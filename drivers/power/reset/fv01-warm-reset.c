// SPDX-License-Identifier: GPL-2.0-only
/*
 * FV01 / FV04 warm-reset helper for Qualcomm bootloader/fastboot and EDL (9008) modes.
 *
 * - FV01 (QCS6490, OEM TZ.XF.5.11 EL1): standard PSCI_0_2_FN_SYSTEM_RESET forces
 *   PMIC PON_PBS (0x0852) to Hard Reset, wiping SDAM2 reboot-mode and TCSR/IMEM
 *   download cookies. Invoking QCOM_SCM_SVC_PWR / DEASSERT_PS_HOLD (0x42000902)
 *   preserves the warm-reset state when a special reboot target is requested.
 * - FV04 (QCS8550, Gunyah VMID 3): programs IMEM restart_reason@65c (or EDL
 *   diag_dload@c8 + TCSR_BOOT_MISC_DETECT 0x01fd9000) and requests architectural
 *   warm reset (REBOOT_WARM -> PSCI 1.1 SYSTEM_RESET2) alongside PMK8550 SDAM
 *   nvmem-reboot-mode.
 */

#include <asm/barrier.h>
#include <asm/virt.h>
#include <linux/arm-smccc.h>
#include <linux/auxiliary_bus.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/efi.h>
#include <linux/firmware/qcom/qcom_scm.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/kernel.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/phy/phy.h>
#include <linux/reboot.h>
#include <linux/soc/qcom/pdr.h>
#include <linux/soc/qcom/pmic_glink.h>
#include <linux/spmi.h>
#include <linux/string.h>
#include <linux/syscore_ops.h>

#define FV01_TCSR_BOOT_MISC_DETECT	0x01fd3000ULL
#define FV04_TCSR_BOOT_MISC_DETECT	0x01fd9000ULL
#define FV01_IMEM_BASE			0x146aa000ULL
#define FV01_IMEM_SIZE			0x1000UL
#define FV01_IMEM_DIAG_DLOAD_OFFSET	0x0c8UL
#define FV01_IMEM_RESTART_REASON_OFFSET	0x65cUL
#define FV01_RESTART_REASON_BOOTLOADER	0x77665500U
#define FV01_RESTART_REASON_RECOVERY	0x77665502U

#define FV01_SCM_DEASSERT_PS_HOLD	0x42000902UL

/*
 * FV04 (QCS8550 + PMK8550 [0-00] + PM8550 [0-01] + PM8550B [0-07]):
 * XBL configures CBLPWR (0x9f58 -> SID=1, PID=0x8c, INT=0) and SYSOK
 * (0x9f60 -> SID=7, PID=0x1c, INT=2) in PMK8550 SDAM48 on every boot so
 * 12V cold plug-in auto-powers on the board.
 *
 * Do NOT enter PM8550B Factory Ship Mode (BC_SHIP_MODE_REQ_SET 0x36 ->
 * 0-07 0x2852 bit 0) on software poweroff: Ship Mode powers down PMIC PON
 * comparators so KPDPWR_N (the physical power button) cannot wake the board
 * until 12V DC is unplugged and re-applied.
 *
 * Instead, using peripherals natively owned by Apps (EE=0) under factory
 * xbl_config:
 *   1. Clear PMK8550 SDAM16 0-00 0x7f5f (0x03 -> 0x00) and set SDAM02
 *      0-00 0x719f bit 0 so the PMK8550/PM8550B shutdown PBS sequence
 *      (0x6df4 / 0x6e88) neither bounces Type-C CC (0-07 0x2b44) for
 *      Android off-mode charging nor pulses 0-07 0x1ce1 bit 2.
 *   2. Suspend PM8550B USBIN + WLSIN (ADSP BC_GENERIC_DEBUG_PROP_SET 0x46
 *      plus direct SPMI 0-07 0x2954 = 0x01 / 0x2a54 = 0x01), dropping
 *      0-07 0x1c10 bit 2 (SYSOK) to 0 while keeping 0-07 0x2852 == 0x00.
 *   3. Mask PM8550 CBLPWR (0-01 0x8c16 / 0x8c14) while leaving KPDPWR_N
 *      (0-00 0x0815 bit 7) enabled.
 * Apply after device_shutdown() (SYS_OFF_MODE_POWER_OFF_PREPARE) and
 * re-assert atomically in syscore_shutdown() right before PSCI SYSTEM_OFF,
 * then restore defaults on the next boot.
 */
#define PMK8550_SDAM02_SYSOK_SKIP	0x719fU
#define PMK8550_SDAM16_SHDN_TYPEC_CFG	0x7f5fU
#define PMK8550_SDAM16_SHDN_DEFAULT	0x03U

#define PM8550_GPIO5_CBLPWR_LATCHED_CLR	0x8c14U
#define PM8550_GPIO5_CBLPWR_EN_SET	0x8c15U
#define PM8550_GPIO5_CBLPWR_EN_CLR	0x8c16U

#define PM8550B_PBS_INT_RT_STS		0x1c10U
#define PM8550B_PBS_SYSOK_BIT		0x04U
#define PM8550B_BATIF_SHIP_MODE_CTRL	0x2852U
#define PM8550B_USB_CMD_IL		0x2954U
#define PM8550B_WLS_CMD_IL		0x2a54U
#define PM8550B_EUSB2_RPTR_STATUS	0xfd08U
#define PM8550B_EUSB2_EN_CTL1		0xfd46U
#define PM8550B_EUSB2_FORCE_EN_5	0xfde8U
#define PM8550B_EUSB2_FORCE_VAL_5	0xfdedU

#define BC_GENERIC_DEBUG_PROP_SET	0x46U
#define FV04_DBG_PROP_USB_ICL		0U
#define FV04_DBG_PROP_INPUT_SUSPEND	2U

enum fv01_reset_target {
	FV01_RESET_NORMAL = 0,
	FV01_RESET_BOOTLOADER,
	FV01_RESET_RECOVERY,
	FV01_RESET_EDL,
};

static void __iomem *fv01_imem_base;
static enum fv01_reset_target fv01_target;
static u64 fv01_tcsr_boot_misc = FV01_TCSR_BOOT_MISC_DETECT;
static bool fv04_psci_warm_mode;
static struct phy *fv04_edl_usb2_phy;

static void fv04_pin_usb2_phy_for_edl(void)
{
	struct device_node *usb_np;
	int rc_init, rc_pwr;

	if (!IS_ENABLED(CONFIG_GENERIC_PHY) || fv04_edl_usb2_phy)
		return;

	usb_np = of_find_node_by_path("/soc@0/usb@a600000");
	if (!usb_np)
		return;

	fv04_edl_usb2_phy = of_phy_get(usb_np, "usb2-phy");
	of_node_put(usb_np);
	if (IS_ERR(fv04_edl_usb2_phy)) {
		fv04_edl_usb2_phy = NULL;
		return;
	}

	/*
	 * Hold an extra init + power reference on usb_1_hsphy before
	 * device_shutdown() so dwc3_core_exit() does not disable the
	 * PM8550B eUSB2 repeater LDO supplies (vdd18 / vdd3) needed by
	 * QCS8550 PBL 9008 USB2 enumeration.
	 */
	rc_init = phy_init(fv04_edl_usb2_phy);
	rc_pwr = phy_power_on(fv04_edl_usb2_phy);
	pr_info("fv01-warm-reset: pinned FV04 usb2-phy + eusb2-repeater for EDL (init=%d pwr=%d)\n",
		rc_init, rc_pwr);
}

static const char *fv01_reset_name(enum fv01_reset_target target)
{
	switch (target) {
	case FV01_RESET_EDL:
		return "edl";
	case FV01_RESET_BOOTLOADER:
		return "bootloader";
	case FV01_RESET_RECOVERY:
		return "recovery";
	default:
		return "normal";
	}
}

static void fv01_program_warm_cookies(void)
{
	int ret;

	if (fv01_target == FV01_RESET_NORMAL)
		return;

	if (fv01_target == FV01_RESET_EDL) {
		if (fv01_imem_base) {
			if (fv04_psci_warm_mode) {
				/*
				 * QCS8550 factory qcom-dload-mode leaves IMEM diag_dload@c8
				 * clear on `reboot edl` so xbl_s_devprg_ns.melf runs clean
				 * DDR_FW_Init_APPs without entering RamDump abort.
				 */
				writel_relaxed(0U, fv01_imem_base + FV01_IMEM_DIAG_DLOAD_OFFSET + 0x0);
				writel_relaxed(0U, fv01_imem_base + FV01_IMEM_DIAG_DLOAD_OFFSET + 0x4);
				writel_relaxed(0U, fv01_imem_base + FV01_IMEM_DIAG_DLOAD_OFFSET + 0x8);
				writel_relaxed(0U, fv01_imem_base + FV01_IMEM_RESTART_REASON_OFFSET);
			} else {
				writel_relaxed(0x322a4f99U,
					       fv01_imem_base + FV01_IMEM_DIAG_DLOAD_OFFSET + 0x0);
				writel_relaxed(0xc67e4350U,
					       fv01_imem_base + FV01_IMEM_DIAG_DLOAD_OFFSET + 0x4);
				writel_relaxed(0x77777777U,
					       fv01_imem_base + FV01_IMEM_DIAG_DLOAD_OFFSET + 0x8);
			}
			dsb(sy);
		}
		ret = qcom_scm_io_writel(fv01_tcsr_boot_misc, 0x1U);
		if (ret)
			pr_err("fv01-warm-reset: failed to write TCSR_BOOT_MISC_DETECT: %d\n",
			       ret);
	} else if (fv01_imem_base) {
		u32 reason = (fv01_target == FV01_RESET_RECOVERY) ?
			     FV01_RESTART_REASON_RECOVERY :
			     FV01_RESTART_REASON_BOOTLOADER;

		writel_relaxed(reason, fv01_imem_base + FV01_IMEM_RESTART_REASON_OFFSET);
		dsb(sy);
	}

	if (fv04_psci_warm_mode)
		reboot_mode = REBOOT_WARM;

#ifdef CONFIG_EFI
	/*
	 * Under U-Boot EFI runtime services, machine_restart() invokes
	 * efi_reboot() before do_kernel_restart(). Bypass generic EFI
	 * ResetSystem when a special Qualcomm target (bootloader/edl/recovery)
	 * was requested so fv01_warm_restart_handler issues the exact vendor
	 * PSCI SYSTEM_RESET2 cookie.
	 */
	efi.runtime_supported_mask &= ~EFI_RT_SUPPORTED_RESET_SYSTEM;
#endif
}

#if IS_REACHABLE(CONFIG_QCOM_PMIC_GLINK) && !IS_ENABLED(CONFIG_BATTERY_QCOM_BATTMGR)
struct fv04_dbg_prop_req {
	struct pmic_glink_hdr hdr;
	__le32 prop_id;
	__le32 data;
};

struct fv04_dbg_prop_resp {
	struct pmic_glink_hdr hdr;
	__le32 status;
};

static struct pmic_glink_client *fv04_battmgr_client;
static struct completion fv04_battmgr_ack;
static bool fv04_battmgr_service_up;
static u32 fv04_battmgr_last_status;
static bool fv04_aux_drv_registered;

static void fv04_battmgr_callback(const void *data, size_t len, void *priv)
{
	const struct fv04_dbg_prop_resp *resp = data;

	if (len < sizeof(struct pmic_glink_hdr))
		return;
	if (le32_to_cpu(resp->hdr.opcode) != BC_GENERIC_DEBUG_PROP_SET)
		return;

	fv04_battmgr_last_status = (len >= sizeof(*resp)) ?
				   le32_to_cpu(resp->status) : 0U;
	complete(&fv04_battmgr_ack);
}

static void fv04_battmgr_pdr_notify(void *priv, int state)
{
	fv04_battmgr_service_up = (state == SERVREG_SERVICE_STATE_UP);
}

static int fv04_battmgr_send_dbg_prop(u32 prop_id, u32 val)
{
	struct fv04_dbg_prop_req req = {
		.hdr.owner = cpu_to_le32(PMIC_GLINK_OWNER_BATTMGR),
		.hdr.type = cpu_to_le32(PMIC_GLINK_REQ_RESP),
		.hdr.opcode = cpu_to_le32(BC_GENERIC_DEBUG_PROP_SET),
		.prop_id = cpu_to_le32(prop_id),
		.data = cpu_to_le32(val),
	};
	unsigned long left;
	int rc;

	if (!fv04_battmgr_client || !fv04_battmgr_service_up)
		return -ENODEV;

	reinit_completion(&fv04_battmgr_ack);
	fv04_battmgr_last_status = 0xffffffffU;
	rc = pmic_glink_send(fv04_battmgr_client, &req, sizeof(req));
	if (rc < 0)
		return rc;

	left = wait_for_completion_timeout(&fv04_battmgr_ack,
					   msecs_to_jiffies(800));
	if (!left)
		return -ETIMEDOUT;

	return fv04_battmgr_last_status ? -EIO : 0;
}

static int fv04_suspend_charger_inputs_for_poweroff(void)
{
	int rc0, rc2;

	rc0 = fv04_battmgr_send_dbg_prop(FV04_DBG_PROP_USB_ICL, 0U);
	rc2 = fv04_battmgr_send_dbg_prop(FV04_DBG_PROP_INPUT_SUSPEND, 0U);
	return rc0 ? rc0 : rc2;
}

static int fv04_battmgr_aux_probe(struct auxiliary_device *adev,
				  const struct auxiliary_device_id *id)
{
	struct pmic_glink_client *cl;

	init_completion(&fv04_battmgr_ack);
	cl = devm_pmic_glink_client_alloc(&adev->dev, PMIC_GLINK_OWNER_BATTMGR,
					  fv04_battmgr_callback,
					  fv04_battmgr_pdr_notify, NULL);
	if (IS_ERR(cl))
		return PTR_ERR(cl);

	fv04_battmgr_client = cl;
	pmic_glink_client_register(cl);
	return 0;
}

static void fv04_battmgr_aux_remove(struct auxiliary_device *adev)
{
	fv04_battmgr_service_up = false;
	fv04_battmgr_client = NULL;
}

static const struct auxiliary_device_id fv04_battmgr_aux_ids[] = {
	{ .name = "pmic_glink.power-supply" },
	{},
};

static struct auxiliary_driver fv04_battmgr_aux_drv = {
	.name = "fv04_poweroff_battmgr",
	.probe = fv04_battmgr_aux_probe,
	.remove = fv04_battmgr_aux_remove,
	.id_table = fv04_battmgr_aux_ids,
};

static void fv04_register_battmgr_poweroff_helper(void)
{
	int rc = auxiliary_driver_register(&fv04_battmgr_aux_drv);

	if (rc)
		pr_warn("fv01-warm-reset: failed to register FV04 battmgr helper: %d\n",
			rc);
	else
		fv04_aux_drv_registered = true;
}

static void fv04_unregister_battmgr_poweroff_helper(void)
{
	if (fv04_aux_drv_registered) {
		auxiliary_driver_unregister(&fv04_battmgr_aux_drv);
		fv04_aux_drv_registered = false;
	}
}
#else
static inline int fv04_suspend_charger_inputs_for_poweroff(void)
{
	return -EOPNOTSUPP;
}
static inline void fv04_register_battmgr_poweroff_helper(void) {}
static inline void fv04_unregister_battmgr_poweroff_helper(void) {}
#endif

#if IS_ENABLED(CONFIG_SPMI)
static struct spmi_device *fv04_spmi_s0;
static struct spmi_device *fv04_spmi_s1;
static struct spmi_device *fv04_spmi_s7;

static struct spmi_device *fv04_get_spmi_dev(const char *dt_path)
{
	struct device_node *np = of_find_node_by_path(dt_path);
	struct spmi_device *sdev;

	if (!np)
		return NULL;
	sdev = spmi_find_device_by_of_node(np);
	of_node_put(np);
	return sdev;
}

static int fv04_spmi_read8(struct spmi_device *sdev, u16 addr, u8 *val)
{
	if (!sdev)
		return -ENODEV;
	return spmi_ext_register_readl(sdev, addr, val, 1);
}

static int fv04_spmi_write8(struct spmi_device *sdev, u16 addr, u8 val)
{
	if (!sdev)
		return -ENODEV;
	return spmi_ext_register_writel(sdev, addr, &val, 1);
}

static void fv04_init_pon_spmi(void)
{
	u8 v8c15 = 0xff, v1c10 = 0xff, v2852 = 0xff, v2954 = 0xff, v7f5f = 0xff;
	int w8c = -ENODEV;

	fv04_spmi_s0 = fv04_get_spmi_dev("/soc@0/spmi@c400000/pmic@0");
	fv04_spmi_s1 = fv04_get_spmi_dev("/soc@0/spmi@c400000/pmic@1");
	fv04_spmi_s7 = fv04_get_spmi_dev("/soc@0/spmi@c400000/pmic@7");

	/* Restore normal runtime SDAM and charger input state on every boot */
	if (fv04_spmi_s0) {
		fv04_spmi_write8(fv04_spmi_s0, PMK8550_SDAM02_SYSOK_SKIP, 0x00U);
		fv04_spmi_write8(fv04_spmi_s0, PMK8550_SDAM16_SHDN_TYPEC_CFG,
				 PMK8550_SDAM16_SHDN_DEFAULT);
		fv04_spmi_read8(fv04_spmi_s0, PMK8550_SDAM16_SHDN_TYPEC_CFG, &v7f5f);
	}
	if (fv04_spmi_s1) {
		w8c = fv04_spmi_write8(fv04_spmi_s1, PM8550_GPIO5_CBLPWR_EN_SET, 0x01U);
		fv04_spmi_read8(fv04_spmi_s1, PM8550_GPIO5_CBLPWR_EN_SET, &v8c15);
	}
	if (fv04_spmi_s7) {
		fv04_spmi_write8(fv04_spmi_s7, PM8550B_USB_CMD_IL, 0x00U);
		fv04_spmi_write8(fv04_spmi_s7, PM8550B_WLS_CMD_IL, 0x00U);
		fv04_spmi_read8(fv04_spmi_s7, PM8550B_PBS_INT_RT_STS, &v1c10);
		fv04_spmi_read8(fv04_spmi_s7, PM8550B_BATIF_SHIP_MODE_CTRL, &v2852);
		fv04_spmi_read8(fv04_spmi_s7, PM8550B_USB_CMD_IL, &v2954);
	}

	pr_info("fv01-warm-reset: FV04 PON init 8c15=0x%x(wr=%d) 1c10=0x%x 2954=0x%x 2852=0x%x 7f5f=0x%x\n",
		v8c15, w8c, v1c10, v2954, v2852, v7f5f);
}

static void fv04_release_pon_spmi(void)
{
	spmi_device_put(fv04_spmi_s0);
	spmi_device_put(fv04_spmi_s1);
	spmi_device_put(fv04_spmi_s7);
	fv04_spmi_s0 = NULL;
	fv04_spmi_s1 = NULL;
	fv04_spmi_s7 = NULL;
}

static void fv04_apply_poweroff_spmi_regs(void)
{
	if (fv04_spmi_s0) {
		fv04_spmi_write8(fv04_spmi_s0, PMK8550_SDAM16_SHDN_TYPEC_CFG, 0x00U);
		fv04_spmi_write8(fv04_spmi_s0, PMK8550_SDAM02_SYSOK_SKIP, 0x01U);
	}
	if (fv04_spmi_s7) {
		fv04_spmi_write8(fv04_spmi_s7, PM8550B_USB_CMD_IL, 0x01U);
		fv04_spmi_write8(fv04_spmi_s7, PM8550B_WLS_CMD_IL, 0x01U);
	}
	if (fv04_spmi_s1) {
		fv04_spmi_write8(fv04_spmi_s1, PM8550_GPIO5_CBLPWR_EN_CLR, 0x01U);
		fv04_spmi_write8(fv04_spmi_s1, PM8550_GPIO5_CBLPWR_LATCHED_CLR, 0x01U);
	}
}

static void fv04_prepare_poweroff_pon_state(const char *stage)
{
	u8 v1c10 = 0xff, v2852 = 0xff, v2954 = 0xff, v7f5f = 0xff, v719f = 0xff;
	int rc_glink, i;

	rc_glink = fv04_suspend_charger_inputs_for_poweroff();
	fv04_apply_poweroff_spmi_regs();

	if (fv04_spmi_s7) {
		for (i = 0; i < 25; i++) {
			if (!fv04_spmi_read8(fv04_spmi_s7, PM8550B_PBS_INT_RT_STS, &v1c10) &&
			    !(v1c10 & PM8550B_PBS_SYSOK_BIT))
				break;
			msleep(10);
			fv04_spmi_write8(fv04_spmi_s7, PM8550B_USB_CMD_IL, 0x01U);
		}
		fv04_spmi_read8(fv04_spmi_s7, PM8550B_BATIF_SHIP_MODE_CTRL, &v2852);
		fv04_spmi_read8(fv04_spmi_s7, PM8550B_USB_CMD_IL, &v2954);
	}
	if (fv04_spmi_s0) {
		fv04_spmi_read8(fv04_spmi_s0, PMK8550_SDAM16_SHDN_TYPEC_CFG, &v7f5f);
		fv04_spmi_read8(fv04_spmi_s0, PMK8550_SDAM02_SYSOK_SKIP, &v719f);
	}

	pr_emerg("fv01-warm-reset: FV04 poweroff %s (glink=%d 1c10=0x%x 2954=0x%x 7f5f=0x%x 719f=0x%x 2852=0x%x)\n",
		 stage, rc_glink, v1c10, v2954, v7f5f, v719f, v2852);
}

static void fv04_syscore_shutdown(void *data)
{
	u8 v1c10 = 0xff, v2852 = 0xff, v2954 = 0xff, v7f5f = 0xff, v719f = 0xff;
	int i;

	if (!fv04_psci_warm_mode || system_state != SYSTEM_POWER_OFF)
		return;

	fv04_apply_poweroff_spmi_regs();

	if (fv04_spmi_s7) {
		for (i = 0; i < 20; i++) {
			if (!fv04_spmi_read8(fv04_spmi_s7, PM8550B_PBS_INT_RT_STS, &v1c10) &&
			    !(v1c10 & PM8550B_PBS_SYSOK_BIT))
				break;
			udelay(1000);
			fv04_spmi_write8(fv04_spmi_s7, PM8550B_USB_CMD_IL, 0x01U);
		}
		fv04_spmi_read8(fv04_spmi_s7, PM8550B_BATIF_SHIP_MODE_CTRL, &v2852);
		fv04_spmi_read8(fv04_spmi_s7, PM8550B_USB_CMD_IL, &v2954);
	}
	if (fv04_spmi_s0) {
		fv04_spmi_read8(fv04_spmi_s0, PMK8550_SDAM16_SHDN_TYPEC_CFG, &v7f5f);
		fv04_spmi_read8(fv04_spmi_s0, PMK8550_SDAM02_SYSOK_SKIP, &v719f);
	}

	pr_emerg("fv01-warm-reset: FV04 syscore poweroff (1c10=0x%x 2954=0x%x 7f5f=0x%x 719f=0x%x 2852=0x%x)\n",
		 v1c10, v2954, v7f5f, v719f, v2852);
}

static void fv04_assert_eusb2_repeater_for_edl(void)
{
	u8 r_en = 0xffU, r_st = 0xffU;

	if (!fv04_spmi_s7)
		return;

	fv04_spmi_write8(fv04_spmi_s7, PM8550B_EUSB2_FORCE_EN_5, 0x00U);
	fv04_spmi_write8(fv04_spmi_s7, PM8550B_EUSB2_FORCE_VAL_5, 0x00U);
	fv04_spmi_write8(fv04_spmi_s7, PM8550B_EUSB2_EN_CTL1, 0x80U);
	fv04_spmi_read8(fv04_spmi_s7, PM8550B_EUSB2_EN_CTL1, &r_en);
	fv04_spmi_read8(fv04_spmi_s7, PM8550B_EUSB2_RPTR_STATUS, &r_st);
	pr_emerg("fv01-warm-reset: FV04 eUSB2 repeater active for 9008 (fd46=0x%x fd08=0x%x)\n",
		 r_en, r_st);
}

static const struct syscore_ops fv04_syscore_ops = {
	.shutdown = fv04_syscore_shutdown,
};

static struct syscore fv04_syscore = {
	.ops = &fv04_syscore_ops,
};
static bool fv04_syscore_registered;
#else
static inline void fv04_init_pon_spmi(void) {}
static inline void fv04_release_pon_spmi(void) {}
static inline void fv04_assert_eusb2_repeater_for_edl(void) {}
static inline void fv04_prepare_poweroff_pon_state(const char *stage)
{
	fv04_suspend_charger_inputs_for_poweroff();
}
#endif

static struct sys_off_handler *fv04_poweroff_prep_hdl;

static int fv04_poweroff_prep_cb(struct sys_off_data *data)
{
	if (fv04_psci_warm_mode)
		fv04_prepare_poweroff_pon_state("post-dev-shutdown");
	return NOTIFY_DONE;
}

static int fv01_warm_reboot_notify(struct notifier_block *nb,
				   unsigned long action, void *data)
{
	const char *cmd = data;

	if (action == SYS_POWER_OFF && fv04_psci_warm_mode) {
		fv04_prepare_poweroff_pon_state("pre-dev-shutdown");
		return NOTIFY_DONE;
	}

	if (action != SYS_RESTART || !cmd) {
		fv01_target = FV01_RESET_NORMAL;
		return NOTIFY_DONE;
	}

	if (!strcmp(cmd, "edl"))
		fv01_target = FV01_RESET_EDL;
	else if (!strcmp(cmd, "bootloader") || !strcmp(cmd, "fastboot"))
		fv01_target = FV01_RESET_BOOTLOADER;
	else if (!strcmp(cmd, "recovery"))
		fv01_target = FV01_RESET_RECOVERY;
	else
		fv01_target = FV01_RESET_NORMAL;

	if (fv04_psci_warm_mode && fv01_target == FV01_RESET_EDL)
		fv04_pin_usb2_phy_for_edl();

	/* Program cookies before machine_restart() so EFI ResetSystem sees them too */
	fv01_program_warm_cookies();

	return NOTIFY_DONE;
}

static int fv01_warm_restart_handler(struct notifier_block *nb,
				     unsigned long action, void *data)
{
	struct arm_smccc_res res;

	if (fv01_target == FV01_RESET_NORMAL)
		return NOTIFY_DONE;

	fv01_program_warm_cookies();

	if (fv04_psci_warm_mode) {
		if (fv01_target == FV01_RESET_EDL)
			fv04_assert_eusb2_repeater_for_edl();
		pr_emerg("fv01-warm-reset: FV04 warm-reset cookies set for %s\n",
			 fv01_reset_name(fv01_target));
		if (fv01_target == FV01_RESET_EDL)
			arm_smccc_smc(0xc4000012UL, 0x80000000UL, 0UL, 0, 0, 0, 0, 0, &res);
		else if (fv01_target == FV01_RESET_BOOTLOADER)
			arm_smccc_smc(0xc4000012UL, 0x80010001UL, 0x2UL, 0, 0, 0, 0, 0, &res);
		return NOTIFY_DONE;
	}

	if (!is_hyp_mode_available()) {
		pr_emerg("fv01-warm-reset: invoking SCM DEASSERT_PS_HOLD for %s\n",
			 fv01_reset_name(fv01_target));
		arm_smccc_smc(FV01_SCM_DEASSERT_PS_HOLD, 1, 0, 0, 0, 0, 0, 0, &res);
	}

	return NOTIFY_DONE;
}

static struct notifier_block fv01_warm_reboot_nb = {
	.notifier_call = fv01_warm_reboot_notify,
	.priority = 255,
};

static struct notifier_block fv01_warm_restart_nb = {
	.notifier_call = fv01_warm_restart_handler,
	.priority = 200,
};

static int __init fv01_warm_reset_init(void)
{
	int ret;

	if (of_machine_is_compatible("faiot,fv04") ||
	    of_machine_is_compatible("qcom,kalamap-hdk")) {
		fv01_tcsr_boot_misc = FV04_TCSR_BOOT_MISC_DETECT;
		fv04_psci_warm_mode = true;
	} else if (!of_machine_is_compatible("faiot,fv01") &&
		   !of_machine_is_compatible("qcom,yupikp-iot")) {
		return 0;
	}

	fv01_imem_base = ioremap(FV01_IMEM_BASE, FV01_IMEM_SIZE);
	if (!fv01_imem_base)
		pr_warn("fv01-warm-reset: failed to ioremap IMEM, IMEM cookies skipped\n");

	ret = register_reboot_notifier(&fv01_warm_reboot_nb);
	if (ret)
		goto err_unmap;

	ret = register_restart_handler(&fv01_warm_restart_nb);
	if (ret)
		goto err_unreg_reboot;

	if (fv04_psci_warm_mode) {
		fv04_register_battmgr_poweroff_helper();
		fv04_init_pon_spmi();
		fv04_poweroff_prep_hdl = register_sys_off_handler(
			SYS_OFF_MODE_POWER_OFF_PREPARE, SYS_OFF_PRIO_DEFAULT,
			fv04_poweroff_prep_cb, NULL);
		if (IS_ERR(fv04_poweroff_prep_hdl)) {
			pr_warn("fv01-warm-reset: failed to register poweroff_prep handler: %ld\n",
				PTR_ERR(fv04_poweroff_prep_hdl));
			fv04_poweroff_prep_hdl = NULL;
		}
#if IS_ENABLED(CONFIG_SPMI)
		register_syscore(&fv04_syscore);
		fv04_syscore_registered = true;
#endif
	}

	pr_info("fv01-warm-reset: registered bootloader/recovery/edl warm-reset handler\n");
	return 0;

err_unreg_reboot:
#if IS_ENABLED(CONFIG_SPMI)
	if (fv04_syscore_registered) {
		unregister_syscore(&fv04_syscore);
		fv04_syscore_registered = false;
	}
#endif
	unregister_sys_off_handler(fv04_poweroff_prep_hdl);
	fv04_poweroff_prep_hdl = NULL;
	fv04_release_pon_spmi();
	fv04_unregister_battmgr_poweroff_helper();
	unregister_reboot_notifier(&fv01_warm_reboot_nb);
err_unmap:
	if (fv01_imem_base) {
		iounmap(fv01_imem_base);
		fv01_imem_base = NULL;
	}
	return ret;
}
late_initcall(fv01_warm_reset_init);
