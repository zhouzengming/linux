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
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/efi.h>
#include <linux/firmware/qcom/qcom_scm.h>
#include <linux/init.h>
#include <linux/io.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/phy/phy.h>
#include <linux/reboot.h>
#include <linux/spmi.h>
#include <linux/string.h>
#include <linux/syscore_ops.h>
#include <linux/workqueue.h>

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
 * During S5 Shutdown, PMK8550 PBS broadcasts a slave digital shutdown reset
 * pulse (pbs 0x6de0: 0x5e089e82 -> 0x5e089e02) before arming rising-edge PON
 * triggers from SDAM48 (pbs 0x433c -> 0-07 0x1c15 |= 0x04 SYSOK). Any volatile
 * override that holds SYSOK low before S5 (such as 0-07 0x2954 = 0x01 or
 * 0-07 0x2b44 = 0x11) is reset back to 0x00 by pbs 0x6de0, causing VBUS/SYSOK
 * to rise 0 -> 1 after 0x1c15 is armed (spurious PON 0x71c2). Conversely, if
 * an active USB-PD 3.0 Explicit Contract is left running into S5, the external
 * PD Source issues a Hard Reset (VBUS 5V -> 0V -> 5V) after Hexagon ADSP dies,
 * also creating a 0 -> 1 SYSOK rising edge.
 *
 * Therefore, to keep SYSOK steady (no 0 -> 1 edge after pbs 0x433c) while
 * preserving KPDPWR_N (0-07 0x2852 == 0x00):
 *   1. If Type-C / USBIN is attached in SYS_OFF_MODE_POWER_OFF_PREPARE, pulse
 *      0-07 0x2b44 = 0x11 unmasked for 20 ms (letting ADSP clear 0-07 0x2d4c
 *      USB_PDPHY_FRAME_FILTER), then mask SCHG_TYPEC/SCHG_USB IRQs and hold
 *      0x2b44 = 0x11 until VBUS reaches vSafe0V (up to 250 ms) so the external
 *      PD Source exits its Explicit PD 3.0 Contract; then set 0x2b44 = 0x00
 *      and 0x2954 = 0x00 (matching pbs 0x6de0 reset state with PD disabled)
 *      and wait for steady passive vSafe5V (0-07 0x1c10 bit 2 == 1) before S5.
 *   2. Clear PMK8550 SDAM16 0-00 0x7f5f (0x03 -> 0x00) so pbs 0x6df4 does not
 *      bounce Type-C CC during S5, and set SDAM02 0-00 0x719f = 0x01 so
 *      pbs 0x6e88 skips the Android off-mode charger re-trigger (0-07 0x1ce0)
 *      when SYSOK is already high.
 *   3. Mask PM8550 CBLPWR (0-01 0x8c16 / 0x8c14) while leaving KPDPWR_N
 *      (0-00 0x0815 bit 7) enabled, and restore runtime defaults on next boot.
 *
 * Runtime 12V DC vs Type-C USBIN power-path arbitration on FV04 / RhinoPi-X1:
 *   The carrier board steps 12V DC down to ~4.07 V onto PM8550B VBAT (leaving
 *   0-07 0x2a06 DCIN unused) and wires 12V presence to PM8550 GPIO5 (0-01
 *   0x8c10 bit 0), whereas OEM signed adsp_dtb.mbn / xbl_config.elf keep
 *   Qualcomm's 4.35 V mobile battery-charging and USB-PD Sink policy enabled.
 *   Without HLOS arbitration, attaching a USB-C PD host switches PM8550B
 *   VPH_PWR onto USBIN (0-07 0x270b USE_USBIN=1), back-feeds the 4.07 V buck
 *   rail, clamps USBIN via AICL (~1.3 A), and trips PM8550B UVLO under load.
 *   Whenever PM8550 GPIO5 reports 12V DC present (0-01 0x8c10 bit 0 == 1),
 *   assert PM8550B_USB_CMD_IL USBIN_SUSPEND (0-07 0x2954 bit 0 = 1) so VPH_PWR
 *   is supplied exclusively by 12V DC while keeping Type-C peripheral data
 *   active; clear USBIN_SUSPEND when 12V DC is absent or before S5 poweroff.
 */
#define PMK8550_SDAM02_SYSOK_SKIP	0x719fU
#define PMK8550_SDAM16_SHDN_TYPEC_CFG	0x7f5fU
#define PMK8550_SDAM16_SHDN_DEFAULT	0x03U

#define PM8550_GPIO5_CBLPWR_INT_RT_STS	0x8c10U
#define PM8550_GPIO5_CBLPWR_PRESENT_BIT	0x01U
#define PM8550_GPIO5_CBLPWR_LATCHED_CLR	0x8c14U
#define PM8550_GPIO5_CBLPWR_EN_SET	0x8c15U
#define PM8550_GPIO5_CBLPWR_EN_CLR	0x8c16U

#define PM8550B_PBS_INT_RT_STS		0x1c10U
#define PM8550B_PBS_SYSOK_BIT		0x04U
#define PM8550B_POWER_PATH_STATUS	0x270bU
#define PM8550B_BATIF_SHIP_MODE_CTRL	0x2852U
#define PM8550B_USB_INT_RT_STS		0x2910U
#define PM8550B_USB_PLUGIN_BIT		0x10U
#define PM8550B_USB_INT_EN_CLR		0x2916U
#define PM8550B_USB_CMD_IL		0x2954U
#define PM8550B_USB_SUSPEND_BIT		0x01U
#define PM8550B_WLS_CMD_IL		0x2a54U
#define PM8550B_TYPEC_SM_STATUS		0x2b0aU
#define PM8550B_TYPEC_VBUS_VSAFE0V	0x40U
#define PM8550B_TYPEC_MISC_STATUS	0x2b0bU
#define PM8550B_TYPEC_CC_ATTACHED	0x01U
#define PM8550B_TYPEC_INT_EN_SET	0x2b15U
#define PM8550B_TYPEC_INT_EN_CLR	0x2b16U
#define PM8550B_TYPEC_INT_DEFAULT	0x1dU
#define PM8550B_TYPEC_MODE_CFG		0x2b44U
#define PM8550B_TYPEC_ROLE_MASK		0x07U
#define PM8550B_TYPEC_DEFAULT_DRP	0x10U
#define PM8550B_TYPEC_DISABLE_CMD	0x11U
#define PM8550B_TYPEC_INT_EN_CFG1	0x2b5eU
#define PM8550B_TYPEC_INT_CFG1_DEFAULT	0x03U
#define PM8550B_EUSB2_RPTR_STATUS	0xfd08U
#define PM8550B_EUSB2_EN_CTL1		0xfd46U
#define PM8550B_EUSB2_FORCE_EN_5	0xfde8U
#define PM8550B_EUSB2_FORCE_VAL_5	0xfdedU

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
	struct device_node *usb_np = NULL, *np;
	int rc_init, rc_pwr;

	if (!IS_ENABLED(CONFIG_GENERIC_PHY) || fv04_edl_usb2_phy)
		return;

	for_each_compatible_node(np, NULL, "snps,dwc3") {
		if (!of_device_is_available(np))
			continue;
		if (of_property_match_string(np, "phy-names", "usb2-phy") >= 0) {
			usb_np = np;
			break;
		}
	}
	if (!usb_np)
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

static struct spmi_device *fv04_find_pmic_spmi(const char *child_compat,
					       u32 fallback_usid,
					       const char *fallback_path)
{
	struct device_node *np, *child;
	struct spmi_device *sdev;

	if (child_compat) {
		for_each_compatible_node(child, NULL, child_compat) {
			if (!of_device_is_available(child))
				continue;
			np = of_get_parent(child);
			if (np) {
				sdev = spmi_find_device_by_of_node(np);
				of_node_put(np);
				if (sdev) {
					of_node_put(child);
					return sdev;
				}
			}
		}
	}

	for_each_compatible_node(np, NULL, "qcom,spmi-pmic") {
		u32 usid = U32_MAX;

		if (!of_device_is_available(np))
			continue;
		if (!of_property_read_u32_index(np, "reg", 0, &usid) &&
		    usid == fallback_usid) {
			sdev = spmi_find_device_by_of_node(np);
			if (sdev) {
				of_node_put(np);
				return sdev;
			}
		}
	}

	return fallback_path ? fv04_get_spmi_dev(fallback_path) : NULL;
}

#define FV04_PWRPATH_FAST_CHECKS	15U
#define FV04_PWRPATH_FAST_DELAY		(2 * HZ)
#define FV04_PWRPATH_STEADY_DELAY	(5 * HZ)

static DEFINE_MUTEX(fv04_pwrpath_lock);
static void fv04_pwrpath_work_fn(struct work_struct *work);
static DECLARE_DELAYED_WORK(fv04_pwrpath_work, fv04_pwrpath_work_fn);
static unsigned int fv04_pwrpath_ticks;
static bool fv04_pwrpath_stopping;

static void fv04_sync_dc_power_path(const char *reason, bool force_log)
{
	u8 v8c10 = 0, cur_2954 = 0, next_2954, v2954 = 0xff, v270b = 0xff;
	bool dc_12v_present;

	if (READ_ONCE(fv04_pwrpath_stopping) || !fv04_spmi_s1 || !fv04_spmi_s7)
		return;

	mutex_lock(&fv04_pwrpath_lock);
	if (READ_ONCE(fv04_pwrpath_stopping))
		goto out_unlock;

	if (fv04_spmi_read8(fv04_spmi_s1, PM8550_GPIO5_CBLPWR_INT_RT_STS, &v8c10) ||
	    fv04_spmi_read8(fv04_spmi_s7, PM8550B_USB_CMD_IL, &cur_2954))
		goto out_unlock;

	dc_12v_present = !!(v8c10 & PM8550_GPIO5_CBLPWR_PRESENT_BIT);
	next_2954 = (cur_2954 & ~PM8550B_USB_SUSPEND_BIT) |
		    (dc_12v_present ? PM8550B_USB_SUSPEND_BIT : 0x00U);

	if (cur_2954 != next_2954) {
		fv04_spmi_write8(fv04_spmi_s7, PM8550B_USB_CMD_IL, next_2954);
		usleep_range(2000, 4000);
	}

	if (cur_2954 != next_2954 || force_log) {
		fv04_spmi_read8(fv04_spmi_s7, PM8550B_USB_CMD_IL, &v2954);
		fv04_spmi_read8(fv04_spmi_s7, PM8550B_POWER_PATH_STATUS, &v270b);
		pr_info("fv01-warm-reset: FV04 power path -> %s (%s: 8c10=0x%02x 2954=0x%02x->0x%02x 270b=0x%02x)\n",
			dc_12v_present ? "12V-DC (USBIN suspended)" : "Type-C USBIN",
			reason, v8c10, cur_2954, v2954, v270b);
	}

out_unlock:
	mutex_unlock(&fv04_pwrpath_lock);
}

static void fv04_pwrpath_work_fn(struct work_struct *work)
{
	unsigned long delay;

	if (READ_ONCE(fv04_pwrpath_stopping))
		return;

	fv04_sync_dc_power_path("guard", false);

	if (READ_ONCE(fv04_pwrpath_stopping))
		return;

	if (fv04_pwrpath_ticks < FV04_PWRPATH_FAST_CHECKS) {
		fv04_pwrpath_ticks++;
		delay = FV04_PWRPATH_FAST_DELAY;
	} else {
		delay = round_jiffies_relative(FV04_PWRPATH_STEADY_DELAY);
	}
	schedule_delayed_work(&fv04_pwrpath_work, delay);
}

static void fv04_stop_pwrpath_guard(void)
{
	WRITE_ONCE(fv04_pwrpath_stopping, true);
	cancel_delayed_work_sync(&fv04_pwrpath_work);
}

static void fv04_init_pon_spmi(void)
{
	u8 v8c15 = 0xff, v1c10 = 0xff, v2852 = 0xff, v2954 = 0xff;
	u8 v2b15 = 0xff, v2b44 = 0xff, v2b5e = 0xff, v7f5f = 0xff;
	int w8c = -ENODEV;

	fv04_spmi_s0 = fv04_find_pmic_spmi("qcom,pmk8350-pon", 0,
					   "/soc@0/spmi@c400000/pmic@0");
	fv04_spmi_s1 = fv04_find_pmic_spmi("qcom,pm8550-gpio", 1,
					   "/soc@0/spmi@c400000/pmic@1");
	fv04_spmi_s7 = fv04_find_pmic_spmi("qcom,pm8550b-gpio", 7,
					   "/soc@0/spmi@c400000/pmic@7");

	/* Restore normal runtime SDAM, Type-C DRP, and charger input state on every boot */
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
		fv04_spmi_write8(fv04_spmi_s7, PM8550B_WLS_CMD_IL, 0x00U);
		if (!fv04_spmi_read8(fv04_spmi_s7, PM8550B_TYPEC_INT_EN_CFG1, &v2b5e) &&
		    (v2b5e & PM8550B_TYPEC_INT_CFG1_DEFAULT) != PM8550B_TYPEC_INT_CFG1_DEFAULT)
			fv04_spmi_write8(fv04_spmi_s7, PM8550B_TYPEC_INT_EN_CFG1,
					 PM8550B_TYPEC_INT_CFG1_DEFAULT);
		if (!fv04_spmi_read8(fv04_spmi_s7, PM8550B_TYPEC_INT_EN_SET, &v2b15) &&
		    (v2b15 & PM8550B_TYPEC_INT_DEFAULT) != PM8550B_TYPEC_INT_DEFAULT)
			fv04_spmi_write8(fv04_spmi_s7, PM8550B_TYPEC_INT_EN_SET,
					 PM8550B_TYPEC_INT_DEFAULT);
		if (!fv04_spmi_read8(fv04_spmi_s7, PM8550B_TYPEC_MODE_CFG, &v2b44) &&
		    (v2b44 & PM8550B_TYPEC_ROLE_MASK) != 0U) {
			fv04_spmi_write8(fv04_spmi_s7, PM8550B_TYPEC_MODE_CFG,
					 PM8550B_TYPEC_DEFAULT_DRP);
			fv04_spmi_read8(fv04_spmi_s7, PM8550B_TYPEC_MODE_CFG, &v2b44);
		}
	}

	WRITE_ONCE(fv04_pwrpath_stopping, false);
	fv04_pwrpath_ticks = 0;
	fv04_sync_dc_power_path("boot", true);
	if (fv04_spmi_s1 && fv04_spmi_s7)
		schedule_delayed_work(&fv04_pwrpath_work, FV04_PWRPATH_FAST_DELAY);

	if (fv04_spmi_s7) {
		fv04_spmi_read8(fv04_spmi_s7, PM8550B_PBS_INT_RT_STS, &v1c10);
		fv04_spmi_read8(fv04_spmi_s7, PM8550B_BATIF_SHIP_MODE_CTRL, &v2852);
		fv04_spmi_read8(fv04_spmi_s7, PM8550B_USB_CMD_IL, &v2954);
	}

	pr_info("fv01-warm-reset: FV04 PON init 8c15=0x%x(wr=%d) 1c10=0x%x 2b44=0x%x 2954=0x%x 2852=0x%x 7f5f=0x%x\n",
		v8c15, w8c, v1c10, v2b44, v2954, v2852, v7f5f);
}

static void fv04_release_pon_spmi(void)
{
	fv04_stop_pwrpath_guard();
	spmi_device_put(fv04_spmi_s0);
	spmi_device_put(fv04_spmi_s1);
	spmi_device_put(fv04_spmi_s7);
	fv04_spmi_s0 = NULL;
	fv04_spmi_s1 = NULL;
	fv04_spmi_s7 = NULL;
}

static void fv04_apply_poweroff_sdam_and_cblpwr(void)
{
	if (fv04_spmi_s0) {
		fv04_spmi_write8(fv04_spmi_s0, PMK8550_SDAM16_SHDN_TYPEC_CFG, 0x00U);
		fv04_spmi_write8(fv04_spmi_s0, PMK8550_SDAM02_SYSOK_SKIP, 0x01U);
	}
	if (fv04_spmi_s7) {
		fv04_spmi_write8(fv04_spmi_s7, PM8550B_USB_CMD_IL, 0x00U);
		fv04_spmi_write8(fv04_spmi_s7, PM8550B_WLS_CMD_IL, 0x00U);
	}
	if (fv04_spmi_s1) {
		fv04_spmi_write8(fv04_spmi_s1, PM8550_GPIO5_CBLPWR_EN_CLR, 0x01U);
		fv04_spmi_write8(fv04_spmi_s1, PM8550_GPIO5_CBLPWR_LATCHED_CLR, 0x01U);
	}
}

static void fv04_prepare_poweroff_pon_state(const char *stage)
{
	u8 v1c10 = 0xff, v2852 = 0xff, v2910 = 0xff, v2954 = 0xff;
	u8 v2b0a = 0xff, v2b0b = 0xff, v2b44 = 0xff, v7f5f = 0xff, v719f = 0xff;
	int i;

	fv04_stop_pwrpath_guard();
	fv04_apply_poweroff_sdam_and_cblpwr();
	usleep_range(5000, 8000);

	if (fv04_spmi_s7) {
		fv04_spmi_read8(fv04_spmi_s7, PM8550B_PBS_INT_RT_STS, &v1c10);
		fv04_spmi_read8(fv04_spmi_s7, PM8550B_USB_INT_RT_STS, &v2910);
		fv04_spmi_read8(fv04_spmi_s7, PM8550B_TYPEC_MISC_STATUS, &v2b0b);

		if ((v1c10 & PM8550B_PBS_SYSOK_BIT) ||
		    (v2910 & PM8550B_USB_PLUGIN_BIT) ||
		    (v2b0b & PM8550B_TYPEC_CC_ATTACHED)) {
			/*
			 * Step 1: Unmasked 20 ms TYPEC_DISABLE_CMD pulse so ADSP
			 * disables USB_PDPHY frame filter (0-07 0x2d4c -> 0x00),
			 * then mask Type-C/USB IRQs and hold CC open up to 250 ms
			 * until the PD Source drops VBUS to vSafe0V.
			 */
			fv04_spmi_write8(fv04_spmi_s7, PM8550B_TYPEC_MODE_CFG,
					 PM8550B_TYPEC_DISABLE_CMD);
			msleep(20);
			fv04_spmi_write8(fv04_spmi_s7, PM8550B_TYPEC_INT_EN_CFG1, 0x00U);
			fv04_spmi_write8(fv04_spmi_s7, PM8550B_TYPEC_INT_EN_CLR, 0xffU);
			fv04_spmi_write8(fv04_spmi_s7, PM8550B_USB_INT_EN_CLR, 0xffU);
			fv04_spmi_write8(fv04_spmi_s7, PM8550B_TYPEC_MODE_CFG,
					 PM8550B_TYPEC_DISABLE_CMD);
			for (i = 0; i < 25; i++) {
				msleep(10);
				if (!fv04_spmi_read8(fv04_spmi_s7,
						     PM8550B_TYPEC_SM_STATUS,
						     &v2b0a) &&
				    (v2b0a & PM8550B_TYPEC_VBUS_VSAFE0V))
					break;
			}
			msleep(50);

			/*
			 * Step 2: Re-attach passive Rd at 0x2b44 = 0x00 (matching
			 * pbs 0x6de0 reset state) with ADSP IRQs masked so no new
			 * USB-PD contract starts, and wait for steady vSafe5V
			 * (SYSOK == 1) before entering S5.
			 */
			fv04_spmi_write8(fv04_spmi_s7, PM8550B_USB_CMD_IL, 0x00U);
			fv04_spmi_write8(fv04_spmi_s7, PM8550B_TYPEC_MODE_CFG, 0x00U);
			for (i = 0; i < 50; i++) {
				msleep(10);
				if (!fv04_spmi_read8(fv04_spmi_s7,
						     PM8550B_PBS_INT_RT_STS,
						     &v1c10) &&
				    (v1c10 & PM8550B_PBS_SYSOK_BIT))
					break;
			}
			msleep(100);
		}

		fv04_spmi_read8(fv04_spmi_s7, PM8550B_PBS_INT_RT_STS, &v1c10);
		fv04_spmi_read8(fv04_spmi_s7, PM8550B_TYPEC_SM_STATUS, &v2b0a);
		fv04_spmi_read8(fv04_spmi_s7, PM8550B_BATIF_SHIP_MODE_CTRL, &v2852);
		fv04_spmi_read8(fv04_spmi_s7, PM8550B_USB_CMD_IL, &v2954);
		fv04_spmi_read8(fv04_spmi_s7, PM8550B_TYPEC_MODE_CFG, &v2b44);
	}
	if (fv04_spmi_s0) {
		fv04_spmi_read8(fv04_spmi_s0, PMK8550_SDAM16_SHDN_TYPEC_CFG, &v7f5f);
		fv04_spmi_read8(fv04_spmi_s0, PMK8550_SDAM02_SYSOK_SKIP, &v719f);
	}

	pr_emerg("fv01-warm-reset: FV04 poweroff %s (1c10=0x%x 2b44=0x%x 2b0a=0x%x 2954=0x%x 7f5f=0x%x 719f=0x%x 2852=0x%x)\n",
		 stage, v1c10, v2b44, v2b0a, v2954, v7f5f, v719f, v2852);
}

static void fv04_syscore_shutdown(void *data)
{
	u8 v1c10 = 0xff, v2852 = 0xff, v2954 = 0xff, v2b0a = 0xff, v2b44 = 0xff;
	u8 v7f5f = 0xff, v719f = 0xff;

	if (!fv04_psci_warm_mode || system_state != SYSTEM_POWER_OFF)
		return;

	WRITE_ONCE(fv04_pwrpath_stopping, true);
	fv04_apply_poweroff_sdam_and_cblpwr();

	if (fv04_spmi_s7) {
		fv04_spmi_read8(fv04_spmi_s7, PM8550B_PBS_INT_RT_STS, &v1c10);
		fv04_spmi_read8(fv04_spmi_s7, PM8550B_BATIF_SHIP_MODE_CTRL, &v2852);
		fv04_spmi_read8(fv04_spmi_s7, PM8550B_USB_CMD_IL, &v2954);
		fv04_spmi_read8(fv04_spmi_s7, PM8550B_TYPEC_SM_STATUS, &v2b0a);
		fv04_spmi_read8(fv04_spmi_s7, PM8550B_TYPEC_MODE_CFG, &v2b44);
	}
	if (fv04_spmi_s0) {
		fv04_spmi_read8(fv04_spmi_s0, PMK8550_SDAM16_SHDN_TYPEC_CFG, &v7f5f);
		fv04_spmi_read8(fv04_spmi_s0, PMK8550_SDAM02_SYSOK_SKIP, &v719f);
	}

	pr_emerg("fv01-warm-reset: FV04 syscore poweroff (1c10=0x%x 2b44=0x%x 2b0a=0x%x 2954=0x%x 7f5f=0x%x 719f=0x%x 2852=0x%x)\n",
		 v1c10, v2b44, v2b0a, v2954, v7f5f, v719f, v2852);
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
static inline void fv04_stop_pwrpath_guard(void) {}
static inline void fv04_assert_eusb2_repeater_for_edl(void) {}
static inline void fv04_prepare_poweroff_pon_state(const char *stage) {}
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

	if (fv04_psci_warm_mode)
		fv04_stop_pwrpath_guard();

	if (action == SYS_POWER_OFF && fv04_psci_warm_mode)
		return NOTIFY_DONE;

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

static u64 __init fv01_resolve_dt_dload_addr(u64 fallback_addr)
{
	struct of_phandle_args args;
	struct device_node *scm_np;
	struct resource res;
	u64 resolved = fallback_addr;

	scm_np = of_find_compatible_node(NULL, NULL, "qcom,scm");
	if (!scm_np)
		return fallback_addr;

	if (!of_parse_phandle_with_fixed_args(scm_np, "qcom,dload-mode",
					      1, 0, &args)) {
		if (!of_address_to_resource(args.np, 0, &res))
			resolved = (u64)res.start + args.args[0];
		of_node_put(args.np);
	}
	of_node_put(scm_np);
	return resolved;
}

static phys_addr_t __init fv01_resolve_dt_imem_base(const char *imem_compat,
						    phys_addr_t fallback_base)
{
	struct device_node *imem_np;
	struct resource res;
	phys_addr_t base = fallback_base;

	imem_np = of_find_compatible_node(NULL, NULL, imem_compat);
	if (!imem_np)
		imem_np = of_find_compatible_node(NULL, NULL, "qcom,msm-imem");
	if (!imem_np)
		return fallback_base;

	if (!of_address_to_resource(imem_np, 0, &res)) {
		resource_size_t sz = resource_size(&res);

		if (fallback_base >= res.start &&
		    fallback_base + FV01_IMEM_SIZE - 1 <= res.end)
			base = fallback_base;
		else if (sz >= FV01_IMEM_SIZE)
			base = res.end + 1 - FV01_IMEM_SIZE;
	}
	of_node_put(imem_np);
	return base;
}

static int __init fv01_warm_reset_init(void)
{
	const char *imem_compat = "qcom,sc7280-imem";
	phys_addr_t imem_phys;
	u64 fallback_dload;
	int ret;

	if (of_machine_is_compatible("qcom,sm8550") ||
	    of_machine_is_compatible("qcom,qcs8550") ||
	    of_machine_is_compatible("qcom,qcm8550") ||
	    of_machine_is_compatible("faiot,fv04") ||
	    of_machine_is_compatible("qcom,kalamap-hdk")) {
		fallback_dload = FV04_TCSR_BOOT_MISC_DETECT;
		imem_compat = "qcom,sm8550-imem";
		fv04_psci_warm_mode = true;
	} else if (of_machine_is_compatible("qcom,sc7280") ||
		   of_machine_is_compatible("qcom,qcm6490") ||
		   of_machine_is_compatible("qcom,qcs6490") ||
		   of_machine_is_compatible("faiot,fv01") ||
		   of_machine_is_compatible("qcom,yupikp-iot")) {
		fallback_dload = FV01_TCSR_BOOT_MISC_DETECT;
	} else {
		return 0;
	}

	fv01_tcsr_boot_misc = fv01_resolve_dt_dload_addr(fallback_dload);
	imem_phys = fv01_resolve_dt_imem_base(imem_compat, FV01_IMEM_BASE);

	fv01_imem_base = ioremap(imem_phys, FV01_IMEM_SIZE);
	if (!fv01_imem_base)
		pr_warn("fv01-warm-reset: failed to ioremap IMEM (%pa), IMEM cookies skipped\n",
			&imem_phys);

	ret = register_reboot_notifier(&fv01_warm_reboot_nb);
	if (ret)
		goto err_unmap;

	ret = register_restart_handler(&fv01_warm_restart_nb);
	if (ret)
		goto err_unreg_reboot;

	if (fv04_psci_warm_mode) {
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
	unregister_reboot_notifier(&fv01_warm_reboot_nb);
err_unmap:
	if (fv01_imem_base) {
		iounmap(fv01_imem_base);
		fv01_imem_base = NULL;
	}
	return ret;
}
late_initcall(fv01_warm_reset_init);
