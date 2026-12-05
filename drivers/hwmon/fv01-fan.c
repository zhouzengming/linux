// SPDX-License-Identifier: GPL-2.0-only
/* FV01 vendor sysfs/thermal ABI on the upstream PWM framework.
 * Derived from observable V02.07 ABI and hardware validation.
 * This driver must not claim the generic "pwm-fan" compatible.
 */
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/math64.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/pwm.h>
#include <linux/sysfs.h>
#include <linux/thermal.h>
#include <linux/time64.h>

#define FV01_MAX_PWM	255

struct fv01_fan {
	struct mutex lock;
	struct pwm_device *pwm;
	struct gpio_desc *power;
	u64 period;
	unsigned int *cooling_levels;
	unsigned int max_state;
	bool has_dt_levels;
	unsigned int level;
	unsigned int pwm_raw;
	unsigned long cooling_state;
	unsigned long thermal_target_state;
	bool power_on;
	bool user_control;
};

static int fv01_fan_apply_raw(struct fv01_fan *fan, unsigned int raw)
{
	struct pwm_state state;
	unsigned int clamped = min_t(unsigned int, raw, FV01_MAX_PWM);
	int ret;

	pwm_init_state(fan->pwm, &state);
	state.period = fan->period;
	state.polarity = PWM_POLARITY_NORMAL;

	if (!fan->power_on || clamped == 0) {
		state.duty_cycle = 0;
		state.enabled = false;
		ret = pwm_apply_might_sleep(fan->pwm, &state);
		if (ret)
			return ret;
		ret = gpiod_direction_output_raw(fan->power, 0);
		if (ret)
			return ret;
		fan->pwm_raw = clamped;
		fan->level = clamped ? DIV_ROUND_UP(clamped * 3, FV01_MAX_PWM) : 0;
		return 0;
	}

	state.duty_cycle = clamped >= FV01_MAX_PWM ? fan->period :
			   DIV_ROUND_UP_ULL((fan->period - 1) * clamped, FV01_MAX_PWM);
	state.enabled = true;
	ret = pwm_apply_might_sleep(fan->pwm, &state);
	if (ret)
		return ret;
	ret = gpiod_direction_output_raw(fan->power, 1);
	if (ret)
		return ret;

	fan->pwm_raw = clamped;
	fan->level = clamp_t(unsigned int,
			     DIV_ROUND_UP(clamped * 3, FV01_MAX_PWM), 1, 3);
	return 0;
}

static int fv01_fan_apply_legacy_level(struct fv01_fan *fan, unsigned long level)
{
	struct pwm_state state;
	unsigned long effective = max(level, 1UL);
	int ret;

	/* Legacy 3-step ABI maps both 0 and 1 to one third. Power is independent. */
	pwm_init_state(fan->pwm, &state);
	state.period = fan->period;
	state.duty_cycle = DIV_ROUND_UP_ULL((fan->period - 1) * effective, 3);
	state.polarity = PWM_POLARITY_NORMAL;
	state.enabled = true;
	ret = pwm_apply_might_sleep(fan->pwm, &state);
	if (!ret) {
		fan->level = effective;
		fan->pwm_raw = DIV_ROUND_CLOSEST(effective * FV01_MAX_PWM, 3);
		fan->cooling_state = min_t(unsigned long, level, fan->max_state);
		if (fan->power_on)
			gpiod_direction_output_raw(fan->power, 1);
	}
	return ret;
}

static int fv01_fan_apply_state(struct fv01_fan *fan, unsigned long state)
{
	unsigned long clamped = min_t(unsigned long, state, fan->max_state);
	int ret;

	if (!fan->has_dt_levels)
		return fv01_fan_apply_legacy_level(fan, clamped);

	ret = fv01_fan_apply_raw(fan, fan->cooling_levels[clamped]);
	if (!ret)
		fan->cooling_state = clamped;
	return ret;
}

static int fv01_fan_update_period(struct fv01_fan *fan, u64 period)
{
	if (period < FV01_MAX_PWM + 1 || period > NSEC_PER_SEC)
		return -EINVAL;
	if (fan->period == period)
		return 0;

	fan->period = period;
	if (fan->user_control)
		return fv01_fan_apply_raw(fan, fan->pwm_raw);
	return fv01_fan_apply_state(fan, fan->cooling_state);
}

static ssize_t fan_power_show(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	struct fv01_fan *fan = dev_get_drvdata(dev);
	int value;

	mutex_lock(&fan->lock);
	value = gpiod_get_raw_value_cansleep(fan->power);
	mutex_unlock(&fan->lock);
	return value < 0 ? value : sysfs_emit(buf, "%d\n", !!value);
}

static ssize_t fan_power_store(struct device *dev,
			       struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct fv01_fan *fan = dev_get_drvdata(dev);
	unsigned int value;
	int ret;

	ret = kstrtouint(buf, 0, &value);
	if (ret || value > 1)
		return -EINVAL;
	mutex_lock(&fan->lock);
	fan->power_on = !!value;
	if (!fan->power_on)
		ret = gpiod_direction_output_raw(fan->power, 0);
	else if (fan->user_control)
		ret = fv01_fan_apply_raw(fan, fan->pwm_raw);
	else
		ret = fv01_fan_apply_state(fan, fan->thermal_target_state);
	mutex_unlock(&fan->lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(fan_power);

static ssize_t pwm_duty_show(struct device *dev,
			     struct device_attribute *attr, char *buf)
{
	struct fv01_fan *fan = dev_get_drvdata(dev);
	unsigned int level;

	mutex_lock(&fan->lock);
	level = fan->level;
	mutex_unlock(&fan->lock);
	return sysfs_emit(buf, "%u\n", level);
}

static ssize_t pwm_duty_store(struct device *dev,
			      struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct fv01_fan *fan = dev_get_drvdata(dev);
	unsigned long level;
	int ret;

	ret = kstrtoul(buf, 10, &level);
	if (ret || level > 3)
		return -EINVAL;
	mutex_lock(&fan->lock);
	ret = fv01_fan_apply_legacy_level(fan, level);
	mutex_unlock(&fan->lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(pwm_duty);

static ssize_t pwm_raw_show(struct device *dev,
			    struct device_attribute *attr, char *buf)
{
	struct fv01_fan *fan = dev_get_drvdata(dev);
	unsigned int raw;

	mutex_lock(&fan->lock);
	raw = fan->pwm_raw;
	mutex_unlock(&fan->lock);
	return sysfs_emit(buf, "%u\n", raw);
}

static ssize_t pwm_raw_store(struct device *dev,
			     struct device_attribute *attr,
			     const char *buf, size_t count)
{
	struct fv01_fan *fan = dev_get_drvdata(dev);
	unsigned int raw;
	int ret;

	ret = kstrtouint(buf, 10, &raw);
	if (ret || raw > FV01_MAX_PWM)
		return -EINVAL;
	mutex_lock(&fan->lock);
	ret = fv01_fan_apply_raw(fan, raw);
	mutex_unlock(&fan->lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(pwm_raw);

static ssize_t pwm_period_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	struct fv01_fan *fan = dev_get_drvdata(dev);
	u64 period;

	mutex_lock(&fan->lock);
	period = fan->period;
	mutex_unlock(&fan->lock);
	return sysfs_emit(buf, "%llu\n", period);
}

static ssize_t pwm_period_store(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct fv01_fan *fan = dev_get_drvdata(dev);
	u64 period;
	int ret;

	ret = kstrtou64(buf, 10, &period);
	if (ret)
		return ret;
	mutex_lock(&fan->lock);
	ret = fv01_fan_update_period(fan, period);
	mutex_unlock(&fan->lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(pwm_period);

static ssize_t pwm_freq_show(struct device *dev,
			     struct device_attribute *attr, char *buf)
{
	struct fv01_fan *fan = dev_get_drvdata(dev);
	u64 freq;

	mutex_lock(&fan->lock);
	freq = fan->period ? DIV_ROUND_CLOSEST_ULL(NSEC_PER_SEC, fan->period) : 0;
	mutex_unlock(&fan->lock);
	return sysfs_emit(buf, "%llu\n", freq);
}

static ssize_t pwm_freq_store(struct device *dev,
			      struct device_attribute *attr,
			      const char *buf, size_t count)
{
	struct fv01_fan *fan = dev_get_drvdata(dev);
	unsigned long freq;
	int ret;

	ret = kstrtoul(buf, 10, &freq);
	if (ret || freq == 0 || freq > NSEC_PER_SEC / (FV01_MAX_PWM + 1))
		return -EINVAL;
	mutex_lock(&fan->lock);
	ret = fv01_fan_update_period(fan, DIV_ROUND_CLOSEST_ULL(NSEC_PER_SEC, freq));
	mutex_unlock(&fan->lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(pwm_freq);

static ssize_t user_control_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	struct fv01_fan *fan = dev_get_drvdata(dev);
	bool uc;

	mutex_lock(&fan->lock);
	uc = fan->user_control;
	mutex_unlock(&fan->lock);
	return sysfs_emit(buf, "%u\n", uc ? 1 : 0);
}

static ssize_t user_control_store(struct device *dev,
				  struct device_attribute *attr,
				  const char *buf, size_t count)
{
	struct fv01_fan *fan = dev_get_drvdata(dev);
	bool uc;
	int ret = 0;

	ret = kstrtobool(buf, &uc);
	if (ret)
		return ret;
	mutex_lock(&fan->lock);
	if (fan->user_control != uc) {
		fan->user_control = uc;
		if (!uc)
			ret = fv01_fan_apply_state(fan, fan->thermal_target_state);
	}
	mutex_unlock(&fan->lock);
	return ret ? ret : count;
}
static DEVICE_ATTR_RW(user_control);

static struct attribute *fv01_fan_attrs[] = {
	&dev_attr_fan_power.attr,
	&dev_attr_pwm_duty.attr,
	&dev_attr_pwm_raw.attr,
	&dev_attr_pwm_period.attr,
	&dev_attr_pwm_freq.attr,
	&dev_attr_user_control.attr,
	NULL,
};
static const struct attribute_group fv01_fan_group = {
	.name = "fan",
	.attrs = fv01_fan_attrs,
};

static int fv01_get_max_state(struct thermal_cooling_device *cdev,
			      unsigned long *state)
{
	struct fv01_fan *fan = cdev->devdata;

	*state = fan->max_state;
	return 0;
}

static int fv01_get_cur_state(struct thermal_cooling_device *cdev,
			      unsigned long *state)
{
	struct fv01_fan *fan = cdev->devdata;

	mutex_lock(&fan->lock);
	*state = fan->cooling_state;
	mutex_unlock(&fan->lock);
	return 0;
}

static int fv01_set_cur_state(struct thermal_cooling_device *cdev,
			      unsigned long state)
{
	struct fv01_fan *fan = cdev->devdata;
	int ret = 0;

	if (state > fan->max_state)
		return -EINVAL;
	mutex_lock(&fan->lock);
	fan->thermal_target_state = state;
	if (!fan->user_control)
		ret = fv01_fan_apply_state(fan, state);
	mutex_unlock(&fan->lock);
	return ret;
}

static const struct thermal_cooling_device_ops fv01_cooling_ops = {
	.get_max_state = fv01_get_max_state,
	.get_cur_state = fv01_get_cur_state,
	.set_cur_state = fv01_set_cur_state,
};

static int fv01_fan_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct thermal_cooling_device *cdev;
	struct pwm_args args;
	struct fv01_fan *fan;
	int count, i, ret;

	fan = devm_kzalloc(dev, sizeof(*fan), GFP_KERNEL);
	if (!fan)
		return -ENOMEM;
	mutex_init(&fan->lock);
	platform_set_drvdata(pdev, fan);
	fan->pwm = devm_pwm_get(dev, NULL);
	if (IS_ERR(fan->pwm))
		return dev_err_probe(dev, PTR_ERR(fan->pwm), "PWM unavailable\n");
	pwm_get_args(fan->pwm, &args);
	if (args.period < 3 || args.period > NSEC_PER_SEC)
		return -EINVAL;
	fan->period = args.period;
	fan->power = devm_gpiod_get(dev, "power", GPIOD_ASIS);
	if (IS_ERR(fan->power))
		return dev_err_probe(dev, PTR_ERR(fan->power), "power GPIO unavailable\n");

	count = of_property_count_u32_elems(dev->of_node, "cooling-levels");
	if (count >= 2) {
		fan->cooling_levels = devm_kcalloc(dev, count,
						   sizeof(*fan->cooling_levels),
						   GFP_KERNEL);
		if (!fan->cooling_levels)
			return -ENOMEM;
		ret = of_property_read_u32_array(dev->of_node, "cooling-levels",
						 fan->cooling_levels, count);
		if (ret)
			return ret;
		for (i = 0; i < count; i++) {
			if (fan->cooling_levels[i] > FV01_MAX_PWM)
				return -EINVAL;
		}
		fan->max_state = count - 1;
		fan->has_dt_levels = true;
	} else {
		fan->max_state = 3;
		fan->has_dt_levels = false;
	}

	fan->power_on = true;
	fan->thermal_target_state = fan->has_dt_levels ? 1 : 0;
	ret = fv01_fan_apply_state(fan, fan->thermal_target_state);
	if (ret)
		return dev_err_probe(dev, ret, "failed to initialize fan PWM\n");

	cdev = devm_thermal_of_cooling_device_register(dev, 0, "fv01-fan", fan,
						       &fv01_cooling_ops);
	if (IS_ERR(cdev))
		return PTR_ERR(cdev);

	ret = devm_device_add_group(dev, &fv01_fan_group);
	if (ret)
		return ret;

	dev_info(dev, "FV01 fan enabled (period=%llu ns, raw=%u, state=%lu/%u)\n",
		 fan->period, fan->pwm_raw, fan->cooling_state, fan->max_state);
	return 0;
}

static int fv01_fan_suspend(struct device *dev)
{
	struct fv01_fan *fan = dev_get_drvdata(dev);
	struct pwm_state state;

	mutex_lock(&fan->lock);
	gpiod_direction_output_raw(fan->power, 0);
	pwm_get_state(fan->pwm, &state);
	state.enabled = false;
	pwm_apply_might_sleep(fan->pwm, &state);
	mutex_unlock(&fan->lock);
	return 0;
}

static int fv01_fan_resume(struct device *dev)
{
	struct fv01_fan *fan = dev_get_drvdata(dev);
	int ret;

	mutex_lock(&fan->lock);
	if (fan->user_control) {
		ret = fv01_fan_apply_raw(fan, fan->pwm_raw);
	} else {
		ret = fv01_fan_apply_state(fan, fan->thermal_target_state);
		if (!fan->power_on)
			gpiod_direction_output_raw(fan->power, 0);
	}
	mutex_unlock(&fan->lock);
	return ret;
}

static DEFINE_SIMPLE_DEV_PM_OPS(fv01_fan_pm_ops, fv01_fan_suspend, fv01_fan_resume);

static const struct of_device_id fv01_fan_match[] = {
	{ .compatible = "faiot,fv01-fan" },
	{ }
};
MODULE_DEVICE_TABLE(of, fv01_fan_match);

static struct platform_driver fv01_fan_driver = {
	.probe = fv01_fan_probe,
	.driver = {
		.name = "fv01-fan",
		.of_match_table = fv01_fan_match,
		.pm = pm_sleep_ptr(&fv01_fan_pm_ops),
	},
};
module_platform_driver(fv01_fan_driver);
MODULE_DESCRIPTION("FV01 legacy fan ABI using upstream Qualcomm LPG PWM");
MODULE_LICENSE("GPL");
