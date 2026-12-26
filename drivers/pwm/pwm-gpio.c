// SPDX-License-Identifier: GPL-2.0-only
/*
 * Generic software PWM for modulating GPIOs
 *
 * Copyright (C) 2020 Axis Communications AB
 * Copyright (C) 2020 Nicola Di Lieto
 * Copyright (C) 2024 Stefan Wahren
 * Copyright (C) 2024 Linus Walleij
 */

#include <linux/cleanup.h>
#include <linux/container_of.h>
#include <linux/cpumask.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/gpio/consumer.h>
#include <linux/hrtimer.h>
#include <linux/irq_work.h>
#include <linux/ktime.h>
#include <linux/limits.h>
#include <linux/math.h>
#include <linux/math64.h>
#include <linux/minmax.h>
#include <linux/module.h>
#include <linux/platform_device.h>
#include <linux/property.h>
#include <linux/pwm.h>
#include <linux/sched/topology.h>
#include <linux/smp.h>
#include <linux/spinlock.h>
#include <linux/time.h>
#include <linux/types.h>

struct pwm_gpio {
	struct hrtimer gpio_timer;
	struct irq_work start_work;
	struct gpio_desc *gpio;
	struct pwm_state state;
	struct pwm_state next_state;

	/* Protect internal state between pwm_ops, irq_work, and hrtimer */
	spinlock_t lock;

	ktime_t last_edge;
	s64 duty_err_scaled;
	u64 lat_ewma_ns;

	int target_cpu;
	bool starting;
	bool changing;
	bool running;
	bool level;
};

/*
 * Minimum pulse width when clamping closed-loop compensation, and maximum
 * PWM period (100 ms / >= 10 Hz) where microsecond idle-exit compensation
 * applies. Keeping period <= 10^8 ns also guarantees s64 products stay >100x
 * below S64_MAX without 128-bit arithmetic.
 */
#define PWM_GPIO_MIN_PULSE_NS		1500ULL
#define PWM_GPIO_REARM_HEADROOM_NS	1000ULL
#define PWM_GPIO_COMP_MAX_PERIOD_NS	100000000ULL

static int pwm_gpio_select_little_cpu(void)
{
	unsigned long best_cap = ULONG_MAX;
	int best_cpu = -1;
	int cpu;

	/*
	 * Pick the highest-numbered lowest-capacity CPU (e.g. CPU2 on 3-little
	 * big.LITTLE SoCs) rather than CPU0, avoiding boot-CPU housekeeping and
	 * default GIC SPI interrupt traffic.
	 */
	for_each_online_cpu(cpu) {
		unsigned long cap = arch_scale_cpu_capacity(cpu);

		if (cap <= best_cap) {
			best_cap = cap;
			best_cpu = cpu;
		}
	}

	return best_cpu >= 0 ? best_cpu : raw_smp_processor_id();
}

static void pwm_gpio_round(struct pwm_state *dest, const struct pwm_state *src)
{
	u64 dividend;
	u32 remainder;

	*dest = *src;

	/* Round down to hrtimer resolution */
	dividend = dest->period;
	remainder = do_div(dividend, hrtimer_resolution);
	dest->period -= remainder;

	dividend = dest->duty_cycle;
	remainder = do_div(dividend, hrtimer_resolution);
	dest->duty_cycle -= remainder;
}

static u64 pwm_gpio_toggle(struct pwm_gpio *gpwm, bool level, ktime_t *edge_now,
			   bool reset_err)
{
	const struct pwm_state *state = &gpwm->state;
	bool invert = state->polarity == PWM_POLARITY_INVERSED;
	u64 period = state->period;
	u64 duty = state->duty_cycle;
	ktime_t now;

	gpwm->level = level;
	gpiod_set_value(gpwm->gpio, gpwm->level ^ invert);
	now = ktime_get();
	if (edge_now)
		*edge_now = now;

	if (!duty || duty == period) {
		gpwm->running = false;
		gpwm->duty_err_scaled = 0;
		gpwm->lat_ewma_ns = 0;
		gpwm->last_edge = now;
		return 0;
	}

	gpwm->running = true;

	if (reset_err || period > PWM_GPIO_COMP_MAX_PERIOD_NS ||
	    ktime_to_ns(gpwm->last_edge) <= 0) {
		gpwm->duty_err_scaled = 0;
		gpwm->lat_ewma_ns = 0;
		gpwm->last_edge = now;
		return level ? duty : period - duty;
	}

	/*
	 * Closed-loop 1st-order delta-sigma duty-cycle servo:
	 * Measure the actual physical duration of the phase that just ended
	 * (!level) and integrate scaled charge error:
	 *   E += T_high * (P - D)   after a HIGH phase
	 *   E -= T_low  * D         after a LOW phase
	 * Adjusting the next toggle by E / P cancels asymmetric cpuidle WFI
	 * wakeup latencies and transient IRQ stalls with zero steady-state
	 * duty error while keeping T_high_cmd + T_low_cmd locked to period P.
	 */
	{
		s64 raw_ns = ktime_to_ns(ktime_sub(now, gpwm->last_edge));
		u64 actual_ns = raw_ns > 0 ? min_t(u64, (u64)raw_ns, period * 4) : 0;
		s64 limit = (s64)(period * 4) * (s64)period;
		s64 max_adj = (s64)(min(duty, period - duty) >> 2);
		s64 adj, cmd;

		gpwm->last_edge = now;

		if (!level)
			gpwm->duty_err_scaled += (s64)actual_ns * (s64)(period - duty);
		else
			gpwm->duty_err_scaled -= (s64)actual_ns * (s64)duty;

		gpwm->duty_err_scaled = clamp(gpwm->duty_err_scaled, -limit, limit);

		if (level) {
			adj = clamp(div64_s64(gpwm->duty_err_scaled, (s64)period),
				    -max_adj, max_adj);
			cmd = (s64)duty - adj;
		} else {
			s64 mid = (s64)duty * (s64)(period - duty);

			adj = clamp(div64_s64(gpwm->duty_err_scaled - mid, (s64)period),
				    -max_adj, max_adj);
			cmd = (s64)(period - duty) + adj;
		}

		return (u64)max_t(s64, cmd, (s64)min_t(u64, min(duty, period - duty),
						       PWM_GPIO_MIN_PULSE_NS));
	}
}

static void pwm_gpio_start_work(struct irq_work *work)
{
	struct pwm_gpio *gpwm = container_of(work, struct pwm_gpio, start_work);
	u64 next_toggle;

	guard(spinlock_irqsave)(&gpwm->lock);

	if (!gpwm->starting)
		return;
	gpwm->starting = false;

	if (gpwm->changing) {
		gpwm->changing = false;
		gpwm->state = gpwm->next_state;
	}

	next_toggle = pwm_gpio_toggle(gpwm, !!gpwm->state.duty_cycle, NULL,
				      true);
	if (next_toggle)
		hrtimer_start(&gpwm->gpio_timer, ns_to_ktime(next_toggle),
			      HRTIMER_MODE_REL_PINNED);
}

static enum hrtimer_restart pwm_gpio_timer(struct hrtimer *gpio_timer)
{
	struct pwm_gpio *gpwm = container_of(gpio_timer, struct pwm_gpio,
					     gpio_timer);
	bool reset_err = false;
	ktime_t edge_now;
	u64 next_toggle;
	bool new_level;

	guard(spinlock_irqsave)(&gpwm->lock);

	if (!gpwm->running)
		return HRTIMER_NORESTART;

	/* Apply new state at end of current period */
	if (!gpwm->level && gpwm->changing) {
		gpwm->changing = false;
		gpwm->state = gpwm->next_state;
		reset_err = true;
		new_level = !!gpwm->state.duty_cycle;
	} else {
		new_level = !gpwm->level;
	}

	if (unlikely(!gpwm->level && new_level &&
		     raw_smp_processor_id() != gpwm->target_cpu &&
		     cpu_online(gpwm->target_cpu))) {
		gpwm->starting = true;
		irq_work_queue_on(&gpwm->start_work, gpwm->target_cpu);
		return HRTIMER_NORESTART;
	}

	next_toggle = pwm_gpio_toggle(gpwm, new_level, &edge_now, reset_err);
	if (next_toggle) {
		const struct pwm_state *st = &gpwm->state;
		u64 nominal = new_level ? st->duty_cycle :
					  st->period - st->duty_cycle;
		ktime_t prev_expires = hrtimer_get_expires(gpio_timer);
		ktime_t min_expires = ktime_add_ns(edge_now,
						   PWM_GPIO_REARM_HEADROOM_NS);
		s64 cur_lat = ktime_to_ns(ktime_sub(edge_now, prev_expires));
		ktime_t next_expires;

		if (!reset_err && cur_lat > 0 && (u64)cur_lat < st->period)
			gpwm->lat_ewma_ns = gpwm->lat_ewma_ns ?
				((gpwm->lat_ewma_ns * 7 + (u64)cur_lat) >> 3) :
				(u64)cur_lat;

		/*
		 * Keep phase lock on prev_expires whenever nominal expiry is
		 * still ahead of min_expires (preventing delta-sigma trimming
		 * from slipping off the carrier grid due to WFI wakeup delay).
		 * When an external stall genuinely overruns nominal expiry,
		 * re-anchor from edge_now minus EWMA wakeup latency so the
		 * upcoming pulse is not stretched by +lat_ewma_ns.
		 */
		next_expires = ktime_add_ns(prev_expires, next_toggle);
		if (unlikely(ktime_before(next_expires, min_expires))) {
			if (!ktime_before(ktime_add_ns(prev_expires, nominal),
					  min_expires)) {
				next_expires = min_expires;
			} else {
				u64 wait_ns = next_toggle > gpwm->lat_ewma_ns ?
					      next_toggle - gpwm->lat_ewma_ns : 0;

				wait_ns = max_t(u64, wait_ns,
						PWM_GPIO_REARM_HEADROOM_NS);
				next_expires = ktime_add_ns(edge_now, wait_ns);
			}
		}

		hrtimer_set_expires(gpio_timer, next_expires);
	}

	return next_toggle ? HRTIMER_RESTART : HRTIMER_NORESTART;
}

static int pwm_gpio_apply(struct pwm_chip *chip, struct pwm_device *pwm,
			  const struct pwm_state *state)
{
	struct pwm_gpio *gpwm = pwmchip_get_drvdata(chip);
	bool invert = state->polarity == PWM_POLARITY_INVERSED;

	if (state->duty_cycle && state->duty_cycle < hrtimer_resolution)
		return -EINVAL;

	if (state->duty_cycle != state->period &&
	    (state->period - state->duty_cycle < hrtimer_resolution))
		return -EINVAL;

	if (!state->enabled) {
		scoped_guard(spinlock_irqsave, &gpwm->lock) {
			pwm_gpio_round(&gpwm->state, state);
			gpwm->starting = false;
			gpwm->running = false;
			gpwm->changing = false;
		}

		hrtimer_cancel(&gpwm->gpio_timer);

		scoped_guard(spinlock_irqsave, &gpwm->lock) {
			if (!gpwm->running)
				gpiod_set_value(gpwm->gpio, invert);
		}

		return 0;
	}

	if (!READ_ONCE(gpwm->running)) {
		int ret;

		/*
		 * This just enables the output, but pwm_gpio_toggle()
		 * really starts the duty cycle.
		 */
		ret = gpiod_direction_output(gpwm->gpio, invert);
		if (ret)
			return ret;
	}

	guard(spinlock_irqsave)(&gpwm->lock);

	gpwm->target_cpu = pwm_gpio_select_little_cpu();

	if (gpwm->running) {
		pwm_gpio_round(&gpwm->next_state, state);
		gpwm->changing = true;
	} else {
		pwm_gpio_round(&gpwm->state, state);
		gpwm->changing = false;

		if (!gpwm->state.duty_cycle ||
		    gpwm->state.duty_cycle == gpwm->state.period ||
		    raw_smp_processor_id() == gpwm->target_cpu) {
			u64 next_toggle;

			gpwm->starting = false;
			next_toggle = pwm_gpio_toggle(gpwm,
						      !!gpwm->state.duty_cycle,
						      NULL, true);
			if (next_toggle)
				hrtimer_start(&gpwm->gpio_timer,
					      ns_to_ktime(next_toggle),
					      HRTIMER_MODE_REL_PINNED);
		} else {
			gpwm->running = true;
			gpwm->starting = true;
			irq_work_queue_on(&gpwm->start_work, gpwm->target_cpu);
		}
	}

	return 0;
}

static int pwm_gpio_get_state(struct pwm_chip *chip, struct pwm_device *pwm,
			       struct pwm_state *state)
{
	struct pwm_gpio *gpwm = pwmchip_get_drvdata(chip);

	guard(spinlock_irqsave)(&gpwm->lock);

	if (gpwm->changing)
		*state = gpwm->next_state;
	else
		*state = gpwm->state;

	return 0;
}

static const struct pwm_ops pwm_gpio_ops = {
	.apply = pwm_gpio_apply,
	.get_state = pwm_gpio_get_state,
};

static void pwm_gpio_disable_hrtimer(void *data)
{
	struct pwm_gpio *gpwm = data;

	scoped_guard(spinlock_irqsave, &gpwm->lock) {
		gpwm->starting = false;
		gpwm->running = false;
	}
	irq_work_sync(&gpwm->start_work);
	hrtimer_cancel(&gpwm->gpio_timer);
}

static int pwm_gpio_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct pwm_chip *chip;
	struct pwm_gpio *gpwm;
	int ret;

	chip = devm_pwmchip_alloc(dev, 1, sizeof(*gpwm));
	if (IS_ERR(chip))
		return PTR_ERR(chip);

	gpwm = pwmchip_get_drvdata(chip);

	spin_lock_init(&gpwm->lock);

	gpwm->gpio = devm_gpiod_get(dev, NULL, GPIOD_ASIS);
	if (IS_ERR(gpwm->gpio))
		return dev_err_probe(dev, PTR_ERR(gpwm->gpio),
				     "%pfw: could not get gpio\n",
				     dev_fwnode(dev));

	if (gpiod_cansleep(gpwm->gpio))
		return dev_err_probe(dev, -EINVAL,
				     "%pfw: sleeping GPIO not supported\n",
				     dev_fwnode(dev));

	chip->ops = &pwm_gpio_ops;
	chip->atomic = true;

	gpwm->target_cpu = pwm_gpio_select_little_cpu();
	gpwm->start_work = IRQ_WORK_INIT_HARD(pwm_gpio_start_work);
	hrtimer_setup(&gpwm->gpio_timer, pwm_gpio_timer, CLOCK_MONOTONIC,
		      HRTIMER_MODE_REL_PINNED);

	ret = devm_add_action_or_reset(dev, pwm_gpio_disable_hrtimer, gpwm);
	if (ret)
		return ret;

	ret = pwmchip_add(chip);
	if (ret < 0)
		return dev_err_probe(dev, ret, "could not add pwmchip\n");

	return 0;
}

static const struct of_device_id pwm_gpio_dt_ids[] = {
	{ .compatible = "pwm-gpio" },
	{ /* sentinel */ }
};
MODULE_DEVICE_TABLE(of, pwm_gpio_dt_ids);

static struct platform_driver pwm_gpio_driver = {
	.driver = {
		.name = "pwm-gpio",
		.of_match_table = pwm_gpio_dt_ids,
	},
	.probe = pwm_gpio_probe,
};
module_platform_driver(pwm_gpio_driver);

MODULE_DESCRIPTION("PWM GPIO driver");
MODULE_AUTHOR("Vincent Whitchurch");
MODULE_LICENSE("GPL");
