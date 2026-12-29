#include "quad_motor.h"

#include <errno.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(quad_motor, LOG_LEVEL_INF);

#define RAMP_PERIOD_MS      20
#define RAMP_STEP_UP        6
#define RAMP_STEP_DOWN      15
#define REVERSE_HOLD_TICKS  4  /* Пауза 80 мс при смене направления */

struct motor_hw {
	const char *name;
	struct pwm_dt_spec pwm;
	struct gpio_dt_spec dir;
	bool inverted; /* Поставь true, если конкретная пара колес крутится в обратную сторону */
};

static const struct motor_hw hw[MOTOR_COUNT] = {
	[MOTOR_FL] = {
		.name = "FL",
		.pwm = PWM_DT_SPEC_GET_BY_NAME(DT_PATH(zephyr_user), fl_pwm),
		.dir = GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), fl_dir_gpios),
		.inverted = false,
	},
	[MOTOR_RL] = {
		.name = "RL",
		.pwm = PWM_DT_SPEC_GET_BY_NAME(DT_PATH(zephyr_user), rl_pwm),
		.dir = GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), rl_dir_gpios),
		.inverted = false,
	},
	[MOTOR_FR] = {
		.name = "FR",
		.pwm = PWM_DT_SPEC_GET_BY_NAME(DT_PATH(zephyr_user), fr_pwm),
		.dir = GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), fr_dir_gpios),
		.inverted = false,
	},
	[MOTOR_RR] = {
		.name = "RR",
		.pwm = PWM_DT_SPEC_GET_BY_NAME(DT_PATH(zephyr_user), rr_pwm),
		.dir = GPIO_DT_SPEC_GET(DT_PATH(zephyr_user), rr_dir_gpios),
		.inverted = false,
	},
};

K_MUTEX_DEFINE(qm_lock);
static struct k_work_delayable ramp_work;

static int8_t target_val[MOTOR_COUNT];
static int8_t applied_val[MOTOR_COUNT];
static uint8_t hold_ticks[MOTOR_COUNT];
static bool drag_brake_enabled;
static atomic_t reported_val[MOTOR_COUNT];

static void apply_one(int idx, int8_t val)
{
	uint32_t period = hw[idx].pwm.period;
	int8_t eff = (val != 0 && hw[idx].inverted) ? -val : val;

	if (eff > 0) {
		uint32_t pulse = (uint32_t)(((uint64_t)period * eff) / 100U);
		gpio_pin_set_dt(&hw[idx].dir, 0);
		pwm_set_dt(&hw[idx].pwm, period, pulse);
	} else if (eff < 0) {
		uint32_t pulse = (uint32_t)(((uint64_t)period * (-eff)) / 100U);
		gpio_pin_set_dt(&hw[idx].dir, 1);
		pwm_set_dt(&hw[idx].pwm, period, period - pulse);
	} else {
		if (drag_brake_enabled) {
			gpio_pin_set_dt(&hw[idx].dir, 1);
			pwm_set_dt(&hw[idx].pwm, period, period);
		} else {
			gpio_pin_set_dt(&hw[idx].dir, 0);
			pwm_set_dt(&hw[idx].pwm, period, 0);
		}
	}

	atomic_set(&reported_val[idx], val);
}

static void ramp_work_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	bool need_more = false;

	k_mutex_lock(&qm_lock, K_FOREVER);

	for (int i = 0; i < MOTOR_COUNT; i++) 
	{
		if (hold_ticks[i] > 0) {
			hold_ticks[i]--;
			applied_val[i] = 0;
		} else if (applied_val[i] != target_val[i]) {
			bool crossing = ((applied_val[i] > 0 && target_val[i] < 0) ||
					 (applied_val[i] < 0 && target_val[i] > 0));
			int8_t goal = crossing ? 0 : target_val[i];

			if (applied_val[i] < goal) {
				int step = (applied_val[i] < 0) ? RAMP_STEP_DOWN : RAMP_STEP_UP;
				int next = applied_val[i] + step;
				applied_val[i] = (next > goal) ? goal : (int8_t)next;
			} else {
				int step = (applied_val[i] > 0) ? RAMP_STEP_DOWN : RAMP_STEP_UP;
				int next = applied_val[i] - step;
				applied_val[i] = (next < goal) ? goal : (int8_t)next;
			}

			if (crossing && applied_val[i] == 0) {
				hold_ticks[i] = REVERSE_HOLD_TICKS;
			}
		}

		apply_one(i, applied_val[i]);
		if (applied_val[i] != target_val[i] || hold_ticks[i] > 0) {
			need_more = true;
		}
	}

	k_mutex_unlock(&qm_lock);

	if (need_more) 
	{
		k_work_schedule(&ramp_work, K_MSEC(RAMP_PERIOD_MS));
	}
}

int quad_motor_init(void)
{
	for (int i = 0; i < MOTOR_COUNT; i++) {
		if (!pwm_is_ready_dt(&hw[i].pwm)) {
			LOG_ERR("PWM not ready for %s", hw[i].name);
			return -ENODEV;
		}
		if (!gpio_is_ready_dt(&hw[i].dir)) {
			LOG_ERR("DIR GPIO not ready for %s", hw[i].name);
			return -ENODEV;
		}
		gpio_pin_configure_dt(&hw[i].dir, GPIO_OUTPUT_INACTIVE);
	}

	k_work_init_delayable(&ramp_work, ramp_work_handler);

	k_mutex_lock(&qm_lock, K_FOREVER);
	drag_brake_enabled = false;
	for (int i = 0; i < MOTOR_COUNT; i++) {
		target_val[i] = 0;
		applied_val[i] = 0;
		hold_ticks[i] = 0;
		apply_one(i, 0);
	}
	k_mutex_unlock(&qm_lock);

	LOG_INF("Quad MX1919 initialized (period=%u ns)", hw[0].pwm.period);
	return 0;
}

void quad_motor_set_all(const int8_t targets[MOTOR_COUNT])
{
	k_mutex_lock(&qm_lock, K_FOREVER);
	for (int i = 0; i < MOTOR_COUNT; i++) {
		int8_t v = CLAMP(targets[i], -100, 100);
		if (v > -3 && v < 3) {
			v = 0;
		}
		target_val[i] = v;
	}
	k_mutex_unlock(&qm_lock);

	k_work_schedule(&ramp_work, K_NO_WAIT);
}

void quad_motor_stop_now(void)
{
	k_work_cancel_delayable(&ramp_work);

	k_mutex_lock(&qm_lock, K_FOREVER);
	for (int i = 0; i < MOTOR_COUNT; i++) {
		target_val[i] = 0;
		applied_val[i] = 0;
		hold_ticks[i] = 0;
		apply_one(i, 0);
	}
	k_mutex_unlock(&qm_lock);
}

void quad_motor_set_drag_brake(bool enable)
{
	k_mutex_lock(&qm_lock, K_FOREVER);
	drag_brake_enabled = enable;
	for (int i = 0; i < MOTOR_COUNT; i++) {
		if (applied_val[i] == 0) {
			apply_one(i, 0);
		}
	}
	k_mutex_unlock(&qm_lock);
}

int8_t quad_motor_get_applied(enum quad_motor_id id)
{
	if (id >= MOTOR_COUNT) {
		return 0;
	}
	return (int8_t)atomic_get(&reported_val[id]);
}