#include "motor.h"

#include <errno.h>
#include <zephyr/device.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(motor, LOG_LEVEL_INF);

#define RAMP_PERIOD_MS      20
#define RAMP_STEP_UP        6
#define RAMP_STEP_DOWN      15
#define REVERSE_HOLD_TICKS  5

static const struct pwm_dt_spec motor_in1 =
	PWM_DT_SPEC_GET_BY_NAME(DT_PATH(zephyr_user), motor_in1);
static const struct pwm_dt_spec motor_in2 =
	PWM_DT_SPEC_GET_BY_NAME(DT_PATH(zephyr_user), motor_in2);

K_MUTEX_DEFINE(motor_lock);
static struct k_work_delayable ramp_work;

static int8_t target_throttle;
static int8_t applied_throttle;
static uint8_t reverse_hold_ticks;
static bool drag_brake_enabled;
static atomic_t reported_throttle = ATOMIC_INIT(0);

static void apply_pwm(int8_t val)
{
	uint32_t period = motor_in1.period;

	if (val > 0) {
		uint32_t pulse = (uint32_t)(((uint64_t)period * val) / 100U);
		pwm_set_dt(&motor_in1, period, period);
		pwm_set_dt(&motor_in2, period, period - pulse);
	} else if (val < 0) {
		uint32_t pulse = (uint32_t)(((uint64_t)period * (-val)) / 100U);
		pwm_set_dt(&motor_in1, period, period - pulse);
		pwm_set_dt(&motor_in2, period, period);
	} else {
		if (drag_brake_enabled) {
			pwm_set_dt(&motor_in1, period, period);
			pwm_set_dt(&motor_in2, period, period);
		} else {
			pwm_set_dt(&motor_in1, period, 0);
			pwm_set_dt(&motor_in2, period, 0);
		}
	}

	atomic_set(&reported_throttle, val);
}

static void ramp_work_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	bool need_more = false;

	k_mutex_lock(&motor_lock, K_FOREVER);

	if (reverse_hold_ticks > 0) {
		reverse_hold_ticks--;
		applied_throttle = 0;
	} else if (applied_throttle != target_throttle) {
		bool crossing_zero = ((applied_throttle > 0 && target_throttle < 0) ||
				      (applied_throttle < 0 && target_throttle > 0));
		int8_t goal = crossing_zero ? 0 : target_throttle;

		if (applied_throttle < goal) {
			int step = (applied_throttle < 0) ? RAMP_STEP_DOWN : RAMP_STEP_UP;
			int next = applied_throttle + step;
			applied_throttle = (next > goal) ? goal : (int8_t)next;
		} else {
			int step = (applied_throttle > 0) ? RAMP_STEP_DOWN : RAMP_STEP_UP;
			int next = applied_throttle - step;
			applied_throttle = (next < goal) ? goal : (int8_t)next;
		}

		if (crossing_zero && applied_throttle == 0) {
			reverse_hold_ticks = REVERSE_HOLD_TICKS;
		}
	}

	apply_pwm(applied_throttle);
	need_more = (applied_throttle != target_throttle) || (reverse_hold_ticks > 0);

	k_mutex_unlock(&motor_lock);

	if (need_more) {
		k_work_schedule(&ramp_work, K_MSEC(RAMP_PERIOD_MS));
	}
}

int motor_init(void)
{
	if (!pwm_is_ready_dt(&motor_in1) || !pwm_is_ready_dt(&motor_in2)) {
		LOG_ERR("Motor PWM device not ready");
		return -ENODEV;
	}

	k_work_init_delayable(&ramp_work, ramp_work_handler);

	k_mutex_lock(&motor_lock, K_FOREVER);
	target_throttle = 0;
	applied_throttle = 0;
	reverse_hold_ticks = 0;
	drag_brake_enabled = false;
	apply_pwm(0);
	k_mutex_unlock(&motor_lock);

	LOG_INF("Motor driver initialized (period=%u ns, slow-decay)", motor_in1.period);
	return 0;
}

void motor_set(int8_t throttle)
{
	int8_t val = CLAMP(throttle, -100, 100);

	if (val > -3 && val < 3) {
		val = 0;
	}

	k_mutex_lock(&motor_lock, K_FOREVER);
	target_throttle = val;
	k_mutex_unlock(&motor_lock);

	k_work_schedule(&ramp_work, K_NO_WAIT);
}

void motor_stop_now(void)
{
	k_work_cancel_delayable(&ramp_work);

	k_mutex_lock(&motor_lock, K_FOREVER);
	target_throttle = 0;
	applied_throttle = 0;
	reverse_hold_ticks = 0;
	apply_pwm(0);
	k_mutex_unlock(&motor_lock);
}

void motor_set_drag_brake(bool enable)
{
	k_mutex_lock(&motor_lock, K_FOREVER);
	drag_brake_enabled = enable;
	if (applied_throttle == 0) {
		apply_pwm(0);
	}
	k_mutex_unlock(&motor_lock);
}

int8_t motor_get_throttle(void)
{
	return (int8_t)atomic_get(&reported_throttle);
}