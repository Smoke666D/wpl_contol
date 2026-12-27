#include "servo.h"

#include <errno.h>
#include <zephyr/device.h>
#include <zephyr/drivers/pwm.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(servo, LOG_LEVEL_INF);

/* Диапазон импульсов для стандартной сервы WPL (в микросекундах).
 * Если серва будет упираться в ограничители моста — подправь эти границы здесь. */
#define SERVO_MIN_USEC    1000
#define SERVO_CENTER_USEC 1500
#define SERVO_MAX_USEC    2000

static const struct pwm_dt_spec servo_pwm =
	PWM_DT_SPEC_GET_BY_NAME(DT_PATH(zephyr_user), servo);

static atomic_t current_steer = ATOMIC_INIT(0);
static atomic_t current_pulse_usec = ATOMIC_INIT(SERVO_CENTER_USEC);

int servo_init(void)
{
	if (!pwm_is_ready_dt(&servo_pwm)) {
		LOG_ERR("Servo PWM device not ready");
		return -ENODEV;
	}

	servo_set(0);
	LOG_INF("Servo initialized (center=%u us)", SERVO_CENTER_USEC);
	return 0;
}

void servo_set(int8_t steer)
{
	int8_t val = CLAMP(steer, -100, 100);
	int32_t span = (val >= 0) ? (SERVO_MAX_USEC - SERVO_CENTER_USEC)
				  : (SERVO_CENTER_USEC - SERVO_MIN_USEC);
	uint32_t pulse_usec = SERVO_CENTER_USEC + (val * span) / 100;

	pwm_set_dt(&servo_pwm, servo_pwm.period, PWM_USEC(pulse_usec));

	atomic_set(&current_steer, val);
	atomic_set(&current_pulse_usec, (atomic_val_t)pulse_usec);
}

int8_t servo_get_steer(void)
{
	return (int8_t)atomic_get(&current_steer);
}

uint32_t servo_get_pulse_usec(void)
{
	return (uint32_t)atomic_get(&current_pulse_usec);
}
