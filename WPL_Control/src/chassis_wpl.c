#include "chassis.h"
#include "motor.h"
#include "servo.h"

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>

LOG_MODULE_REGISTER(chassis_wpl, LOG_LEVEL_INF);

static atomic_t cur_flags = ATOMIC_INIT(0);

int chassis_init(void)
{
	int err = motor_init();
	if (err) {
		return err;
	}

	return servo_init();
}

void chassis_apply_cmd(int8_t throttle, int8_t steer, uint8_t flags,
		       const int8_t *extra, uint8_t extra_len)
{
	ARG_UNUSED(extra);
	ARG_UNUSED(extra_len);

	motor_set(throttle);
	servo_set(steer);
	atomic_set(&cur_flags, flags);
}

void chassis_stop_now(void)
{
	motor_stop_now();
	servo_set(0);
}

void chassis_log_status(void)
{
	int thr = motor_get_throttle();
	int str = servo_get_steer();
	uint32_t usec = servo_get_pulse_usec();
	int flg = (int)atomic_get(&cur_flags);

	int angle_deg = (str * 45) / 100;
	const char *dir = (thr > 0) ? "FWD" : (thr < 0) ? "REV" : "STOP";

	LOG_INF("STATUS | Motor: %s (%d%%) | Servo: %d%% (%d deg, %u us) | Flags: 0x%02x",
		dir, thr, str, angle_deg, usec, flg);
}