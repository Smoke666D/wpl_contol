#include "chassis.h"
#include "quad_motor.h"

#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(chassis_8wd, LOG_LEVEL_INF);

static atomic_t cur_flags = ATOMIC_INIT(0);

int chassis_init(void)
{
	return quad_motor_init();
}

void chassis_apply_cmd(int8_t throttle, int8_t steer, uint8_t flags,
		       const int8_t *extra, uint8_t extra_len)
{
	int thr = CLAMP(throttle, -100, 100);
	int str = CLAMP(steer, -100, 100);

	int8_t trim_lr = (extra && extra_len >= 1) ? CLAMP(extra[0], -25, 25) : 0;
	int8_t bias_fb = (extra && extra_len >= 2) ? CLAMP(extra[1], -50, 50) : 0;

	/* Пропорциональный микшер с сохранением радиуса поворота */
	int left = thr + str;
	int right = thr - str;
	int abs_l = (left < 0) ? -left : left;
	int abs_r = (right < 0) ? -right : right;
	int max_lr = MAX(abs_l, abs_r);

	if (max_lr > 100) {
		left = (left * 100) / max_lr;
		right = (right * 100) / max_lr;
	}

	/* Триммер прямолинейности Л/П (поджимаем более быстрый борт) */
	if (trim_lr > 0) {
		left = (left * (100 - trim_lr)) / 100;
	} else if (trim_lr < 0) {
		right = (right * (100 + trim_lr)) / 100;
	}

	/* Баланс Перед (1-2) / Зад (3-4) */
	int front_scale = (bias_fb < 0) ? (100 + bias_fb) : 100;
	int rear_scale = (bias_fb > 0) ? (100 - bias_fb) : 100;

	/* Помощь при повороте (bit 4): при крутом рулении ослабляем задние пары */
	int abs_str = (str < 0) ? -str : str;
	if ((flags & 0x10U) && abs_str > 40) {
		int assist = 100 - ((abs_str - 40) * 55) / 60;
		rear_scale = (rear_scale * assist) / 100;
	}

	int8_t targets[MOTOR_COUNT] = {
		[MOTOR_FL] = (flags & 0x01U) ? 0 : (int8_t)((left * front_scale) / 100),
		[MOTOR_RL] = (flags & 0x02U) ? 0 : (int8_t)((left * rear_scale) / 100),
		[MOTOR_FR] = (flags & 0x04U) ? 0 : (int8_t)((right * front_scale) / 100),
		[MOTOR_RR] = (flags & 0x08U) ? 0 : (int8_t)((right * rear_scale) / 100),
	};

	atomic_set(&cur_flags, flags);
	quad_motor_set_drag_brake((flags & 0x20U) != 0);
	quad_motor_set_all(targets);
}

void chassis_stop_now(void)
{
	quad_motor_stop_now();
}

void chassis_log_status(void)
{
	int fl = quad_motor_get_applied(MOTOR_FL);
	int rl = quad_motor_get_applied(MOTOR_RL);
	int fr = quad_motor_get_applied(MOTOR_FR);
	int rr = quad_motor_get_applied(MOTOR_RR);
	int flg = (int)atomic_get(&cur_flags);

	LOG_INF("STATUS 8WD | FL:%d RL:%d FR:%d RR:%d | Flags:0x%02x",
		fl, rl, fr, rr, flg);
}