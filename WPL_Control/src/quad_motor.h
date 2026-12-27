#ifndef QUAD_MOTOR_H_
#define QUAD_MOTOR_H_

#include <stdbool.h>
#include <stdint.h>

enum quad_motor_id {
	MOTOR_FL = 0,
	MOTOR_RL,
	MOTOR_FR,
	MOTOR_RR,
	MOTOR_COUNT
};

int quad_motor_init(void);
void quad_motor_set_all(const int8_t targets[MOTOR_COUNT]);
void quad_motor_stop_now(void);
void quad_motor_set_drag_brake(bool enable);
int8_t quad_motor_get_applied(enum quad_motor_id id);

#endif /* QUAD_MOTOR_H_ */