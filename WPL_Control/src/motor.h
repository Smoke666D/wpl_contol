#ifndef MOTOR_H_
#define MOTOR_H_

#include <stdbool.h>
#include <stdint.h>

int motor_init(void);
void motor_set(int8_t throttle);
void motor_stop_now(void);
void motor_set_drag_brake(bool enable);
int8_t motor_get_throttle(void);

#endif /* MOTOR_H_ */