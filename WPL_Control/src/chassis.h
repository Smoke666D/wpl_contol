#ifndef CHASSIS_H_
#define CHASSIS_H_

#include <stdint.h>

int chassis_init(void);
void chassis_apply_cmd(int8_t throttle, int8_t steer, uint8_t flags,
		       const int8_t *extra, uint8_t extra_len);
void chassis_stop_now(void);
void chassis_log_status(void);

#endif /* CHASSIS_H_ */