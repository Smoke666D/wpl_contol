#ifndef BATTERY_H_
#define BATTERY_H_

#include <stdint.h>

int battery_init(void);
int battery_read_mv(uint16_t *out_mv);
uint16_t battery_get_last_mv(void);

#endif /* BATTERY_H_ */