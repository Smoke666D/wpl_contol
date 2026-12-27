#ifndef RADIO_H_
#define RADIO_H_

#include <stdbool.h>
#include <stdint.h>

struct radio_callbacks {
	void (*on_cmd)(int8_t throttle, int8_t steer, uint8_t flags,
		       const int8_t *extra, uint8_t extra_len);
	void (*on_failsafe)(void);
	void (*on_conn_changed)(bool connected);
};

int radio_init(const struct radio_callbacks *cb);
bool radio_is_connected(void);

#endif /* RADIO_H_ */