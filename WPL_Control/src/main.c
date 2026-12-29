#include <stdbool.h>
#include <stdint.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/logging/log.h>

#include "battery.h"
#include "chassis.h"
#include "radio.h"

LOG_MODULE_REGISTER(wpl, LOG_LEVEL_INF);

static const struct gpio_dt_spec status_led =
	GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);

static void on_radio_cmd(int8_t throttle, int8_t steer, uint8_t flags,
			 const int8_t *extra, uint8_t extra_len)
{
	chassis_apply_cmd(throttle, steer, flags, extra, extra_len);
}

static void on_radio_failsafe(void)
{
	chassis_stop_now();
}

static void on_radio_conn_changed(bool is_conn)
{
	if (is_conn) {
		gpio_pin_set_dt(&status_led, 1);
	} else {
		chassis_stop_now();
	}
}

static const struct radio_callbacks radio_cb = {
	.on_cmd = on_radio_cmd,
	.on_failsafe = on_radio_failsafe,
	.on_conn_changed = on_radio_conn_changed,
};

int main(void)
{
	int err;

	k_sleep(K_MSEC(1500));
	LOG_INF("RC Control starting (%s)...", CONFIG_BT_DEVICE_NAME);

	err = chassis_init();
	if (err) {
		return err;
	}

	err = battery_init();
	if (err) {
		LOG_WRN("Battery init failed (err %d), continuing without ADC", err);
	}

	if (!gpio_is_ready_dt(&status_led)) {
		LOG_ERR("LED GPIO not ready");
		return -ENODEV;
	}
	gpio_pin_configure_dt(&status_led, GPIO_OUTPUT_INACTIVE);

	err = radio_init(&radio_cb);
	if (err) {
		return err;
	}

	while (1) {
		if (!radio_is_connected()) {
			gpio_pin_toggle_dt(&status_led);
			k_sleep(K_MSEC(300));
		} else {
			uint16_t vbat_mv = 0;
			if (battery_read_mv(&vbat_mv) == 0) {
				LOG_INF("VBAT: %u.%02u V (%u mV)",
					vbat_mv / 1000U, (vbat_mv % 1000U) / 10U, vbat_mv);
				radio_send_telemetry(vbat_mv, 0);
			}
			chassis_log_status();
			k_sleep(K_MSEC(500));
		}
	}

	return 0;
}