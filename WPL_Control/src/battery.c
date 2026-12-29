#include "battery.h"

#include <errno.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/drivers/adc/voltage_divider.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>

LOG_MODULE_REGISTER(battery, LOG_LEVEL_INF);

static const struct voltage_divider_dt_spec vbatt =
	VOLTAGE_DIVIDER_DT_SPEC_GET(DT_NODELABEL(vbatt));

static atomic_t last_vbat_mv = ATOMIC_INIT(0);

int battery_init(void)
{
	if (!adc_is_ready_dt(&vbatt.port)) {
		LOG_ERR("Battery ADC device not ready");
		return -ENODEV;
	}

	int err = adc_channel_setup_dt(&vbatt.port);
	if (err < 0) {
		LOG_ERR("Battery ADC channel setup failed (err %d)", err);
		return err;
	}

	uint16_t mv = 0;
	if (battery_read_mv(&mv) == 0) {
		LOG_INF("Battery monitor ready: %u.%02u V (%u mV)",
			mv / 1000U, (mv % 1000U) / 10U, mv);
	}
	return 0;
}

int battery_read_mv(uint16_t *out_mv)
{
	int32_t sum_mv = 0;

	for (int i = 0; i < 4; i++) {
		int16_t raw = 0;
		struct adc_sequence sequence = {
			.buffer = &raw,
			.buffer_size = sizeof(raw),
		};

		int err = adc_sequence_init_dt(&vbatt.port, &sequence);
		if (err < 0) {
			return err;
		}

		err = adc_read_dt(&vbatt.port, &sequence);
		if (err < 0) {
			return err;
		}

		int32_t val_mv = raw;
		err = adc_raw_to_millivolts_dt(&vbatt.port, &val_mv);
		if (err < 0) {
			return err;
		}

		err = voltage_divider_scale_dt(&vbatt, &val_mv);
		if (err < 0) {
			return err;
		}

		if (val_mv < 0) {
			val_mv = 0;
		}
		sum_mv += val_mv;
	}

	uint16_t avg_mv = (uint16_t)(sum_mv / 4);
	atomic_set(&last_vbat_mv, avg_mv);
	if (out_mv) {
		*out_mv = avg_mv;
	}
	return 0;
}

uint16_t battery_get_last_mv(void)
{
	return (uint16_t)atomic_get(&last_vbat_mv);
}