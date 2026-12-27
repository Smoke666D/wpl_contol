#include "radio.h"

#include <errno.h>
#include <stddef.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/util.h>

#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/uuid.h>

LOG_MODULE_REGISTER(radio, LOG_LEVEL_INF);

#define FAILSAFE_TIMEOUT_MS 500

/* Кастомный BLE GATT сервис */
#define BT_UUID_WPL_SERVICE_VAL \
	BT_UUID_128_ENCODE(0x12345678, 0x1234, 0x5678, 0x1234, 0x56789abcdef0)
#define BT_UUID_WPL_CTRL_VAL \
	BT_UUID_128_ENCODE(0x12345678, 0x1234, 0x5678, 0x1234, 0x56789abcdef1)

static struct bt_uuid_128 wpl_service_uuid = BT_UUID_INIT_128(BT_UUID_WPL_SERVICE_VAL);
static struct bt_uuid_128 wpl_ctrl_uuid = BT_UUID_INIT_128(BT_UUID_WPL_CTRL_VAL);

static struct radio_callbacks user_cb;
static atomic_t connected = ATOMIC_INIT(0);

static struct k_work_delayable failsafe_work;
static struct k_work adv_restart_work;

/* --- BLE Advertising --- */
static const struct bt_data ad[] = {
	BT_DATA_BYTES(BT_DATA_FLAGS, (BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR)),
	BT_DATA_BYTES(BT_DATA_UUID128_ALL, BT_UUID_WPL_SERVICE_VAL),
};

static const struct bt_data sd[] = {
	BT_DATA(BT_DATA_NAME_COMPLETE, CONFIG_BT_DEVICE_NAME,
		sizeof(CONFIG_BT_DEVICE_NAME) - 1),
};

static int start_advertising(void)
{
	int err = bt_le_adv_start(BT_LE_ADV_CONN_FAST_1,
				  ad, ARRAY_SIZE(ad),
				  sd, ARRAY_SIZE(sd));
	if (err) {
		LOG_ERR("Advertising failed to start (err %d)", err);
		return err;
	}
	LOG_INF("Advertising as \"%s\"", CONFIG_BT_DEVICE_NAME);
	return 0;
}

static void adv_restart_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	(void)start_advertising();
}

static void failsafe_handler(struct k_work *work)
{
	ARG_UNUSED(work);
	LOG_WRN("Failsafe timeout (%d ms)", FAILSAFE_TIMEOUT_MS);
	if (user_cb.on_failsafe) {
		user_cb.on_failsafe();
	}
}

/* --- BLE GATT Write Callback --- */
static ssize_t ctrl_write_cb(struct bt_conn *conn,
			     const struct bt_gatt_attr *attr,
			     const void *buf, uint16_t len,
			     uint16_t offset, uint8_t flags)
{
	ARG_UNUSED(conn);
	ARG_UNUSED(attr);
	ARG_UNUSED(flags);

	if (offset != 0 || len < 2 || len > 8) {
		return BT_GATT_ERR(BT_ATT_ERR_INVALID_ATTRIBUTE_LEN);
	}

	const int8_t *data = buf;
	int8_t throttle = data[0];
	int8_t steer = data[1];
	uint8_t ctrl_flags = (len >= 3) ? (uint8_t)data[2] : 0;
	const int8_t *extra = (len > 3) ? &data[3] : NULL;
	uint8_t extra_len = (len > 3) ? (uint8_t)(len - 3) : 0;

	if (user_cb.on_cmd) {
		user_cb.on_cmd(throttle, steer, ctrl_flags, extra, extra_len);
	}

	k_work_reschedule(&failsafe_work, K_MSEC(FAILSAFE_TIMEOUT_MS));
	return len;
}

BT_GATT_SERVICE_DEFINE(wpl_svc,
	BT_GATT_PRIMARY_SERVICE(&wpl_service_uuid),
	BT_GATT_CHARACTERISTIC(&wpl_ctrl_uuid.uuid,
			       BT_GATT_CHRC_WRITE | BT_GATT_CHRC_WRITE_WITHOUT_RESP,
			       BT_GATT_PERM_WRITE,
			       NULL, ctrl_write_cb, NULL),
);

/* --- Соединение BLE --- */
static void connected_cb(struct bt_conn *conn, uint8_t err)
{
	ARG_UNUSED(conn);
	if (err) {
		LOG_ERR("Connection failed (err %u)", err);
		return;
	}

	atomic_set(&connected, 1);
	LOG_INF("Phone connected");

	if (user_cb.on_conn_changed) {
		user_cb.on_conn_changed(true);
	}
}

static void disconnected_cb(struct bt_conn *conn, uint8_t reason)
{
	ARG_UNUSED(conn);

	atomic_set(&connected, 0);
	k_work_cancel_delayable(&failsafe_work);
	LOG_INF("Phone disconnected (reason 0x%02x)", reason);

	if (user_cb.on_conn_changed) {
		user_cb.on_conn_changed(false);
	}

	/* Перезапускаем рекламу через workqueue, чтобы стек успел освободить объект conn */
	k_work_submit(&adv_restart_work);
}

BT_CONN_CB_DEFINE(conn_callbacks) = {
	.connected = connected_cb,
	.disconnected = disconnected_cb,
};

int radio_init(const struct radio_callbacks *cb)
{
	int err;

	if (cb) {
		user_cb = *cb;
	}

	k_work_init_delayable(&failsafe_work, failsafe_handler);
	k_work_init(&adv_restart_work, adv_restart_handler);

	err = bt_enable(NULL);
	if (err) {
		LOG_ERR("Bluetooth init failed (err %d)", err);
		return err;
	}
	LOG_INF("Bluetooth initialized");

	return start_advertising();
}

bool radio_is_connected(void)
{
	return atomic_get(&connected) != 0;
}