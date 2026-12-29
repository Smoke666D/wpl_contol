#include "radio.h"

#include <errno.h>
#include <stddef.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/util.h>

#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/uuid.h>

LOG_MODULE_REGISTER(radio, LOG_LEVEL_INF);

#define FAILSAFE_TIMEOUT_MS 500

#define BT_UUID_WPL_SERVICE_VAL \
	BT_UUID_128_ENCODE(0x12345678, 0x1234, 0x5678, 0x1234, 0x56789abcdef0)
#define BT_UUID_WPL_CTRL_VAL \
	BT_UUID_128_ENCODE(0x12345678, 0x1234, 0x5678, 0x1234, 0x56789abcdef1)
#define BT_UUID_WPL_TELEM_VAL \
	BT_UUID_128_ENCODE(0x12345678, 0x1234, 0x5678, 0x1234, 0x56789abcdef2)

static struct bt_uuid_128 wpl_service_uuid = BT_UUID_INIT_128(BT_UUID_WPL_SERVICE_VAL);
static struct bt_uuid_128 wpl_ctrl_uuid = BT_UUID_INIT_128(BT_UUID_WPL_CTRL_VAL);
static struct bt_uuid_128 wpl_telem_uuid = BT_UUID_INIT_128(BT_UUID_WPL_TELEM_VAL);

static struct radio_callbacks user_cb;
static atomic_t connected = ATOMIC_INIT(0);
static atomic_t telem_notify_enabled = ATOMIC_INIT(0);
static atomic_t last_vbat_mv = ATOMIC_INIT(0);
static atomic_t last_status_flags = ATOMIC_INIT(0);

K_MUTEX_DEFINE(conn_lock);
static struct bt_conn *current_conn;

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

/* --- BLE GATT Callbacks --- */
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

static ssize_t telem_read_cb(struct bt_conn *conn,
			     const struct bt_gatt_attr *attr,
			     void *buf, uint16_t len, uint16_t offset)
{
	uint8_t pkt[4] = { 0 };
	uint16_t mv = (uint16_t)atomic_get(&last_vbat_mv);
	uint8_t flg = (uint8_t)atomic_get(&last_status_flags);

	sys_put_le16(mv, &pkt[0]);
	pkt[2] = flg;

	return bt_gatt_attr_read(conn, attr, buf, len, offset, pkt, sizeof(pkt));
}

static void telem_ccc_changed(const struct bt_gatt_attr *attr, uint16_t value)
{
	ARG_UNUSED(attr);
	bool enabled = (value == BT_GATT_CCC_NOTIFY);
	atomic_set(&telem_notify_enabled, enabled ? 1 : 0);
	LOG_INF("Telemetry notify %s", enabled ? "enabled" : "disabled");
}

BT_GATT_SERVICE_DEFINE(wpl_svc,
	BT_GATT_PRIMARY_SERVICE(&wpl_service_uuid),
	BT_GATT_CHARACTERISTIC(&wpl_ctrl_uuid.uuid,
			       BT_GATT_CHRC_WRITE | BT_GATT_CHRC_WRITE_WITHOUT_RESP,
			       BT_GATT_PERM_WRITE,
			       NULL, ctrl_write_cb, NULL),
	BT_GATT_CHARACTERISTIC(&wpl_telem_uuid.uuid,
			       BT_GATT_CHRC_READ | BT_GATT_CHRC_NOTIFY,
			       BT_GATT_PERM_READ,
			       telem_read_cb, NULL, NULL),
	BT_GATT_CCC(telem_ccc_changed, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),
);

/* --- Соединение BLE --- */
static void connected_cb(struct bt_conn *conn, uint8_t err)
{
	if (err) {
		LOG_ERR("Connection failed (err %u)", err);
		return;
	}

	k_mutex_lock(&conn_lock, K_FOREVER);
	if (current_conn) {
		bt_conn_unref(current_conn);
	}
	current_conn = bt_conn_ref(conn);
	k_mutex_unlock(&conn_lock);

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
	atomic_set(&telem_notify_enabled, 0);
	k_work_cancel_delayable(&failsafe_work);

	k_mutex_lock(&conn_lock, K_FOREVER);
	if (current_conn) {
		bt_conn_unref(current_conn);
		current_conn = NULL;
	}
	k_mutex_unlock(&conn_lock);

	LOG_INF("Phone disconnected (reason 0x%02x)", reason);

	if (user_cb.on_conn_changed) {
		user_cb.on_conn_changed(false);
	}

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

void radio_send_telemetry(uint16_t vbat_mv, uint8_t status_flags)
{
	atomic_set(&last_vbat_mv, vbat_mv);
	atomic_set(&last_status_flags, status_flags);

	if (!atomic_get(&telem_notify_enabled)) {
		return;
	}

	k_mutex_lock(&conn_lock, K_FOREVER);
	struct bt_conn *conn = current_conn ? bt_conn_ref(current_conn) : NULL;
	k_mutex_unlock(&conn_lock);

	if (!conn) {
		return;
	}

	uint8_t pkt[4] = { 0 };
	sys_put_le16(vbat_mv, &pkt[0]);
	pkt[2] = status_flags;

	/* Индекс 4 в wpl_svc — значение характеристики телеметрии */
	(void)bt_gatt_notify(conn, &wpl_svc.attrs[4], pkt, sizeof(pkt));
	bt_conn_unref(conn);
}