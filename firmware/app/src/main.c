#include "hks_attitude.h"
#include "hks_contract.h"
#include "hks_flash_log.h"
#include "hks_hal.h"
#include "hks_protocol.h"

#include <string.h>

#ifdef __ZEPHYR__
#include <errno.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/ring_buffer.h>
#include <zephyr/usb/usb_device.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/uuid.h>
#endif

static hks_flash_log_t g_flash_log;
static hks_protocol_t g_proto;
static hks_attitude_t g_att;
static hks_imu_sample_t g_imu_buf[HKS_IMU_MAX_SAMPLES];

#ifdef __ZEPHYR__
/* Mutex guarding shared access to g_proto and g_flash_log between main() and BLE thread */
K_MUTEX_DEFINE(g_hks_mutex);
#define HKS_LOCK()   (void)k_mutex_lock(&g_hks_mutex, K_FOREVER)
#define HKS_UNLOCK() (void)k_mutex_unlock(&g_hks_mutex)

/* Nordic UART Service (NUS) UUIDs for BLE 5.3 2M PHY telemetry/command transport */
#define BT_UUID_NUS_SERVICE_VAL \
    BT_UUID_128_ENCODE(0x6e400001, 0xb5a3, 0xf393, 0xe0a9, 0xe50e24dcca9e)
#define BT_UUID_NUS_RX_VAL \
    BT_UUID_128_ENCODE(0x6e400002, 0xb5a3, 0xf393, 0xe0a9, 0xe50e24dcca9e)
#define BT_UUID_NUS_TX_VAL \
    BT_UUID_128_ENCODE(0x6e400003, 0xb5a3, 0xf393, 0xe0a9, 0xe50e24dcca9e)

static struct bt_uuid_128 g_nus_svc_uuid = BT_UUID_INIT_128(BT_UUID_NUS_SERVICE_VAL);
static struct bt_uuid_128 g_nus_rx_uuid  = BT_UUID_INIT_128(BT_UUID_NUS_RX_VAL);
static struct bt_uuid_128 g_nus_tx_uuid  = BT_UUID_INIT_128(BT_UUID_NUS_TX_VAL);

static const struct bt_data g_ble_ad[] = {
    BT_DATA_BYTES(BT_DATA_FLAGS, (BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR)),
    BT_DATA(BT_DATA_NAME_COMPLETE, CONFIG_BT_DEVICE_NAME, sizeof(CONFIG_BT_DEVICE_NAME) - 1),
};

static const struct bt_data g_ble_sd[] = {
    BT_DATA_BYTES(BT_DATA_UUID128_ALL, BT_UUID_NUS_SERVICE_VAL),
};

K_MUTEX_DEFINE(g_ble_conn_mutex);
static struct bt_conn *g_ble_conn = NULL;
static volatile bool g_nus_notify_enabled = false;
static uint8_t g_ble_rsp_buf[HKS_PROTO_MAX_TX_FRAME];

/* Non-blocking RX ring buffer + dedicated TX thread so BT RX callback never blocks or overflows */
RING_BUF_DECLARE(g_ble_rx_rb, 512);
static struct k_spinlock g_ble_rx_lock;
K_SEM_DEFINE(g_ble_rx_sem, 0, 1);

static void ble_start_advertising(void) {
    (void)bt_le_adv_start(BT_LE_ADV_CONN, g_ble_ad, ARRAY_SIZE(g_ble_ad),
                          g_ble_sd, ARRAY_SIZE(g_ble_sd));
}

static void adv_restart_work_handler(struct k_work *work) {
    (void)work;
    ble_start_advertising();
}
K_WORK_DEFINE(g_adv_restart_work, adv_restart_work_handler);

static void ble_connected(struct bt_conn *conn, uint8_t err) {
    if (err != 0u) {
        return;
    }
    (void)k_mutex_lock(&g_ble_conn_mutex, K_FOREVER);
    if (g_ble_conn != NULL) {
        bt_conn_unref(g_ble_conn);
    }
    g_ble_conn = bt_conn_ref(conn);
    (void)k_mutex_unlock(&g_ble_conn_mutex);
}

static void ble_disconnected(struct bt_conn *conn, uint8_t reason) {
    (void)conn;
    (void)reason;
    (void)k_mutex_lock(&g_ble_conn_mutex, K_FOREVER);
    g_nus_notify_enabled = false;
    if (g_ble_conn != NULL) {
        bt_conn_unref(g_ble_conn);
        g_ble_conn = NULL;
    }
    (void)k_mutex_unlock(&g_ble_conn_mutex);
    (void)k_work_submit(&g_adv_restart_work);
}

BT_CONN_CB_DEFINE(hks_conn_callbacks) = {
    .connected = ble_connected,
    .disconnected = ble_disconnected,
};

static ssize_t nus_rx_write(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                            const void *buf, uint16_t len, uint16_t offset, uint8_t flags);

static void nus_tx_ccc_changed(const struct bt_gatt_attr *attr, uint16_t value) {
    (void)attr;
    g_nus_notify_enabled = (value == BT_GATT_CCC_NOTIFY);
}

BT_GATT_SERVICE_DEFINE(hks_nus_svc,
    BT_GATT_PRIMARY_SERVICE(&g_nus_svc_uuid),
    BT_GATT_CHARACTERISTIC(&g_nus_rx_uuid.uuid,
                           BT_GATT_CHRC_WRITE | BT_GATT_CHRC_WRITE_WITHOUT_RESP,
                           BT_GATT_PERM_WRITE, NULL, nus_rx_write, NULL),
    BT_GATT_CHARACTERISTIC(&g_nus_tx_uuid.uuid,
                           BT_GATT_CHRC_NOTIFY,
                           BT_GATT_PERM_NONE, NULL, NULL, NULL),
    BT_GATT_CCC(nus_tx_ccc_changed, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),
);

static ssize_t nus_rx_write(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                            const void *buf, uint16_t len, uint16_t offset, uint8_t flags) {
    (void)conn;
    (void)attr;
    (void)offset;
    (void)flags;
    if (buf == NULL || len == 0u) {
        return (ssize_t)len;
    }
    k_spinlock_key_t key = k_spin_lock(&g_ble_rx_lock);
    (void)ring_buf_put(&g_ble_rx_rb, (const uint8_t *)buf, (uint32_t)len);
    k_spin_unlock(&g_ble_rx_lock, key);
    k_sem_give(&g_ble_rx_sem);
    return (ssize_t)len;
}

static void ble_send_paced_notifications(const uint8_t *data, size_t len) {
    struct bt_conn *conn = NULL;
    (void)k_mutex_lock(&g_ble_conn_mutex, K_FOREVER);
    if (g_ble_conn != NULL && g_nus_notify_enabled) {
        conn = bt_conn_ref(g_ble_conn);
    }
    (void)k_mutex_unlock(&g_ble_conn_mutex);

    if (conn == NULL) {
        return;
    }

    uint16_t mtu = bt_gatt_get_mtu(conn);
    uint16_t max_chunk = (mtu > 3u) ? (uint16_t)(mtu - 3u) : 20u;
    size_t sent = 0u;
    while (sent < len && g_nus_notify_enabled) {
        uint16_t chunk = (uint16_t)((len - sent > max_chunk) ? max_chunk : (len - sent));
        int rc = -EAGAIN;
        for (int attempt = 0; attempt < 200 && g_nus_notify_enabled; attempt++) {
            rc = bt_gatt_notify(conn, &hks_nus_svc.attrs[4], data + sent, chunk);
            if (rc == 0) {
                break;
            }
            if (rc == -ENOMEM || rc == -EAGAIN) {
                k_msleep(5);
                continue;
            }
            break;
        }
        if (rc != 0) {
            break;
        }
        sent += chunk;
    }
    bt_conn_unref(conn);
}

static void ble_proto_tx_thread(void *p1, void *p2, void *p3) {
    (void)p1;
    (void)p2;
    (void)p3;
    uint8_t rx_chunk[64];
    for (;;) {
        (void)k_sem_take(&g_ble_rx_sem, K_FOREVER);
        for (;;) {
            k_spinlock_key_t key = k_spin_lock(&g_ble_rx_lock);
            uint32_t got = ring_buf_get(&g_ble_rx_rb, rx_chunk, sizeof(rx_chunk));
            k_spin_unlock(&g_ble_rx_lock, key);
            if (got == 0u) {
                break;
            }
            HKS_LOCK();
            size_t rsp_len = hks_protocol_feed_bytes(&g_proto,
                                                     rx_chunk,
                                                     (size_t)got,
                                                     g_ble_rsp_buf,
                                                     sizeof(g_ble_rsp_buf));
            HKS_UNLOCK();
            if (rsp_len > 0u) {
                ble_send_paced_notifications(g_ble_rsp_buf, rsp_len);
            }
        }
    }
}

K_THREAD_DEFINE(hks_ble_tx_tid, 3072, ble_proto_tx_thread,
                NULL, NULL, NULL, 7, 0, 0);
#else
#define HKS_LOCK()   ((void)0)
#define HKS_UNLOCK() ((void)0)
#endif

int main(void) {
    (void)hks_hal_nand_init();
    if (hks_flash_log_init(&g_flash_log) != 0) {
        return -1;
    }
    hks_protocol_init(&g_proto, &g_flash_log, HKS_FW_VERSION_DEFAULT, HKS_HW_REV_DEFAULT);

    hks_cal_block_t cal;
    if (hks_flash_log_read_factory_cal(&g_flash_log, &cal) != 0) {
        hks_cal_block_init_default(&cal, 0ULL);
    }
    hks_attitude_init(&g_att, &cal);

#ifdef __ZEPHYR__
    (void)usb_enable(NULL);
    if (bt_enable(NULL) == 0) {
        ble_start_advertising();
    }
#endif

    uint32_t loop_tick = 0u;
    bool prev_btn = false;
    hks_hal_pmic_info_t pmic_cache = {
        .vbatt_mv = 3900u,
        .batt_temp_c_x100 = 2000,
        .soc_pct_x10 = 850u,
        .pmic_status = HKS_PMIC_FG_VALID
    };
    hks_aux_env_t aux_env;
    memset(&aux_env, 0, sizeof(aux_env));

    for (;;) {
        const uint64_t ts_us = hks_hal_time_us();
        const uint8_t base_flags =
            (hks_hal_highg_is_present() ? (uint8_t)HKS_FLAG_HIGH_G_ACTIVE : 0u) |
            (((pmic_cache.pmic_status & HKS_PMIC_LOW_BATT) != 0u) ? (uint8_t)HKS_FLAG_LOW_BATT : 0u) |
            (g_proto.utc_synced ? (uint8_t)HKS_FLAG_UTC_SYNCED : 0u);

        bool btn = hks_hal_button_pressed();
        if (btn && !prev_btn) {
            HKS_LOCK();
            if (g_flash_log.state == HKS_FLASH_STATE_RECORDING) {
                hks_event_marker_t flush_evt;
                if (hks_attitude_flush_impact(&g_att, &flush_evt)) {
                    (void)hks_flash_log_append_event(&g_flash_log, base_flags, ts_us, &flush_evt);
                }
                (void)hks_flash_log_stop_session(&g_flash_log, HKS_END_BUTTON_STOP,
                                                 hks_protocol_now_utc_ms(&g_proto), ts_us);
            } else if (g_flash_log.state == HKS_FLASH_STATE_IDLE) {
                hks_session_header_t sh;
                memset(&sh, 0, sizeof(sh));
                sh.magic[0] = HKS_SESSION_MAGIC_0;
                sh.magic[1] = HKS_SESSION_MAGIC_1;
                sh.magic[2] = HKS_SESSION_MAGIC_2;
                sh.magic[3] = HKS_SESSION_MAGIC_3;
                sh.format_version = HKS_FORMAT_VERSION;
                sh.hw_rev = HKS_HW_REV_DEFAULT;
                sh.fw_version = HKS_FW_VERSION_DEFAULT;
                sh.session_id = ts_us + 1ULL;
                sh.start_utc_ms = hks_protocol_now_utc_ms(&g_proto);
                sh.device_id = hks_hal_device_id();
                sh.imu_odr_hz = 208u;
                sh.high_g_odr_hz = hks_hal_highg_is_present() ? 3200u : 0u;
                sh.mag_odr_hz = 50u;
                sh.baro_odr_hz = 25u;
                sh.accel_scale_mps2_per_lsb = HKS_ACCEL_SCALE_MPS2_PER_LSB;
                sh.gyro_scale_rads_per_lsb = HKS_GYRO_SCALE_RADS_PER_LSB;
                sh.high_g_scale_mps2_per_lsb = HKS_HIGH_G_SCALE_MPS2_PER_LSB;
                sh.mag_scale_ut_per_lsb = HKS_MAG_SCALE_UT_PER_LSB;
                sh.rink_preset = (uint8_t)HKS_RINK_NHL_200X85FT;
                sh.mount_location = (uint8_t)HKS_MOUNT_STERNUM_POCKET;
                sh.player_height_cm = 180u;
                sh.bench_gate_x_m = -6.0f;
                sh.bench_gate_y_m = 12.954f;
                (void)hks_flash_log_start_session(&g_flash_log, &sh, &cal, base_flags, ts_us);
            }
            HKS_UNLOCK();
        }
        prev_btn = btn;

        hks_high_g_sample_t hg_sample;
        size_t hg_cnt = 0u;
        const hks_high_g_sample_t *hg_opt = NULL;
        if (hks_hal_highg_is_present() &&
            hks_hal_highg_read_fifo(&hg_sample, 1u, &hg_cnt) == 0 &&
            hg_cnt > 0u) {
            hg_opt = &hg_sample;
        }

        size_t imu_cnt = 0u;
        int16_t temp_c_x100 = 2000;
        uint8_t att_flags = 0u;
        if (hks_hal_imu_read_fifo(g_imu_buf, HKS_IMU_MAX_SAMPLES, &imu_cnt, &temp_c_x100) == 0 &&
            imu_cnt > 0u) {
            HKS_LOCK();
            for (size_t i = 0u; i < imu_cnt; i++) {
                hks_attitude_step_out_t step_out;
                hks_attitude_step(&g_att, &g_imu_buf[i], hg_opt, ts_us, 1.0f / 208.0f, &step_out);
                att_flags |= step_out.frame_flags;
                if (g_flash_log.state == HKS_FLASH_STATE_RECORDING) {
                    if (step_out.emit_impact) {
                        (void)hks_flash_log_append_event(&g_flash_log, (uint8_t)(base_flags | att_flags),
                                                         ts_us, &step_out.impact_event);
                    }
                    if (step_out.emit_shift_hint) {
                        (void)hks_flash_log_append_event(&g_flash_log, (uint8_t)(base_flags | att_flags),
                                                         ts_us, &step_out.shift_event);
                    }
                }
            }
            if (g_flash_log.state == HKS_FLASH_STATE_RECORDING) {
                hks_imu_batch_hdr_t bh;
                memset(&bh, 0, sizeof(bh));
                bh.sample_count = (uint16_t)imu_cnt;
                bh.odr_hz = 208u;
                bh.temp_c_x100 = temp_c_x100;
                (void)hks_flash_log_append_imu_batch(&g_flash_log, (uint8_t)(base_flags | att_flags),
                                                     ts_us, &bh, g_imu_buf);
            }
            HKS_UNLOCK();
        }

        if ((loop_tick % 2u) == 0u) {
            int32_t mx = 0, my = 0, mz = 0;
            bool sr = false;
            if (hks_hal_mag_read(&mx, &my, &mz, &sr) == 0) {
                aux_env.mx_raw = mx;
                aux_env.my_raw = my;
                aux_env.mz_raw = mz;
                aux_env.validity_flags |= (uint16_t)HKS_AUX_MAG_FRESH;
                if (sr) {
                    aux_env.validity_flags |= (uint16_t)HKS_AUX_MAG_SET_RESET;
                }
            }
            if ((loop_tick % 4u) == 0u) {
                uint32_t p_x64 = 0u;
                int16_t b_temp = 2000;
                if (hks_hal_baro_read(&p_x64, &b_temp) == 0) {
                    aux_env.pressure_pa_x64 = p_x64;
                    aux_env.baro_temp_c_x100 = b_temp;
                    aux_env.validity_flags |= (uint16_t)HKS_AUX_BARO_FRESH;
                }
            }
            HKS_LOCK();
            if (g_flash_log.state == HKS_FLASH_STATE_RECORDING) {
                (void)hks_flash_log_append_aux_env(&g_flash_log, (uint8_t)(base_flags | att_flags),
                                                   ts_us, &aux_env);
            }
            HKS_UNLOCK();
            aux_env.validity_flags = 0u;
        }

        if ((loop_tick % 100u) == 0u) {
            if (hks_hal_pmic_read(&pmic_cache) == 0) {
                HKS_LOCK();
                hks_protocol_update_pmic_cache(&g_proto, pmic_cache.vbatt_mv,
                                               pmic_cache.soc_pct_x10, pmic_cache.pmic_status);
                HKS_UNLOCK();
                aux_env.vbatt_mv = pmic_cache.vbatt_mv;
                aux_env.batt_temp_c_x100 = pmic_cache.batt_temp_c_x100;
                aux_env.soc_pct_x10 = pmic_cache.soc_pct_x10;
                aux_env.pmic_status = pmic_cache.pmic_status;
                aux_env.validity_flags |= (uint16_t)HKS_AUX_PMIC_FRESH;
            }
            HKS_LOCK();
            bool is_rec = (g_flash_log.state == HKS_FLASH_STATE_RECORDING);
            HKS_UNLOCK();
            hks_hal_led_set(is_rec ? (uint8_t)HKS_LED_GREEN : (uint8_t)HKS_LED_AMBER);
        }

        HKS_LOCK();
        (void)hks_protocol_poll_usb(&g_proto);
        HKS_UNLOCK();

        loop_tick++;
#ifdef __ZEPHYR__
        k_msleep(10);
#else
        break;
#endif
    }
    return 0;
}
