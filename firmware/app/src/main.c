#include "hks_attitude.h"
#include "hks_contract.h"
#include "hks_flash_log.h"
#include "hks_hal.h"
#include "hks_protocol.h"

#include <string.h>

#ifdef __ZEPHYR__
#include <zephyr/kernel.h>
#include <zephyr/usb/usb_device.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/uuid.h>
#endif

static hks_flash_log_t g_flash_log;
static hks_protocol_t g_proto;
static hks_attitude_t g_att;
static hks_imu_sample_t g_imu_buf[HKS_IMU_MAX_SAMPLES];

#ifdef __ZEPHYR__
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
static bool g_nus_notify_enabled = false;
static uint8_t g_ble_rsp_buf[HKS_PROTO_MAX_TX_FRAME];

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
    (void)attr;
    (void)offset;
    (void)flags;
    if (buf == NULL || len == 0u) {
        return (ssize_t)len;
    }
    const size_t rsp_len = hks_protocol_feed_bytes(&g_proto,
                                                   (const uint8_t *)buf,
                                                   (size_t)len,
                                                   g_ble_rsp_buf,
                                                   sizeof(g_ble_rsp_buf));
    if (rsp_len > 0u && g_nus_notify_enabled && conn != NULL) {
        uint16_t mtu = bt_gatt_get_mtu(conn);
        uint16_t max_chunk = (mtu > 3u) ? (uint16_t)(mtu - 3u) : 20u;
        size_t sent = 0u;
        while (sent < rsp_len) {
            uint16_t chunk = (uint16_t)((rsp_len - sent > max_chunk) ? max_chunk : (rsp_len - sent));
            if (bt_gatt_notify(conn, &hks_nus_svc.attrs[4], g_ble_rsp_buf + sent, chunk) != 0) {
                break;
            }
            sent += chunk;
        }
    }
    return (ssize_t)len;
}
#endif

int main(void) {
#ifdef __ZEPHYR__
    (void)usb_enable(NULL);
    if (bt_enable(NULL) == 0) {
        static const struct bt_data ad[] = {
            BT_DATA_BYTES(BT_DATA_FLAGS, (BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR)),
            BT_DATA(BT_DATA_NAME_COMPLETE, CONFIG_BT_DEVICE_NAME, sizeof(CONFIG_BT_DEVICE_NAME) - 1),
        };
        (void)bt_le_adv_start(BT_LE_ADV_CONN, ad, ARRAY_SIZE(ad), NULL, 0);
    }
#endif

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

    uint32_t loop_tick = 0u;
    bool prev_btn = false;
    hks_hal_pmic_info_t pmic_cache = { .vbatt_mv = 3900u, .batt_temp_c_x100 = 2000, .soc_pct_x10 = 850u, .pmic_status = HKS_PMIC_FG_VALID };
    hks_aux_env_t aux_env;
    memset(&aux_env, 0, sizeof(aux_env));

    for (;;) {
        const uint64_t ts_us = hks_hal_time_us();
        const uint8_t base_flags =
            (hks_hal_highg_is_present() ? (uint8_t)HKS_FLAG_HIGH_G_ACTIVE : 0u) |
            (((pmic_cache.pmic_status & HKS_PMIC_LOW_BATT) != 0u) ? (uint8_t)HKS_FLAG_LOW_BATT : 0u);

        bool btn = hks_hal_button_pressed();
        if (btn && !prev_btn) {
            if (g_flash_log.state == HKS_FLASH_STATE_RECORDING) {
                (void)hks_flash_log_stop_session(&g_flash_log, HKS_END_BUTTON_STOP, hks_protocol_now_utc_ms(&g_proto), ts_us);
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
                sh.device_id = hks_hal_device_id();
                sh.imu_odr_hz = 208u;
                sh.high_g_odr_hz = hks_hal_highg_is_present() ? 3200u : 0u;
                sh.mag_odr_hz = 50u;
                sh.baro_odr_hz = 25u;
                sh.accel_scale_mps2_per_lsb = HKS_ACCEL_SCALE_MPS2_PER_LSB;
                sh.gyro_scale_rads_per_lsb = HKS_GYRO_SCALE_RADS_PER_LSB;
                sh.high_g_scale_mps2_per_lsb = HKS_HIGH_G_SCALE_MPS2_PER_LSB;
                sh.mag_scale_ut_per_lsb = HKS_MAG_SCALE_UT_PER_LSB;
                (void)hks_flash_log_start_session(&g_flash_log, &sh, &cal, base_flags, ts_us);
            }
        }
        prev_btn = btn;

        size_t imu_cnt = 0u;
        int16_t temp_c_x100 = 2000;
        uint8_t att_flags = 0u;
        if (hks_hal_imu_read_fifo(g_imu_buf, HKS_IMU_MAX_SAMPLES, &imu_cnt, &temp_c_x100) == 0 &&
            imu_cnt > 0u) {
            for (size_t i = 0u; i < imu_cnt; i++) {
                hks_attitude_step_out_t step_out;
                hks_attitude_step(&g_att, &g_imu_buf[i], NULL, ts_us, 1.0f / 208.0f, &step_out);
                att_flags |= step_out.frame_flags;
            }
            if (g_flash_log.state == HKS_FLASH_STATE_RECORDING) {
                hks_imu_batch_hdr_t bh;
                memset(&bh, 0, sizeof(bh));
                bh.sample_count = (uint16_t)imu_cnt;
                bh.odr_hz = 208u;
                bh.temp_c_x100 = temp_c_x100;
                (void)hks_flash_log_append_imu_batch(&g_flash_log, (uint8_t)(base_flags | att_flags), ts_us, &bh, g_imu_buf);
            }
        }

        if ((loop_tick % 2u) == 0u) {
            int32_t mx = 0, my = 0, mz = 0;
            bool sr = false;
            if (hks_hal_mag_read(&mx, &my, &mz, &sr) == 0) {
                aux_env.mx_raw = mx;
                aux_env.my_raw = my;
                aux_env.mz_raw = mz;
                aux_env.validity_flags |= 0x01u;
            }
            if ((loop_tick % 4u) == 0u) {
                uint32_t p_x64 = 0u;
                int16_t b_temp = 2000;
                if (hks_hal_baro_read(&p_x64, &b_temp) == 0) {
                    aux_env.pressure_pa_x64 = p_x64;
                    aux_env.baro_temp_c_x100 = b_temp;
                    aux_env.validity_flags |= 0x02u;
                }
            }
            if (g_flash_log.state == HKS_FLASH_STATE_RECORDING) {
                (void)hks_flash_log_append_aux_env(&g_flash_log, (uint8_t)(base_flags | att_flags), ts_us, &aux_env);
            }
            aux_env.validity_flags = 0u;
        }

        if ((loop_tick % 100u) == 0u) {
            if (hks_hal_pmic_read(&pmic_cache) == 0) {
                hks_protocol_update_pmic_cache(&g_proto, pmic_cache.vbatt_mv, pmic_cache.soc_pct_x10, pmic_cache.pmic_status);
                aux_env.vbatt_mv = pmic_cache.vbatt_mv;
                aux_env.batt_temp_c_x100 = pmic_cache.batt_temp_c_x100;
                aux_env.soc_pct_x10 = pmic_cache.soc_pct_x10;
                aux_env.pmic_status = pmic_cache.pmic_status;
                aux_env.validity_flags |= 0x04u;
            }
            hks_hal_led_set((g_flash_log.state == HKS_FLASH_STATE_RECORDING)
                                ? (uint8_t)HKS_LED_GREEN
                                : (uint8_t)HKS_LED_AMBER);
        }

        (void)hks_protocol_poll_usb(&g_proto);
        loop_tick++;
#ifdef __ZEPHYR__
        k_msleep(10);
#else
        break;
#endif
    }
    return 0;
}
