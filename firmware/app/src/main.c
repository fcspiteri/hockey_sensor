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
#endif

static hks_flash_log_t g_flash_log;
static hks_protocol_t g_proto;
static hks_attitude_t g_att;
static hks_imu_sample_t g_imu_buf[HKS_IMU_BATCH_TARGET_SAMPLES];

int main(void) {
#ifdef __ZEPHYR__
    (void)usb_enable(NULL);
    (void)bt_enable(NULL);
#endif

    if (hks_flash_log_init(&g_flash_log) != 0) {
        return -1;
    }
    hks_protocol_init(&g_proto, &g_flash_log, HKS_FW_VERSION_DEFAULT, HKS_HW_REV_DEFAULT);

    hks_cal_block_t cal;
    if (hks_flash_log_read_factory_cal(&g_flash_log, &cal) != 0) {
        hks_cal_block_init_default(&cal, 0ULL);
    }
    hks_attitude_init(&g_att, &cal, false);
    (void)hks_hal_nand_init();

    uint32_t loop_tick = 0u;
    for (;;) {
        size_t imu_cnt = 0u;
        int16_t temp_c_x100 = 2000;
        if (hks_hal_imu_read_fifo(g_imu_buf, HKS_IMU_BATCH_TARGET_SAMPLES, &imu_cnt, &temp_c_x100) == 0 &&
            imu_cnt > 0u) {
            const uint64_t ts_us = hks_hal_time_us();
            for (size_t i = 0u; i < imu_cnt; i++) {
                hks_attitude_step_out_t step_out;
                hks_attitude_step(&g_att, &g_imu_buf[i], NULL, ts_us, 1.0f / 208.0f, &step_out);
            }
            if (g_flash_log.state == HKS_FLASH_STATE_RECORDING) {
                hks_imu_batch_hdr_t bh;
                memset(&bh, 0, sizeof(bh));
                bh.sample_count = (uint16_t)imu_cnt;
                bh.temp_c_x100 = temp_c_x100;
                (void)hks_flash_log_append_imu_batch(&g_flash_log, 0u, ts_us, &bh, g_imu_buf);
            }
        }

        if ((loop_tick % 10u) == 0u) {
            hks_hal_pmic_info_t pmic;
            if (hks_hal_pmic_read(&pmic) == 0) {
                hks_protocol_update_pmic_cache(&g_proto, pmic.vbatt_mv, pmic.soc_pct_x10, pmic.pmic_status);
            }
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
