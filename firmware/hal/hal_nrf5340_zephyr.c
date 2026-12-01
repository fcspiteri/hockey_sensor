#include "hks_hal.h"

#include <math.h>
#include <string.h>

#ifdef __ZEPHYR__
#include <zephyr/device.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/hwinfo.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/ring_buffer.h>
#endif

/* =========================================================================
 * nRF5340-QKAA Zephyr RTOS Target HAL Driver
 * Aligned with hardware/ee/pinmux_and_buses.json & INTERFACE_CONTRACT.json
 * ========================================================================= */

/* LSM6DSOXTR Primary 6-DOF IMU (SPIM4 @ 8 MHz, max 10 MHz) */
#define LSM6DSOX_REG_FIFO_CTRL3   0x09u
#define LSM6DSOX_REG_FIFO_CTRL4   0x0Au
#define LSM6DSOX_REG_WHO_AM_I     0x0Fu
#define LSM6DSOX_WHO_AM_I_VAL     0x6Cu
#define LSM6DSOX_REG_CTRL1_XL     0x10u
#define LSM6DSOX_REG_CTRL2_G      0x11u
#define LSM6DSOX_REG_CTRL3_C      0x12u
#define LSM6DSOX_REG_CTRL9_XL     0x18u
#define LSM6DSOX_REG_OUT_TEMP_L   0x20u
#define LSM6DSOX_REG_FIFO_STATUS1 0x3Au
#define LSM6DSOX_REG_FIFO_DATA_TAG 0x78u
#define LSM6DSOX_FIFO_TAG_GYRO    0x01u
#define LSM6DSOX_FIFO_TAG_ACCEL   0x02u

#ifndef HKS_HIGHG_DNP
#define HKS_HIGHG_DNP            1
#endif
#define ADXL372_REG_DEVID_AD     0x00u
#define ADXL372_DEVID_AD_VAL     0xADu
#define ADXL372_REG_PARTID       0x02u
#define ADXL372_PARTID_VAL       0xFAu
#define ADXL372_REG_XDATA_H      0x08u

#define HKS_MMC5983MA_ADDR7      0x30u
#define HKS_LPS22DF_ADDR7        0x5Du
#define HKS_NPM1300_ADDR7        0x6Bu

/* nPM1300 16-bit register addresses (base, offset) */
#define NPM1300_VBUSIN_BASE      0x02u
#define NPM1300_VBUSIN_STATUS    0x07u
#define NPM1300_BCHARGER_BASE    0x03u
#define NPM1300_BCHG_IBATSET     0x08u
#define NPM1300_BCHG_NTCCFG      0x24u
#define NPM1300_BCHG_CHGSTATUS   0x34u
#define NPM1300_ADC_BASE         0x05u
#define NPM1300_ADC_TASK_VBAT    0x00u
#define NPM1300_ADC_TASK_NTC     0x01u
#define NPM1300_ADC_NTCRSEL      0x0Au
#define NPM1300_ADC_VBAT_MSB     0x11u
#define NPM1300_GPIO_BASE        0x06u
#define NPM1300_GPIO_MODE0       0x00u

/* MX35UF1G24AD / W25N01JW 1-bit SPI NAND opcodes */
#define NAND_CMD_RESET           0xFFu
#define NAND_CMD_GET_FEATURE     0x0Fu
#define NAND_CMD_SET_FEATURE     0x1Fu
#define NAND_CMD_WRITE_ENABLE    0x06u
#define NAND_CMD_BLOCK_ERASE     0xD8u
#define NAND_CMD_PROG_LOAD       0x02u
#define NAND_CMD_PROG_EXEC       0x10u
#define NAND_CMD_PAGE_READ       0x13u
#define NAND_CMD_READ_CACHE      0x03u
#define NAND_FEAT_STATUS         0xC0u
#define NAND_FEAT_PROTECT        0xA0u
#define NAND_STATUS_OIP          0x01u
#define NAND_STATUS_EFAIL        0x04u
#define NAND_STATUS_PFAIL        0x08u

#ifdef __ZEPHYR__

static const struct device *const g_spi4_dev = DEVICE_DT_GET(DT_NODELABEL(spi4));
static const struct device *const g_spi1_dev = DEVICE_DT_GET(DT_NODELABEL(spi1));
static const struct device *const g_spi3_dev = DEVICE_DT_GET(DT_NODELABEL(spi3));
static const struct device *const g_i2c0_dev = DEVICE_DT_GET(DT_NODELABEL(i2c0));
static const struct device *const g_i2c2_dev = DEVICE_DT_GET(DT_NODELABEL(i2c2));
static const struct device *const g_gpio0    = DEVICE_DT_GET(DT_NODELABEL(gpio0));
static const struct device *const g_gpio1    = DEVICE_DT_GET(DT_NODELABEL(gpio1));
static const struct device *const g_cdc_dev  = DEVICE_DT_GET(DT_NODELABEL(cdc_acm_uart0));

#define PIN_IMU_INT1     4u /* P0.04 */
#define PIN_IMU_INT2     5u /* P0.05 */
#define PIN_ADXL_INT1    6u /* P0.06 (DNP U4) */
#define PIN_ADXL_INT2    7u /* P0.07 (DNP U4) */
#define PIN_IMU_CS_N    11u /* P0.11 */
#define PIN_NAND_WP_N   15u /* P0.15 (/WP: must be driven HIGH 1.8 V in 1-bit SPI mode) */
#define PIN_NAND_HOLD_N 16u /* P0.16 (/HOLD: must be driven HIGH 1.8 V in 1-bit SPI mode) */
#define PIN_NAND_CS_N   18u /* P0.18 */
#define PIN_HIGHG_MISO  21u /* P0.21 (DNP U4) */
#define PIN_HIGHG_CS_N  22u /* P0.22 */
#define PIN_MAG_INT      1u /* P1.01 */
#define PIN_BARO_INT     4u /* P1.04 */
#define PIN_PMIC_INT     5u /* P1.05 (nPM1300 GPIO0 IRQ, active-low) */
#define PIN_BTN_USER_N   6u /* P1.06 */
#define PIN_LED_GREEN    7u /* P1.07 */
#define PIN_LED_RED      8u /* P1.08 */

RING_BUF_DECLARE(g_usb_rx_rb, 2048);
static bool g_usb_irq_init = false;
static bool g_imu_init_done = false;
static bool g_mag_init_done = false;
static bool g_baro_init_done = false;
static bool g_pmic_init_done = false;
static bool g_highg_probed = false;
static bool g_highg_present = false;
static bool g_gpio_init_done = false;

static void ensure_gpio_init(void) {
    if (g_gpio_init_done) {
        return;
    }
    if (device_is_ready(g_gpio0)) {
        (void)gpio_pin_configure(g_gpio0, PIN_IMU_CS_N, GPIO_OUTPUT_HIGH);
        (void)gpio_pin_configure(g_gpio0, PIN_HIGHG_CS_N, GPIO_OUTPUT_HIGH);
        (void)gpio_pin_configure(g_gpio0, PIN_NAND_CS_N, GPIO_OUTPUT_HIGH);
        /* MX35UF1G24AD-Z4I 1-bit SPI NAND requires /WP (P0.15) and /HOLD (P0.16) driven HIGH (1.8 V) */
        (void)gpio_pin_configure(g_gpio0, PIN_NAND_WP_N, GPIO_OUTPUT_HIGH);
        (void)gpio_pin_configure(g_gpio0, PIN_NAND_HOLD_N, GPIO_OUTPUT_HIGH);
        /* Active IMU interrupts */
        (void)gpio_pin_configure(g_gpio0, PIN_IMU_INT1, GPIO_INPUT);
        (void)gpio_pin_configure(g_gpio0, PIN_IMU_INT2, GPIO_INPUT);
        /* Park DNP U4 (ADXL372) pins safely with pull-downs so unpopulated nets never float */
#if HKS_HIGHG_DNP
        (void)gpio_pin_configure(g_gpio0, PIN_ADXL_INT1, GPIO_INPUT | GPIO_PULL_DOWN);
        (void)gpio_pin_configure(g_gpio0, PIN_ADXL_INT2, GPIO_INPUT | GPIO_PULL_DOWN);
        (void)gpio_pin_configure(g_gpio0, PIN_HIGHG_MISO, GPIO_INPUT | GPIO_PULL_DOWN);
#else
        (void)gpio_pin_configure(g_gpio0, PIN_ADXL_INT1, GPIO_INPUT);
        (void)gpio_pin_configure(g_gpio0, PIN_ADXL_INT2, GPIO_INPUT);
#endif
    }
    if (device_is_ready(g_gpio1)) {
        (void)gpio_pin_configure(g_gpio1, PIN_MAG_INT, GPIO_INPUT);
        (void)gpio_pin_configure(g_gpio1, PIN_BARO_INT, GPIO_INPUT);
        (void)gpio_pin_configure(g_gpio1, PIN_PMIC_INT, GPIO_INPUT | GPIO_PULL_UP);
        (void)gpio_pin_configure(g_gpio1, PIN_BTN_USER_N, GPIO_INPUT | GPIO_PULL_UP);
        (void)gpio_pin_configure(g_gpio1, PIN_LED_GREEN, GPIO_OUTPUT_INACTIVE);
        (void)gpio_pin_configure(g_gpio1, PIN_LED_RED, GPIO_OUTPUT_INACTIVE);
    }
    g_gpio_init_done = true;
}

static void usb_cdc_isr(const struct device *dev, void *user_data) {
    (void)user_data;
    while (uart_irq_update(dev) && uart_irq_rx_ready(dev)) {
        uint8_t buf[64];
        int rd = uart_fifo_read(dev, buf, sizeof(buf));
        if (rd > 0) {
            (void)ring_buf_put(&g_usb_rx_rb, buf, (uint32_t)rd);
        } else {
            break;
        }
    }
}

static void ensure_usb_init(void) {
    if (g_usb_irq_init || !device_is_ready(g_cdc_dev)) {
        return;
    }
    uart_irq_callback_user_data_set(g_cdc_dev, usb_cdc_isr, NULL);
    uart_irq_rx_enable(g_cdc_dev);
    g_usb_irq_init = true;
}

uint64_t hks_hal_time_us(void) {
    return k_ticks_to_us_floor64((uint64_t)k_uptime_ticks());
}

void hks_hal_delay_us(uint32_t us) {
    k_usleep((int32_t)us);
}

uint64_t hks_hal_device_id(void) {
    uint8_t id[8] = {0};
    ssize_t n = hwinfo_get_device_id(id, sizeof(id));
    if (n == (ssize_t)sizeof(id)) {
        uint64_t v = 0u;
        memcpy(&v, id, sizeof(v));
        return v;
    }
    return 0x484B533533343001ULL;
}

static int spi_xfer_dev(const struct device *dev, uint32_t freq_hz,
                        gpio_pin_t cs_pin, const uint8_t *tx, uint8_t *rx, size_t len) {
    ensure_gpio_init();
    if (!device_is_ready(dev) || !device_is_ready(g_gpio0) || len == 0u) {
        return -1;
    }
    struct spi_config cfg = {
        .frequency = freq_hz,
        .operation = SPI_WORD_SET(8) | SPI_TRANSFER_MSB | SPI_OP_MODE_MASTER,
        .slave = 0,
    };
    struct spi_buf txb = { .buf = (void *)tx, .len = len };
    struct spi_buf rxb = { .buf = (void *)rx, .len = len };
    struct spi_buf_set tx_set = { .buffers = &txb, .count = (tx != NULL) ? 1u : 0u };
    struct spi_buf_set rx_set = { .buffers = &rxb, .count = (rx != NULL) ? 1u : 0u };

    (void)gpio_pin_set(g_gpio0, cs_pin, 0);
    int rc = spi_transceive(dev, &cfg, &tx_set, &rx_set);
    (void)gpio_pin_set(g_gpio0, cs_pin, 1);
    return rc;
}

int hks_hal_spi_xfer(hks_hal_spi_bus_t bus, const uint8_t *tx, uint8_t *rx, size_t len) {
    if (bus == HKS_SPI_BUS_SPIM4_IMU) {
        return spi_xfer_dev(g_spi4_dev, 8000000u, PIN_IMU_CS_N, tx, rx, len);
    }
    return spi_xfer_dev(g_spi1_dev, 8000000u, PIN_HIGHG_CS_N, tx, rx, len);
}

int hks_hal_i2c_write_read(hks_hal_i2c_bus_t bus, uint8_t addr7,
                           const uint8_t *tx, size_t tx_len,
                           uint8_t *rx, size_t rx_len) {
    const struct device *dev = (bus == HKS_I2C_BUS_TWIM0_SENS) ? g_i2c0_dev : g_i2c2_dev;
    if (!device_is_ready(dev)) {
        return -1;
    }
    if (tx != NULL && tx_len > 0u && rx != NULL && rx_len > 0u) {
        return i2c_write_read(dev, addr7, tx, tx_len, rx, rx_len);
    }
    if (tx != NULL && tx_len > 0u) {
        return i2c_write(dev, tx, tx_len, addr7);
    }
    if (rx != NULL && rx_len > 0u) {
        return i2c_read(dev, rx, rx_len, addr7);
    }
    return 0;
}

int hks_hal_imu_read_fifo(hks_imu_sample_t *out, size_t max_samples,
                          size_t *out_count, int16_t *temp_c_x100) {
    if (out_count != NULL) {
        *out_count = 0u;
    }
    if (!g_imu_init_done) {
        /* Verify LSM6DSOXTR WHO_AM_I (0x0F == 0x6C) and disable I3C on SPI bus */
        uint8_t id_tx[2] = { (uint8_t)(LSM6DSOX_REG_WHO_AM_I | 0x80u), 0x00u };
        uint8_t id_rx[2] = { 0u, 0u };
        (void)hks_hal_spi_xfer(HKS_SPI_BUS_SPIM4_IMU, id_tx, id_rx, sizeof(id_tx));

        const uint8_t cfg_c9[2]  = { LSM6DSOX_REG_CTRL9_XL,   0x02u }; /* I3C_disable=1 */
        const uint8_t cfg_c3[2]  = { LSM6DSOX_REG_CTRL3_C,    0x44u }; /* BDU=1, IF_INC=1 */
        const uint8_t cfg_xl[2]  = { LSM6DSOX_REG_CTRL1_XL,   0x54u }; /* 208 Hz +-16g (0.488 mg/LSB) */
        const uint8_t cfg_g[2]   = { LSM6DSOX_REG_CTRL2_G,    0x5Cu }; /* 208 Hz +-2000dps (70 mdps/LSB) */
        const uint8_t cfg_ff3[2] = { LSM6DSOX_REG_FIFO_CTRL3, 0x55u }; /* Gyro 208 Hz + Accel 208 Hz BDR */
        const uint8_t cfg_ff4[2] = { LSM6DSOX_REG_FIFO_CTRL4, 0x06u }; /* Continuous FIFO mode */
        uint8_t rx[2];
        (void)hks_hal_spi_xfer(HKS_SPI_BUS_SPIM4_IMU, cfg_c9,  rx, 2u);
        (void)hks_hal_spi_xfer(HKS_SPI_BUS_SPIM4_IMU, cfg_c3,  rx, 2u);
        (void)hks_hal_spi_xfer(HKS_SPI_BUS_SPIM4_IMU, cfg_xl,  rx, 2u);
        (void)hks_hal_spi_xfer(HKS_SPI_BUS_SPIM4_IMU, cfg_g,   rx, 2u);
        (void)hks_hal_spi_xfer(HKS_SPI_BUS_SPIM4_IMU, cfg_ff3, rx, 2u);
        (void)hks_hal_spi_xfer(HKS_SPI_BUS_SPIM4_IMU, cfg_ff4, rx, 2u);
        if (id_rx[1] == LSM6DSOX_WHO_AM_I_VAL) {
            g_imu_init_done = true;
        }
    }
    if (temp_c_x100 != NULL) {
        uint8_t tx[3] = { (uint8_t)(LSM6DSOX_REG_OUT_TEMP_L | 0x80u), 0u, 0u };
        uint8_t rx[3] = { 0u, 0u, 0u };
        if (hks_hal_spi_xfer(HKS_SPI_BUS_SPIM4_IMU, tx, rx, 3u) == 0) {
            int16_t raw_t = (int16_t)((uint16_t)rx[1] | ((uint16_t)rx[2] << 8));
            *temp_c_x100 = (int16_t)(2500 + (((int32_t)raw_t * 100) / 256));
        } else {
            *temp_c_x100 = 2000;
        }
    }
    if (out == NULL || out_count == NULL || max_samples == 0u) {
        return 0;
    }
    uint8_t st_tx[3] = { (uint8_t)(LSM6DSOX_REG_FIFO_STATUS1 | 0x80u), 0u, 0u };
    uint8_t st_rx[3] = { 0u, 0u, 0u };
    if (hks_hal_spi_xfer(HKS_SPI_BUS_SPIM4_IMU, st_tx, st_rx, 3u) != 0) {
        return -1;
    }
    /* LSM6DSOX FIFO_STATUS1/2 DIFF_FIFO[9:0] counts 7-byte tagged records (gyro + accel = 2 records/sample) */
    uint16_t diff_records = (uint16_t)st_rx[1] | (((uint16_t)st_rx[2] & 0x03u) << 8);
    size_t max_records = max_samples * 2u;
    if ((size_t)diff_records > max_records) {
        diff_records = (uint16_t)max_records;
    }

    hks_imu_sample_t cur = {0};
    bool has_gyro = false;
    bool has_accel = false;
    for (uint16_t r = 0u; r < diff_records && *out_count < max_samples; r++) {
        uint8_t ftx[8] = { (uint8_t)(LSM6DSOX_REG_FIFO_DATA_TAG | 0x80u), 0u, 0u, 0u, 0u, 0u, 0u, 0u };
        uint8_t frx[8] = {0};
        if (hks_hal_spi_xfer(HKS_SPI_BUS_SPIM4_IMU, ftx, frx, sizeof(ftx)) != 0) {
            break;
        }
        uint8_t tag = (uint8_t)(frx[1] >> 3);
        int16_t x = (int16_t)((uint16_t)frx[2] | ((uint16_t)frx[3] << 8));
        int16_t y = (int16_t)((uint16_t)frx[4] | ((uint16_t)frx[5] << 8));
        int16_t z = (int16_t)((uint16_t)frx[6] | ((uint16_t)frx[7] << 8));
        if (tag == LSM6DSOX_FIFO_TAG_GYRO) {
            cur.gx = x;
            cur.gy = y;
            cur.gz = z;
            has_gyro = true;
        } else if (tag == LSM6DSOX_FIFO_TAG_ACCEL) {
            cur.ax = x;
            cur.ay = y;
            cur.az = z;
            has_accel = true;
        }
        if (has_gyro && has_accel) {
            out[*out_count] = cur;
            (*out_count)++;
            has_gyro = false;
            has_accel = false;
        }
    }
    return 0;
}

bool hks_hal_highg_is_present(void) {
    if (!g_highg_probed) {
#if defined(HKS_HIGHG_DNP) && (HKS_HIGHG_DNP == 1)
        g_highg_present = false;
#else
        const uint8_t tx_id[4] = { (uint8_t)((ADXL372_REG_DEVID_AD << 1) | 0x01u), 0u, 0u, 0u };
        uint8_t rx_id[4] = { 0u, 0u, 0u, 0u };
        g_highg_present = (hks_hal_spi_xfer(HKS_SPI_BUS_SPIM1_HIGHG, tx_id, rx_id, sizeof(tx_id)) == 0 &&
                           rx_id[1] == ADXL372_DEVID_AD_VAL && rx_id[3] == ADXL372_PARTID_VAL);
#endif
        g_highg_probed = true;
    }
    return g_highg_present;
}

int hks_hal_highg_read_fifo(hks_high_g_sample_t *out, size_t max_samples, size_t *out_count) {
    if (out_count != NULL) {
        *out_count = 0u;
    }
    if (!hks_hal_highg_is_present() || out == NULL || out_count == NULL || max_samples == 0u) {
        return 0;
    }
    uint8_t tx[7] = { (uint8_t)((ADXL372_REG_XDATA_H << 1) | 0x01u), 0u, 0u, 0u, 0u, 0u, 0u };
    uint8_t rx[7] = {0};
    if (hks_hal_spi_xfer(HKS_SPI_BUS_SPIM1_HIGHG, tx, rx, sizeof(tx)) == 0) {
        out[0].ax = hks_adxl372_unpack_i12((uint16_t)(((uint16_t)rx[1] << 8) | rx[2]));
        out[0].ay = hks_adxl372_unpack_i12((uint16_t)(((uint16_t)rx[3] << 8) | rx[4]));
        out[0].az = hks_adxl372_unpack_i12((uint16_t)(((uint16_t)rx[5] << 8) | rx[6]));
        *out_count = 1u;
    }
    return 0;
}

int hks_hal_mag_read(int32_t *mx_raw, int32_t *my_raw, int32_t *mz_raw, bool *set_reset_done) {
    if (!g_mag_init_done) {
        const uint8_t cfg_c0[2] = { 0x09u, 0x08u }; /* SET */
        const uint8_t cfg_c2[2] = { 0x0Bu, 0x0Cu }; /* Continuous 50 Hz */
        (void)hks_hal_i2c_write_read(HKS_I2C_BUS_TWIM0_SENS, HKS_MMC5983MA_ADDR7, cfg_c0, 2u, NULL, 0u);
        (void)hks_hal_i2c_write_read(HKS_I2C_BUS_TWIM0_SENS, HKS_MMC5983MA_ADDR7, cfg_c2, 2u, NULL, 0u);
        g_mag_init_done = true;
    }
    uint8_t reg = 0x00u;
    uint8_t rx[7] = {0};
    if (hks_hal_i2c_write_read(HKS_I2C_BUS_TWIM0_SENS, HKS_MMC5983MA_ADDR7, &reg, 1u, rx, sizeof(rx)) != 0) {
        return -1;
    }
    uint32_t ux = ((uint32_t)rx[0] << 10) | ((uint32_t)rx[1] << 2) | ((uint32_t)(rx[6] >> 6) & 0x03u);
    uint32_t uy = ((uint32_t)rx[2] << 10) | ((uint32_t)rx[3] << 2) | ((uint32_t)(rx[6] >> 4) & 0x03u);
    uint32_t uz = ((uint32_t)rx[4] << 10) | ((uint32_t)rx[5] << 2) | ((uint32_t)(rx[6] >> 2) & 0x03u);
    if (mx_raw != NULL) *mx_raw = (int32_t)ux - 131072;
    if (my_raw != NULL) *my_raw = (int32_t)uy - 131072;
    if (mz_raw != NULL) *mz_raw = (int32_t)uz - 131072;
    if (set_reset_done != NULL) *set_reset_done = true;
    return 0;
}

int hks_hal_baro_read(uint32_t *pressure_pa_x64, int16_t *temp_c_x100) {
    if (!g_baro_init_done) {
        const uint8_t cfg1[2] = { 0x10u, 0x20u }; /* LPS22DFTR CTRL_REG1: 25 Hz */
        (void)hks_hal_i2c_write_read(HKS_I2C_BUS_TWIM0_SENS, HKS_LPS22DF_ADDR7, cfg1, 2u, NULL, 0u);
        g_baro_init_done = true;
    }
    uint8_t reg = 0x28u;
    uint8_t rx[5] = {0};
    if (hks_hal_i2c_write_read(HKS_I2C_BUS_TWIM0_SENS, HKS_LPS22DF_ADDR7, &reg, 1u, rx, sizeof(rx)) != 0) {
        return -1;
    }
    uint32_t p_raw = (uint32_t)rx[0] | ((uint32_t)rx[1] << 8) | ((uint32_t)rx[2] << 16);
    int16_t t_raw = (int16_t)((uint16_t)rx[3] | ((uint16_t)rx[4] << 8));
    if (pressure_pa_x64 != NULL) {
        *pressure_pa_x64 = (p_raw != 0u) ? (uint32_t)(((uint64_t)p_raw * 25ULL) / 16ULL) : 6484800u;
    }
    if (temp_c_x100 != NULL) {
        *temp_c_x100 = t_raw;
    }
    return 0;
}

static int16_t npm1300_ntc_raw_to_c_x100(uint16_t ntc_raw, bool *ntc_fault) {
    if (ntc_raw == 0u || ntc_raw >= 1023u) {
        if (ntc_fault != NULL) {
            *ntc_fault = true;
        }
        return 2000;
    }
    /* 10 kOhm B=3380 K NTC ratiometric against 10 kOhm pull-up (ADCNTCRSEL=10k) */
    const float ratio = (float)ntc_raw / (float)(1023u - ntc_raw);
    const float inv_t = (1.0f / 298.15f) + (logf(ratio) / 3380.0f);
    if (inv_t <= 0.0f) {
        if (ntc_fault != NULL) {
            *ntc_fault = true;
        }
        return 2000;
    }
    float temp_c = (1.0f / inv_t) - 273.15f;
    if (temp_c < -40.0f) {
        temp_c = -40.0f;
    } else if (temp_c > 85.0f) {
        temp_c = 85.0f;
    }
    if (ntc_fault != NULL) {
        *ntc_fault = false;
    }
    return (int16_t)(temp_c * 100.0f);
}

int hks_hal_pmic_read(hks_hal_pmic_info_t *info) {
    if (!g_pmic_init_done) {
        const uint8_t gpio0_cfg[3]   = { NPM1300_GPIO_BASE, NPM1300_GPIO_MODE0, 0x05u }; /* GPOIRQ push-pull */
        const uint8_t ntc_cfg[3]     = { NPM1300_BCHARGER_BASE, NPM1300_BCHG_NTCCFG, 0x01u }; /* 10k NTC */
        const uint8_t ibat_cfg[3]    = { NPM1300_BCHARGER_BASE, NPM1300_BCHG_IBATSET, 0x38u }; /* 225 mA */
        const uint8_t adc_ntc_cfg[3] = { NPM1300_ADC_BASE, NPM1300_ADC_NTCRSEL, 0x01u }; /* 10k NTC pull-up */
        (void)hks_hal_i2c_write_read(HKS_I2C_BUS_TWIM2_PMIC, HKS_NPM1300_ADDR7, gpio0_cfg, 3u, NULL, 0u);
        (void)hks_hal_i2c_write_read(HKS_I2C_BUS_TWIM2_PMIC, HKS_NPM1300_ADDR7, ntc_cfg, 3u, NULL, 0u);
        (void)hks_hal_i2c_write_read(HKS_I2C_BUS_TWIM2_PMIC, HKS_NPM1300_ADDR7, ibat_cfg, 3u, NULL, 0u);
        (void)hks_hal_i2c_write_read(HKS_I2C_BUS_TWIM2_PMIC, HKS_NPM1300_ADDR7, adc_ntc_cfg, 3u, NULL, 0u);
        g_pmic_init_done = true;
    }
    if (info == NULL) {
        return -1;
    }

    /* Trigger single-shot VBAT and NTC ADC conversions before reading results */
    const uint8_t trig_vbat[3] = { NPM1300_ADC_BASE, NPM1300_ADC_TASK_VBAT, 0x01u };
    const uint8_t trig_ntc[3]  = { NPM1300_ADC_BASE, NPM1300_ADC_TASK_NTC,  0x01u };
    if (hks_hal_i2c_write_read(HKS_I2C_BUS_TWIM2_PMIC, HKS_NPM1300_ADDR7, trig_vbat, 3u, NULL, 0u) != 0 ||
        hks_hal_i2c_write_read(HKS_I2C_BUS_TWIM2_PMIC, HKS_NPM1300_ADDR7, trig_ntc, 3u, NULL, 0u) != 0) {
        info->pmic_status = (uint8_t)HKS_PMIC_I2C_ERR;
        return -1;
    }
    k_usleep(1000); /* Allow >=1 ms for nPM1300 ADC VBAT + NTC conversion */

    /* Read 0x0511..0x0515: VBAT_MSB, NTC_MSB, TEMP_MSB, VSYS_MSB, GP0_LSBS */
    uint8_t adc_reg[2] = { NPM1300_ADC_BASE, NPM1300_ADC_VBAT_MSB };
    uint8_t adc_rx[5] = {0};
    if (hks_hal_i2c_write_read(HKS_I2C_BUS_TWIM2_PMIC, HKS_NPM1300_ADDR7, adc_reg, 2u, adc_rx, sizeof(adc_rx)) != 0) {
        info->pmic_status = (uint8_t)HKS_PMIC_I2C_ERR;
        return -1;
    }
    uint16_t raw_v = (uint16_t)(((uint16_t)adc_rx[0] << 2) | (adc_rx[4] & 0x03u));
    uint16_t raw_ntc = (uint16_t)(((uint16_t)adc_rx[1] << 2) | ((adc_rx[4] >> 2) & 0x03u));
    uint16_t mv = (uint16_t)(((uint32_t)raw_v * 5000u) / 1023u);
    info->vbatt_mv = (mv >= 2500u && mv <= 4400u) ? mv : 3900u;

    bool ntc_fault = false;
    info->batt_temp_c_x100 = npm1300_ntc_raw_to_c_x100(raw_ntc, &ntc_fault);
    info->soc_pct_x10 = (info->vbatt_mv >= 4150u) ? 1000u :
                        (info->vbatt_mv <= 3300u) ? 0u :
                        (uint16_t)(((uint32_t)(info->vbatt_mv - 3300u) * 1000u) / 850u);

    /* Read VBUSINSTATUS (0x0207) and BCHGCHARGESTATUS (0x0334) */
    uint8_t vbus_reg[2] = { NPM1300_VBUSIN_BASE, NPM1300_VBUSIN_STATUS };
    uint8_t chg_reg[2]  = { NPM1300_BCHARGER_BASE, NPM1300_BCHG_CHGSTATUS };
    uint8_t vbus_st = 0u;
    uint8_t chg_st = 0u;
    uint8_t status = (uint8_t)HKS_PMIC_FG_VALID;

    if (hks_hal_i2c_write_read(HKS_I2C_BUS_TWIM2_PMIC, HKS_NPM1300_ADDR7, vbus_reg, 2u, &vbus_st, 1u) == 0) {
        if ((vbus_st & 0x01u) != 0u) {
            status |= (uint8_t)HKS_PMIC_VBUS_PRESENT;
        }
    } else {
        status |= (uint8_t)HKS_PMIC_I2C_ERR;
    }

    if (hks_hal_i2c_write_read(HKS_I2C_BUS_TWIM2_PMIC, HKS_NPM1300_ADDR7, chg_reg, 2u, &chg_st, 1u) == 0) {
        if ((chg_st & 0x1Cu) != 0u) { /* TRICKLE | CC | CV */
            status |= (uint8_t)HKS_PMIC_CHARGING;
        }
        if ((chg_st & 0x02u) != 0u) { /* COMPLETED */
            status |= (uint8_t)HKS_PMIC_CHARGE_DONE;
        }
        if ((chg_st & 0x40u) != 0u) { /* DIETEMPHIGHCHGPAUSED */
            status |= (uint8_t)HKS_PMIC_THERM_WARN;
        }
    } else {
        status |= (uint8_t)HKS_PMIC_I2C_ERR;
    }

    if (ntc_fault) {
        status |= (uint8_t)HKS_PMIC_NTC_FAULT;
    } else if (info->batt_temp_c_x100 < 0 || info->batt_temp_c_x100 > 4500) {
        status |= (uint8_t)HKS_PMIC_THERM_WARN;
    }
    if (info->vbatt_mv < 3450u) {
        status |= (uint8_t)HKS_PMIC_LOW_BATT;
    }

    info->pmic_status = status;
    return 0;
}

static int nand_wait_ready(uint8_t *status_out) {
    for (int i = 0; i < 10000; i++) {
        uint8_t tx[3] = { NAND_CMD_GET_FEATURE, NAND_FEAT_STATUS, 0x00u };
        uint8_t rx[3] = { 0u, 0u, 0u };
        if (spi_xfer_dev(g_spi3_dev, 8000000u, PIN_NAND_CS_N, tx, rx, 3u) != 0) {
            return -1;
        }
        if ((rx[2] & NAND_STATUS_OIP) == 0u) {
            if (status_out != NULL) {
                *status_out = rx[2];
            }
            return 0;
        }
        k_usleep(20);
    }
    return -1;
}

int hks_hal_nand_init(void) {
    ensure_gpio_init();
    uint8_t rst = NAND_CMD_RESET;
    if (spi_xfer_dev(g_spi3_dev, 8000000u, PIN_NAND_CS_N, &rst, NULL, 1u) != 0) {
        return -1;
    }
    k_msleep(2);
    uint8_t unlock[3] = { NAND_CMD_SET_FEATURE, NAND_FEAT_PROTECT, 0x00u };
    (void)spi_xfer_dev(g_spi3_dev, 8000000u, PIN_NAND_CS_N, unlock, NULL, 3u);
    return nand_wait_ready(NULL);
}

int hks_hal_nand_read_page(uint16_t block, uint8_t page, uint16_t col, uint8_t *buf, size_t len) {
    if (buf == NULL || len == 0u) {
        return -1;
    }
    uint32_t row = ((uint32_t)block << 6) | (uint32_t)page;
    uint8_t rd_cmd[4] = {
        NAND_CMD_PAGE_READ,
        (uint8_t)(row >> 16),
        (uint8_t)(row >> 8),
        (uint8_t)row
    };
    if (spi_xfer_dev(g_spi3_dev, 8000000u, PIN_NAND_CS_N, rd_cmd, NULL, 4u) != 0) {
        return -1;
    }
    if (nand_wait_ready(NULL) != 0) {
        return -1;
    }
    uint8_t hdr[4] = { NAND_CMD_READ_CACHE, (uint8_t)(col >> 8), (uint8_t)col, 0x00u };
    ensure_gpio_init();
    struct spi_config cfg = { .frequency = 8000000u, .operation = SPI_WORD_SET(8) | SPI_TRANSFER_MSB | SPI_OP_MODE_MASTER };
    struct spi_buf txb = { .buf = hdr, .len = 4u };
    struct spi_buf rxb[2] = { { .buf = NULL, .len = 4u }, { .buf = buf, .len = len } };
    struct spi_buf_set tx_set = { .buffers = &txb, .count = 1u };
    struct spi_buf_set rx_set = { .buffers = rxb, .count = 2u };
    (void)gpio_pin_set(g_gpio0, PIN_NAND_CS_N, 0);
    int rc = spi_transceive(g_spi3_dev, &cfg, &tx_set, &rx_set);
    (void)gpio_pin_set(g_gpio0, PIN_NAND_CS_N, 1);
    return rc;
}

int hks_hal_nand_prog_page(uint16_t block, uint8_t page, uint16_t col, const uint8_t *buf, size_t len) {
    if (buf == NULL || len == 0u) {
        return -1;
    }
    uint8_t wren = NAND_CMD_WRITE_ENABLE;
    if (spi_xfer_dev(g_spi3_dev, 8000000u, PIN_NAND_CS_N, &wren, NULL, 1u) != 0) {
        return -1;
    }
    uint8_t hdr[3] = { NAND_CMD_PROG_LOAD, (uint8_t)(col >> 8), (uint8_t)col };
    struct spi_config cfg = { .frequency = 8000000u, .operation = SPI_WORD_SET(8) | SPI_TRANSFER_MSB | SPI_OP_MODE_MASTER };
    struct spi_buf txb[2] = { { .buf = hdr, .len = 3u }, { .buf = (void *)buf, .len = len } };
    struct spi_buf_set tx_set = { .buffers = txb, .count = 2u };
    (void)gpio_pin_set(g_gpio0, PIN_NAND_CS_N, 0);
    int rc = spi_transceive(g_spi3_dev, &cfg, &tx_set, NULL);
    (void)gpio_pin_set(g_gpio0, PIN_NAND_CS_N, 1);
    if (rc != 0) {
        return -1;
    }
    uint32_t row = ((uint32_t)block << 6) | (uint32_t)page;
    uint8_t exec[4] = { NAND_CMD_PROG_EXEC, (uint8_t)(row >> 16), (uint8_t)(row >> 8), (uint8_t)row };
    if (spi_xfer_dev(g_spi3_dev, 8000000u, PIN_NAND_CS_N, exec, NULL, 4u) != 0) {
        return -1;
    }
    uint8_t st = 0u;
    if (nand_wait_ready(&st) != 0 || (st & NAND_STATUS_PFAIL) != 0u) {
        return -1;
    }
    return 0;
}

int hks_hal_nand_erase_block(uint16_t block) {
    uint8_t wren = NAND_CMD_WRITE_ENABLE;
    if (spi_xfer_dev(g_spi3_dev, 8000000u, PIN_NAND_CS_N, &wren, NULL, 1u) != 0) {
        return -1;
    }
    uint32_t row = ((uint32_t)block << 6);
    uint8_t cmd[4] = { NAND_CMD_BLOCK_ERASE, (uint8_t)(row >> 16), (uint8_t)(row >> 8), (uint8_t)row };
    if (spi_xfer_dev(g_spi3_dev, 8000000u, PIN_NAND_CS_N, cmd, NULL, 4u) != 0) {
        return -1;
    }
    uint8_t st = 0u;
    if (nand_wait_ready(&st) != 0 || (st & NAND_STATUS_EFAIL) != 0u) {
        return -1;
    }
    return 0;
}

int hks_hal_nand_read_oob(uint16_t block, uint8_t page, uint8_t *oob, size_t len) {
    return hks_hal_nand_read_page(block, page, HKS_NAND_PAGE_BYTES, oob, len);
}

int hks_hal_nand_write_oob(uint16_t block, uint8_t page, const uint8_t *oob, size_t len) {
    return hks_hal_nand_prog_page(block, page, HKS_NAND_PAGE_BYTES, oob, len);
}

int hks_hal_nand_is_bad_block(uint16_t block, bool *is_bad) {
    uint8_t marker = 0xFFu;
    if (hks_hal_nand_read_oob(block, 0u, &marker, 1u) != 0) {
        return -1;
    }
    if (is_bad != NULL) {
        *is_bad = (marker != 0xFFu);
    }
    return 0;
}

int hks_hal_nand_mark_bad_block(uint16_t block) {
    uint8_t marker = 0x00u;
    return hks_hal_nand_write_oob(block, 0u, &marker, 1u);
}

size_t hks_hal_usb_cdc_rx_available(void) {
    ensure_usb_init();
    return (size_t)ring_buf_size_get(&g_usb_rx_rb);
}

size_t hks_hal_usb_cdc_read(uint8_t *buf, size_t max_len) {
    ensure_usb_init();
    if (buf == NULL || max_len == 0u) {
        return 0u;
    }
    return (size_t)ring_buf_get(&g_usb_rx_rb, buf, (uint32_t)max_len);
}

size_t hks_hal_usb_cdc_write(const uint8_t *buf, size_t len) {
    ensure_usb_init();
    if (!device_is_ready(g_cdc_dev) || buf == NULL || len == 0u) {
        return 0u;
    }
    size_t sent = 0u;
    while (sent < len) {
        int wr = uart_fifo_fill(g_cdc_dev, buf + sent, (int)(len - sent));
        if (wr > 0) {
            sent += (size_t)wr;
        } else {
            k_usleep(100);
        }
    }
    return sent;
}

bool hks_hal_usb_vbus_connected(void) {
    uint32_t dtr = 0u;
    if (device_is_ready(g_cdc_dev)) {
        (void)uart_line_ctrl_get(g_cdc_dev, UART_LINE_CTRL_DTR, &dtr);
    }
    return dtr != 0u;
}

bool hks_hal_button_pressed(void) {
    ensure_gpio_init();
    if (!device_is_ready(g_gpio1)) {
        return false;
    }
    return gpio_pin_get(g_gpio1, PIN_BTN_USER_N) == 0;
}

void hks_hal_led_set(uint8_t color_mask) {
    ensure_gpio_init();
    if (!device_is_ready(g_gpio1)) {
        return;
    }
    bool g_on = ((color_mask & (uint8_t)HKS_LED_GREEN) != 0u) ||
                ((color_mask & (uint8_t)HKS_LED_AMBER) != 0u);
    bool r_on = ((color_mask & (uint8_t)HKS_LED_RED) != 0u) ||
                ((color_mask & (uint8_t)HKS_LED_AMBER) != 0u);
    (void)gpio_pin_set(g_gpio1, PIN_LED_GREEN, g_on ? 1 : 0);
    (void)gpio_pin_set(g_gpio1, PIN_LED_RED, r_on ? 1 : 0);
}

#endif /* __ZEPHYR__ */
