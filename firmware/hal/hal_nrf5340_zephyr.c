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
 * nRF5340-QKAA Zephyr RTOS Target HAL Driver (Rev 1.0 Production Hardware)
 * Aligned with hardware/ee/pinmux_and_buses.json & INTERFACE_CONTRACT.json
 *   - U2: NPM1300-CAAA-R7 (TWIM2 @ 0x6B, PMIC_INT P1.05 active-HIGH no-pull)
 *   - U3: LSM6DSOXTR      (SPIM4 @ 8 MHz, 208 Hz +/-16g & +/-2000 dps)
 *   - U4: ADXL372         (Removed / DNP on Rev 1.0, HKS_HIGHG_DNP=1)
 *   - U5: MMC5603NJ       (TWIM0 @ 0x30, direct 1.8V, 50 Hz 20-bit +/-30 G, polled)
 *   - U6: LPS22HHTR       (TWIM0 @ 0x5D, 25 Hz BDU=1)
 *   - U7: W25N01GWZEIG    (SPIM3 @ 8 MHz 1-bit SPI NAND, ECC-E=1 | BUF=1)
 * ========================================================================= */

/* U3: LSM6DSOXTR Primary 6-DOF IMU (SPIM4 @ 8 MHz, max 10 MHz) */
#define LSM6DSOX_REG_FIFO_CTRL3    0x09u
#define LSM6DSOX_REG_FIFO_CTRL4    0x0Au
#define LSM6DSOX_REG_WHO_AM_I      0x0Fu
#define LSM6DSOX_WHO_AM_I_VAL      0x6Cu
#define LSM6DSOX_REG_CTRL1_XL      0x10u
#define LSM6DSOX_REG_CTRL2_G       0x11u
#define LSM6DSOX_REG_CTRL3_C       0x12u
#define LSM6DSOX_REG_CTRL4_C       0x13u /* bit2 = I2C_disable (required w/ CTRL9_XL I3C_disable) */
#define LSM6DSOX_REG_CTRL9_XL      0x18u
#define LSM6DSOX_REG_OUT_TEMP_L    0x20u
#define LSM6DSOX_REG_FIFO_STATUS1  0x3Au
#define LSM6DSOX_REG_FIFO_DATA_TAG 0x78u
#define LSM6DSOX_FIFO_TAG_GYRO     0x01u
#define LSM6DSOX_FIFO_TAG_ACCEL    0x02u

/* U4: Optional/DNP ADXL372 High-G Accelerometer (removed on Rev 1.0 PCB) */
#ifndef HKS_HIGHG_DNP
#define HKS_HIGHG_DNP              1
#endif
#define ADXL372_REG_DEVID_AD       0x00u
#define ADXL372_DEVID_AD_VAL       0xADu
#define ADXL372_REG_PARTID         0x02u
#define ADXL372_PARTID_VAL         0xFAu
#define ADXL372_REG_XDATA_H        0x08u

/* U5: MMC5603NJ 3-Axis Magnetometer (TWIM0 @ 0x30, U5_MMC5603NJ.pdf pp. 6-13) */
#define HKS_MMC5603NJ_ADDR7        0x30u
#define MMC5603_REG_XOUT0          0x00u /* 9-byte burst 0x00..0x08 (20-bit X/Y/Z) */
#define MMC5603_REG_STATUS1        0x18u
#define MMC5603_STATUS1_MEAS_M_DONE 0x40u /* bit6: Meas_m_done (U5_MMC5603NJ.pdf p. 8) */
#define MMC5603_REG_ODR            0x1Au
#define MMC5603_REG_INT_CTRL0      0x1Bu
#define MMC5603_REG_INT_CTRL1      0x1Cu
#define MMC5603_REG_INT_CTRL2      0x1Du
#define MMC5603_REG_PRODUCT_ID     0x39u
#define MMC5603_PRODUCT_ID_VAL     0x10u
#define MMC5603_ODR_50HZ           0x32u /* 50 Hz continuous ODR */
#define MMC5603_CTRL0_CMM_AUTOSR   0xA0u /* Cmm_freq_en (bit7) | Auto_SR_en (bit5) */
#define MMC5603_CTRL1_BW10         0x02u /* BW=10 (2.0 ms, ~0.65 mA @ 50 Hz, 3.0 mG RMS; U5 pp. 5, 15) */
#define MMC5603_CTRL2_CMM_PRDSET   0x18u /* Cmm_en (bit4) | En_prd_set (bit3), Prd_set=000 */

/* U6: LPS22HHTR Barometer (TWIM0 @ 0x5D, U6_LPS22HHTR.pdf pp. 42-46) */
#define HKS_LPS22HH_ADDR7          0x5Du
#define LPS22HH_REG_IF_CTRL        0x0Eu /* bit1 = I3C_DISABLE (U6_LPS22HHTR.pdf p. 42) */
#define LPS22HH_IF_CTRL_I3C_DIS    0x02u
#define LPS22HH_REG_WHO_AM_I       0x0Fu
#define LPS22HH_WHO_AM_I_VAL       0xB3u
#define LPS22HH_REG_CTRL_REG1      0x10u
#define LPS22HH_REG_CTRL_REG2      0x11u
#define LPS22HH_REG_PRESS_OUT_XL   0x28u /* 0x28..0x2C: 24-bit pressure + 16-bit temp */
#define LPS22HH_CTRL1_POWERDOWN    0x00u /* Power-down required before setting LOW_NOISE_EN (p. 46) */
#define LPS22HH_CTRL2_IFINC_LN     0x12u /* IF_ADD_INC=1 (bit4) | LOW_NOISE_EN=1 (bit1) */
#define LPS22HH_CTRL1_25HZ_LPF_BDU 0x3Eu /* ODR=011 (25 Hz) | EN_LPFP=1 | LPFP_CFG=1 (ODR/20) | BDU=1 -> 0.65 Pa RMS */

/* U2: NPM1300-CAAA-R7 PMIC (TWIM2 @ 0x6B, U2_nPM1300-QEAA.pdf) */
#define HKS_NPM1300_ADDR7          0x6Bu
#define NPM1300_VBUSIN_BASE        0x02u
#define NPM1300_VBUSIN_TASK_ILIM   0x00u /* TASKUPDATEILIMSW (0x0200): 0x01 = latch VBUSINILIM0 */
#define NPM1300_VBUSIN_ILIM0       0x01u /* VBUSINILIM0 (0x0201): 1=100mA, 2=200mA..5=500mA..15=1500mA */
#define NPM1300_VBUSIN_STATUS      0x07u /* VBUSINSTATUS (0x0207): bit0 = VBUSINPRESENT */
#define NPM1300_BCHARGER_BASE      0x03u
#define NPM1300_BCHG_ENABLESET     0x04u /* BCHGENABLESET (0x0304): bit0 = ENABLECHARGING */
#define NPM1300_BCHG_ENABLECLR     0x05u /* BCHGENABLECLR (0x0305): bit0 = DISABLECHG */
#define NPM1300_BCHG_ISETMSB       0x08u /* BCHGISETMSB (0x0308): floor(ICHG/4) */
#define NPM1300_BCHG_ISETLSB       0x09u /* BCHGISETLSB (0x0309): (ICHG/2)&1 (2 mA step) */
#define NPM1300_BCHG_VTERM         0x0Cu /* BCHGVTERM (0x030C): 0x08 = 4.20 V */
#define NPM1300_BCHG_VTERMR        0x0Du /* BCHGVTERMR (0x030D): 0x06 = 4.10 V */
#define NPM1300_BCHG_NTCSTATUS     0x32u /* NTCSTATUS (0x0332): bit0=NTCCOLD, bit3=NTCHOT (p. 44) */
#define NPM1300_BCHG_CHGSTATUS     0x34u /* BCHGCHARGESTATUS (0x0334): bit0 = BATTERYDETECTED */
#define NPM1300_BCHG_CONFIG        0x3Cu /* BCHGCONFIG (0x033C): bit0 = DISABLECHARGEWARM */
#define NPM1300_BUCK_BASE          0x04u
#define NPM1300_BUCK2_ENASET       0x02u /* BUCK2ENASET (0x0402): 0x01 = enable BUCK2 (3.0 V LEDs) */
#define NPM1300_BUCK2_ENACLR       0x03u /* BUCK2ENACLR (0x0403): 0x01 = disable BUCK2 */
#define NPM1300_ADC_BASE           0x05u
#define NPM1300_ADC_TASK_VBAT      0x00u /* TASKVBATMEASURE (0x0500) */
#define NPM1300_ADC_TASK_NTC       0x01u /* TASKNTCMEASURE (0x0501) */
#define NPM1300_ADC_NTCRSEL        0x0Au /* ADCNTCRSEL (0x050A): 0x01 = 10 kOhm NTC */
#define NPM1300_ADC_TASK_AUTOTIM   0x0Cu /* TASKAUTOTIMUPDATE (0x050C): enable auto NTC/die temp (p. 98, 105) */
#define NPM1300_ADC_VBAT_MSB       0x11u /* ADCVBATRESULTMSB (0x0511..0x0515) */
#define NPM1300_GPIO_BASE          0x06u
#define NPM1300_GPIO_MODE0         0x00u /* GPIOMODE[0] (0x0600): 0x05 = GPOIRQ active-HIGH PP */
#define NPM1300_GPIO_PDEN0         0x0Fu /* GPIOPDEN[0] (0x060F): 0x00 = pull-down disabled */
#define NPM1300_SHIP_BASE          0x0Bu
#define NPM1300_SHIP_TASK_STROBE   0x01u /* TASKSHPHLDCFGSTROBE (0x0B01): 0x01 = latch SHPHLDCONFIG */
#define NPM1300_SHIP_TASK_ENTER    0x02u /* TASKENTERSHIPMODE (0x0B02): 0x01 = enter Ship Mode */
#define NPM1300_SHIP_SHPHLD_CFG    0x04u /* SHPHLDCONFIG (0x0B04): 0x03 = 96 ms wake press */
#define NPM1300_SHIP_SHPHLD_STAT   0x05u /* SHPHLDSTATUS (0x0B05): bit0 = 1 HIGH (released), 0 LOW */

/* U7: W25N01GWZEIG 1-bit SPI NAND opcodes & status registers (U7_W25N01GWZEIG.pdf pp. 16-29) */
#define NAND_CMD_RESET             0xFFu
#define NAND_CMD_JEDEC_ID          0x9Fu
#define NAND_CMD_GET_FEATURE       0x0Fu
#define NAND_CMD_SET_FEATURE       0x1Fu
#define NAND_CMD_WRITE_ENABLE      0x06u
#define NAND_CMD_BLOCK_ERASE       0xD8u
#define NAND_CMD_PROG_LOAD         0x02u
#define NAND_CMD_PROG_EXEC         0x10u
#define NAND_CMD_PAGE_READ         0x13u
#define NAND_CMD_READ_CACHE        0x03u
#define NAND_FEAT_PROTECT          0xA0u /* SR-1 */
#define NAND_FEAT_CONFIG           0xB0u /* SR-2 */
#define NAND_FEAT_STATUS           0xC0u /* SR-3 */
#define NAND_SR2_ECC_BUF           0x18u /* ECC-E (bit4) | BUF (bit3), ODS=00 (100% drive) */
#define NAND_STATUS_OIP            0x01u
#define NAND_STATUS_EFAIL          0x04u
#define NAND_STATUS_PFAIL          0x08u
#define NAND_STATUS_ECC_MASK       0x30u
#define NAND_STATUS_ECC_UNCORR     0x20u /* ECC[1:0] == 10b or 11b uncorrectable */
#define NAND_JEDEC_WINBOND_MFR     0xEFu
#define NAND_JEDEC_W25N01GW_DEV0   0xBAu
#define NAND_JEDEC_W25N01GW_DEV1   0x21u
#define NAND_JEDEC_GD_MFR          0xC8u /* Verified alt: GD5F1GQ5REYIGR */
#define NAND_JEDEC_GD5F1GQ5_DEV    0x41u

#ifdef __ZEPHYR__

static const struct device *const g_spi4_dev = DEVICE_DT_GET(DT_NODELABEL(spi4));
#if !HKS_HIGHG_DNP
static const struct device *const g_spi1_dev = DEVICE_DT_GET(DT_NODELABEL(spi1));
#endif
static const struct device *const g_spi3_dev = DEVICE_DT_GET(DT_NODELABEL(spi3));
static const struct device *const g_i2c0_dev = DEVICE_DT_GET(DT_NODELABEL(i2c0));
static const struct device *const g_i2c2_dev = DEVICE_DT_GET(DT_NODELABEL(i2c2));
static const struct device *const g_gpio0    = DEVICE_DT_GET(DT_NODELABEL(gpio0));
static const struct device *const g_gpio1    = DEVICE_DT_GET(DT_NODELABEL(gpio1));
static const struct device *const g_cdc_dev  = DEVICE_DT_GET(DT_NODELABEL(cdc_acm_uart0));

#define PIN_IMU_INT1     4u /* P0.04 */
#define PIN_IMU_INT2     5u /* P0.05 */
#define PIN_ADXL_INT1    6u /* P0.06 (removed U4, NC) */
#define PIN_ADXL_INT2    7u /* P0.07 (removed U4, NC) */
#define PIN_IMU_CS_N    11u /* P0.11 */
#define PIN_NAND_WP_N   15u /* P0.15 (/WP: driven HIGH 1.8 V in 1-bit SPI mode) */
#define PIN_NAND_HOLD_N 16u /* P0.16 (/HOLD: driven HIGH 1.8 V in 1-bit SPI mode) */
#define PIN_NAND_CS_N   18u /* P0.18 */
#define PIN_HIGHG_SCK   19u /* P0.19 (removed U4, NC) */
#define PIN_HIGHG_MOSI  20u /* P0.20 (removed U4, NC) */
#define PIN_HIGHG_MISO  21u /* P0.21 (removed U4, NC) */
#define PIN_HIGHG_CS_N  22u /* P0.22 (removed U4, NC) */
#define PIN_MAG_INT      1u /* P1.01 (NC on Rev 1.0 PCB — MMC5603NJ has no INT pin) */
#define PIN_BARO_INT     4u /* P1.04 */
#define PIN_PMIC_INT     5u /* P1.05 (nPM1300 GPIO0 GPOIRQ, active-HIGH push-pull, no pull) */
#define PIN_BTN_USER_N   6u /* P1.06 (active-low via D2 BAT54WS + 100k PU) */
#define PIN_LED_GREEN    7u /* P1.07 (LD1 Green -> Q1A G1) */
#define PIN_LED_RED      8u /* P1.08 (LD2 Red -> Q1B G2) */

/* Dedicated mutex serializing all TWIM2 (U2 nPM1300) transactions and static state
 * across main() (LED/PMIC poll/VBUS ILIM/Ship Mode) and ble_proto_tx_thread (GET_DEVICE_STATUS). */
K_MUTEX_DEFINE(g_pmic_i2c_mutex);

RING_BUF_DECLARE(g_usb_rx_rb, 2048);
static bool g_usb_irq_init = false;
static bool g_imu_init_done = false;
static bool g_mag_init_done = false;
static bool g_baro_init_done = false;
static bool g_pmic_init_done = false;
static bool g_highg_probed = false;
static bool g_highg_present = false;
static bool g_gpio_init_done = false;
static bool g_buck2_enabled = true; /* R2=150k starts BUCK2 ON at 3.0 V on POR */
static uint8_t g_led_mask = 0u;

/* Persistent LSM6DSOXTR FIFO pairing accumulator across calls */
static hks_imu_sample_t g_imu_cur;
static bool g_imu_has_gyro = false;
static bool g_imu_has_accel = false;

static void ensure_gpio_init(void) {
    if (g_gpio_init_done) {
        return;
    }
    if (device_is_ready(g_gpio0)) {
        (void)gpio_pin_configure(g_gpio0, PIN_IMU_CS_N, GPIO_OUTPUT_HIGH);
        (void)gpio_pin_configure(g_gpio0, PIN_NAND_CS_N, GPIO_OUTPUT_HIGH);
        /* W25N01GWZEIG 1-bit SPI NAND requires /WP (P0.15) and /HOLD (P0.16) held HIGH (1.8 V) */
        (void)gpio_pin_configure(g_gpio0, PIN_NAND_WP_N, GPIO_OUTPUT_HIGH);
        (void)gpio_pin_configure(g_gpio0, PIN_NAND_HOLD_N, GPIO_OUTPUT_HIGH);
        /* Active U3 (LSM6DSOXTR) interrupts */
        (void)gpio_pin_configure(g_gpio0, PIN_IMU_INT1, GPIO_INPUT);
        (void)gpio_pin_configure(g_gpio0, PIN_IMU_INT2, GPIO_INPUT);
#if HKS_HIGHG_DNP
        /* U4 (ADXL372) removed on Rev 1.0 PCB: disconnect all 6 NC pins (no float, no drive) */
        (void)gpio_pin_configure(g_gpio0, PIN_ADXL_INT1, GPIO_DISCONNECTED);
        (void)gpio_pin_configure(g_gpio0, PIN_ADXL_INT2, GPIO_DISCONNECTED);
        (void)gpio_pin_configure(g_gpio0, PIN_HIGHG_SCK, GPIO_DISCONNECTED);
        (void)gpio_pin_configure(g_gpio0, PIN_HIGHG_MOSI, GPIO_DISCONNECTED);
        (void)gpio_pin_configure(g_gpio0, PIN_HIGHG_MISO, GPIO_DISCONNECTED);
        (void)gpio_pin_configure(g_gpio0, PIN_HIGHG_CS_N, GPIO_DISCONNECTED);
#else
        (void)gpio_pin_configure(g_gpio0, PIN_HIGHG_CS_N, GPIO_OUTPUT_HIGH);
        (void)gpio_pin_configure(g_gpio0, PIN_ADXL_INT1, GPIO_INPUT);
        (void)gpio_pin_configure(g_gpio0, PIN_ADXL_INT2, GPIO_INPUT);
#endif
    }
    if (device_is_ready(g_gpio1)) {
        /* P1.01 is NC on Rev 1.0 PCB (MMC5603NJ is polled): disconnect to avoid shoot-through */
        (void)gpio_pin_configure(g_gpio1, PIN_MAG_INT, GPIO_DISCONNECTED);
        (void)gpio_pin_configure(g_gpio1, PIN_BARO_INT, GPIO_INPUT);
        /* P1.05 PMIC_INT: active-HIGH push-pull GPOIRQ from U2 GPIO0 (NO pull-up -> 0 uA idle leak) */
        (void)gpio_pin_configure(g_gpio1, PIN_PMIC_INT, GPIO_INPUT);
        /* P1.06 BTN_USER_N: external R14 = 100 kOhm pull-up fitted -> no internal pull-up (saves ~124 uA held) */
        (void)gpio_pin_configure(g_gpio1, PIN_BTN_USER_N, GPIO_INPUT);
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
#if !HKS_HIGHG_DNP
    return spi_xfer_dev(g_spi1_dev, 8000000u, PIN_HIGHG_CS_N, tx, rx, len);
#else
    (void)tx;
    (void)rx;
    (void)len;
    return -1;
#endif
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
        if (hks_hal_spi_xfer(HKS_SPI_BUS_SPIM4_IMU, id_tx, id_rx, sizeof(id_tx)) != 0 ||
            id_rx[1] != LSM6DSOX_WHO_AM_I_VAL) {
            return -1;
        }

        const uint8_t cfg_c9[2]  = { LSM6DSOX_REG_CTRL9_XL,   0x02u }; /* I3C_disable=1 */
        const uint8_t cfg_c4[2]  = { LSM6DSOX_REG_CTRL4_C,    0x04u }; /* I2C_disable=1 (disconnects CS PU; p. 17, 41) */
        const uint8_t cfg_c3[2]  = { LSM6DSOX_REG_CTRL3_C,    0x44u }; /* BDU=1, IF_INC=1 */
        const uint8_t cfg_xl[2]  = { LSM6DSOX_REG_CTRL1_XL,   0x54u }; /* 208 Hz +-16g (0.488 mg/LSB) */
        const uint8_t cfg_g[2]   = { LSM6DSOX_REG_CTRL2_G,    0x5Cu }; /* 208 Hz +-2000dps (70 mdps/LSB) */
        const uint8_t cfg_ff3[2] = { LSM6DSOX_REG_FIFO_CTRL3, 0x55u }; /* Gyro 208 Hz + Accel 208 Hz BDR */
        const uint8_t cfg_ff4[2] = { LSM6DSOX_REG_FIFO_CTRL4, 0x06u }; /* Continuous FIFO mode */
        uint8_t rx[2];
        if (hks_hal_spi_xfer(HKS_SPI_BUS_SPIM4_IMU, cfg_c9,  rx, 2u) != 0 ||
            hks_hal_spi_xfer(HKS_SPI_BUS_SPIM4_IMU, cfg_c4,  rx, 2u) != 0 ||
            hks_hal_spi_xfer(HKS_SPI_BUS_SPIM4_IMU, cfg_c3,  rx, 2u) != 0 ||
            hks_hal_spi_xfer(HKS_SPI_BUS_SPIM4_IMU, cfg_xl,  rx, 2u) != 0 ||
            hks_hal_spi_xfer(HKS_SPI_BUS_SPIM4_IMU, cfg_g,   rx, 2u) != 0 ||
            hks_hal_spi_xfer(HKS_SPI_BUS_SPIM4_IMU, cfg_ff3, rx, 2u) != 0 ||
            hks_hal_spi_xfer(HKS_SPI_BUS_SPIM4_IMU, cfg_ff4, rx, 2u) != 0) {
            return -1;
        }
        memset(&g_imu_cur, 0, sizeof(g_imu_cur));
        g_imu_has_gyro = false;
        g_imu_has_accel = false;
        g_imu_init_done = true;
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
            hks_remap_lsm6dsox_to_frame_s(x, y, z, &g_imu_cur.gx, &g_imu_cur.gy, &g_imu_cur.gz);
            g_imu_has_gyro = true;
        } else if (tag == LSM6DSOX_FIFO_TAG_ACCEL) {
            hks_remap_lsm6dsox_to_frame_s(x, y, z, &g_imu_cur.ax, &g_imu_cur.ay, &g_imu_cur.az);
            g_imu_has_accel = true;
        }
        if (g_imu_has_gyro && g_imu_has_accel) {
            out[*out_count] = g_imu_cur;
            (*out_count)++;
            g_imu_has_gyro = false;
            g_imu_has_accel = false;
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
        /* Verify MMC5603NJ Product ID (0x39 == 0x10) */
        const uint8_t id_reg = MMC5603_REG_PRODUCT_ID;
        uint8_t prod_id = 0u;
        if (hks_hal_i2c_write_read(HKS_I2C_BUS_TWIM0_SENS, HKS_MMC5603NJ_ADDR7,
                                   &id_reg, 1u, &prod_id, 1u) != 0 ||
            prod_id != MMC5603_PRODUCT_ID_VAL) {
            return -1;
        }
        /* Configure MMC5603NJ 50 Hz continuous mode, BW=10 (2.0 ms, ~0.65 mA), Auto SET/RESET */
        const uint8_t cfg_c1[2]  = { MMC5603_REG_INT_CTRL1, MMC5603_CTRL1_BW10 };
        const uint8_t cfg_odr[2] = { MMC5603_REG_ODR,       MMC5603_ODR_50HZ };
        const uint8_t cfg_c0[2]  = { MMC5603_REG_INT_CTRL0, MMC5603_CTRL0_CMM_AUTOSR };
        const uint8_t cfg_c2[2]  = { MMC5603_REG_INT_CTRL2, MMC5603_CTRL2_CMM_PRDSET };
        if (hks_hal_i2c_write_read(HKS_I2C_BUS_TWIM0_SENS, HKS_MMC5603NJ_ADDR7, cfg_c1,  2u, NULL, 0u) != 0 ||
            hks_hal_i2c_write_read(HKS_I2C_BUS_TWIM0_SENS, HKS_MMC5603NJ_ADDR7, cfg_odr, 2u, NULL, 0u) != 0 ||
            hks_hal_i2c_write_read(HKS_I2C_BUS_TWIM0_SENS, HKS_MMC5603NJ_ADDR7, cfg_c0,  2u, NULL, 0u) != 0 ||
            hks_hal_i2c_write_read(HKS_I2C_BUS_TWIM0_SENS, HKS_MMC5603NJ_ADDR7, cfg_c2,  2u, NULL, 0u) != 0) {
            return -1;
        }
        /* Wait t_TM >= 2.0 ms (BW=10) & poll STATUS1.Meas_m_done (bit6) before reading first sample */
        k_usleep(2500);
        const uint8_t st_reg = MMC5603_REG_STATUS1;
        for (int tries = 0; tries < 10; tries++) {
            uint8_t st = 0u;
            if (hks_hal_i2c_write_read(HKS_I2C_BUS_TWIM0_SENS, HKS_MMC5603NJ_ADDR7,
                                       &st_reg, 1u, &st, 1u) == 0 &&
                (st & MMC5603_STATUS1_MEAS_M_DONE) != 0u) {
                break;
            }
            k_usleep(500);
        }
        g_mag_init_done = true;
    }
    /* Read 9 bytes (0x00..0x08): Xout0/1, Yout0/1, Zout0/1, Xout2[7:4], Yout2[7:4], Zout2[7:4] */
    uint8_t reg = MMC5603_REG_XOUT0;
    uint8_t rx[9] = {0};
    if (hks_hal_i2c_write_read(HKS_I2C_BUS_TWIM0_SENS, HKS_MMC5603NJ_ADDR7,
                               &reg, 1u, rx, sizeof(rx)) != 0) {
        return -1;
    }
    /* 20-bit centered signed counts [-524288, +524287] @ 16384 counts/G = 100/16384 uT/LSB (+/-30 G)
     * Remapped from U5 package axes (rot=0 deg) into canonical right-handed PCB Frame S. */
    uint32_t ux = ((uint32_t)rx[0] << 12) | ((uint32_t)rx[1] << 4) | ((uint32_t)(rx[6] >> 4) & 0x0Fu);
    uint32_t uy = ((uint32_t)rx[2] << 12) | ((uint32_t)rx[3] << 4) | ((uint32_t)(rx[7] >> 4) & 0x0Fu);
    uint32_t uz = ((uint32_t)rx[4] << 12) | ((uint32_t)rx[5] << 4) | ((uint32_t)(rx[8] >> 4) & 0x0Fu);
    int32_t sx = 0, sy = 0, sz = 0;
    hks_remap_mmc5603_to_frame_s((int32_t)ux - 524288, (int32_t)uy - 524288, (int32_t)uz - 524288,
                                 &sx, &sy, &sz);
    if (mx_raw != NULL) *mx_raw = sx;
    if (my_raw != NULL) *my_raw = sy;
    if (mz_raw != NULL) *mz_raw = sz;
    if (set_reset_done != NULL) *set_reset_done = true;
    return 0;
}

int hks_hal_baro_read(uint32_t *pressure_pa_x64, int16_t *temp_c_x100) {
    if (!g_baro_init_done) {
        /* Verify LPS22HHTR WHO_AM_I (0x0F == 0xB3) */
        const uint8_t id_reg = LPS22HH_REG_WHO_AM_I;
        uint8_t who_am_i = 0u;
        if (hks_hal_i2c_write_read(HKS_I2C_BUS_TWIM0_SENS, HKS_LPS22HH_ADDR7,
                                   &id_reg, 1u, &who_am_i, 1u) != 0 ||
            who_am_i != LPS22HH_WHO_AM_I_VAL) {
            return -1;
        }
        /* Per U6_LPS22HHTR.pdf pp. 42-46: disable I3C (IF_CTRL=0x02), enter power-down (ODR=000)
         * before setting LOW_NOISE_EN, then enable ODR=25 Hz + ODR/20 LPF + BDU=1 -> 0.65 Pa RMS. */
        const uint8_t cfg_if[2] = { LPS22HH_REG_IF_CTRL,   LPS22HH_IF_CTRL_I3C_DIS };
        const uint8_t cfg_pd[2] = { LPS22HH_REG_CTRL_REG1, LPS22HH_CTRL1_POWERDOWN };
        const uint8_t cfg2[2]   = { LPS22HH_REG_CTRL_REG2, LPS22HH_CTRL2_IFINC_LN };
        const uint8_t cfg1[2]   = { LPS22HH_REG_CTRL_REG1, LPS22HH_CTRL1_25HZ_LPF_BDU };
        if (hks_hal_i2c_write_read(HKS_I2C_BUS_TWIM0_SENS, HKS_LPS22HH_ADDR7, cfg_if, 2u, NULL, 0u) != 0 ||
            hks_hal_i2c_write_read(HKS_I2C_BUS_TWIM0_SENS, HKS_LPS22HH_ADDR7, cfg_pd, 2u, NULL, 0u) != 0 ||
            hks_hal_i2c_write_read(HKS_I2C_BUS_TWIM0_SENS, HKS_LPS22HH_ADDR7, cfg2,   2u, NULL, 0u) != 0 ||
            hks_hal_i2c_write_read(HKS_I2C_BUS_TWIM0_SENS, HKS_LPS22HH_ADDR7, cfg1,   2u, NULL, 0u) != 0) {
            return -1;
        }
        g_baro_init_done = true;
    }
    uint8_t reg = LPS22HH_REG_PRESS_OUT_XL;
    uint8_t rx[5] = {0};
    if (hks_hal_i2c_write_read(HKS_I2C_BUS_TWIM0_SENS, HKS_LPS22HH_ADDR7,
                               &reg, 1u, rx, sizeof(rx)) != 0) {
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

static int pmic_write_reg(uint8_t base, uint8_t off, uint8_t val) {
    const uint8_t buf[3] = { base, off, val };
    return hks_hal_i2c_write_read(HKS_I2C_BUS_TWIM2_PMIC, HKS_NPM1300_ADDR7,
                                  buf, sizeof(buf), NULL, 0u);
}

static void pmic_set_buck2_locked(bool enable) {
    if (enable) {
        if (!g_buck2_enabled) {
            if (pmic_write_reg(NPM1300_BUCK_BASE, NPM1300_BUCK2_ENASET, 0x01u) == 0) {
                g_buck2_enabled = true;
                k_usleep(1500); /* >= 1.2 ms t_STRT (U2_nPM1300-QEAA.pdf p. 49 Table 22) */
            }
        }
    } else {
        if (g_buck2_enabled) {
            if (pmic_write_reg(NPM1300_BUCK_BASE, NPM1300_BUCK2_ENACLR, 0x01u) == 0) {
                g_buck2_enabled = false;
            }
        }
    }
}

static int pmic_set_vbus_ilim_ma_locked(uint16_t ma) {
    /* Per U2_nPM1300-QEAA.pdf Table 6.1.8.2 (p. 24):
     * 0x01 = 100 mA, 0x02 = 200 mA, ..., 0x05 = 500 mA, ..., 0x0F = 1500 mA (0x00 = 500MA0). */
    uint8_t code;
    if (ma < 200u) {
        code = 0x01u; /* 100 mA */
    } else if (ma >= 1500u) {
        code = 0x0Fu; /* 1500 mA */
    } else {
        code = (uint8_t)(ma / 100u);
    }
    if (pmic_write_reg(NPM1300_VBUSIN_BASE, NPM1300_VBUSIN_ILIM0, code) != 0) {
        return -1;
    }
    return pmic_write_reg(NPM1300_VBUSIN_BASE, NPM1300_VBUSIN_TASK_ILIM, 0x01u);
}

int hks_hal_pmic_set_vbus_ilim_ma(uint16_t ma) {
    (void)k_mutex_lock(&g_pmic_i2c_mutex, K_FOREVER);
    int rc = pmic_set_vbus_ilim_ma_locked(ma);
    (void)k_mutex_unlock(&g_pmic_i2c_mutex);
    return rc;
}

int hks_hal_pmic_enter_ship_mode(void) {
    /* Per U2_nPM1300-QEAA.pdf pp. 117-120:
     * 1) VBUS must be absent/disconnected before entering Ship Mode.
     * 2) SHPHLDCONFIG (0x0B04) + TASKSHPHLDCFGSTROBE (0x0B01) must be strobed first.
     * 3) Trigger TASKENTERSHIPMODE (0x0B02 = 0x01). */
    (void)k_mutex_lock(&g_pmic_i2c_mutex, K_FOREVER);
    const uint8_t vbus_reg[2] = { NPM1300_VBUSIN_BASE, NPM1300_VBUSIN_STATUS };
    uint8_t vbus_st = 0u;
    int rc = -1;
    if (hks_hal_i2c_write_read(HKS_I2C_BUS_TWIM2_PMIC, HKS_NPM1300_ADDR7,
                               vbus_reg, sizeof(vbus_reg), &vbus_st, 1u) == 0 &&
        (vbus_st & 0x01u) == 0u &&
        pmic_write_reg(NPM1300_SHIP_BASE, NPM1300_SHIP_SHPHLD_CFG,  0x03u) == 0 &&
        pmic_write_reg(NPM1300_SHIP_BASE, NPM1300_SHIP_TASK_STROBE, 0x01u) == 0) {
        rc = pmic_write_reg(NPM1300_SHIP_BASE, NPM1300_SHIP_TASK_ENTER, 0x01u);
    }
    (void)k_mutex_unlock(&g_pmic_i2c_mutex);
    return rc;
}

static int16_t npm1300_ntc_raw_to_c_x100(uint16_t ntc_raw, bool *ntc_fault) {
    if (ntc_raw == 0u || ntc_raw >= 1023u) {
        if (ntc_fault != NULL) {
            *ntc_fault = true;
        }
        return 2000;
    }
    /* 10 kOhm B=3380 K NTC ratiometric against 10 kOhm pull-up (U2_nPM1300-QEAA.pdf p. 100: 1024 - ADC) */
    const float ratio = (float)ntc_raw / (float)(1024u - ntc_raw);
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
    ensure_gpio_init();
    (void)k_mutex_lock(&g_pmic_i2c_mutex, K_FOREVER);
    if (!g_pmic_init_done) {
        /* 1) Configure GPIO0 as active-HIGH push-pull GPOIRQ with pull-down disabled (0 uA leak) */
        if (pmic_write_reg(NPM1300_GPIO_BASE, NPM1300_GPIO_PDEN0, 0x00u) != 0 ||
            pmic_write_reg(NPM1300_GPIO_BASE, NPM1300_GPIO_MODE0, 0x05u) != 0) {
            if (info != NULL) {
                info->pmic_status = (uint8_t)HKS_PMIC_I2C_ERR;
            }
            (void)k_mutex_unlock(&g_pmic_i2c_mutex);
            return -1;
        }
        /* 2) Configure LiPo charger while disabled per U2_nPM1300-QEAA.pdf pp. 28-29, 36-46, 98, 105:
         *    - 10 kOhm NTC (ADCNTCRSEL 0x050A = 0x01) + TASKAUTOTIMUPDATE (0x050C = 0x01)
         *    - ICHG = 100 mA (0.5 C for 402025 200 mAh LiPo: MSB=25=0x19, LSB=0x00)
         *    - VTERM = 4.20 V (0x030C = 0x08), VTERMR = 4.10 V (0x030D = 0x06)
         *    - DISABLECHARGEWARM = 1 (0x033C = 0x01, 0-45 degC JEITA)
         *    - Enable charger (BCHGENABLESET 0x0304 = 0x01) */
        if (pmic_write_reg(NPM1300_BCHARGER_BASE, NPM1300_BCHG_ENABLECLR,  0x01u) != 0 ||
            pmic_write_reg(NPM1300_ADC_BASE,      NPM1300_ADC_NTCRSEL,     0x01u) != 0 ||
            pmic_write_reg(NPM1300_ADC_BASE,      NPM1300_ADC_TASK_AUTOTIM, 0x01u) != 0 ||
            pmic_write_reg(NPM1300_BCHARGER_BASE, NPM1300_BCHG_ISETMSB,    0x19u) != 0 ||
            pmic_write_reg(NPM1300_BCHARGER_BASE, NPM1300_BCHG_ISETLSB,    0x00u) != 0 ||
            pmic_write_reg(NPM1300_BCHARGER_BASE, NPM1300_BCHG_VTERM,      0x08u) != 0 ||
            pmic_write_reg(NPM1300_BCHARGER_BASE, NPM1300_BCHG_VTERMR,     0x06u) != 0 ||
            pmic_write_reg(NPM1300_BCHARGER_BASE, NPM1300_BCHG_CONFIG,     0x01u) != 0 ||
            pmic_write_reg(NPM1300_BCHARGER_BASE, NPM1300_BCHG_ENABLESET,  0x01u) != 0) {
            if (info != NULL) {
                info->pmic_status = (uint8_t)HKS_PMIC_I2C_ERR;
            }
            (void)k_mutex_unlock(&g_pmic_i2c_mutex);
            return -1;
        }
        /* 3) Gate off BUCK2 (3.0 V LED-only rail) while both LD1 and LD2 are OFF */
        if ((g_led_mask & (uint8_t)(HKS_LED_GREEN | HKS_LED_AMBER | HKS_LED_RED)) == 0u) {
            pmic_set_buck2_locked(false);
        }
        g_pmic_init_done = true;
    }
    if (info == NULL) {
        (void)k_mutex_unlock(&g_pmic_i2c_mutex);
        return -1;
    }

    /* Trigger single-shot VBAT and NTC ADC conversions before reading results */
    if (pmic_write_reg(NPM1300_ADC_BASE, NPM1300_ADC_TASK_VBAT, 0x01u) != 0 ||
        pmic_write_reg(NPM1300_ADC_BASE, NPM1300_ADC_TASK_NTC,  0x01u) != 0) {
        info->pmic_status = (uint8_t)HKS_PMIC_I2C_ERR;
        (void)k_mutex_unlock(&g_pmic_i2c_mutex);
        return -1;
    }
    k_usleep(1000); /* Allow >=1 ms for nPM1300 ADC VBAT + NTC conversion */

    /* Read 0x0511..0x0515: VBAT_MSB, NTC_MSB, TEMP_MSB, VSYS_MSB, GP0_LSBS */
    uint8_t adc_reg[2] = { NPM1300_ADC_BASE, NPM1300_ADC_VBAT_MSB };
    uint8_t adc_rx[5] = {0};
    if (hks_hal_i2c_write_read(HKS_I2C_BUS_TWIM2_PMIC, HKS_NPM1300_ADDR7,
                               adc_reg, 2u, adc_rx, sizeof(adc_rx)) != 0) {
        info->pmic_status = (uint8_t)HKS_PMIC_I2C_ERR;
        (void)k_mutex_unlock(&g_pmic_i2c_mutex);
        return -1;
    }
    uint16_t raw_v = (uint16_t)(((uint16_t)adc_rx[0] << 2) | (adc_rx[4] & 0x03u));
    uint16_t raw_ntc = (uint16_t)(((uint16_t)adc_rx[1] << 2) | ((adc_rx[4] >> 2) & 0x03u));
    uint16_t mv = (uint16_t)(((uint32_t)raw_v * 5000u) / 1023u);

    /* Read VBUSINSTATUS (0x0207), NTCSTATUS (0x0332), and BCHGCHARGESTATUS (0x0334) */
    uint8_t vbus_reg[2] = { NPM1300_VBUSIN_BASE, NPM1300_VBUSIN_STATUS };
    uint8_t ntc_reg[2]  = { NPM1300_BCHARGER_BASE, NPM1300_BCHG_NTCSTATUS };
    uint8_t chg_reg[2]  = { NPM1300_BCHARGER_BASE, NPM1300_BCHG_CHGSTATUS };
    uint8_t vbus_st = 0u;
    uint8_t ntc_st = 0u;
    uint8_t chg_st = 0u;
    uint8_t status = 0u;
    bool vbus_present = false;
    bool chg_ok = false;

    if (hks_hal_i2c_write_read(HKS_I2C_BUS_TWIM2_PMIC, HKS_NPM1300_ADDR7,
                               vbus_reg, 2u, &vbus_st, 1u) == 0) {
        if ((vbus_st & 0x01u) != 0u) {
            vbus_present = true;
            status |= (uint8_t)HKS_PMIC_VBUS_PRESENT;
        }
    } else {
        status |= (uint8_t)HKS_PMIC_I2C_ERR;
    }

    if (hks_hal_i2c_write_read(HKS_I2C_BUS_TWIM2_PMIC, HKS_NPM1300_ADDR7,
                               ntc_reg, 2u, &ntc_st, 1u) == 0) {
        if ((ntc_st & 0x09u) != 0u) { /* NTCCOLD (bit0) or NTCHOT (bit3) hardware JEITA inhibit */
            status |= (uint8_t)HKS_PMIC_THERM_WARN;
        }
    } else {
        status |= (uint8_t)HKS_PMIC_I2C_ERR;
    }

    if (hks_hal_i2c_write_read(HKS_I2C_BUS_TWIM2_PMIC, HKS_NPM1300_ADDR7,
                               chg_reg, 2u, &chg_st, 1u) == 0) {
        chg_ok = true;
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

    /* Per U2_nPM1300-QEAA.pdf §6.2.1-6.2.2 (pp. 27-28, 45), BATTERYDETECTED (bit0) only asserts
     * after VBUS is attached and charger battery-detection runs. On battery-only operation
     * (!vbus_present), a valid VBAT ADC reading (>= 2.50 V) proves the battery is present so
     * FG_VALID, SOC, and LOW_BATT auto-stop remain active off-USB; on USB-only bench bring-up
     * without a cell (vbus_present && BATTERYDETECTED==0), FG_VALID remains cleanly cleared. */
    info->vbatt_mv = mv;
    bool batt_present = vbus_present ? (chg_ok && ((chg_st & 0x01u) != 0u))
                                     : (mv >= 2500u && mv <= 4500u);
    if (batt_present) {
        status |= (uint8_t)HKS_PMIC_FG_VALID;
        info->soc_pct_x10 = (info->vbatt_mv >= 4150u) ? 1000u :
                            (info->vbatt_mv <= 3300u) ? 0u :
                            (uint16_t)(((uint32_t)(info->vbatt_mv - 3300u) * 1000u) / 850u);
        if (info->vbatt_mv < 3450u) {
            status |= (uint8_t)HKS_PMIC_LOW_BATT;
        }
    } else {
        info->soc_pct_x10 = 0u;
    }

    bool ntc_fault = false;
    info->batt_temp_c_x100 = npm1300_ntc_raw_to_c_x100(raw_ntc, &ntc_fault);
    if (ntc_fault) {
        status |= (uint8_t)HKS_PMIC_NTC_FAULT;
    } else if (info->batt_temp_c_x100 < 0 || info->batt_temp_c_x100 > 4500) {
        status |= (uint8_t)HKS_PMIC_THERM_WARN;
    }

    info->pmic_status = status;
    (void)k_mutex_unlock(&g_pmic_i2c_mutex);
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
    if (nand_wait_ready(NULL) != 0) {
        return -1;
    }

    /* Read JEDEC ID (9Fh + dummy byte -> 3 ID bytes): accept W25N01GWZEIG or verified alt GD5F1GQ5REYIGR */
    uint8_t id_tx[5] = { NAND_CMD_JEDEC_ID, 0x00u, 0x00u, 0x00u, 0x00u };
    uint8_t id_rx[5] = { 0u, 0u, 0u, 0u, 0u };
    if (spi_xfer_dev(g_spi3_dev, 8000000u, PIN_NAND_CS_N, id_tx, id_rx, sizeof(id_tx)) != 0) {
        return -1;
    }
    const bool is_w25n01gw = (id_rx[2] == NAND_JEDEC_WINBOND_MFR &&
                              id_rx[3] == NAND_JEDEC_W25N01GW_DEV0 &&
                              id_rx[4] == NAND_JEDEC_W25N01GW_DEV1);
    const bool is_gd5f1gq5 = (id_rx[2] == NAND_JEDEC_GD_MFR &&
                              id_rx[3] == NAND_JEDEC_GD5F1GQ5_DEV);
    if (!is_w25n01gw && !is_gd5f1gq5) {
        return -1;
    }

    /* Unlock all blocks in SR-1 (0xA0 = 0x00) and enable ECC + Buffer Read in SR-2 (0xB0 = 0x18) */
    uint8_t unlock[3] = { NAND_CMD_SET_FEATURE, NAND_FEAT_PROTECT, 0x00u };
    uint8_t cfg_sr2[3] = { NAND_CMD_SET_FEATURE, NAND_FEAT_CONFIG, NAND_SR2_ECC_BUF };
    if (spi_xfer_dev(g_spi3_dev, 8000000u, PIN_NAND_CS_N, unlock, NULL, 3u) != 0 ||
        spi_xfer_dev(g_spi3_dev, 8000000u, PIN_NAND_CS_N, cfg_sr2, NULL, 3u) != 0) {
        return -1;
    }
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
    uint8_t sr3 = 0u;
    if (nand_wait_ready(&sr3) != 0) {
        return -1;
    }
    /* Reject page on uncorrectable on-die ECC error (SR-3 ECC[1:0] == 10b or 11b) */
    if ((sr3 & NAND_STATUS_ECC_MASK) >= NAND_STATUS_ECC_UNCORR) {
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
    const int64_t t_start_ms = k_uptime_get();
    int64_t t_progress_ms = t_start_ms;
    size_t sent = 0u;
    while (sent < len) {
        if (!hks_hal_usb_vbus_connected()) {
            break;
        }
        int wr = uart_fifo_fill(g_cdc_dev, buf + sent, (int)(len - sent));
        if (wr > 0) {
            sent += (size_t)wr;
            t_progress_ms = k_uptime_get();
        } else {
            const int64_t now_ms = k_uptime_get();
            if ((now_ms - t_progress_ms) >= 50 || (now_ms - t_start_ms) >= 250) {
                break; /* Bounded non-deadlocking abort on stalled host or USB unplug */
            }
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
    const bool g_on = ((color_mask & (uint8_t)HKS_LED_GREEN) != 0u) ||
                      ((color_mask & (uint8_t)HKS_LED_AMBER) != 0u);
    const bool r_on = ((color_mask & (uint8_t)HKS_LED_RED) != 0u) ||
                      ((color_mask & (uint8_t)HKS_LED_AMBER) != 0u);
    const bool any_on = g_on || r_on;

    /* Serialize BUCK2 (TWIM2) + LED state with PMIC mutex to prevent I2C2 race with BLE thread */
    (void)k_mutex_lock(&g_pmic_i2c_mutex, K_FOREVER);
    g_led_mask = color_mask;
    if (any_on) {
        pmic_set_buck2_locked(true);
    }
    (void)gpio_pin_set(g_gpio1, PIN_LED_GREEN, g_on ? 1 : 0);
    (void)gpio_pin_set(g_gpio1, PIN_LED_RED, r_on ? 1 : 0);
    if (!any_on) {
        pmic_set_buck2_locked(false);
    }
    (void)k_mutex_unlock(&g_pmic_i2c_mutex);
}

#endif /* __ZEPHYR__ */
