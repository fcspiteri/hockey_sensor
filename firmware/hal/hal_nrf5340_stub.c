#include "hks_hal.h"

#include <string.h>

/* =========================================================================
 * nRF5340-QKAA Bare-Metal / Freestanding Target HAL Stub (Rev 1.0 Hardware)
 * Aligned with hardware/ee/pinmux_and_buses.json & INTERFACE_CONTRACT.json
 * -------------------------------------------------------------------------
 * Silicon Peripheral Mapping (non-secure App Core 0x4000xxxx):
 *   - TWIM0 (ID  8, 0x40008000): P1.02/P1.03 -> U5 MMC5603NJ (0x30, direct 1.8V) & U6 LPS22HHTR (0x5D)
 *   - SPIM1 (ID  9, 0x40009000): P0.19..P0.22 -> Removed U4 (ADXL372 DNP, pins disconnected)
 *   - SPIM4 (ID 10, 0x4000A000): P0.08..P0.11 -> U3 LSM6DSOXTR (8 MHz, <=10 MHz max)
 *   - TWIM2 (ID 11, 0x4000B000): P0.23/P0.24 -> U2 NPM1300-CAAA-R7 (0x6B)
 *       Contract alias 'TWIM1': avoids Peripheral ID 9 conflict with SPIM1.
 *   - SPIM3 (ID 12, 0x4000C000): P0.13..P0.18 -> U7 W25N01GWZEIG (8 MHz 1-bit SPI NAND)
 *       Contract alias 'QSPI': avoids QSPI 24-bit EasyDMA vs W25N01GW 16-bit column addr.
 *   - P1.01 SPARE (NC): disconnected (MMC5603NJ has no INT pin).
 *   - P1.05 PMIC_INT: nPM1300 GPIO0 GPOIRQ active-HIGH push-pull, NO pull-up/down.
 *   - P1.06 BTN_USER_N: active-low via passive Schottky D2 (BAT54WS) + 100 kOhm 1.8 V pull-up.
 * ========================================================================= */

#define NRF5340_FICR_BASE        0x00FF0000UL
#define NRF5340_TWIM0_BASE       0x40008000UL /* ID  8: U5 MMC5603NJ & U6 LPS22HHTR */
#define NRF5340_SPIM1_BASE       0x40009000UL /* ID  9: Removed U4 (DNP) */
#define NRF5340_SPIM4_BASE       0x4000A000UL /* ID 10: U3 LSM6DSOXTR */
#define NRF5340_TWIM2_BASE       0x4000B000UL /* ID 11: U2 NPM1300-CAAA-R7 (contract 'TWIM1' alias) */
#define NRF5340_TWIM1_BASE       NRF5340_TWIM2_BASE
#define NRF5340_SPIM3_BASE       0x4000C000UL /* ID 12: U7 W25N01GWZEIG 1-bit SPI NAND */
#define NRF5340_QSPI_BASE        NRF5340_SPIM3_BASE
#define NRF5340_RTC0_BASE        0x40014000UL
#define NRF5340_USBD_BASE        0x40036000UL
#define NRF5340_P0_BASE          0x40842500UL /* App Core P0 GPIO base */
#define NRF5340_P1_BASE          0x40842800UL /* App Core P1 GPIO base */
#define NRF_PIN_CNF_INPUT_NOPULL 0x00000000u  /* DIR=Input(0), INPUT=Connect(0), PULL=Disabled(0) */
#define NRF_PIN_CNF_DISCONNECTED 0x00000002u  /* DIR=Input(0), INPUT=Disconnect(1<<1), PULL=Disabled(0) */
#define NRF_PIN_CNF_STD_OUT      0x00000003u  /* DIR=Output(1), INPUT=Disconnect(1<<1), DRIVE=S0S1(0) */
#define NRF_PIN_CNF_PULLUP_IN    0x0000000Cu  /* DIR=Input(0), INPUT=Connect(0), PULL=Pullup(3<<2) */

/* U3: LSM6DSOXTR Primary 6-DOF IMU on SPIM4 */
#define LSM6DSOX_REG_FIFO_CTRL3  0x09u
#define LSM6DSOX_REG_FIFO_CTRL4  0x0Au
#define LSM6DSOX_REG_WHO_AM_I    0x0Fu
#define LSM6DSOX_WHO_AM_I_VAL    0x6Cu
#define LSM6DSOX_REG_CTRL1_XL    0x10u
#define LSM6DSOX_REG_CTRL2_G     0x11u
#define LSM6DSOX_REG_CTRL3_C     0x12u
#define LSM6DSOX_REG_CTRL4_C     0x13u /* I2C_disable */
#define LSM6DSOX_REG_CTRL9_XL    0x18u

/* U4: ADXL372 High-G Accelerometer (removed / DNP on Rev 1.0 PCB) */
#ifndef HKS_HIGHG_DNP
#define HKS_HIGHG_DNP            1
#endif
#define ADXL372_REG_DEVID_AD     0x00u
#define ADXL372_DEVID_AD_VAL     0xADu
#define ADXL372_REG_PARTID       0x02u
#define ADXL372_PARTID_VAL       0xFAu

/* U5: MMC5603NJ Magnetometer (TWIM0 @ 0x30) */
#define HKS_MMC5603NJ_ADDR7      0x30u
#define MMC5603_REG_XOUT0        0x00u
#define MMC5603_REG_STATUS1      0x18u
#define MMC5603_STATUS1_MEAS_M_DONE 0x40u
#define MMC5603_REG_ODR          0x1Au
#define MMC5603_REG_INT_CTRL0    0x1Bu
#define MMC5603_REG_INT_CTRL1    0x1Cu
#define MMC5603_REG_INT_CTRL2    0x1Du
#define MMC5603_REG_PRODUCT_ID   0x39u
#define MMC5603_PRODUCT_ID_VAL   0x10u
#define MMC5603_ODR_50HZ         0x32u
#define MMC5603_CTRL0_CMM_AUTOSR 0xA0u
#define MMC5603_CTRL1_BW10       0x02u /* BW=10 (2.0 ms, ~0.65 mA @ 50 Hz) */
#define MMC5603_CTRL2_CMM_PRDSET 0x18u

/* U6: LPS22HHTR Barometer (TWIM0 @ 0x5D) */
#define HKS_LPS22HH_ADDR7        0x5Du
#define LPS22HH_REG_IF_CTRL      0x0Eu
#define LPS22HH_IF_CTRL_I3C_DIS  0x02u
#define LPS22HH_REG_WHO_AM_I     0x0Fu
#define LPS22HH_WHO_AM_I_VAL     0xB3u
#define LPS22HH_REG_CTRL_REG1    0x10u
#define LPS22HH_REG_CTRL_REG2    0x11u
#define LPS22HH_REG_PRESS_OUT_XL 0x28u
#define LPS22HH_CTRL1_POWERDOWN  0x00u
#define LPS22HH_CTRL2_IFINC_LN   0x12u /* IF_ADD_INC=1 | LOW_NOISE_EN=1 */
#define LPS22HH_CTRL1_25HZ_LPF_BDU 0x3Eu /* 25 Hz | EN_LPFP | LPFP_CFG (ODR/20) | BDU=1 */

/* U2: NPM1300-CAAA-R7 PMIC (TWIM2 @ 0x6B) */
#define HKS_NPM1300_ADDR7        0x6Bu
#define NPM1300_VBUSIN_BASE      0x02u
#define NPM1300_VBUSIN_TASK_ILIM 0x00u
#define NPM1300_VBUSIN_ILIM0     0x01u
#define NPM1300_VBUSIN_STATUS    0x07u
#define NPM1300_BCHARGER_BASE    0x03u
#define NPM1300_BCHG_ENABLESET   0x04u
#define NPM1300_BCHG_ENABLECLR   0x05u
#define NPM1300_BCHG_ISETMSB     0x08u
#define NPM1300_BCHG_ISETLSB     0x09u
#define NPM1300_BCHG_VTERM       0x0Cu
#define NPM1300_BCHG_VTERMR      0x0Du
#define NPM1300_BCHG_NTCSTATUS   0x32u
#define NPM1300_BCHG_CHGSTATUS   0x34u
#define NPM1300_BCHG_CONFIG      0x3Cu
#define NPM1300_BUCK_BASE        0x04u
#define NPM1300_BUCK2_ENASET     0x02u
#define NPM1300_BUCK2_ENACLR     0x03u
#define NPM1300_ADC_BASE         0x05u
#define NPM1300_ADC_TASK_VBAT    0x00u
#define NPM1300_ADC_TASK_NTC     0x01u
#define NPM1300_ADC_NTCRSEL      0x0Au
#define NPM1300_ADC_TASK_AUTOTIM 0x0Cu
#define NPM1300_ADC_VBAT_MSB     0x11u
#define NPM1300_GPIO_BASE        0x06u
#define NPM1300_GPIO_MODE0       0x00u
#define NPM1300_GPIO_PDEN0       0x0Fu
#define NPM1300_SHIP_BASE        0x0Bu
#define NPM1300_SHIP_TASK_STROBE 0x01u /* TASKSHPHLDCFGSTROBE (0x0B01) */
#define NPM1300_SHIP_TASK_ENTER  0x02u /* TASKENTERSHIPMODE (0x0B02) */
#define NPM1300_SHIP_SHPHLD_CFG  0x04u /* SHPHLDCONFIG (0x0B04): 0x03 = 96 ms */

/* U7: W25N01GWZEIG 1-bit SPI NAND instruction opcodes & registers */
#define W25N_CMD_RESET           0xFFu
#define W25N_CMD_JEDEC_ID        0x9Fu
#define W25N_CMD_GET_FEATURE     0x0Fu
#define W25N_CMD_SET_FEATURE     0x1Fu
#define W25N_CMD_WRITE_ENABLE    0x06u
#define W25N_CMD_BLOCK_ERASE     0xD8u
#define W25N_CMD_PROG_DATA_LOAD  0x02u
#define W25N_CMD_PROG_EXECUTE    0x10u
#define W25N_CMD_PAGE_DATA_READ  0x13u
#define W25N_CMD_READ_DATA       0x03u
#define W25N_FEAT_PROTECT        0xA0u
#define W25N_FEAT_CONFIG         0xB0u
#define W25N_FEAT_STATUS         0xC0u
#define W25N_SR2_ECC_BUF         0x18u /* ECC-E=1 | BUF=1 */
#define W25N_STATUS_OIP          0x01u
#define W25N_STATUS_ECC_MASK     0x30u
#define W25N_STATUS_ECC_UNCORR   0x20u
#define W25N_JEDEC_WINBOND_MFR   0xEFu
#define W25N_JEDEC_DEV0          0xBAu
#define W25N_JEDEC_DEV1          0x21u
#define W25N_JEDEC_GD_MFR        0xC8u
#define W25N_JEDEC_GD_DEV        0x41u

#define NRF_GPIO_PIN(port, pin) (((uint32_t)(port) * 32u) + (uint32_t)(pin))

/* Rev 1.0 silicon pinmap (override via -DHKS_PINMUX_OVERRIDDEN) */
#ifndef HKS_PINMUX_OVERRIDDEN
/* SPIM4: U3 LSM6DSOXTR */
#define HKS_PIN_SPIM4_SCK        NRF_GPIO_PIN(0u, 8u)   /* P0.08 */
#define HKS_PIN_SPIM4_MOSI       NRF_GPIO_PIN(0u, 9u)   /* P0.09 */
#define HKS_PIN_SPIM4_MISO       NRF_GPIO_PIN(0u, 10u)  /* P0.10 */
#define HKS_PIN_CS_IMU_N         NRF_GPIO_PIN(0u, 11u)  /* P0.11 */
/* SPIM1: Removed U4 ADXL372 (NC on Rev 1.0) */
#define HKS_PIN_SPIM1_SCK        NRF_GPIO_PIN(0u, 19u)  /* P0.19 */
#define HKS_PIN_SPIM1_MOSI       NRF_GPIO_PIN(0u, 20u)  /* P0.20 */
#define HKS_PIN_SPIM1_MISO       NRF_GPIO_PIN(0u, 21u)  /* P0.21 */
#define HKS_PIN_CS_HIGHG_N       NRF_GPIO_PIN(0u, 22u)  /* P0.22 */
/* TWIM0: U5 MMC5603NJ (0x30) & U6 LPS22HHTR (0x5D) */
#define HKS_PIN_TWIM0_SDA        NRF_GPIO_PIN(1u, 2u)   /* P1.02 */
#define HKS_PIN_TWIM0_SCL        NRF_GPIO_PIN(1u, 3u)   /* P1.03 */
/* TWIM2 (contract alias TWIM1): U2 NPM1300-CAAA-R7 (0x6B) */
#define HKS_PIN_TWIM2_SDA        NRF_GPIO_PIN(0u, 23u)  /* P0.23 */
#define HKS_PIN_TWIM2_SCL        NRF_GPIO_PIN(0u, 24u)  /* P0.24 */
#define HKS_PIN_TWIM1_SDA        HKS_PIN_TWIM2_SDA
#define HKS_PIN_TWIM1_SCL        HKS_PIN_TWIM2_SCL
/* SPIM3 (contract alias QSPI): U7 W25N01GWZEIG */
#define HKS_PIN_SPIM3_MOSI       NRF_GPIO_PIN(0u, 13u)  /* P0.13 IO0/SI */
#define HKS_PIN_SPIM3_MISO       NRF_GPIO_PIN(0u, 14u)  /* P0.14 IO1/SO */
#define HKS_PIN_FLASH_WP_N       NRF_GPIO_PIN(0u, 15u)  /* P0.15 IO2 /WP held 1V8 */
#define HKS_PIN_FLASH_HOLD_N     NRF_GPIO_PIN(0u, 16u)  /* P0.16 IO3 /HOLD held 1V8 */
#define HKS_PIN_SPIM3_SCK        NRF_GPIO_PIN(0u, 17u)  /* P0.17 SCK */
#define HKS_PIN_FLASH_CS_N       NRF_GPIO_PIN(0u, 18u)  /* P0.18 FLASH_CS_N */
#define HKS_PIN_QSPI_SCK         HKS_PIN_SPIM3_SCK
#define HKS_PIN_QSPI_CSN         HKS_PIN_FLASH_CS_N
/* Interrupts, button & LEDs */
#define HKS_PIN_IMU_INT1         NRF_GPIO_PIN(0u, 4u)   /* P0.04 */
#define HKS_PIN_IMU_INT2         NRF_GPIO_PIN(0u, 5u)   /* P0.05 */
#define HKS_PIN_ADXL_INT1        NRF_GPIO_PIN(0u, 6u)   /* P0.06 (NC) */
#define HKS_PIN_ADXL_INT2        NRF_GPIO_PIN(0u, 7u)   /* P0.07 (NC) */
#define HKS_PIN_MAG_INT          NRF_GPIO_PIN(1u, 1u)   /* P1.01 (NC) */
#define HKS_PIN_BARO_INT         NRF_GPIO_PIN(1u, 4u)   /* P1.04 */
#define HKS_PIN_PMIC_INT         NRF_GPIO_PIN(1u, 5u)   /* P1.05 active-HIGH GPOIRQ, no pull */
#define HKS_PIN_BTN_USER_N       NRF_GPIO_PIN(1u, 6u)   /* P1.06 D2 BAT54WS + 100k PU */
#define HKS_PIN_SHPHLD_BTN       HKS_PIN_BTN_USER_N
#define HKS_PIN_LED_GREEN        NRF_GPIO_PIN(1u, 7u)   /* P1.07 LED_STATUS_G */
#define HKS_PIN_LED_RED          NRF_GPIO_PIN(1u, 8u)   /* P1.08 LED_STATUS_R */
#endif

static volatile uint64_t g_stub_mono_us = 0u;
static volatile uint32_t g_stub_p0_pin_cnf[32];
static volatile uint32_t g_stub_p1_out = 0u;
static volatile uint32_t g_stub_p1_pin_cnf[32];
static bool g_imu_init_done = false;
static bool g_mag_init_done = false;
static bool g_baro_init_done = false;
static bool g_pmic_init_done = false;
static bool g_highg_probed = false;
static bool g_highg_present = false;
static bool g_buck2_enabled = true;
static uint8_t g_led_mask = 0u;
static bool g_vbus_was_present = false;

static inline uintptr_t spi_bus_base(hks_hal_spi_bus_t bus) {
    return (bus == HKS_SPI_BUS_SPIM4_IMU)
               ? (uintptr_t)NRF5340_SPIM4_BASE
               : (uintptr_t)NRF5340_SPIM1_BASE;
}

static inline uintptr_t i2c_bus_base(hks_hal_i2c_bus_t bus) {
    return (bus == HKS_I2C_BUS_TWIM0_SENS)
               ? (uintptr_t)NRF5340_TWIM0_BASE
               : (uintptr_t)NRF5340_TWIM1_BASE;
}

static int stub_pmic_write(uint8_t base, uint8_t off, uint8_t val) {
    const uint8_t buf[3] = { base, off, val };
    return hks_hal_i2c_write_read(HKS_I2C_BUS_TWIM2_PMIC, HKS_NPM1300_ADDR7,
                                  buf, sizeof(buf), NULL, 0u);
}

static void stub_pmic_set_buck2(bool enable) {
    if (enable && !g_buck2_enabled) {
        if (stub_pmic_write(NPM1300_BUCK_BASE, NPM1300_BUCK2_ENASET, 0x01u) == 0) {
            g_buck2_enabled = true;
            hks_hal_delay_us(1000u);
        }
    } else if (!enable && g_buck2_enabled) {
        if (stub_pmic_write(NPM1300_BUCK_BASE, NPM1300_BUCK2_ENACLR, 0x01u) == 0) {
            g_buck2_enabled = false;
        }
    }
}

uint64_t hks_hal_time_us(void) {
    (void)NRF5340_RTC0_BASE;
    return g_stub_mono_us;
}

void hks_hal_delay_us(uint32_t us) {
    g_stub_mono_us += (uint64_t)us;
}

uint64_t hks_hal_device_id(void) {
    (void)NRF5340_FICR_BASE;
    return 0x484B533533343001ULL;
}

int hks_hal_spi_xfer(hks_hal_spi_bus_t bus, const uint8_t *tx, uint8_t *rx, size_t len) {
#if HKS_HIGHG_DNP
    if (bus == HKS_SPI_BUS_SPIM1_HIGHG) {
        (void)tx;
        (void)rx;
        (void)len;
        return -1;
    }
#endif
    (void)spi_bus_base(bus);
    (void)tx;
    (void)HKS_PIN_CS_IMU_N;
    (void)HKS_PIN_CS_HIGHG_N;
    if (rx != NULL && len > 0u) {
        memset(rx, 0, len);
    }
    return 0;
}

int hks_hal_i2c_write_read(hks_hal_i2c_bus_t bus, uint8_t addr7,
                           const uint8_t *tx, size_t tx_len,
                           uint8_t *rx, size_t rx_len) {
    (void)i2c_bus_base(bus);
    (void)addr7;
    (void)tx;
    (void)tx_len;
    (void)HKS_PIN_TWIM0_SCL;
    (void)HKS_PIN_TWIM1_SCL;
    if (rx != NULL && rx_len > 0u) {
        memset(rx, 0, rx_len);
    }
    return 0;
}

int hks_hal_imu_read_fifo(hks_imu_sample_t *out, size_t max_samples,
                          size_t *out_count, int16_t *temp_c_x100) {
    (void)out;
    (void)max_samples;
    (void)HKS_PIN_SPIM4_SCK;
    if (!g_imu_init_done) {
        const uint8_t probe_lsm[2] = { (uint8_t)(LSM6DSOX_REG_WHO_AM_I | 0x80u), 0x00u };
        uint8_t rx_id[2] = { 0u, 0u };
        if (hks_hal_spi_xfer(HKS_SPI_BUS_SPIM4_IMU, probe_lsm, rx_id, sizeof(probe_lsm)) != 0 ||
            rx_id[1] != LSM6DSOX_WHO_AM_I_VAL) {
            return -1;
        }
        const uint8_t cfg_c9[2]  = { LSM6DSOX_REG_CTRL9_XL,   0x02u };
        const uint8_t cfg_c4[2]  = { LSM6DSOX_REG_CTRL4_C,    0x04u };
        const uint8_t cfg_c3[2]  = { LSM6DSOX_REG_CTRL3_C,    0x44u };
        const uint8_t cfg_xl[2]  = { LSM6DSOX_REG_CTRL1_XL,   0x54u };
        const uint8_t cfg_g[2]   = { LSM6DSOX_REG_CTRL2_G,    0x5Cu };
        const uint8_t cfg_ff3[2] = { LSM6DSOX_REG_FIFO_CTRL3, 0x55u };
        const uint8_t cfg_ff4[2] = { LSM6DSOX_REG_FIFO_CTRL4, 0x06u };
        (void)hks_hal_spi_xfer(HKS_SPI_BUS_SPIM4_IMU, cfg_c9,  rx_id, 2u);
        (void)hks_hal_spi_xfer(HKS_SPI_BUS_SPIM4_IMU, cfg_c4,  rx_id, 2u);
        (void)hks_hal_spi_xfer(HKS_SPI_BUS_SPIM4_IMU, cfg_c3,  rx_id, 2u);
        (void)hks_hal_spi_xfer(HKS_SPI_BUS_SPIM4_IMU, cfg_xl,  rx_id, 2u);
        (void)hks_hal_spi_xfer(HKS_SPI_BUS_SPIM4_IMU, cfg_g,   rx_id, 2u);
        (void)hks_hal_spi_xfer(HKS_SPI_BUS_SPIM4_IMU, cfg_ff3, rx_id, 2u);
        (void)hks_hal_spi_xfer(HKS_SPI_BUS_SPIM4_IMU, cfg_ff4, rx_id, 2u);
        g_imu_init_done = true;
    }
    if (out_count != NULL) {
        *out_count = 0u;
    }
    if (temp_c_x100 != NULL) {
        *temp_c_x100 = 2000;
    }
    return 0;
}

bool hks_hal_highg_is_present(void) {
    if (!g_highg_probed) {
        (void)NRF5340_P0_BASE;
#if HKS_HIGHG_DNP
        g_highg_present = false;
#else
        const uint8_t tx_id[4] = { (uint8_t)((ADXL372_REG_DEVID_AD << 1) | 0x01u), 0x00u, 0x00u, 0x00u };
        uint8_t rx_id[4] = { 0u, 0u, 0u, 0u };
        g_highg_present = (hks_hal_spi_xfer(HKS_SPI_BUS_SPIM1_HIGHG, tx_id, rx_id, sizeof(tx_id)) == 0 &&
                           rx_id[1] == ADXL372_DEVID_AD_VAL && rx_id[3] == ADXL372_PARTID_VAL);
#endif
        if (!g_highg_present) {
            /* Removed U4 (ADXL372): disconnect all 6 NC pins cleanly */
            g_stub_p0_pin_cnf[HKS_PIN_ADXL_INT1 & 31u]  = NRF_PIN_CNF_DISCONNECTED;
            g_stub_p0_pin_cnf[HKS_PIN_ADXL_INT2 & 31u]  = NRF_PIN_CNF_DISCONNECTED;
            g_stub_p0_pin_cnf[HKS_PIN_SPIM1_SCK & 31u]  = NRF_PIN_CNF_DISCONNECTED;
            g_stub_p0_pin_cnf[HKS_PIN_SPIM1_MOSI & 31u] = NRF_PIN_CNF_DISCONNECTED;
            g_stub_p0_pin_cnf[HKS_PIN_SPIM1_MISO & 31u] = NRF_PIN_CNF_DISCONNECTED;
            g_stub_p0_pin_cnf[HKS_PIN_CS_HIGHG_N & 31u] = NRF_PIN_CNF_DISCONNECTED;
        }
        g_highg_probed = true;
    }
    return g_highg_present;
}

int hks_hal_highg_read_fifo(hks_high_g_sample_t *out, size_t max_samples,
                            size_t *out_count) {
    uint8_t rx[6];
    (void)HKS_PIN_SPIM1_SCK;
    if (out == NULL || out_count == NULL) {
        return -1;
    }
    *out_count = 0u;
    if (!hks_hal_highg_is_present()) {
        return 0;
    }
    if (max_samples > 0u && hks_hal_spi_xfer(HKS_SPI_BUS_SPIM1_HIGHG, NULL, rx, sizeof(rx)) == 0) {
        const uint16_t raw_x = (uint16_t)(((uint16_t)rx[0] << 8) | rx[1]);
        const uint16_t raw_y = (uint16_t)(((uint16_t)rx[2] << 8) | rx[3]);
        const uint16_t raw_z = (uint16_t)(((uint16_t)rx[4] << 8) | rx[5]);
        out[0].ax = hks_adxl372_unpack_i12(raw_x);
        out[0].ay = hks_adxl372_unpack_i12(raw_y);
        out[0].az = hks_adxl372_unpack_i12(raw_z);
        *out_count = 1u;
    }
    return 0;
}

int hks_hal_mag_read(int32_t *mx_raw, int32_t *my_raw, int32_t *mz_raw,
                     bool *set_reset_done) {
    if (!g_mag_init_done) {
        /* Park NC P1.01 (no INT on MMC5603NJ) */
        g_stub_p1_pin_cnf[HKS_PIN_MAG_INT & 31u] = NRF_PIN_CNF_DISCONNECTED;
        const uint8_t id_reg = MMC5603_REG_PRODUCT_ID;
        uint8_t prod_id = 0u;
        if (hks_hal_i2c_write_read(HKS_I2C_BUS_TWIM0_SENS, HKS_MMC5603NJ_ADDR7,
                                   &id_reg, 1u, &prod_id, 1u) != 0 ||
            prod_id != MMC5603_PRODUCT_ID_VAL) {
            return -1;
        }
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
        hks_hal_delay_us(2500u);
        const uint8_t st_reg = MMC5603_REG_STATUS1;
        uint8_t st = 0u;
        (void)hks_hal_i2c_write_read(HKS_I2C_BUS_TWIM0_SENS, HKS_MMC5603NJ_ADDR7, &st_reg, 1u, &st, 1u);
        (void)MMC5603_STATUS1_MEAS_M_DONE;
        g_mag_init_done = true;
    }
    uint8_t reg = MMC5603_REG_XOUT0;
    uint8_t rx[9] = {0};
    if (hks_hal_i2c_write_read(HKS_I2C_BUS_TWIM0_SENS, HKS_MMC5603NJ_ADDR7,
                               &reg, 1u, rx, sizeof(rx)) != 0) {
        return -1;
    }
    const uint32_t ux = ((uint32_t)rx[0] << 12) | ((uint32_t)rx[1] << 4) | ((uint32_t)(rx[6] >> 4) & 0x0Fu);
    const uint32_t uy = ((uint32_t)rx[2] << 12) | ((uint32_t)rx[3] << 4) | ((uint32_t)(rx[7] >> 4) & 0x0Fu);
    const uint32_t uz = ((uint32_t)rx[4] << 12) | ((uint32_t)rx[5] << 4) | ((uint32_t)(rx[8] >> 4) & 0x0Fu);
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
        const uint8_t id_reg = LPS22HH_REG_WHO_AM_I;
        uint8_t who_am_i = 0u;
        if (hks_hal_i2c_write_read(HKS_I2C_BUS_TWIM0_SENS, HKS_LPS22HH_ADDR7,
                                   &id_reg, 1u, &who_am_i, 1u) != 0 ||
            who_am_i != LPS22HH_WHO_AM_I_VAL) {
            return -1;
        }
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
    const uint32_t p_raw = (uint32_t)rx[0] | ((uint32_t)rx[1] << 8) | ((uint32_t)rx[2] << 16);
    const int16_t t_raw = (int16_t)((uint16_t)rx[3] | ((uint16_t)rx[4] << 8));
    if (pressure_pa_x64 != NULL) {
        *pressure_pa_x64 = (p_raw != 0u) ? (uint32_t)(((uint64_t)p_raw * 25ULL) / 16ULL) : 6484800u;
    }
    if (temp_c_x100 != NULL) {
        *temp_c_x100 = t_raw;
    }
    return 0;
}

int hks_hal_pmic_set_vbus_ilim_ma(uint16_t ma) {
    uint8_t code;
    if (ma < 200u) {
        code = 0x01u; /* 100 mA */
    } else if (ma >= 1500u) {
        code = 0x0Fu; /* 1500 mA */
    } else {
        code = (uint8_t)(ma / 100u);
    }
    if (stub_pmic_write(NPM1300_VBUSIN_BASE, NPM1300_VBUSIN_ILIM0, code) != 0) {
        return -1;
    }
    return stub_pmic_write(NPM1300_VBUSIN_BASE, NPM1300_VBUSIN_TASK_ILIM, 0x01u);
}

int hks_hal_pmic_enter_ship_mode(void) {
    const uint8_t vbus_reg[2] = { NPM1300_VBUSIN_BASE, NPM1300_VBUSIN_STATUS };
    uint8_t vbus_st = 0u;
    if (hks_hal_i2c_write_read(HKS_I2C_BUS_TWIM2_PMIC, HKS_NPM1300_ADDR7,
                               vbus_reg, sizeof(vbus_reg), &vbus_st, 1u) != 0 ||
        (vbus_st & 0x01u) != 0u) {
        return -1;
    }
    if (stub_pmic_write(NPM1300_SHIP_BASE, NPM1300_SHIP_SHPHLD_CFG,  0x03u) != 0 ||
        stub_pmic_write(NPM1300_SHIP_BASE, NPM1300_SHIP_TASK_STROBE, 0x01u) != 0) {
        return -1;
    }
    return stub_pmic_write(NPM1300_SHIP_BASE, NPM1300_SHIP_TASK_ENTER, 0x01u);
}

int hks_hal_pmic_read(hks_hal_pmic_info_t *info) {
    (void)NRF5340_P1_BASE;
    if (!g_pmic_init_done) {
        /* P1.05 PMIC_INT: active-HIGH push-pull GPOIRQ, NO pull-up (eliminates 138 uA leak) */
        g_stub_p1_pin_cnf[HKS_PIN_PMIC_INT & 31u] = NRF_PIN_CNF_INPUT_NOPULL;
        /* P1.06 BTN_USER_N: external R14=100k pull-up fitted -> no internal pull-up */
        g_stub_p1_pin_cnf[HKS_PIN_BTN_USER_N & 31u] = NRF_PIN_CNF_INPUT_NOPULL;
        if (stub_pmic_write(NPM1300_GPIO_BASE,     NPM1300_GPIO_PDEN0,      0x00u) != 0 ||
            stub_pmic_write(NPM1300_GPIO_BASE,     NPM1300_GPIO_MODE0,      0x05u) != 0 ||
            stub_pmic_write(NPM1300_BCHARGER_BASE, NPM1300_BCHG_ENABLECLR,  0x01u) != 0 ||
            stub_pmic_write(NPM1300_ADC_BASE,      NPM1300_ADC_NTCRSEL,     0x01u) != 0 ||
            stub_pmic_write(NPM1300_ADC_BASE,      NPM1300_ADC_TASK_AUTOTIM, 0x01u) != 0 ||
            stub_pmic_write(NPM1300_BCHARGER_BASE, NPM1300_BCHG_ISETMSB,    0x19u) != 0 ||
            stub_pmic_write(NPM1300_BCHARGER_BASE, NPM1300_BCHG_ISETLSB,    0x00u) != 0 ||
            stub_pmic_write(NPM1300_BCHARGER_BASE, NPM1300_BCHG_VTERM,      0x08u) != 0 ||
            stub_pmic_write(NPM1300_BCHARGER_BASE, NPM1300_BCHG_VTERMR,     0x06u) != 0 ||
            stub_pmic_write(NPM1300_BCHARGER_BASE, NPM1300_BCHG_CONFIG,     0x01u) != 0 ||
            stub_pmic_write(NPM1300_BCHARGER_BASE, NPM1300_BCHG_ENABLESET,  0x01u) != 0) {
            if (info != NULL) {
                info->pmic_status = (uint8_t)HKS_PMIC_I2C_ERR;
            }
            return -1;
        }
        if ((g_led_mask & (uint8_t)(HKS_LED_GREEN | HKS_LED_AMBER | HKS_LED_RED)) == 0u) {
            stub_pmic_set_buck2(false);
        }
        g_pmic_init_done = true;
    }
    if (info == NULL) {
        return -1;
    }

    (void)stub_pmic_write(NPM1300_ADC_BASE, NPM1300_ADC_TASK_VBAT, 0x01u);
    (void)stub_pmic_write(NPM1300_ADC_BASE, NPM1300_ADC_TASK_NTC,  0x01u);
    hks_hal_delay_us(1000u);

    uint8_t adc_reg[2] = { NPM1300_ADC_BASE, NPM1300_ADC_VBAT_MSB };
    uint8_t adc_rx[5] = {0};
    if (hks_hal_i2c_write_read(HKS_I2C_BUS_TWIM2_PMIC, HKS_NPM1300_ADDR7,
                               adc_reg, 2u, adc_rx, sizeof(adc_rx)) != 0) {
        info->pmic_status = (uint8_t)HKS_PMIC_I2C_ERR;
        return -1;
    }
    const uint16_t raw_v = (uint16_t)(((uint16_t)adc_rx[0] << 2) | (adc_rx[4] & 0x03u));
    const uint16_t mv = (uint16_t)(((uint32_t)raw_v * 5000u) / 1023u);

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
        if ((ntc_st & 0x09u) != 0u) {
            status |= (uint8_t)HKS_PMIC_THERM_WARN;
        }
    } else {
        status |= (uint8_t)HKS_PMIC_I2C_ERR;
    }
    g_vbus_was_present = vbus_present;

    if (hks_hal_i2c_write_read(HKS_I2C_BUS_TWIM2_PMIC, HKS_NPM1300_ADDR7,
                               chg_reg, 2u, &chg_st, 1u) == 0) {
        chg_ok = true;
        if ((chg_st & 0x1Cu) != 0u) {
            status |= (uint8_t)HKS_PMIC_CHARGING;
        }
        if ((chg_st & 0x02u) != 0u) {
            status |= (uint8_t)HKS_PMIC_CHARGE_DONE;
        }
        if ((chg_st & 0x40u) != 0u) {
            status |= (uint8_t)HKS_PMIC_THERM_WARN;
        }
    } else {
        status |= (uint8_t)HKS_PMIC_I2C_ERR;
    }

    info->vbatt_mv = mv;
    info->batt_temp_c_x100 = 2000;
    const bool batt_present = vbus_present ? (chg_ok && ((chg_st & 0x01u) != 0u))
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
    info->pmic_status = status;
    return 0;
}

static int stub_nand_spi_xfer(const uint8_t *tx, uint8_t *rx, size_t len) {
    (void)NRF5340_QSPI_BASE;
    (void)HKS_PIN_SPIM3_MOSI;
    (void)HKS_PIN_SPIM3_MISO;
    (void)HKS_PIN_FLASH_WP_N;
    (void)HKS_PIN_FLASH_HOLD_N;
    (void)HKS_PIN_QSPI_SCK;
    (void)HKS_PIN_QSPI_CSN;
    (void)tx;
    if (rx != NULL && len > 0u) {
        memset(rx, 0, len);
    }
    return 0;
}

static int stub_nand_wait_ready(uint8_t *sr3_out) {
    const uint8_t tx[3] = { W25N_CMD_GET_FEATURE, W25N_FEAT_STATUS, 0x00u };
    uint8_t rx[3] = { 0u, 0u, 0u };
    if (stub_nand_spi_xfer(tx, rx, sizeof(tx)) != 0) {
        return -1;
    }
    if ((rx[2] & W25N_STATUS_OIP) != 0u) {
        return -1;
    }
    if (sr3_out != NULL) {
        *sr3_out = rx[2];
    }
    return 0;
}

int hks_hal_nand_init(void) {
    /* W25N01GWZEIG 1-bit SPI NAND on SPIM3 (8 MHz, ID 12) with /WP & /HOLD held 1V8 */
    const uint8_t rst = W25N_CMD_RESET;
    if (stub_nand_spi_xfer(&rst, NULL, 1u) != 0) {
        return -1;
    }
    hks_hal_delay_us(2000u);

    const uint8_t id_tx[5] = { W25N_CMD_JEDEC_ID, 0x00u, 0x00u, 0x00u, 0x00u };
    uint8_t id_rx[5] = { 0u, 0u, 0u, 0u, 0u };
    if (stub_nand_spi_xfer(id_tx, id_rx, sizeof(id_tx)) != 0) {
        return -1;
    }
    const bool is_w25n01gw = (id_rx[2] == W25N_JEDEC_WINBOND_MFR &&
                              id_rx[3] == W25N_JEDEC_DEV0 &&
                              id_rx[4] == W25N_JEDEC_DEV1);
    const bool is_gd5f1gq5 = (id_rx[2] == W25N_JEDEC_GD_MFR &&
                              id_rx[3] == W25N_JEDEC_GD_DEV);
    if (!is_w25n01gw && !is_gd5f1gq5) {
        return -1;
    }

    const uint8_t unlock[3]  = { W25N_CMD_SET_FEATURE, W25N_FEAT_PROTECT, 0x00u };
    const uint8_t cfg_sr2[3] = { W25N_CMD_SET_FEATURE, W25N_FEAT_CONFIG,  W25N_SR2_ECC_BUF };
    if (stub_nand_spi_xfer(unlock, NULL, 3u) != 0 ||
        stub_nand_spi_xfer(cfg_sr2, NULL, 3u) != 0) {
        return -1;
    }
    return stub_nand_wait_ready(NULL);
}

int hks_hal_nand_read_page(uint16_t block, uint8_t page, uint16_t col,
                           uint8_t *buf, size_t len) {
    if (buf == NULL || len == 0u) {
        return -1;
    }
    const uint32_t row = ((uint32_t)block << 6) | (uint32_t)page;
    const uint8_t rd_cmd[4] = {
        W25N_CMD_PAGE_DATA_READ,
        (uint8_t)(row >> 16),
        (uint8_t)(row >> 8),
        (uint8_t)row
    };
    if (stub_nand_spi_xfer(rd_cmd, NULL, sizeof(rd_cmd)) != 0) {
        return -1;
    }
    uint8_t sr3 = 0u;
    if (stub_nand_wait_ready(&sr3) != 0 ||
        (sr3 & W25N_STATUS_ECC_MASK) >= W25N_STATUS_ECC_UNCORR) {
        return -1;
    }
    const uint8_t hdr[4] = { W25N_CMD_READ_DATA, (uint8_t)(col >> 8), (uint8_t)col, 0x00u };
    (void)stub_nand_spi_xfer(hdr, NULL, sizeof(hdr));
    memset(buf, 0xFF, len);
    return 0;
}

int hks_hal_nand_prog_page(uint16_t block, uint8_t page, uint16_t col,
                           const uint8_t *buf, size_t len) {
    (void)block;
    (void)page;
    (void)col;
    (void)buf;
    (void)len;
    (void)W25N_CMD_WRITE_ENABLE;
    (void)W25N_CMD_PROG_DATA_LOAD;
    (void)W25N_CMD_PROG_EXECUTE;
    return 0;
}

int hks_hal_nand_erase_block(uint16_t block) {
    (void)block;
    (void)W25N_CMD_BLOCK_ERASE;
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
    (void)NRF5340_USBD_BASE;
    return 0u;
}

size_t hks_hal_usb_cdc_read(uint8_t *buf, size_t max_len) {
    (void)buf;
    (void)max_len;
    return 0u;
}

size_t hks_hal_usb_cdc_write(const uint8_t *buf, size_t len) {
    (void)buf;
    return len;
}

bool hks_hal_usb_vbus_connected(void) {
    return false;
}

bool hks_hal_button_pressed(void) {
    (void)HKS_PIN_SHPHLD_BTN;
    return false;
}

void hks_hal_led_set(uint8_t color_mask) {
    /* LD1 = Green (P1.07 -> Q1A G1), LD2 = Red (P1.08 -> Q1B G2); AMBER drives both LD1+LD2 */
    const uint32_t g_pin = HKS_PIN_LED_GREEN & 31u;
    const uint32_t r_pin = HKS_PIN_LED_RED & 31u;
    const bool green_on = ((color_mask & (uint8_t)HKS_LED_GREEN) != 0u) ||
                          ((color_mask & (uint8_t)HKS_LED_AMBER) != 0u);
    const bool red_on   = ((color_mask & (uint8_t)HKS_LED_RED) != 0u) ||
                          ((color_mask & (uint8_t)HKS_LED_AMBER) != 0u);
    const bool any_on = green_on || red_on;
    g_led_mask = color_mask;
    if (any_on) {
        stub_pmic_set_buck2(true);
    }
    g_stub_p1_pin_cnf[g_pin] = NRF_PIN_CNF_STD_OUT;
    g_stub_p1_pin_cnf[r_pin] = NRF_PIN_CNF_STD_OUT;
    if (green_on) {
        g_stub_p1_out |= (1UL << g_pin);
    } else {
        g_stub_p1_out &= ~(1UL << g_pin);
    }
    if (red_on) {
        g_stub_p1_out |= (1UL << r_pin);
    } else {
        g_stub_p1_out &= ~(1UL << r_pin);
    }
    if (!any_on) {
        stub_pmic_set_buck2(false);
    }
}
