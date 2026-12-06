# Hockey Sensor Rev 1.0 — Board Bring-Up & Firmware Flashing Guide

This guide walks through safe initial hardware bring-up, rail verification, firmware building and flashing, functional testing, and LiPo battery commissioning for the **Hockey Sensor Rev 1.0 PCBA** (`nRF5340-QKAA` + `NPM1300-CAAA-R7` + `LSM6DSOXTR` + `MMC5603NJ` + `LPS22HHTR` + `W25N01GWZEIG`).

> [!TIP]
> **Interactive Companion App:** Run the local bring-up wizard (`python3 -m tools.bringup_app`) alongside this guide to log measurements, test BLE / USB connectivity, download and verify `.hks` sessions, and run guided physical motion & sensor-axis checks automatically.

---

## 0. Required Equipment & Critical Warnings

### Equipment
- **SWD Debugger with 1.8 V Level Shifting:** Segger J-Link BASE/EDU/PLUS (with `VTref` connected) or an **nRF5340-DK** (`P19` Debug Out with `VTG` sense).
- **Programming Cable:** Tag-Connect **TC2050-IDC-NL** (10-pin, 1.27 mm pitch, no-legs pogo cable) + 10-pin Cortex-M adapter for `J2`.
- **Digital Multimeter (DMM):** Continuity / resistance mode + DC voltage mode.
- **USB-C Cable & Host Computer (macOS/Linux/Windows):** Preferably through a USB current meter or current-limited USB hub for first power-on.
- **LiPo Battery (Phase 6 only):** 3.7 V nominal `450 mAh` (`502535`) single-cell LiPo with integrated protection PCB and **10 kΩ (`B ≈ 3380 K`) NTC thermistor** (3-wire: `+VBAT`, `NTC`, `GND`).
- **Host Toolchain:** Nordic **nRF Connect SDK (NCS)** (`west`, `nrfjprog` / `nrfutil`), Python 3.11+ (`bleak` for native BLE).

> [!CAUTION]
> **1.8 V Logic Domain Only!**
> All MCU and debug pins on `J2` operate at **`1.8 V`** (`VDD_1V8`), **NOT 3.3 V**.
> - **Do NOT** connect a fixed 3.3 V ST-Link, DAP-Link, or USB-UART adapter to `J2` or any GPIO.
> - Confirm your J-Link or nRF5340-DK senses target voltage from `J2.1` (`VDD_1V8`) and drives `SWDIO`/`SWDCLK`/`NRESET` at `1.8 V`.
> - **Do NOT** attach the LiPo battery to `BT1` until **Phase 6** (after rails, flashing, and USB-only bring-up pass).

---

## 1. Phase 1 — Visual Inspection & Unpowered Short Check

Before applying any power:

1. **Microscope / Loupe Visual Check:**
   - Inspect `U1` (`nRF5340-QKAA`), `U2` (`NPM1300-CAAA-R7` WLCSP-35), `U3` (`LSM6DSOXTR`), `U5` (`MMC5603NJ` WLCSP-4), `U6` (`LPS22HHTR`), `U7` (`W25N01GWZEIG`), and `J1` (USB-C) for solder bridges, tombstoning, or shifted packages.
   - Verify `A1` (2.4 GHz chip antenna `2450AT18B100`), `Y1` (32 MHz crystal), and `Y2` (32.768 kHz crystal) orientation and clean fillets.
   - Verify `LD1` (Green, `(138.80, 113.00)`) and `LD2` (Red, `(138.80, 114.60)`): **Pin 1 = Cathode (left)**, **Pin 2 = Anode (right)**.
   - Confirm `BT1` pads are clean and unpopulated (no battery connected yet).

2. **Unpowered Rail Resistance to `GND` (DMM in Ω mode, Black probe on `J2.3` or `BT1.3`):**

| Net | Probe Point (Top Side) | Expected Resistance to GND | Fail Criterion |
|---|---|---|---|
| `/VBUS_5V` | `C19.1` | `> 10 kΩ` (rises as cap charges) | `< 100 Ω` (dead short) |
| `/VBUSOUT` | `C31.1` or `C34.1` | `> 10 kΩ` | `< 100 Ω` |
| `/VSYS` | `C29.1` | `> 10 kΩ` | `< 100 Ω` |
| `/VDD_1V8` | `C20.1` or `J2.1` | `> 1 kΩ` (typically `> 5 kΩ`) | `< 50 Ω` |
| `/VDD_3V0` | `C21.1` | `> 5 kΩ` | `< 100 Ω` |
| `/VBAT` | `BT1.1` (`122.50, 115.50`) | `> 10 kΩ` | `< 100 Ω` |
| `/PMIC_NTC` | `BT1.2` | `> 10 kΩ` (open before LiPo attach) | `< 100 Ω` |

> [!WARNING]
> If any rail measures `< 50 Ω` to `GND`, **STOP** and locate the solder bridge or reversed component before applying power.

---

## 2. Phase 2 — First Power-On (USB-C Only, No Battery)

1. Leave `BT1` **disconnected**.
2. Plug a USB-C cable into `J1` (ideally through a USB current meter).
3. **Check Input Current:** A blank `nRF5340` board powered from USB should draw **`< 35 mA`** (typically `10–25 mA`). If current spikes `> 100 mA` or any IC warms up immediately, unplug immediately.
4. **Verify Power Rails (DMM DC Volts, Black probe on `J2.3` GND):**

| Net | Probe Point | Expected Voltage | Pass Tolerance | Notes |
|---|---|---|---|---|
| `/VBUS_5V` | `C19.1` | `5.00 V` | `4.75 – 5.25 V` | USB-C VBUS input |
| `/VBUSOUT` | `C31.1` / `C34.1` | `4.95 V` | `4.65 – 5.25 V` | NPM1300 VBUS switch output |
| `/VSYS` | `C29.1` | `~4.2 – 5.0 V` | `3.60 – 5.25 V` | System rail powered from VBUS |
| `/VDD_1V8` | `C20.1` / `J2.1` | **`1.80 V`** | **`1.75 – 1.85 V`** | `BUCK1` main logic & sensor rail (`R1=240 kΩ`) |
| `/VDD_3V0` | `C21.1` | **`3.00 V`** | **`2.90 – 3.10 V`** | `BUCK2` LED rail (`R2=150 kΩ`, POR-enabled until FW gates it) |
| `/NRESET` | `J2.10` | **`1.80 V`** | **`1.70 – 1.85 V`** | Released (HIGH) |

---

## 3. Phase 3 — Building the Production Firmware

The Rev 1.0 Zephyr / nRF Connect SDK application lives in `firmware/app/`. It configures:
- Internal load capacitors for `Y1` (`32 MHz`, `15.0 pF`) and `Y2` (`32.768 kHz`, `9 pF`) — no external crystal load caps on Rev 1.0.
- Internal `VREGMAIN` & `VREGRADIO` DC/DC converters (`L3`/`L4` 10 µH), `VREGH` disabled (Normal Voltage Mode `1.8 V`).
- `U3` `LSM6DSOXTR` (`SPIM4`, 208 Hz, ±16 g, ±2000 dps), `U5` `MMC5603NJ` (`TWIM0` `0x30`, 50 Hz, 20-bit auto SET/RESET), `U6` `LPS22HHTR` (`TWIM0` `0x5D`, 25 Hz), `U2` `NPM1300-CAAA-R7` (`TWIM2` `0x6B`), `U7` `W25N01GWZEIG` (`SPIM3`, 1-bit SPI SLC NAND with on-die ECC).
- `U4` (`ADXL372`) disabled via `HKS_HIGHG_DNP=1` and `&spi1 { status = "disabled"; }`.
- USB CDC-ACM (`"hockey_sensor"`, `CONFIG_CONSOLE=n` for clean binary `0xAA55`/`0x55AA` framing) and BLE 5.3 NUS (`"hockey_sensor"`, `MTU=247`, dual-core `hci_ipc`).

From an activated **nRF Connect SDK (v2.6–v2.9+)** environment:

```bash
cd /path/to/hockey_sensor/firmware/app

west build -p always -b nrf5340dk_nrf5340_cpuapp -- \
  -DDTC_OVERLAY_FILE="$PWD/boards/nrf5340_hks_cpuapp.overlay" \
  -Dhci_ipc_DTC_OVERLAY_FILE="$PWD/child_image/hci_ipc.overlay"
```

*(Note: On NCS v3.x / Zephyr 4.x with sysbuild, use `-b nrf5340dk/nrf5340/cpuapp` and pass the matching overlay flags. Both NCS v2.x Kconfig and NCS v3.x DTS crystal/regulator settings are already included in `prj.conf` and `nrf5340_hks_cpuapp.overlay`.)*

The build outputs `build/zephyr/merged_domains.hex` (containing both the Application Core firmware and the Network Core BLE `hci_ipc` image).

---

## 4. Phase 4 — SWD Connection, Unlock & Flashing

### `J2` Tag-Connect Pinout (`(125.20, 83.10)` Top Side)

| `J2` Pin | Net | Function |
|---|---|---|
| `1` | `/VDD_1V8` | Target voltage sense (`VTref = 1.8 V`) |
| `2` | `/SWDIO` | SWD Bidirectional Data |
| `3` | `/GND` | Ground |
| `4` | `/SWDCLK` | SWD Clock |
| `5` | `/GND` | Ground |
| `6–8` | `NC` | Not connected |
| `9` | `/GND` | Ground |
| `10` | `/NRESET` | Active-low MCU Reset |

### Step 4.1 — Connect & Recover Virgin `nRF5340`
Factory-fresh `nRF5340` chips ship with **APPROTECT enabled** on both cores. Recover **Network Core first**, then **Application Core**:

```bash
# 1. Confirm J-Link sees target at ~1.8 V
nrfjprog --ids

# 2. Unlock Network Core (BLE controller) FIRST
nrfjprog --family NRF53 --coprocessor CP_NETWORK --recover

# 3. Unlock Application Core SECOND
nrfjprog --family NRF53 --coprocessor CP_APPLICATION --recover
```

### Step 4.2 — Flash Both Cores & Reset

```bash
# Option A: via west (from firmware/app)
west flash

# Option B: directly with nrfjprog using merged_domains.hex
nrfjprog --family NRF53 --program build/zephyr/merged_domains.hex --chiperase --verify --reset
```

---

## 5. Phase 5 — Initial Functional Bring-Up (USB-Only, No Battery)

After `nrfjprog --reset`, remove the Tag-Connect pogo cable and verify each subsystem:

1. **LED Boot Status (`LD1` Green, `LD2` Red):**
   - **Solid Amber** (`LD1` + `LD2` ON): **PASS** — `W25N01GWZEIG` NAND JEDEC ID (`0xEF 0xBA 0x21`) verified, flash log mounted, idle & ready.
   - **1 Hz Red Blink** (`500 ms` ON / `500 ms` OFF): **FAULT** — NAND init or flash log mount failed (`SPIM3` wiring, `/WP`, `/HOLD`, or `U7` soldering).
2. **USB CDC-ACM Enumeration:**
   - macOS: `ls /dev/cu.usbmodem*` shows a new CDC-ACM device (product string `"hockey_sensor"`).
   - Linux: `/dev/ttyACM0`.
   - Note: `CONFIG_CONSOLE=n` is intentional — the USB port speaks the binary `0xAA55`/`0x55AA` protocol (no ASCII boot text).
3. **BLE Advertising & Protocol Check:**
   - Launch the local bring-up app (`python3 -m tools.bringup_app`) and open `http://localhost:8010`.
   - Scan for BLE device **`hockey_sensor`** (advertising Nordic UART Service `6e400001-b5a3-f393-e0a9-e50e24dcca9e`).
   - Connect and run **GET_DEVICE_STATUS (`0x06`)** + **SET_UTC_TIME (`0x07`)** + **LIST_SESSIONS (`0x01`)**.
   - Confirm `fw_version = 0x01000000`, `hw_rev = 0x0100`, `pmic_status` has `VBUS_PRESENT (bit 0)` set, and `flash_free_kb > 120000`.
4. **Button (`SW1`) & Recording Smoke Test:**
   - Press `SW1` (`(139.50, 109.20)`) briefly (`~100–500 ms`, `< 3 s`).
   - LED switches from **Solid Amber** → **Solid Green** (recording active).
   - Perform the guided sensor motion checks in the bring-up app (flat stationary, orientation tilts, axis rotations, magnetometer 360° sweep).
   - Press `SW1` briefly again → LED returns to **Solid Amber** (session closed & footer written).
   - Use the bring-up app to **Download, Verify (`ACK_VERIFY` CRC32 + SHA-256), and Inspect** the recorded `.hks` session against expected Frame S sensor responses.

---

## 6. Phase 6 — LiPo Battery Attach, Charging & Ship Mode Verification

Only proceed once Phases 1–5 pass completely.

1. **Unplug USB-C** before soldering/connecting the LiPo cell.
2. **Double-Check Battery Polarity & NTC Before Connecting `BT1` (`(122.50, 115.50)`):**
   - `BT1.1` = **`/VBAT`** (Red `+`, `3.0–4.2 V`)
   - `BT1.2` = **`/PMIC_NTC`** (Yellow/White, `~10 kΩ` to `GND` at `25 °C`)
   - `BT1.3` = **`/GND`** (Black `-`)
   - Verify with a DMM **before** attaching: `+VBAT` to `GND` is `+3.5` to `+4.2 V` (not reversed!), and `NTC` to `GND` is `~8–12 kΩ` at room temperature.
3. **Connect LiPo to `BT1`:**
   - Note: A fresh `NPM1300` may remain in Ship Mode until woken by a brief `SW1` press or USB-C plug-in.
   - Wake the board → LED turns **Solid Amber** running purely on battery.
   - Connect over BLE (`hockey_sensor`) and verify `GET_DEVICE_STATUS`: `vbatt_mv` matches your DMM reading within `±30 mV`, `FG_VALID (bit 6)` is set, `NTC_FAULT (bit 3)` is clear, and `VBUS_PRESENT (bit 0)` is clear.
4. **Verify USB Charging & `500 mA` VBUS ILIM:**
   - Plug in USB-C with a partially discharged battery (`< 4.05 V`).
   - Firmware automatically raises `NPM1300` VBUS input limit to `500 mA` and enables `224 mA` CC / `4.20 V` CV JEITA charging.
   - Confirm USB draw rises to `~230–260 mA` and `GET_DEVICE_STATUS` shows `VBUS_PRESENT (bit 0)` + `CHARGING (bit 1)` set (or `CHARGE_DONE (bit 2)` if battery is already at `4.20 V`).
5. **Verify Ship Mode (`SW1` 3-Second Hold):**
   - Unplug USB-C.
   - Press and hold `SW1` for **≥ 3 seconds**.
   - Observe **3 quick Red blinks** (`100 ms` ON / `100 ms` OFF), then LEDs turn OFF (`BUCK2` gated off) and `NPM1300` enters Ship Mode.
   - Probe `C20.1` (`/VDD_1V8`) and `C21.1` (`/VDD_3V0`): both drop to **`0.00 V`**.
   - Press `SW1` briefly (or plug in USB-C) to confirm clean wake-up back to **Solid Amber**.

---

## 7. Quick Troubleshooting

| Symptom | Likely Cause | Check / Fix |
|---|---|---|
| `VDD_1V8` is `0 V` with USB plugged in | `U2` solder bridge/open, or `U2` in Ship Mode/thermal shutdown | Check `VBUS_5V` (`C19.1`) and `VSYS` (`C29.1`); press `SW1` briefly; inspect `U2` WLCSP-35 solder balls & `R1=240 kΩ` |
| `nrfjprog` cannot connect | `VTref` missing, 3.3 V probe mismatch, or `APPROTECT` locked | Verify `J2.1 = 1.80 V`, use 1.8 V-capable J-Link, run `--coprocessor CP_NETWORK --recover` before `CP_APPLICATION` |
| **1 Hz Red Blink** after flashing | `U7` (`W25N01GWZEIG`) init failed | Verify `U7` orientation/EP solder, `SPIM3` pins (`P0.13/14/17/18`), `/WP` (`P0.15`) & `/HOLD` (`P0.16`) at `1.8 V` |
| USB doesn't enumerate | `J1` D+/D- bridge, `D1` ESD short, or `Y1` 32 MHz HFXO not oscillating | Inspect `J1`, `D1`, `R11`/`R12`, and `Y1` solder joints; confirm `CONFIG_SOC_HFXO_CAP_INTERNAL=y` |
| BLE doesn't advertise | Network Core `hci_ipc` not flashed or `Y2`/`A1` RF issue | Ensure `merged_domains.hex` (both cores) was flashed and `CP_NETWORK` was recovered |
| `NTC_FAULT` set / won't charge | Missing or wrong-value NTC on `BT1.2` | Confirm `~10 kΩ` between `BT1.2` and `BT1.3` at `25 °C` |
| Mag or Baro reads zero / `FRESH` bit clear | `TWIM0` (`P1.02`/`P1.03`) pull-up or `U5`/`U6` solder fault | Verify `1.8 V` on `I2C0_SDA`/`I2C0_SCL` (`R3`/`R4`), check `U5` (`0x30`) WLCSP-4 and `U6` (`0x5D`) HLGA-10 fillets |
