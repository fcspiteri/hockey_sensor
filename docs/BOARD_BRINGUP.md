# Hockey Sensor Rev 1.0 — Board Bring-Up & Firmware Flashing Guide

This guide walks through safe initial hardware bring-up, rail verification, firmware building and flashing, functional testing, and LiPo battery commissioning for the **Hockey Sensor Rev 1.0 PCBA** (`nRF5340-QKAA` + `NPM1300-CAAA-R7` + `LSM6DSOXTR` + `MMC5603NJ` + `LPS22HHTR` + `W25N01GWZEIG`).

> [!TIP]
> **Interactive Companion App:** Run the local bring-up wizard (`python3 -m tools.bringup_app`) alongside this guide to log measurements, test BLE / USB connectivity, download and verify `.hks` sessions, and run guided physical motion & sensor-axis checks automatically.

---

## 0. Required Equipment, Bring-Up BOM & Critical Warnings

The recommended bring-up setup replaces the ~\$1,070 J-Link BASE + Tag-Connect + bench-tool baseline with a **~\$102–\$110** kit centered on the **Nordic `nRF54L15-DK`** (`P19` Debug Out). It gives you an official SEGGER J-Link OB debugger with native `1.8–3.6 V` level shifting, full dual-core `nRF5340` APPROTECT recovery, `nrfutil` / `west flash` support, SEGGER RTT live logging, and VS Code step-debugging.

### Core Bring-Up Equipment BOM

| Item | Recommended Part / Spec | Approx. Cost | Where to Buy / Part Numbers | Role in Bring-Up |
|---|---|---:|---|---|
| **SWD Debugger (`1.8 V`-Safe)** | **Nordic `nRF54L15-DK`** (onboard SEGGER J-Link OB on `P19` Debug Out; native `1.8–3.6 V` level shifting via `SWD0_VTG` + auto-select via `P19.3 SWD0_SELECT`) | ~\$39 | [Nordic](https://www.nordicsemi.com/Products/Development-hardware/nRF54L15-DK) · [DigiKey `1490-NRF54L15-DK-ND`](https://www.digikey.com/en/products/result?keywords=1490-NRF54L15-DK-ND) · [Mouser `949-NRF54L15-DK`](https://www.mouser.com/c/?q=949-NRF54L15-DK) | Unlocks `APPROTECT`, flashes `merged_domains.hex`, provides SEGGER RTT logs & VS Code debug |
| **SWD Ribbon Cable** | **Adafruit `#1675`** 10-pin 2×5 Socket-Socket `1.27 mm` IDC Cable (`150 mm`) | ~\$2.95 | [Adafruit `#1675`](https://www.adafruit.com/product/1675) · [DigiKey `1528-2009-ND`](https://www.digikey.com/en/products/result?keywords=1528-2009-ND) | Plugs into `nRF54L15-DK` `P19`; cut one end to `<= 6 cm` and solder 5 wires to `J2` (or pair with `#2743` breakout below) |
| **SWD Breakout *(optional)*** | **Adafruit `#2743`** SWD 2×5 `1.27 mm` Cable Breakout Board | ~\$2.95 | [Adafruit `#2743`](https://www.adafruit.com/product/2743) · [DigiKey `1528-2743-ND`](https://www.digikey.com/en/products/result?keywords=1528-2743-ND) | Lets you keep the `#1675` ribbon uncut and run short (`<= 5 cm`) `30 AWG` wires from the breakout to `J2` |
| **Hookup Wire & Strain Relief** | **`30 AWG` Kynar wire-wrap wire** + **`10 mm` Kapton polyimide tape** | ~\$8–\$12 | [Adafruit `#4730`](https://www.adafruit.com/product/4730) · [DigiKey Jonard 30 AWG](https://www.digikey.com/en/products/result?keywords=Jonard+30+AWG+Kynar) · [Amazon Kapton Tape](https://www.amazon.com/s?k=kapton+polyimide+tape+10mm) | Low-mass pigtail wires soldered to `J2` pads; Kapton tape prevents pad lift |
| **Digital Multimeter (DMM)** | Auto-ranging DMM with `Ω` + `±10 mV` DCV accuracy (**ANENG AN8008** or **UNI-T UT136B+ / UT33D+**) | ~\$20–\$30 | [Amazon ANENG AN8008](https://www.amazon.com/s?k=ANENG+AN8008+multimeter) · [Amazon UNI-T UT136B+](https://www.amazon.com/s?k=UNI-T+UT136B+multimeter) | Phase 1 short checks (`Ω`), Phase 2 rail checks (`1.80 V` / `3.00 V`), Phase 6 battery & NTC checks |
| **Fine Needle-Tip DMM Probes** | Sharp needle-point test leads (`4 mm` shrouded banana plugs) | ~\$6–\$12 | [DigiKey Needle Probes](https://www.digikey.com/en/products/result?keywords=needle+probe+test+leads) · [Amazon Needle Test Leads](https://www.amazon.com/s?k=sharp+needle+tip+multimeter+test+leads) | Required to probe `0402`/`0603` capacitors (`C19`, `C20`, `C21`, `C31`) safely without shorting adjacent pads |
| **USB-C Inline Power Meter** | **Adafruit `#6271`** Mini OLED USB-C Power Analyzer *(or generic `KWS-MX23`)* | ~\$14.95 | [Adafruit `#6271`](https://www.adafruit.com/product/6271) · [DigiKey `1528-6271-ND`](https://www.digikey.com/en/products/result?keywords=1528-6271-ND) | Monitors live USB draw in Phase 2 (`10–25 mA` blank) and Phase 6 (`105–125 mA` charging) |
| **Sacrificial USB 2.0 Hub** | Basic 4-port USB 2.0 hub (unpowered or cheap powered hub) | ~\$6–\$8 | [Amazon Basic USB 2.0 Hub](https://www.amazon.com/s?k=basic+USB+2.0+4-port+hub) | Protects your host computer's USB-C port during first power-on smoke testing |
| **Visual Inspection Optic** | **10×–20× Achromatic Triplet Jeweler's Loupe** *(or entry USB digital microscope ~\$30)* | ~\$15–\$30 | [Amazon 10× Triplet Loupe](https://www.amazon.com/s?k=10x+triplet+jewelers+loupe) · [Amazon USB Microscope](https://www.amazon.com/s?k=USB+digital+microscope+SMD+soldering) | Phase 1 inspection of `0402` joints, `J1` USB-C pins, `U1` aQFN-94, `A1`, `Y1`/`Y2`, and `LD1`/`LD2` polarity |
| **LiPo Battery (Phase 6 only)** | **`402025` `3.7 V` `200 mAh`** single-cell LiPo with integrated protection PCM + **`10 kΩ` (`B ≈ 3380 K`) 3-wire NTC** (`+VBAT`, `NTC`, `GND`) | ~\$6–\$10 | [Amazon 402025 3-wire NTC LiPo](https://www.amazon.com/s?k=402025+3.7V+200mAh+3+wire+NTC+LiPo) | Phase 6 battery, JEITA charging (`100 mA` `0.5 C`), fuel-gauge, and Ship Mode verification *(for room-temp bench bring-up only, a 2-wire `3.7 V` cell + temporary `10 kΩ` resistor across `BT1.2–BT1.3` works, but a cell-mounted NTC is mandatory for rink/field use)* |

> [!TIP]
> **Single-Order Consolidation:** `nRF54L15-DK` (`1490-NRF54L15-DK-ND`), SWD ribbon (`1528-2009-ND`), SWD breakout (`1528-2743-ND`), USB-C meter (`1528-6271-ND`), `30 AWG` wire, and needle DMM probes can all be placed in a single DigiKey cart to minimize shipping cost.

### Optional / Scaling Equipment & Host Toolchain

| Item | Notes | Approx. Cost | Where to Buy |
|---|---|---:|---|
| **Tag-Connect `TC2050-IDC-NL-050-ALL`** + 3D-printed clip | Recommended only if flashing **5+ boards** without soldering `J2` wires. Connects directly to `nRF54L15-DK` `P19` (`1.27 mm` pitch, all 10 pins wired straight through — no adapter needed). Avoid standard `TC2050-IDC-NL` (`2.54 mm` end) unless paired with `TC2050-ARM2010`. | ~\$60–\$70 | [Tag-Connect `TC2050-IDC-NL-050-ALL`](https://www.tag-connect.com/product/tc2050-idc-nl-050-all) · [Printables TC2050 Clip](https://www.printables.com/search/models?q=TC2050+clip) |
| **Fine-Tip Soldering Iron** *(if not on bench)* | Needed to solder `J2` bring-up pigtail and `BT1` battery leads (**Pinecil V2** USB-C PD iron) | ~\$26–\$35 | [Pine64 Pinecil V2](https://pine64.com/product/pinecil-smart-mini-portable-soldering-iron/) |
| **Host Software Toolchain** | Nordic **nRF Connect SDK (NCS v2.6–v3.x)** (`west`, `nrfutil` with `device` command; legacy `nrfjprog` optional), **SEGGER J-Link Software** (RTT Viewer), **Python 3.11+** (`bleak` for native BLE) | Free | [Nordic nRF Connect SDK](https://www.nordicsemi.com/Products/Development-software/nRF-Connect-SDK) · [nRF Util](https://www.nordicsemi.com/Products/Development-tools/nRF-Util) |

> [!CAUTION]
> **1.8 V Logic Domain Only (`AbsMax = 2.1 V`)!**
> All MCU and debug pins on `J2` operate at **`1.8 V`** (`VDD_1V8`), **NOT 3.3 V**.
> - **Recommended (`nRF54L15-DK` `P19`):** Natively senses `J2.1` (`VDD_1V8`) on `SWD0_VTG` (`P19.1`) and automatically activates external Debug Out when `J2.3` (`GND`) pulls `P19.3` (`SWD0_SELECT`) LOW.
> - **Do NOT** connect fixed `3.3 V` probes (`Raspberry Pi Debug Probe`, `ST-Link V2` clones, `nRF52840-DK`, `J-Link EDU Mini V1 Micro-USB`, or generic `3.3 V` USB-UART/DAP-Link adapters) to `J2` or any GPIO.
> - **Warning on `nRF5340-DK`:** Unlike `nRF54L15-DK`, an unmodified `nRF5340-DK` runs its debug domain at **`3.0 V`** by default and requires solder-bridge modification (e.g., `SB19` / matching `VDD` to `1.8 V`) before connecting `P19` to a `1.8 V` board.
> - **Warning on `J-Link EDU Mini`:** Only **V2 (USB-C)** supports `1.8 V`; **V1 (Micro-USB)** is fixed `3.3 V`.
> - **Do NOT** attach the LiPo battery to `BT1` until **Phase 6** (after rails, flashing, and USB-only bring-up pass).
> - **WLCSP Ambient Light Sensitivity (`U2` & `U5`):** Per Nordic `nPM1300` PS §5.2 (p. 19), unencapsulated WLCSP silicon sidewalls (`U2` `NPM1300-CAAA-R7` & `U5` `MMC5603NJ`) are photosensitive to intense bench/microscope illumination. Shield bare boards from direct LED lamps during rail/sleep-current tests before **opaque black capillary epoxy underfill** (`Loctite 3513` / `Namics U8410`) is applied.

---

## 1. Phase 1 — Visual Inspection & Unpowered Short Check

Before applying any power:

1. **Loupe / Microscope Visual Check:**
   - Inspect `U1` (`nRF5340-QKAA`), `U2` (`NPM1300-CAAA-R7` WLCSP-35), `U3` (`LSM6DSOXTR`), `U5` (`MMC5603NJ` WLCSP-4), `U6` (`LPS22HHTR`), `U7` (`W25N01GWZEIG`), and `J1` (USB-C) for solder bridges, tombstoning, or shifted packages.
   - Verify `A1` (2.4 GHz chip antenna `RFANT3216120A5T`), `Y1` (32 MHz crystal), and `Y2` (32.768 kHz crystal) orientation and clean fillets.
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
2. Plug a USB-C cable into `J1` through your **sacrificial USB 2.0 hub** and **inline USB-C current meter**.
3. **Check Input Current:** A blank `nRF5340` board powered from USB should draw **`< 35 mA`** (typically `10–25 mA`). If current spikes `> 100 mA` or any IC warms up immediately, unplug immediately.
4. **Verify Power Rails (DMM DC Volts, Black probe on `J2.3` GND):**

| Net | Probe Point | Expected Voltage | Pass Tolerance | Notes |
|---|---|---|---|---|
| `/VBUS_5V` | `C19.1` | `5.00 V` | `4.75 – 5.25 V` | USB-C VBUS input |
| `/VBUSOUT` | `C31.1` / `C34.1` | `4.95 V` | `4.65 – 5.25 V` | NPM1300 VBUS switch output |
| `/VSYS` | `C29.1` | `~4.2 – 5.0 V` | `3.60 – 5.25 V` | System rail powered from VBUS |
| `/VDD_1V8` | `C20.1` / `J2.1` | **`1.80 V`** | **`1.75 – 1.85 V`** | `BUCK1` main logic & sensor rail (`R1=47 kΩ`) |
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

### `J2` Tag-Connect Pinout (`(125.20, 83.10)` Top Side) → `nRF54L15-DK` `P19`

| `J2` Pin | Net | Function | `nRF54L15-DK` `P19` Pin / Role | Required for 5-Wire Pigtail? |
|---|---|---|---|---|
| `1` | `/VDD_1V8` | Target voltage sense (`VTref = 1.8 V`) | `P19.1` (`SWD0_VTG`, sense input) | **Yes** |
| `2` | `/SWDIO` | SWD Bidirectional Data | `P19.2` (`SWD0_SWDIO`) | **Yes** |
| `3` | `/GND` | Ground | `P19.3` (`SWD0_SELECT` — pulling LOW activates Debug Out) | **Yes** |
| `4` | `/SWDCLK` | SWD Clock | `P19.4` (`SWD0_SWDCLK`) | **Yes** |
| `5` | `/GND` | Ground | `P19.5` (`GND`) | Optional (tie `P19.3`+`P19.5` or wire `J2.3`→`P19.3`) |
| `6–8` | `NC` | Not connected | `P19.6–P19.8` | No |
| `9` | `/GND` | Ground | `P19.9` (`GND` / `GNDDetect`) | No |
| `10` | `/NRESET` | Active-low MCU Reset | `P19.10` (`SWD0_RESET`) | **Yes** |

### Step 4.0 — Wire `nRF54L15-DK` `P19` to `J2`

- **Method A (Recommended Low-Cost — Soldered 5-Wire Pigtail):**
  1. Cut one end of **Adafruit `#1675`** (`1.27 mm` 10-pin IDC ribbon) to **`<= 6 cm`** total length (or plug an uncut ribbon into **Adafruit `#2743`** breakout and run `<= 5 cm` `30 AWG` Kynar wires). Keep SWD wires short because `1.8 V` logic has tighter noise margins than `3.3 V`.
  2. Tin the 5 bare ENIG pads on `J2` (`1`, `2`, `3`, `4`, `10`) and solder the matching `P19` conductors (`1` `VTG`, `2` `SWDIO`, `3` `GND/SWD0_SELECT`, `4` `SWDCLK`, `10` `NRESET`).
  3. **Strain-relieve immediately** with Kapton tape across the PCB edge so flexing the cable never rips the `0.787 mm` `J2` pads off the board.
  4. Buzz out `J2.1` (`VDD_1V8`) to `J2.3` (`GND`) with your DMM before applying power to verify there are no solder shorts.
  5. **Power Sequencing:** Power the Hockey Sensor board via USB-C (`J1`) **first**, confirm `J2.1 = 1.80 V`, then plug the ribbon into `nRF54L15-DK` `P19` (with the DK powered over its USB-C port). Never dual-power the target from both USB-C and a DK power pin.
- **Method B (Multi-Board Flashing — Tag-Connect):**
  - Plug **`TC2050-IDC-NL-050-ALL`** directly into `nRF54L15-DK` `P19` (no adapter needed) and clamp onto `J2` using a 3D-printed retaining clip.

### Step 4.1 — Connect & Recover Virgin `nRF5340`
Factory-fresh `nRF5340` chips ship with **APPROTECT enabled** on both cores. Recover **Network Core first**, then **Application Core**:

```bash
# 1. Confirm nRF54L15-DK J-Link OB is detected (with target powered at 1.8 V on P19)
nrfutil device list

# 2. Unlock Network Core (BLE controller) FIRST
nrfutil device recover --core Network

# 3. Unlock Application Core SECOND
nrfutil device recover --core Application
```

*(Legacy `nrfjprog` fallback if using an older NCS install: `nrfjprog --ids`, then `nrfjprog --family NRF53 --coprocessor CP_NETWORK --recover`, then `nrfjprog --family NRF53 --coprocessor CP_APPLICATION --recover`.)*

### Step 4.2 — Flash Both Cores & Reset

```bash
# Option A: via west (from firmware/app)
west flash

# Option B: directly with nrfutil using merged_domains.hex
nrfutil device program --firmware build/zephyr/merged_domains.hex \
  --options chip_erase_mode=ERASE_ALL,verify=VERIFY_READ --reset
```

*(Legacy `nrfjprog` fallback: `nrfjprog --family NRF53 --program build/zephyr/merged_domains.hex --chiperase --verify --reset`.)*

---

## 5. Phase 5 — Initial Functional Bring-Up (USB-Only, No Battery)

After resetting, unplug the SWD cable from `nRF54L15-DK` `P19` (you can desolder the `J2` pigtail once Phase 5 passes, or leave it strain-relieved until Phase 6 passes) and verify each subsystem:

1. **LED Boot Status (`LD1` Green, `LD2` Red):**
   - **Amber Heartbeat** (`20 ms` ON / `980 ms` OFF, `LD1` + `LD2` pulsing at `1 Hz` so `BUCK2` stays gated OFF 98% of the time): **PASS** — `W25N01GWZEIG` NAND JEDEC ID (`0xEF 0xBA 0x21`) verified, flash log mounted, idle & ready.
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
   - LED switches from **Amber Heartbeat** → **Green Heartbeat** (recording active).
   - Perform the guided sensor motion checks in the bring-up app (flat stationary, orientation tilts, axis rotations, magnetometer 360° sweep).
   - Press `SW1` briefly again → LED returns to **Amber Heartbeat** (session closed & footer written).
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
   - Wake the board → LED pulses **Amber Heartbeat** running purely on battery.
   - Connect over BLE (`hockey_sensor`) and verify `GET_DEVICE_STATUS`: `vbatt_mv` matches your DMM reading within `±30 mV`, `FG_VALID (bit 6)` is set, `NTC_FAULT (bit 3)` is clear, and `VBUS_PRESENT (bit 0)` is clear.
4. **Verify USB Charging & `500 mA` VBUS ILIM:**
   - Plug in USB-C with a partially discharged battery (`< 4.05 V`).
   - Firmware automatically raises `NPM1300` VBUS input limit to `500 mA` and enables **`100 mA` (`0.5 C`) CC / `4.20 V` CV** JEITA charging (for `402025` `200 mAh` cell).
   - Confirm USB draw rises to `~105–125 mA` and `GET_DEVICE_STATUS` shows `VBUS_PRESENT (bit 0)` + `CHARGING (bit 1)` set (or `CHARGE_DONE (bit 2)` if battery is already at `4.20 V`).
5. **Verify Ship Mode (`SW1` 3-Second Hold):**
   - Unplug USB-C (Ship Mode refuses cleanly if VBUS is attached).
   - Press and hold `SW1` for **≥ 3 seconds**, observe **3 quick Red blinks** (`100 ms` ON / `100 ms` OFF), then **release `SW1`** — firmware waits for button release + `50 ms` debounce before strobing `SHPHLDCONFIG` and entering `NPM1300` Ship Mode (`BUCK2` gated off).
   - Probe `C20.1` (`/VDD_1V8`) and `C21.1` (`/VDD_3V0`): both drop to **`0.00 V`**.
   - Press `SW1` briefly (or plug in USB-C) to confirm clean wake-up back to **Amber Heartbeat**.

---

## 7. Quick Troubleshooting

| Symptom | Likely Cause | Check / Fix |
|---|---|---|
| `VDD_1V8` is `0 V` with USB plugged in | `U2` solder bridge/open, or `U2` in Ship Mode/thermal shutdown | Check `VBUS_5V` (`C19.1`) and `VSYS` (`C29.1`); press `SW1` briefly; inspect `U2` WLCSP-35 solder balls & `R1=47 kΩ` |
| `nrfutil` / `nrfjprog` cannot connect | `VTref` missing, `SWD0_SELECT` not grounded, wire too long, or `APPROTECT` locked | Verify `J2.1 = 1.80 V`, `J2.3` ties `P19.3` (`SWD0_SELECT`) to `GND`, SWD wires `<= 6 cm`, use `nRF54L15-DK` `P19` (or `1.8 V` J-Link), and recover `Network` before `Application` |
| **1 Hz Red Blink** after flashing | `U7` (`W25N01GWZEIG`) init failed | Verify `U7` orientation/EP solder, `SPIM3` pins (`P0.13/14/17/18`), `/WP` (`P0.15`) & `/HOLD` (`P0.16`) at `1.8 V` |
| USB doesn't enumerate | `J1` D+/D- bridge, `U10` (`TPD4E05U06DQAR`) ESD short, `R3`/`R4` `CC` fault, or `Y1` 32 MHz HFXO not oscillating | Inspect `J1`, `U10` (`D+`/`D-` ESD), `D1` (`VBUS` TVS), `R3`/`R4` (`5.1 kΩ` `CC1`/`CC2`), and `Y1` solder joints; confirm `CONFIG_SOC_HFXO_CAP_INTERNAL=y` |
| BLE doesn't advertise | Network Core `hci_ipc` not flashed or `Y2`/`A1` RF issue | Ensure `merged_domains.hex` (both cores) was flashed and `Network` core was recovered |
| `NTC_FAULT` set / won't charge | Missing or wrong-value NTC on `BT1.2` | Confirm `~10 kΩ` between `BT1.2` and `BT1.3` at `25 °C` |
| Mag or Baro reads zero / `FRESH` bit clear | `TWIM0` (`P1.02`/`P1.03`) pull-up or `U5`/`U6` solder fault | Verify `1.8 V` on `I2C0_SDA`/`I2C0_SCL` (`R5`/`R6`, `2.2 kΩ`), check `U5` (`0x30`) WLCSP-4 and `U6` (`0x5D`) HLGA-10 fillets |
