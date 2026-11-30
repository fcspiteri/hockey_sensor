# Independent Cold Review Report — `hockey_sensor`

**Date:** 2026-11-29  
**Scope:** Uncommitted working-tree changes (`git status`), recent commits (`8135a3c` → `796463e` → `7592f6e` → `fadf06f` → `d711871`), and full-repository design/requirements cross-check (KiCad schematic/PCB/footprints/production ZIPs, BOM/CPL, mechanical specs, firmware, and fusion/host software).  
**Executive Verdict:** **DO NOT FABRICATE / NOT PRODUCTION-READY**

Recent commits and uncommitted working-tree edits attempted to make the board turnkey-manufacturable at JLCPCB by enlarging via drills, swapping sensors/connectors/switches/antennas (`U3`, `U6`, `U7`, `J1`, `SW1`, `A1`), DNP'ing `U4` (`ADXL372`), and populating `RT1`. Direct inspection shows that **the PCB cannot be assembled or fabricated as designed**, **hard system requirements (`R1.1` 200 g range, `R2.1` IP67 sealing, `R2.3` flash alternates) are broken**, **two LiPo battery safety hazards exist (mechanical THT lead puncture + parallel-NTC JEITA cold-charge defeat)**, **turnkey production ZIPs contain contradictory/stale Gerbers and drills**, **target MCU firmware is a compile-time no-op stub with a ~23 KiB C-stack overflow**, and **sensor scale/ODR/bus changes do not match firmware or fusion assumptions**.

---

## Summary of Findings by Severity

| ID | Severity | Category | Short Title |
| :--- | :---: | :--- | :--- |
| **C-01** | **CRITICAL** | Hardware-Manufacturing Bug | All 4 MEMS LGA footprints (`U3`, `U4`, `U5`, `U6`) are synthetic 2-row dual-edge footprints with wrong pitches (`0.35–0.40 mm`) instead of 4-sided `0.50 mm` LGA |
| **C-02** | **CRITICAL** | Missed Requirement / Diff Regression | DNP'ing `U4` (`ADXL372`) + hardcoding `#define HKS_HIGHG_DNP 1` violates `R1.1` (`0–200 g`) and clips all `>16 g` impacts |
| **C-03** | **CRITICAL** | Hardware-Manufacturing Bug / Missed Requirement / Diff Regression | Swapping `J1` (`USB4105-GF-A`), `SW1` (`SKRPABE010`), and `A1` (`RFANT3216120A5T`) breaks `R2.1` IP67, crashes Z-height, mismatches pad geometry, and risks LiPo pouch puncture |
| **C-04** | **CRITICAL** | Firmware Logic Bug / Hardware-Manufacturing Bug / Diff Regression | Swapped `U3` (`LSM6DS3TR-C`), `U6` (`LPS22DFTR`), and `U7` alternates have wrong gyro scale (`-12.89%`), wrong ODR (`208 Hz` vs `200 Hz`, `+4%` clock drift), dead baro I2C driver, floating/shorted pins, and incompatible NOR flash alternates |
| **C-05** | **CRITICAL** | Hardware-Manufacturing Bug / Diff Regression | Populating PCB `RT1` in parallel with 3-wire `BT1` pack NTC (`10k || 10k = 5k`) defeats JEITA `< 0 °C` cold-charge protection (`-5 °C` reads as `+11.1 °C`); PMIC charger/NTC never configured |
| **C-06** | **CRITICAL** | Missed Requirement / Firmware Logic Bug | Target MCU HAL (`hal_nrf5340_stub.c`) is a dummy RAM stub with zero real nRF5340 peripheral drivers, zero `main()`/RTOS/BLE/USB firmware, and broken `*out_count = 0` FIFO stub |
| **H-01** | **HIGH** | Hardware-Manufacturing Bug / Diff Regression | All 367 PCB vias (`0.30 mm` drill in `0.40`/`0.425 mm` pad = `0.050–0.0625 mm` annular ring) violate JLCPCB 4-layer DFM; all primary power rails (`VBAT`, `VSYS`, `VDD_3V0`) routed on `0.09 mm` (`3.5 mil`) traces; `VBUSOUT` shorted to `VBUS_5V` |
| **H-02** | **HIGH** | Diff Regression / Hardware-Manufacturing Bug | Turnkey production ZIPs (`production/*.zip`) bundle contradictory mixed + split drill files, stale ODB++/IPC-2581/PDFs (`J1` off by `0.95 mm`), and out-of-sync `pos_top.csv` |
| **H-03** | **HIGH** | Firmware Logic Bug | `~23 KiB` C-stack allocation in `hks_flash_log_init()` crash-recovery call chain (`8.2 KiB` in normal `append_imu_batch`) risks Cortex-M33 HardFault boot loop |
| **H-04** | **HIGH** | Algorithm / Firmware Logic Bug / Missed Requirement | `sim/fusion_pipeline.py` relies on simulator-only `SHIFT_HINT` markers never emitted by firmware; real faceoffs (`>= 5 s`) trigger bench-gate teleportation; timestamp gaps corrupt output timeline |
| **M-01** | **MEDIUM** | Algorithm Logic Bug / Missed Requirement | `fusion_pipeline.py` runs ES-EKF at `10 Hz` (vs `50–100 Hz` spec), drops 80% of mag samples, omits pitch/roll Jacobian in mag yaw update, and misclassifies start-on-bench as `(0, 0)` center ice |
| **M-02** | **MEDIUM** | Firmware Logic Bug / Edge Case | `hks_protocol.c` `ACK_VERIFY` silently bypasses SHA-256 verification when `computed_sha256` is all-zero; `SerialCdcTransport` leaves stale bytes in RX buffer on retry |
| **M-03** | **MEDIUM** | Firmware Logic Bug | `hks_attitude.c` repeats stale peak `last_high_g_b` samples during 20 ms hysteresis and sets `HKS_FLAG_HIGH_G_ACTIVE` even when `U4` is DNP |
| **L-01** | **LOW** | Missed Requirement / Edge Case | Split BOM architecture (`hardware/ee/bom.csv` vs `production/hockey_sensor_pcba_bom.csv`) blinds `power_budget.py`, `test_hardware_budgets.py`, and `e2e/test_rubric.py` to production part regressions |
| **I-01** | **INFO** | Diff Regression / Repo Hygiene | 10 untracked duplicate Gerber files in `production/gerbers/`, untracked root `erc_report.json`, and stale `generate_kicad.py` (`0.20 mm` drill) vs `.kicad_pcb` (`0.30 mm` drill) |
| **I-02** | **INFO** | Tooling Config | `.agents/agents/cold-reviewer.md` references legacy tool names (`run_terminal_command`, `view_file`, `grep_search`) |

---

## Detailed Verified Findings

### [C-01] CRITICAL — All 4 MEMS LGA Footprints (`U3`, `U4`, `U5`, `U6`) Are Synthetic 2-Row Footprints That Cannot Physically Solder to Real Silicon
- **Category:** `Hardware-Manufacturing Bug`
- **Files:**
  - `hardware/kicad/generate_kicad.py` (`_ic_dual_row_pads`, lines 206–230; lines 660–729)
  - `hardware/kicad/HKS.pretty/LGA-14_2.5x3.0mm_P0.5mm.kicad_mod` (lines 12–25, `U3`)
  - `hardware/kicad/HKS.pretty/LGA-16_3.0x3.25mm_P0.5mm.kicad_mod` (lines 12–27, `U4`)
  - `hardware/kicad/HKS.pretty/LGA-16_3.0x3.0mm_P0.5mm.kicad_mod` (lines 12–27, `U5`)
  - `hardware/kicad/HKS.pretty/LGA-10_2.0x2.0mm_P0.5mm.kicad_mod` (lines 12–21, `U6`)
- **Technical Proof & Failure Mode:**
  - `generate_kicad.py` generates all four MEMS LGA footprints via `_ic_dual_row_pads()`, placing every pad on **two opposing left/right columns only** (`x = ±(body_x/2 - 0.15)`) at fabricated pitches, with **zero pads on the top and bottom package edges**:
    - **`U3` (`LGA-14_2.5x3.0mm_P0.5mm`)**: Generated as **7 + 7 dual-row at `0.40 mm` pitch** (`y = -1.20 .. +1.20 mm`, `x = ±1.10 mm`). Real `LSM6DS3TR-C` / `ICM-42688-P` / `BMI270` `2.5 × 3.0 mm` LGA-14 packages have **4-sided `0.50 mm`-pitch** perimeter lands (`4` pads each along the `3.0 mm` sides + `3` pads each along the `2.5 mm` ends).
    - **`U5` (`LGA-16_3.0x3.0mm_P0.5mm`, `MMC5983MA`)**: Generated as **8 + 8 dual-row at `0.35 mm` pitch** (`y = -1.225 .. +1.225 mm`). Real `MMC5983MA` (`3.0 × 3.0 mm` LGA-16) is a **4-sided `4 × 4` perimeter LGA at `0.50 mm` pitch**.
    - **`U6` (`LGA-10_2.0x2.0mm_P0.5mm`, `LPS22DFTR` / `BMP581`)**: Generated as **5 + 5 dual-row at `0.40 mm` pitch** (`y = -0.80 .. +0.80 mm`). Real ST `LPS22DFTR` (`HLGA-10L` `2.0 × 2.0 mm`) and Bosch `BMP581` (`LGA-10` `2.0 × 2.0 mm`) are **4-sided `3 × 2` (`3` left/right + `2` top/bottom) at `0.50 mm` pitch**.
    - **`U4` (`LGA-16_3.0x3.25mm_P0.5mm`, `ADXL372`)**: Generated as **8 + 8 dual-row at `0.38 mm` pitch** (`y = -1.33 .. +1.33 mm`). Real Analog Devices `ADXL372` (`CC-16-4`) has `0.50 mm` BSC pad layout (`7` left/right + `1` top + `1` bottom center).
  - **Consequence:** During SMT reflow at JLCPCB, `U3`, `U5`, and `U6` (and `U4` if populated) will short power/ground/SPI/I2C pads underneath the package and leave top/bottom silicon lands completely unconnected. Every assembled PCBA will be DOA and likely short `VDD_1V8` to `GND`.

---

### [C-02] CRITICAL — DNP'ing `U4` (`ADXL372`) + Hardcoding `HKS_HIGHG_DNP=1` Directly Violates Hard Requirement `R1.1` (`0–200 g`)
- **Category:** `Missed Requirement` / `Diff Regression`
- **Files:**
  - `PROJECT_SPEC.md` (`R1.1` line 16, line 40, line 94)
  - `INTERFACE_CONTRACT.json` (lines 90–92, 197–202)
  - `hardware/kicad/generate_kicad.py` (line 2128)
  - `hardware/kicad/production/hockey_sensor_pcba_bom.csv` (line 5)
  - `hardware/kicad/production/hockey_sensor_pcba_bom_populated_only.csv` (lines 1–20)
  - `firmware/hal/hal_nrf5340_stub.c` (lines 56–58, 226–230)
- **Technical Proof & Failure Mode:**
  - Commit `7592f6e` marked `U4` (`ADXL372BCCZ-RL7`) as `DNP` across the schematic, PCB, and turnkey BOM/CPL (`75` populated placements instead of `76`), and hardcoded `#ifndef HKS_HIGHG_DNP` / `#define HKS_HIGHG_DNP 1` in `hal_nrf5340_stub.c:56-58`, compiling out SPI probing of `U4` (`#if HKS_HIGHG_DNP` immediately sets `g_highg_present = false` and returns `HKS_ERR_OK`).
  - `PROJECT_SPEC.md` `R1.1` mandates **`0–200 g`** acceleration measurement (`INTERFACE_CONTRACT.json` `operating_range: [-2008.40, 2008.40] m/s²`), and Layer 1 (`PROJECT_SPEC.md:94`) relies on unclipped `±200 g` `ADXL372` data whenever primary IMU acceleration exceeds `14.5 g` (`142.2 m/s²`) so attitude integration does not diverge during `30–120 g` body checks and board collisions.
  - Without `U4`, acceleration clips hard at **`±16 g` (`156.9 m/s²`)** — losing **92% of the required `200 g` dynamic range**, emitting zero `HIGH_G_BATCH` (`0x03`) frames, under-reporting impact `peak_g`, and corrupting gravity/attitude recovery after collisions.
  - Secondary waste/floating-net issue: `C14` (`100nF` on `/ADXL_BYP`, pin 3 internal LDO bypass of unpopulated `U4`) and `R10` (`10k` pull-up on `/SPI4_CS_HIGHG`) remain populated in `hockey_sensor_pcba_bom_populated_only.csv`, while `/INT_HIGHG1` (`P1.06`) and `/INT_HIGHG2` (`P1.07`) have no external pull-downs if MCU pins are Hi-Z before init.

---

### [C-03] CRITICAL — Swapped `J1`, `SW1`, and `A1` Break `R2.1` IP67 Sealing, Exceed Enclosure Z-Stackup, Mismatch Footprints, and Create a LiPo Pouch Puncture Hazard
- **Category:** `Hardware-Manufacturing Bug` / `Missed Requirement` / `Diff Regression`
- **Files:**
  - `PROJECT_SPEC.md` (`R2.1` line 18)
  - `hardware/mechanical/enclosure_spec.md` (lines 50–92)
  - `hardware/mechanical/dimensions.json` (lines 33–116)
  - `hardware/kicad/generate_kicad.py` (lines 805–870, 926–940, 2135–2140)
  - `hardware/kicad/HKS.pretty/USB_C_Receptacle_GCT_USB4720-03-A_IP67.kicad_mod` (lines 1–180)
  - `hardware/kicad/production/hockey_sensor_pcba_bom.csv` (lines 12–17)
- **Technical Proof & Failure Mode:**
  1. **`J1` (`GCT USB4105-GF-A`, LCSC `C2765186`) — IP20 Open Shell + Z-Height Crash + LiPo Puncture Risk:**
     - Replaced IP67 potted/gasketed `GCT USB4720-03-A` with standard **IP20 unsealed** top-mount `GCT USB4105-GF-A` (`hockey_sensor_pcba_bom.csv:12`, even while keeping footprint name `HKS:USB_C_Receptacle_GCT_USB4720-03-A_IP67` and `Value`/`MPN` `USB4720-03-A` inside `hockey_sensor.kicad_pcb:1957-1988`). Once the user opens the tethered dust cap to charge in a wet locker room or if sweat wicks past the dust plug, liquid enters directly into the PCB/LiPo cavity through the open USB4105 shell, violating **`R2.1` (`IP67`, 1 m / 30 min)**.
     - **Front Z-Height Collision:** `dimensions.json:48-52` allocates only **`1.25 mm` nominal (`1.15 mm` min)** front IC clearance above `F.Cu`, and the entire front stack above `F.Cu` (`1.25 + 0.85 + 0.80 = 2.90 mm`) is thinner than `USB4105-GF-A`'s **`3.16 mm` above-PCB height** — `J1` physically bursts through the front PC+ABS + TPU wall.
     - **Rear THT Shield Leg LiPo Puncture Hazard:** `USB4105-GF-A` has 4 through-hole shell tabs (`S1..S4`, `1.20–1.60 mm` leg length) through a **`0.80 mm` PCB**, protruding **`0.40–0.80 mm` out the bottom (`B.Cu`)** where only a **`0.35 mm` Poron pad (`0.15 mm` compressed)** separates the PCB from the `502535` LiPo pouch (`enclosure_spec.md:59-61`). Under a `100–200 g` hockey check against the sternum, those sharp soldered THT pins and `0.65 mm` locator posts drive straight into the LiPo aluminum-laminate pouch (**internal short / thermal runaway fire hazard**).
  2. **`SW1` (`Alps SKRPABE010`, LCSC `C115357`) — Unmountable 4-Pin Switch on 2-Pad Footprint + IP20 + Z-Crash:**
     - `hockey_sensor_pcba_bom.csv:17` substitutes `Alps SKRPABE010` (`4.2 × 3.2 × 2.50 mm`, **IP20**, 4 corner J-leads) onto `HKS:SW_SPST_EVPAW`, which was drawn for `Panasonic EVPAWCD4A` (`3.0 × 2.0 × 0.60 mm`, **IP67**, **2 center-end pads** at `x = ±1.20 mm, y = 0` in `generate_kicad.py:928`).
     - `SKRPABE010`'s 4 leads sit at `x ≈ ±2.10 mm, y = ±1.10 mm` — completely missing the two `(±1.20, 0)` pads on the PCB — and its `2.50 mm` height exceeds the `1.25 mm` front IC clearance by **`+1.25 mm`**.
  3. **`A1` (`Walsin RFANT3216120A5T`, LCSC `C72009`) — 3-Pad Antenna on 2-Pad Footprint:**
     - `hockey_sensor_pcba_bom.csv:14` substitutes `Walsin RFANT3216120A5T` (`3.2 × 1.6 × 1.2 mm`, **3 bottom pads**: Pin 1 feed, Pin 2 center ID dot, Pin 3 solder anchor) onto the **2-pad** `Johanson_2450AT18B100` footprint (`generate_kicad.py:852-870`, pads at `x = ±1.50 mm`, one `ANT_FEED` and one `GND`; `generate_kicad.py:553` ties Pad 2 to `GND`, detuning the monopole match tuned for `2450AT18B100`).

---

### [C-04] CRITICAL — Swapped Sensors & Flash (`U3`, `U6`, `U7`) Have Wrong Gyro Scale (`-12.89%`), Wrong ODR (`208 Hz`), Dead Baro Driver, Pin Contention, and Unsafe NOR Alternates
- **Category:** `Firmware Logic Bug` / `Hardware-Manufacturing Bug` / `Diff Regression`
- **Files:**
  - `firmware/hal/hal_nrf5340_stub.c` (lines 75–125, 189–225, 275–296)
  - `firmware/include/hks_contract.h` (lines 36–40)
  - `firmware/src/hks_attitude.c` (lines 190–195)
  - `hardware/kicad/generate_kicad.py` (lines 480–545, 2127–2132)
  - `hardware/kicad/production/hockey_sensor_pcba_bom.csv` (lines 4–8)
- **Technical Proof & Failure Mode:**
  1. **`U3` (`LSM6DS3TR-C`, `C967633`, alternates `BMI270;QMI8658C;ICM-42688-P`):**
     - **Gyro Full-Scale Sensitivity Error (`-12.89%`):** `LSM6DS3TR-C` with `CTRL2_G = 0x5C` (`±2000 dps`) outputs **`70.0 mdps/LSB = 0.0012217305 rad/s/LSB`** (`FS = ±2293.76 dps` internal ADC span), NOT `ICM-42688-P`'s `16.4 LSB/dps = 60.9756 mdps/LSB = 0.0010642252 rad/s/LSB` hardcoded in `HKS_ICM_GYRO_SCALE_RADS_LSB` (`hks_contract.h:37`), `hks_attitude.c:192-194`, `flash_codec.py:55`, and `INTERFACE_CONTRACT.json:210`. Every `90°` hockey turn integrates as **`78.4°`** (`11.6°` heading error per single turn).
     - **ODR Timebase Drift (`+4.0%`):** `CTRL1_XL = 0x54` / `CTRL2_G = 0x5C` configures `LSM6DS3TR-C` ODR to **`208 Hz`** (`dt = 4807.7 µs`), while `SESSION_HEADER` and `IMU_BATCH` hardcode `odr_hz = 200` (`dt = 5000 µs`). Over a 2-hour game, batch sample timestamps and EKF integration drift by **`+288 seconds` (`4.8 minutes`)**.
     - **Pinout & Alternate Contention (`generate_kicad.py:482-491`):** Pins 2 & 3 (`SDx`, `SCx` on `LSM6DS3TR-C`) are left `unconnected` in `u3_nets`, violating ST's Mode 1 datasheet rule (must tie `SDx`/`SCx` to `VDDIO` or `GND` to prevent internal I2C master input shoot-through/EMI). Meanwhile, Pins 10 & 11 are tied directly to `GND`: on approved BOM alternate **`BMI270`**, Pin 10 is `OCSB` (active-low OIS SPI chip select) and Pin 11 is `OSDO` (OIS SPI data **output**) — tying both to `GND` enables BMI270's secondary SPI output driver and **shorts `OSDO` directly to `GND`**. Furthermore, `BMI270` requires an **8 KiB microcode config blob** upload before outputting data, and `QMI8658C` uses completely different registers — neither is implemented in `hal_nrf5340_stub.c:207-212`.
  2. **`U6` (`LPS22DFTR`, `C3253714`, alternates `BMP388;BMP390;BMP581`):**
     - **Dead Runtime Barometer Driver:** While `hal_nrf5340_stub.c:275-285` probes `LPS22DFTR` (`0x5D`) and `BMP388` (`0x77`) during `init`, `hks_hal_baro_read()` (lines 288–296) **ignores the detected chip** and unconditionally reads `HKS_BMP581_ADDR7` (`0x47`), register `0x1D` (`PRESS_XLSB`). On a real `LPS22DFTR` (`0x5D`), every baro read NACKs (`HKS_ERR_IO`).
     - **Wrong Scale & Uncompensated ADC on Alternates:** Even if read from `0x5D` (`PRESS_OUT_XL = 0x28`), `LPS22DFTR` scale is `4096 LSB/hPa = 40.96 LSB/Pa` (interpreting as `1/64 Pa/LSB` yields **`64,000 Pa` instead of `100,000 Pa`**, a `-36%` error). Worse, alternates `BMP388`/`BMP390` output **raw uncompensated ADC counts** that are physically meaningless without reading 21 bytes of NVM calibration coefficients (`0x31..0x45`) and evaluating a 3rd-order temperature-compensated polynomial.
     - **Pinout Contention:** `u6_nets` (`generate_kicad.py:521-532`) assigns Bosch `BMP581` pin numbers (`Pin 1 = VDDIO`, `Pin 7 = INT_BARO`, `Pin 10 = VDD`). On ST `LPS22DFTR` (`HLGA-10L`), Pin 7 is **`GND`** (must be grounded, here tied to MCU GPIO `/INT_BARO`) and Pin 9 is `INT_DRDY` (here tied to `GND`, shorting `LPS22DFTR`'s push-pull interrupt output if enabled).
  3. **`U7` (`MX35UF1G24AD-Z4I`, `C20099991`, alternates `FM25M64C-1AIB4R;IS25WP256D-JLLE-TR;XT26Q01DWSIGA`):**
     - Approved BOM alternates `FM25M64C-1AIB4R` (**64 Mbit = 8 MiB SPI NOR**) and `IS25WP256D-JLLE-TR` (**256 Mbit = 32 MiB SPI NOR**) in `hockey_sensor_pcba_bom.csv:8` are **SPI NOR** devices, not `1 Gbit` (`128 MiB`) SPI NAND. They do not respond to SPI NAND page-read (`0x13`/`0x03` 2-byte column), program-load (`0x02`) + program-execute (`0x10`), or 128 KiB block-erase (`0xD8` row address) commands in `hks_flash_log.c`, AND `8 MiB` / `32 MiB` cannot even store a single 2-hour session (`38.71 MB` nominal, `75.57 MB` worst-case), violating **`R2.3`**.

---

### [C-05] CRITICAL — Parallel Double-NTC Hazard Defeats JEITA `< 0 °C` LiPo Cold-Charge Protection (`-5 °C` Reads as `+11.1 °C`)
- **Category:** `Hardware-Manufacturing Bug` / `Diff Regression`
- **Files:**
  - `hardware/kicad/generate_kicad.py` (lines 1184, 1207, 2162)
  - `hardware/kicad/production/hockey_sensor_pcba_bom_populated_only.csv` (line 35, `RT1`)
  - `hardware/ee/bom.csv` (line 45, `BT1` 3-wire LiPo w/ integrated `10k B=3380K` NTC)
  - `firmware/hal/hal_nrf5340_stub.c` (lines 298–322)
- **Technical Proof & Failure Mode:**
  - Commit `fadf06f` changed `RT1` (`NCP15XH103F03RC`, `10 kΩ B=3380 K`, `C77130`) from `DNI` to **populated** between `/PMIC_NTC` (`U2` Pin 7) and `GND`, while `BT1` (`LP502535-PCM-NTC`, `hardware/ee/bom.csv:45`, `mechanical/bom.csv:2`, `BT1` Pad 2 on `/PMIC_NTC`) still specifies a **3-wire LiPo with an integrated `10 kΩ B=3380 K` NTC**.
  - Connecting two `10 kΩ` (`B = 3380 K`) thermistors in parallel halves total resistance at every temperature (`R_eff(T) = 0.5 × R_NTC(T)`):
    - At **`T_cell = -5 °C`** (frozen rink-bag battery where Li-ion charging MUST be inhibited to prevent metallic lithium plating): single `R_NTC(-5 °C) = 10 kΩ × exp(3380 × (1/268.15 - 1/298.15)) = 35.53 kΩ`, so parallel `R_eff = 17.77 kΩ`, which `nPM1300` decodes as **`T = +11.1 °C`** — **enabling full-current charging of a sub-zero LiPo cell (`< 0 °C`)**, violating `PROJECT_SPEC.md:20` (`0 °C` charge floor) and creating a severe lithium-plating / internal-short fire hazard.
    - At **`T_cell = +25 °C`**: `R_eff = 5.0 kΩ`, which `nPM1300` decodes as **`+43.7 °C`** (warm-zone charge derating on the brink of the `45 °C` hot cutoff; above `+26.5 °C` charging aborts completely).
  - Even if a 2-wire battery were substituted instead, PCB-mounted `RT1` sits next to `U2` (`nPM1300` linear charger dissipating `(5.0 V - 3.7 V) × 0.225 A = 293 mW`) and is thermally insulated from the pouch cell by the `0.35 mm` Poron pad.
  - Furthermore, `nPM1300` powers up with `BCHARGER` NTC thermistor type / `IBAT` requiring TWI register configuration (`BCHARGER.NTCCFG` for `10k B=3380K`, `BCHARGER.IBATSET` for `225 mA`), and `hal_nrf5340_stub.c:298-322` writes **zero** `nPM1300` configuration registers.

---

### [C-06] CRITICAL — Target MCU Firmware Is Only a Compile-Time No-Op Stub (Zero Real nRF5340 Drivers, Main Loop, BLE Stack, or USB Stack)
- **Category:** `Missed Requirement` / `Firmware Logic Bug`
- **Files:**
  - `firmware/hal/hal_nrf5340_stub.c` (lines 60–71, 139–175, 258–272, 350–392)
  - `firmware/Makefile` (lines 1–55)
  - `sim/downloader.py` (lines 1–120)
- **Technical Proof & Failure Mode:**
  - There is **no** Zephyr/nRF Connect SDK project (`CMakeLists.txt`, `prj.conf`, `.dts`/`.overlay`), **no** Cortex-M33 startup/vector table or `main()` acquisition loop, **no** BLE 5.3 2M PHY GATT/L2CAP service (`PROJECT_SPEC.md:39,144`), and **no** USB CDC-ACM device driver anywhere in `firmware/`.
  - `hal_nrf5340_stub.c` writes pin configurations and CS toggles to **static RAM arrays** (`static uint32_t g_stub_p0_pin_cnf[32]`, `g_stub_p1_out`) rather than `NRF_P0_S`/`NRF_P1_S` MMIO (`0x50842500`), stubs `spim_xfer()`/`twim_write_read()` to `memset(rx, 0, rx_len)`, and stubs NAND reads to `memset(buf, 0xFF, len)`.
  - Even as a stub, `hks_hal_highg_read_fifo()` (lines 258–272) sets `*out_count = 0u` at line 262 and never assigns `*out_count = count` after reading `FIFO_ENTRIES`, so it would always return `0` samples even if `spim_xfer` were wired up.
  - On the host side, `sim/downloader.py` implements only `InMemoryTransport` and `SerialCdcTransport` — zero BLE 5.3 host transport exists.

---

### [H-01] HIGH — All 367 Vias Violate JLCPCB 4-Layer Annular Ring Rules (`0.050 mm`), Primary Power Rails Use `0.09 mm` Traces, and `VBUSOUT` Is Shorted to `VBUS_5V`
- **Category:** `Hardware-Manufacturing Bug` / `Diff Regression`
- **Files:**
  - `hardware/kicad/hockey_sensor.kicad_pcb` (`260` vias of `size 0.4 / drill 0.3` + `107` vias of `size 0.425 / drill 0.3`; `707` `0.09 mm` segments on `F.Cu`, `103` on `B.Cu`, `220` on `In1/In2.Cu`)
  - `hardware/kicad/hockey_sensor.kicad_pro` (lines 104–116: `min_via_annular_width: 0.05`, `min_hole_clearance: 0.14`)
  - `hardware/kicad/generate_kicad.py` (lines 465, 2039)
- **Technical Proof & Failure Mode:**
  1. **`0.050 mm` (`2.0 mil`) Via Annular Ring Across All 367 Vias:** Commit `d711871` increased all 367 via drills from `0.20 mm` to `0.30 mm` **without enlarging the `0.40 mm` / `0.425 mm` via pads** (and relaxed `.kicad_pro` `min_via_annular_width` to `0.05 mm` so local DRC passed with `0` violations). That leaves an annular ring of **`(0.40 - 0.30)/2 = 0.050 mm` (`1.97 mil`)** on 260 vias and **`0.0625 mm` (`2.46 mil`)** on 107 vias. JLCPCB's 4-layer minimum via annular ring is **`0.10–0.13 mm`** (`0.30 mm` drill requires **`>= 0.50–0.55 mm` via pad**; inside the `0.40 mm`-pitch `nRF5340` `aQFN-94` escape array, `0.50 mm` pads short together). This board will be rejected at CAM or suffer drill breakout across inner/outer layers.
  2. **Hair-Thin `0.09 mm` (`3.5 mil`) Power Rail Traces:** Direct extraction of all routed segments in `hockey_sensor.kicad_pcb` shows `/VBAT`, `/VSYS`, and `/VDD_3V0` are routed **exclusively on `0.09 mm` (`3.5 mil`) traces**, and `/VDD_1V8` on `0.09–0.10 mm` traces. Routing battery charge/discharge (`225 mA` continuous + pulsed NAND/radio transients) and buck rails on minimum-width `3.5 mil` signal traces introduces high series resistance/inductance, voltage droop, and outer-layer etching fragility.
  3. **`U2` (`nPM1300`) `VBUSOUT` (Pin 22) Shorted Directly to `VBUS_5V` (Pin 21):** `generate_kicad.py:465` ties both `U2` Pin 21 (`VBUS`) and Pin 22 (`VBUSOUT`) AND `U1` Pin `A5` (`nRF5340` `VBUS`) directly to `/VBUS_5V`. On `nPM1300`, `VBUS` withstands up to `22 V` surges and feeds `VBUSOUT` through an internal OVP-protected switch specifically intended to safely drive `nRF5340`'s `5.5 V`-max `VBUS` sense pin (`A5`). Shorting `VBUSOUT` to raw `VBUS_5V` bypasses `nPM1300`'s `22 V` overvoltage protection to `U1` (`A5`) and back-drives `VBUSOUT` when OVP trips.

---

### [H-02] HIGH — Contradictory & Stale Fabrication Files Inside Turnkey Production ZIP Archives
- **Category:** `Diff Regression` / `Hardware-Manufacturing Bug`
- **Files:**
  - `hardware/kicad/production/hockey_sensor_gerbers_and_drills.zip`
  - `hardware/kicad/production/hockey_sensor_turnkey_pcba_package.zip`
  - `hardware/kicad/production/gerbers/hockey_sensor.drl` (lines 1–35)
  - `hardware/kicad/production/gerbers/hockey_sensor-PTH.drl` (lines 1–25)
  - `hardware/kicad/production/gerbers/hockey_sensor-NPTH.drl` (lines 1–20)
  - `hardware/kicad/production/hockey_sensor_pos_top.csv` (lines 1–76)
- **Technical Proof & Failure Mode:**
  1. **Duplicate + Stale Drill Files in Both ZIPs:** Both production ZIPs simultaneously contain:
     - `hockey_sensor.drl` (generated `09:01:08`, `%TF.FileFunction,MixedPlating,1,4*%`, containing `T1=0.30 mm` PTH vias, `T2=0.60 mm` PTH oval slots for `J1`, `T3=0.65 mm` NPTH locator holes for `J1`, `T4=1.50 mm` NPTH mounting holes), **AND**
     - Stale `hockey_sensor-PTH.drl` and `hockey_sensor-NPTH.drl` (generated `07:15:12` before `J1` slots/holes existed and before `J1` moved by `0.95 mm`, duplicating all `0.30 mm` vias and `1.50 mm` holes while missing `J1` `T2`/`T3`). Submitting both mixed and split drill files in the same Gerber ZIP causes double-hit drills, missing connector slots (if CAM picks `-PTH`/`-NPTH`), or accidental through-hole copper plating of `NPTH` locator/alignment holes (from single-file `MixedPlating`).
  2. **Stale ODB++, IPC-2581, and Assembly PDFs Inside `turnkey_pcba_package.zip`:** `hockey_sensor_ipc2581.xml` (`07:15:37`), `hockey_sensor_odb.zip` (`07:15:42`), `hockey_sensor_pcb_routed.pdf`, `hockey_sensor_pcb_top.pdf`, and `hockey_sensor_schematic.pdf` predate the `09:01` uncommitted move of `J1` from `PosY = -116.0 mm` to `-116.95 mm` and THT slot addition — so the ODB++/IPC-2581 CAD datasets disagree with the Gerbers and CPL (`hockey_sensor_cpl_pick_and_place.csv`) by **`0.95 mm`** on `J1`.
  3. **`hockey_sensor_pos_top.csv` Regressed & Contradicts CPL/BOM:** `hockey_sensor_pos_top.csv` has only **74 rows** (omitting `C28` and `J2`, regressing commit `8135a3c`'s 76-designator fix) and still lists old values (`ICM-42688-P`, `BMP581`, `W25N01JWZEIG`, `USB4720-03-A`, `10k_NTC_DNI`) that contradict `hockey_sensor_cpl_*.csv` and `hockey_sensor_pcba_bom*.csv`.

---

### [H-03] HIGH — `~23 KiB` C-Stack Overflow in `hks_flash_log_init()` Crash-Recovery Call Chain
- **Category:** `Firmware Logic Bug`
- **Files:**
  - `firmware/src/hks_flash_log.c` (lines 604–606 `index_block_has_data`, 786 `index_emit_checkpoint`, 868 `index_append_op`, 1368–1370 `append_footer_at_offset`, 1502 `recover_open_session`, 1672 `hks_flash_log_init`, 1894–1895 `hks_flash_log_append_imu_batch`)
- **Technical Proof & Failure Mode:**
  - Host unit tests pass on macOS (`8 MiB` thread stack), but on nRF5340 Cortex-M33 (typical Zephyr `main`/workqueue thread stack `2–8 KiB`), `hks_flash_log_init()` recovering an unclosed session chains:
    1. `hks_flash_log_init`: `hks_index_loc_t locs[256]` = **`4,096 B`** (line 1672)
    2. `recover_open_session`: `uint8_t win[6144]` (`3 × 2048`) = **`6,144 B`** (line 1502)
    3. `append_footer_at_offset`: `pg_buf[2048] + last_buf[2048] + spill_buf[2048]` = **`6,144 B`** (lines 1368–1370)
    4. `index_append_op`: `page_buf[2048]` = **`2,048 B`** (line 868)
    5. `index_emit_checkpoint`: `page_buf[2048]` = **`2,048 B`** (line 786)
    6. `index_block_has_data`: `buf[2048]` = **`2,048 B`** (line 606)
  - **Total synchronous stack depth: `> 22,528 B` (`~23 KiB`)** plus struct/register frames. Any watchdog reset or battery brownout during an active session leaves an open session on NAND; on next boot, `hks_flash_log_init()` enters `recover_open_session()`, overflows the Cortex-M33 stack before writing the recovery footer, and locks the device in a **permanent reboot HardFault loop**. Even normal `hks_flash_log_append_imu_batch()` (lines 1894–1895) allocates `payload[4072] + frame[4096] = 8,168 B` on stack every batch.

---

### [H-04] HIGH — `sim/fusion_pipeline.py` Relies on Simulator-Only `SHIFT_HINT` Markers Never Emitted by Firmware & Corrupts Output Timeline Across Timestamp Gaps
- **Category:** `Firmware / Algorithm Logic Bug` / `Missed Requirement`
- **Files:**
  - `sim/fusion_pipeline.py` (lines 607–640, 1003–1011, 1116–1131, 1250–1295, 1330)
  - `sim/physics_sim.py` (`SHIFT_HINT_ON` / `SHIFT_HINT_OFF` generation)
  - `firmware/include/hks_contract.h` (lines 76–77)
  - `PROJECT_SPEC.md` (lines 121–128, `§5.2` Shift & Macro-State Detector)
- **Technical Proof & Failure Mode:**
  1. **Oracle `SHIFT_HINT` Dependency & Faceoff Bench-Teleportation:**
     - `physics_sim.py` injects `SHIFT_HINT_ON` (`4`) and `SHIFT_HINT_OFF` (`5`) `EVENT_MARKER` packets, causing `fusion_pipeline.py:607-615` (`if has_shift_hints:`) to use those hints for bench vs. on-ice segmentation during E2E tests.
     - However, **zero firmware source files in `firmware/` ever emit `HKS_EVT_SHIFT_HINT_ON` or `HKS_EVT_SHIFT_HINT_OFF`**. On real firmware logs, `has_shift_hints` is always `False`, falling into `lines 616–640`, which omits `PROJECT_SPEC.md §5.2`'s `< 45 s` `ON_ICE_STOPPAGE` rule, upright `theta_pitch < 8°` test, and `P_stride` gate: **any stillness `>= 5.0 s`** (`min_bench_steps = 50`) unconditionally sets `pre_macro[run_start:k] = 1` (`BENCH`), splitting the shift and firing `bench_pose_xy` (`sigma = 1.5 m`) EKF position updates (`lines 1003–1011`) + RTS backward smoothing that drag an on-ice faceoff wait across the rink toward `(0, -12.95)`.
  2. **Timestamp-Gap Timeline Corruption:**
     - `lines 1116–1131` synthesize uniform output timestamps `t_out = np.arange(n_out) * dt_out + t_ekf[0]` (`n_out = n_steps * 5`), ignoring actual `t_ekf` gaps (such as `hks_fw_sim_cli.c`'s `+7200 s` timestamp jump or dropped/paused intervals).
     - On a `45 s` session with a `+7200 s` midpoint timestamp jump: `session_summary["total_duration_s"]` (`line 1330`, computed from `t_imu[-1] - t_imu[0]`) reports **`7245.0 s`**, while `trajectory[-1]["t"]` ends at **`44.98 s`** and `shifts` report `end_s = 39.9 s` instead of `7239.9 s` — and `HIGH_G_BATCH` peak matching (`lines 1205–1217`) compares real `t_rel` (`~7222 s`) against compressed `t_out` (`0..45 s`), dropping post-gap impact associations.

---

### [M-01] MEDIUM — ES-EKF Rate (`10 Hz` vs `50–100 Hz` Spec), Dropped Magnetometer Samples, Missing Tilt-Dip Jacobian, and Fragile Start-Mode Heuristic
- **Category:** `Algorithm Logic Bug` / `Missed Requirement`
- **Files:**
  - `sim/fusion_pipeline.py` (lines 61, 583–595, 642–655, 695, 749–768, 958–968, 1014–1032, 1271–1281)
  - `PROJECT_SPEC.md` (line 139, `50–100 Hz` ES-EKF)
- **Technical Proof & Failure Mode:**
  - **10 Hz Filter Rate & 80% Mag Data Loss:** `FusionConfig.ekf_hz` defaults to **`10`** (`line 61`, vs `PROJECT_SPEC.md:139` `50–100 Hz`). `aux_step_map[int(k_step)] = idx_aux` (`line 695`) overwrites 4 out of every 5 `50 Hz` `AUX_ENV` magnetometer packets without averaging, and `lines 958, 965` evaluate ZARU and gravity tilt using single point sample `omega_body[s0]` / `a_body[s0]` instead of the 20-sample bin mean.
  - **Missing Pitch/Roll Coupling in Mag Yaw Update:** `lines 1014–1032` set `h_mag = [0..0, 1.0, ...]`, omitting `∂yaw_mag/∂δθ_x,y`. At North American hockey magnetic dip (`66.4°`, `tan(66.4°) = 2.29`), a `2°` torso pitch error induces up to `4.6°` of horizontal magnetic azimuth error with underestimated innovation variance. Also `joseph_scalar_update()` (`lines 749–768`) computes standard `(I - K H) P` + symmetry average rather than the true Joseph form `(I - K H) P (I - K H)^T + K R K^T`.
  - **Start-on-Bench Misclassification:** `lines 642–655` classify `start_on_bench` ONLY if `(still >= 8.0 s)` OR `(baro_delta > 2.0 Pa)`. If the barometer fails (as `LPS22DFTR` currently does) or rink HVAC fluctuates `-2 Pa` and the player steps onto the ice `< 8 s` after power-on (or powers on while already moving, where `init_end_imu = max(1, 0) = 1` averages a single noisy IMU sample at `lines 583–595`), the filter initializes at **center ice `(0, 0)` facing `+X_W`** instead of the bench gate (`14.1 m` initial position error, `90°` yaw error).
  - **Bout Merge Missing `>= 1.0 s` Gap:** `lines 1271–1281` contain the comment `# bouts >= 1.0 s, separated by >= 1.0 s`, but the code never merges bouts separated by `< 1.0 s`.

---

### [M-02] MEDIUM — `ACK_VERIFY` Zero-SHA256 Bypass & Host CDC-ACM Desync on Retry
- **Category:** `Firmware Logic Bug` / `Edge Case`
- **Files:**
  - `firmware/src/hks_protocol.c` (lines 187–194, 304–315)
  - `sim/downloader.py` (lines 493–496, 589–598, 634–665)
- **Technical Proof & Failure Mode:**
  - In `hks_protocol.c:187-194`, when a 44-byte `ACK_VERIFY` command arrives with all-zero `computed_sha256[32]`, firmware sets `check_sha = false` (`hash_mode = 1`), **silently bypassing SHA-256 verification** and marking the session verified solely on `crc32` (contradicting `INTERFACE_CONTRACT.json` and `downloader.py:493-496`).
  - In `hks_protocol.c:304-315`, if `rx_payload_len > HKS_PROTO_MAX_RX_PAYLOAD` (e.g., corrupted length header on noisy link), firmware transmits `ERR_INVALID_PARAM` **before verifying frame CRC32** and blindly discards up to `4,100` subsequent valid RX bytes while `STATE_DRAIN` runs.
  - In `downloader.py:589-598,634-665`, `SerialCdcTransport` never calls `reset_input_buffer()` after a timeout or bad sync/CRC error, so leftover bytes from a delayed chunk sit at the head of the serial buffer and cause every subsequent retry (`_rpc`) to fail framing and abort the download.

---

### [M-03] MEDIUM — Stale High-G Vector Repetition & False `HKS_FLAG_HIGH_G_ACTIVE` When `U4` Is DNP
- **Category:** `Firmware Logic Bug`
- **Files:**
  - `firmware/src/hks_attitude.c` (lines 232–257)
- **Technical Proof & Failure Mode:**
  - During the 4-sample (`20 ms`) `HIGHG_EXIT_CONSEC_SAMPLES` hysteresis tail after an impact drops below `12.0 g`, if `hg_sample_opt == NULL` (either between `400 Hz` bursts or when `U4` is DNP), `att->has_high_g_sample` remains `true` from the earlier spike and `use_high_g` feeds the **stale frozen `att->last_high_g_b`** vector into `a_fused_b` for 4 consecutive `200 Hz` steps. Furthermore, `att->high_g_active` (and thus `HKS_FLAG_HIGH_G_ACTIVE` in frame headers) asserts whenever `|a_icm| > 14.5 g` even when `U4` is DNP and no high-g sensor exists.

---

### [L-01] LOW — Split BOM Files Mask Hardware Cost/Power/Mass/Requirement Regressions From Automated Test Suites
- **Category:** `Missed Requirement` / `Edge Case`
- **Files:**
  - `hardware/ee/bom.csv` (lines 1–48)
  - `hardware/kicad/production/hockey_sensor_pcba_bom.csv` (lines 1–43)
  - `hardware/power_budget.py` (lines 1–120)
  - `hardware/tests/test_hardware_budgets.py` (lines 1–120)
- **Technical Proof & Failure Mode:**
  - `power_budget.py`, `test_hardware_budgets.py`, and `e2e/test_rubric.py` read **only** `hardware/ee/bom.csv`, which was never updated to reflect the production swaps in `hardware/kicad/production/hockey_sensor_pcba_bom.csv` (`LSM6DS3TR-C`, `ADXL372 DNP`, `LPS22DFTR`, `MX35UF1G24AD`, `USB4105-GF-A`, `SKRPABE010`, `RFANT3216120A5T`, `RT1 qty=1`). Consequently, automated budget tests still compute power/mass/IP67 compliance on phantom parts (`ICM-42688-P`, `ADXL372`, `BMP581`, `USB4720-03-A`, `EVPAWCD4A`).

---

### [I-01] & [I-02] INFORMATIONAL — Repo Hygiene, Generator/PCB Drift, and Subagent Tool Config
- **Working-tree / generator drift (`I-01`):** `hardware/kicad/production/gerbers/` has 10 untracked duplicate `.gbr` files alongside `.gtl/.gbl/...`, repo root has an untracked duplicate `erc_report.json`, and `hardware/kicad/generate_kicad.py` (line 2039) still emits `(size 0.4) (drill 0.2)`, so re-running the generator will overwrite manual `.kicad_pcb` edits (`0.30 mm` via drills and `J1` placement).
- **Agent config (`I-02`):** `.agents/agents/cold-reviewer.md` (line 7) lists `tools: [view_file, grep_search, run_terminal_command]` instead of current tool registry names.

---

## Requirements Traceability Summary

| Req ID / Spec | Requirement Target | Status | Current Design / Diff Evidence |
| :--- | :--- | :---: | :--- |
| **`R1.1` Accel Range & Rate** | `0–200 g`, `>= 200 Hz` (`400–800 Hz` high-g) | **FAIL** | `U4` (`ADXL372`) is **DNP** in schematic/PCB/BOM (`7592f6e`) and compiled out via `HKS_HIGHG_DNP=1` (`hal_nrf5340_stub.c:57`). Clips at **`±16 g`**; `U3` footprint unmanufacturable (`C-01`, `C-02`). |
| **`R1.2` Gyro Range & Rate** | `±2000 dps`, `>= 200 Hz` | **FAIL (HW) / DEGRADED (FW)** | `LSM6DS3TR-C` silicon supports `±2000 dps`, but `U3` LGA-14 footprint is 2-row `0.40 mm` (`C-01`), firmware uses `ICM-42688-P` gyro scale (**`-12.89%` error**) and `208 Hz` ODR (**`+4.0%` clock drift**), and `BMI270` alternate shorts `OSDO` to `GND` (`C-04`). |
| **`R2.1` Waterproofing & Enclosure** | `IP67` (`1 m / 30 min`), `<= 55×40×12 mm`, `<= 40 g`, `200 g` shock | **FAIL** | `J1` (`USB4105-GF-A`) and `SW1` (`SKRPABE010`) are **IP20 unsealed**, exceed front `1.25 mm` Z-clearance (`3.16 mm` & `2.50 mm`), `SW1` misses 2-pad footprint, and `J1` THT shield legs risk puncturing `502535` LiPo pouch (`C-03`). |
| **`R2.2` Battery Life & Safe Charging** | `>= 8 h` continuous logging; `0 °C..45 °C` JEITA NTC protection | **FAIL (Safety)** | `500 mAh` capacity (`~29 h`) exceeds `8 h`, **but** populating `RT1` in parallel with `BT1` pack NTC (`10k \|\| 10k`) makes `-5 °C` read as `+11.1 °C` (**defeats `< 0 °C` cold-charge cutoff**), `VBAT` uses `0.09 mm` traces, `VBUSOUT` shorted to `VBUS_5V`, and PMIC I2C config is missing (`C-05`, `H-01`). |
| **`R2.3` On-Board Flash Logging** | `>= 2 h` lossless (`128 MB` SPI NAND, CRC32 + SHA-256, crash recovery) | **FAIL (Alternates & Stack)** | Primary `MX35UF1G24AD` is `128 MiB` NAND, **but** BOM alternates `FM25M64C` (`8 MiB` NOR) and `IS25WP256D` (`32 MiB` NOR) are incompatible NOR parts below `38.7 MB` session size (`C-04`), and `hks_flash_log_init()` overflows Cortex-M33 stack (`~23 KiB`, `H-03`). |
| **Target MCU / BLE 5.3 / USB CDC** | Dual-core nRF5340 firmware + USB-C CDC-ACM + BLE 5.3 2M PHY | **FAIL** | Only host-compiled C libraries + dummy RAM stub (`hal_nrf5340_stub.c`) exist; zero real nRF5340 peripheral drivers, zero `main()`/Zephyr build, zero USB device stack, zero BLE 5.3 stack (`C-06`). |
| **Barometer Bench/Door Detection** | `25 Hz` pressure (`1/64 Pa/LSB`) via ePTFE vent | **FAIL** | `U6` footprint is fake 2-row LGA-10 (`C-01`), `LPS22DFTR` pinout mismatches Bosch `BMP581` net assignment, and `hks_hal_baro_read()` is hardcoded to `BMP581` (`0x47`) so `LPS22DFTR` (`0x5D`) always fails (`C-04`). |
| **Anchor-Free Trajectory & Shift Analytics** | `<= 2.0 m` RMSE, shift timing `<= 1.5 s`, on-ice stoppage immunity | **DEGRADED** | Passes synthetic benchmark only because `physics_sim.py` injects oracle `SHIFT_HINT` markers never emitted by firmware; real `>= 5 s` on-ice faceoffs trigger bench teleportation, and timestamp gaps corrupt output timeline (`H-04`, `M-01`). |
| **PCB Fabrication & Turnkey Package** | DRC-clean, JLCPCB 4-layer manufacturable, consistent BOM/CPL/Gerbers | **FAIL** | All 367 vias have `0.050–0.0625 mm` annular ring (`0.30 mm` drill / `0.40 mm` pad), turnkey ZIPs bundle contradictory mixed + stale split drill files and stale ODB++/IPC-2581/PDFs, and `pos_top.csv` is out of sync (`H-01`, `H-02`). |


---

# Second Cold Audit (`HEAD = 3b23e02`, 2026-11-29)

**Verdict:** **STILL DO NOT FABRICATE / NOT PRODUCTION-READY**  
*(Read-only audit of commit `3b23e02`.)*

Commit `3b23e02` resolved several major issues from the first audit (4-sided LGA footprints, `0–15 g` spec update, `SW1`/`A1` pad layouts, `LSM6DS3TR-C` gyro scale, `LPS22DFTR` pinout/driver, `RT1` DNP parity, `VBUSOUT` separation, `hks_flash_log.c` scratch buffers, `hks_protocol.c` CRC-before-drain, `SerialCdcTransport` buffer flush, and `ekf_hz=50`). However, **the latest PCB fails DRC with 46 violations including 9 direct copper shorts (baked into the exported Gerbers), 87 vias still have `0.050 mm` annular rings, power rails remain `0.09 mm`, the MCU HAL is still a RAM stub, and `fusion_pipeline.py` introduced an `UnboundLocalError`.**

## Verification Checks Run
- `make -C firmware test`: **PASS** (`ALL 13 M3 TESTS PASSED`)
- `python3 hardware/power_budget.py` & `python3 hardware/tests/test_hardware_budgets.py`: **PASS** (`Ran 8 tests in 7.772s OK`)
- `python3 docs/validate_contract.py`: **PASS** (`CONTRACT_VALID`, `Ran 27 tests in 6.028s OK`)
- `pytest`: not installed in the local Python environment (`sim/tests` and `e2e` pytest suites not executed via `pytest`).

## Remaining & Newly Introduced Findings

### [CRITICAL-1] PCB Fails DRC with 46 Violations & 11 Unconnected Nets (9 Copper Shorts Exported to Gerbers)
- **Files:** `hardware/kicad/drc_report.json`, `drc_report.json`, `hardware/kicad/production/hockey_sensor_gerbers_and_drills.zip`
- **Evidence:**
  - `hardware/kicad/drc_report.json` (`2026-11-29T08:25:37`) reports **46 DRC violations** and **11 unconnected items**:
    - **9 `shorting_items` errors**: `/GND` shorted to `/VDD_3V0` (3×), `/I2C0_SCL_1V8_P1.03` shorted to `/I2C0_SCL_3V0` (3×), `/MAG_INT_3V0` shorted to `/VDD_3V0`, `/IMU_INT2_P0.05` shorted to `/IMU_INT1_P0.04`, and `/IMU_INT1_P0.04` shorted to `/GND`.
    - **5 `tracks_crossing`**, **16 `clearance`** (down to `0.0154 mm` vs `0.0900 mm` min), **1 `solder_mask_bridge`**, **10 `track_dangling`**, **1 `via_dangling`**, **3 `hole_to_hole`** (`0.0686 mm`), **1 `lib_footprint_mismatch`**, and **11 unconnected items**.
  - Meanwhile, root `drc_report.json` is stale (`0 violations` from `2026-11-26T09:01:06`), and `hockey_sensor_gerbers_and_drills.zip` (`08:26`) was exported with these shorts and unconnected nets present.

### [CRITICAL-2] Target MCU Firmware Is Still a Dummy RAM Stub (`hal_nrf5340_stub.c` & `main.c`)
- **Files:** `firmware/app/CMakeLists.txt` (lines 9–18), `firmware/app/src/main.c` (lines 20–74), `firmware/hal/hal_nrf5340_stub.c` (lines 191–224)
- **Evidence:**
  - `firmware/app/CMakeLists.txt` still links `../hal/hal_nrf5340_stub.c`, where `hks_hal_spi_xfer`, `hks_hal_i2c_write_read`, `hks_hal_nand_*`, `hks_hal_usb_cdc_*`, and `hks_hal_imu_read_fifo` (`*out_count = 0u` unconditionally) remain dummy stubs.
  - `firmware/app/src/main.c` never calls `hks_hal_imu_init()`, `hks_hal_mag_init()`, or `hks_hal_baro_init()`, never logs `AUX_ENV` (mag/baro), passes hardcoded `frame_flags = 0u` and `bh.odr_hz = 0` to `hks_flash_log_append_imu_batch()`, and registers no BLE GATT/NUS service or USB CDC-ACM RX/TX callbacks.

### [HIGH-1] 87 Vias Still Have `0.050 mm` Annular Ring + Primary Power Rails Still `0.09 mm` (`3.5 mil`)
- **Files:** `hardware/kicad/hockey_sensor.kicad_pcb`
- **Evidence:**
  - `290` vias were enlarged to `(size 0.5) (drill 0.3)`, but **`87` vias remain `(size 0.4) (drill 0.3)`** (`0.050 mm` annular ring, below JLCPCB's `0.10–0.13 mm` 4-layer minimum).
  - All routed segments on `/VBAT` (`8/8`), `/VSYS` (`11/11`), `/VDD_3V0` (`46/46`), `/VBUS_5V` (`18/18`), `/VBUSOUT` (`18/18`), and `132/149` segments on `/VDD_1V8` are still **`0.09 mm` (`3.5 mil`)** minimum-width traces.

### [HIGH-2] `sim/fusion_pipeline.py` Has a New `UnboundLocalError` + Remaining `208 Hz` vs `200 Hz` ODR Mismatch
- **Files:** `sim/fusion_pipeline.py` (lines 1151–1159), `firmware/hal/hal_nrf5340_stub.c` (line 204), `INTERFACE_CONTRACT.json` (line 1346)
- **Evidence:**
  - **New `UnboundLocalError` (`fusion_pipeline.py:1155`)**: In the `cfg.output_hz > ekf_hz` upsampling branch, `t_out = (1.0 - alpha[:, 0]) * t_ekf[k0_arr] + alpha[:, 0] * t_ekf[k1_arr]` references `alpha`, `k0_arr`, and `k1_arr` **before** lines 1156–1159 define them (currently masked only because `ekf_hz` defaults to `50 == output_hz`).
  - **`208 Hz` vs `200 Hz` ODR Drift**: `hal_nrf5340_stub.c:204` configures `LSM6DS3TR-C` for **`208 Hz`** (`0x54`/`0x5C`), while `INTERFACE_CONTRACT.json`, `flash_codec.py`, and `fusion_pipeline.py` still assume **`200 Hz`** (`+4.0%` clock drift = `+288 s` over 2 h).

### [MEDIUM-1] `hockey_sensor_pos_top.csv` Out of Sync with CPL (`72` vs `76` Rows) & `J1` Footprint Mismatch
- **Files:** `hardware/kicad/production/hockey_sensor_pos_top.csv`, `hardware/kicad/production/hockey_sensor_cpl_pick_and_place.csv`
- **Evidence:**
  - `hockey_sensor_pos_top.csv` has **72 rows** (missing `C28`, `J2`, `RT1`, `U4` vs `76` in `hockey_sensor_cpl_pick_and_place.csv`).
  - `J1` still uses footprint `HKS:USB_C_Receptacle_GCT_USB4720-03-A_IP67` (`lib_footprint_mismatch` warning in DRC) while BOM/MPN is `USB4105-GF-A`.

### [LOW-1] Remaining `~2 KiB` Stack Array in `hks_flash_log_erase_all()`
- **Files:** `firmware/src/hks_flash_log.c` (line 2013), `firmware/app/prj.conf` (line 27)
- **Evidence:** While the 2–6 KiB page/window buffers were moved into `hks_flash_log_t`, `hks_flash_log_erase_all()` still allocates `uint16_t blocks_to_erase[998]` (`1,996 B`, ~49% of Zephyr's `4096 B` `CONFIG_MAIN_STACK_SIZE`) on the stack.

## Summary of Items Resolved in `3b23e02`
- **C-01**: All 4 MEMS LGA footprints (`U3`, `U4`, `U5`, `U6`) converted to 4-sided `0.50 mm` perimeter LGAs.
- **C-02**: `PROJECT_SPEC.md` and `INTERFACE_CONTRACT.json` updated to `0–15 g` (`U4` kept DNP).
- **C-03 (pads)**: `SW_SPST_EVPAW` updated to 4-pad `SKRPABE010` layout and `Johanson_2450AT18B100` updated to 3-pad layout.
- **C-04 (scale/pinouts/alternates)**: Gyro scale updated to `70.0 mdps/LSB`; incompatible `U3`/`U6`/`U7` alternates removed from BOM; `u3_nets` (`SDx`/`SCx`) and `u6_nets` (`LPS22DFTR`) pinouts fixed; `hks_hal_baro_read` updated for `LPS22DFTR` (`0x5D`).
- **C-05**: `RT1` marked `DNP` in both BOMs (`BT1` 3-wire NTC only); `NTCCFG`/`IBATSET` writes added to `hks_hal_pmic_read`.
- **H-01 (`VBUSOUT`)**, **H-02 (drill deduplication)**, **H-03 (page/window scratch buffers)**, **M-01 (`50 Hz` EKF, mag averaging, tilt-dip Jacobian, Joseph update, bout merge)**, **M-02 (`ACK_VERIFY`/drain/`reset_input_buffer`)**, **M-03 (`hks_attitude.c`)**, and **L-01 (BOM sync)** were addressed.


---

# Third Cold Audit (`HEAD = acee86c`, 2026-11-29)

**Verdict:** **NOT FABRICATION-READY (DRC & ZIP Drill Regression + Zephyr HAL Runtime Bugs)**  
*(Read-only audit of commit `acee86c`.)*

Commit `acee86c` resolved the 9 copper shorts, 5 crossing tracks, 87 undersized `0.40 mm` via pads (all 380 vias are now `0.50 mm` pad / `0.30 mm` drill), `0.09 mm` power rail traces (widened to `0.15–0.20 mm`), `fusion_pipeline.py:1155` `UnboundLocalError`, `208 Hz` ODR contract support, `hks_flash_log_erase_all()` stack array, and added a real Zephyr HAL (`hal_nrf5340_zephyr.c`). However, **the PCB still fails DRC with 15 violations and 7 unconnected items, the Gerber ZIP still bundles contradictory old + new drill files, and the new Zephyr HAL/app has several runtime-blocking bugs.**

## Verification Checks Run
- `make -C firmware test`: **PASS** (`ALL 13 M3 TESTS PASSED`)
- `python3 hardware/tests/test_hardware_budgets.py`: **PASS** (`Ran 8 tests in 2.680s OK`)
- `python3 docs/validate_contract.py`: **PASS** (`CONTRACT_VALID`, `Ran 27 tests in 1.325s OK`)
- `pytest`: not installed in the local Python environment (`sim/tests` and `e2e` pytest suites not executed via `pytest`).

## Remaining & Newly Introduced Findings

### [CRITICAL-1] PCB Still Fails DRC with 15 Violations & 7 Unconnected Items
- **Files:** `hardware/kicad/drc_report.json` (`2026-11-29T10:43:19`), `drc_report.json` (stale `2026-11-26`)
- **Evidence:**
  - **8 `clearance` errors** (`0.0745–0.0863 mm` actual vs `0.0900 mm` min)
  - **2 `solder_mask_bridge` errors** (front solder mask aperture bridges items with different nets)
  - **4 `via_dangling` warnings** and **1 `lib_footprint_mismatch` warning** (`USB_C_Receptacle_GCT_USB4105-GF-A`)
  - **7 unconnected items**
  - Root `drc_report.json` remains stale (`0` violations from `2026-11-26`).

### [CRITICAL-2] `hockey_sensor_gerbers_and_drills.zip` Still Bundles Contradictory Old + New Drill Files
- **Files:** `hardware/kicad/production/hockey_sensor_gerbers_and_drills.zip`
- **Evidence:**
  - Even though `hockey_sensor-PTH.drl` and `hockey_sensor-NPTH.drl` were deleted from `hardware/kicad/production/gerbers/` on disk, `hockey_sensor_gerbers_and_drills.zip` (`17` files) still contains **both** old `hockey_sensor-PTH.drl` (`5,808 B`, `08:27:02`) + `hockey_sensor-NPTH.drl` (`382 B`, `08:27:02`) **and** the new mixed-plating `hockey_sensor.drl` (`5,957 B`, `10:43:40`), causing double-hit drills / CAM rejection.

### [HIGH-1] Zephyr HAL (`hal_nrf5340_zephyr.c`), Devicetree Overlay, and `main.c` Have Runtime-Blocking Bugs
- **Files:** `firmware/hal/hal_nrf5340_zephyr.c` (lines 166, 199, 231–242), `firmware/app/boards/nrf5340_hks_cpuapp.overlay`, `firmware/app/src/main.c` (lines 28–36, 92–94, 127–129, 147–170)
- **Evidence:**
  - **`LSM6DS3TR-C` FIFO Never Populated & Overclocked**: `FIFO_CTRL3` (`0x08`) is never configured (defaults to `0x00` = gyro & accel disabled in FIFO, so `FIFO_STATUS1` always reads `0`); `FIFO_DATA_OUT_L/H` (`0x3E..0x3F`) is a 2-byte word port rather than a 12-byte register burst; and `16 MHz` SPI (`line 166`) exceeds `LSM6DS3TR-C`'s `10 MHz` max SPI clock.
  - **Missing `pinctrl` in Devicetree Overlay**: `nrf5340_hks_cpuapp.overlay` enables `&spi4`, `&spi1`, `&i2c0`, `&i2c2`, and `&spi3` without `pinctrl-0` / `pinctrl-names` pin assignments.
  - **BLE NUS RX Is a No-Op**: `nus_rx_write()` (`main.c:28-36`) discards incoming bytes and never feeds `hks_protocol_feed_bytes()` or sends `bt_gatt_notify()`.
  - **Stale `aux_env.validity_flags` & Ignored `step_out.frame_flags`**: `main.c:147,155,170` ORs `validity_flags` cumulatively without clearing after `hks_flash_log_append_aux_env()`, marking stale `25 Hz` baro and `1 Hz` PMIC readings as fresh at `50 Hz`; `frame_flags` ignores `step_out.frame_flags` from `hks_attitude_step()`.

### [LOW-1] `pos_top.csv` vs `cpl_pick_and_place.csv` Row-Count Mismatch (`72` vs `71`)
- **Files:** `hardware/kicad/production/hockey_sensor_pos_top.csv`, `hardware/kicad/production/hockey_sensor_cpl_pick_and_place.csv`
- **Evidence:** `acee86c` removed DNP rows from `cpl_pick_and_place.csv` (`71` rows), while `pos_top.csv` still has `72` rows.


---

# Fourth Cold Audit (`HEAD = d64999e`, 2026-11-29)

**Verdict:** **NOT FABRICATION-READY (4 Unconnected Critical Nets + 7 Clearance DRC Errors + Zephyr Thread-Safety Race)**  
*(Read-only audit of commit `d64999e`.)*

Commit `d64999e` resolved the contradictory drill files in `hockey_sensor_gerbers_and_drills.zip` (now `14` files with only `hockey_sensor.drl`), synced `hockey_sensor_pos_top.csv` with `hockey_sensor_cpl_pick_and_place.csv` (`71` vs `71` rows), synced root `drc_report.json` with `hardware/kicad/drc_report.json`, fixed `LSM6DS3TR-C` FIFO configuration (`FIFO_CTRL3 = 0x09`, `8 MHz` SPI, 2-byte `FIFO_DATA_OUT_L` reads), added `pinctrl` pin assignments in `nrf5340_hks_cpuapp.overlay`, wired BLE NUS RX/TX chunked notifications, and cleared `aux_env.validity_flags` after each `AUX_ENV` append. However, **4 nets remain unconnected (including `/PMIC_VSET2` and `/I2C0_SCL_1V8_P1.03`), 7 clearance errors remain in DRC, the turnkey ZIP dropped CAD/STEP/PDF deliverables, and `main.c` has a thread-safety race between BLE RX and the main loop.**

## Verification Checks Run
- `make -C firmware test`: **PASS** (`ALL 13 M3 TESTS PASSED`)
- `python3 hardware/tests/test_hardware_budgets.py`: **PASS** (`Ran 8 tests in 2.289s OK`)
- `python3 docs/validate_contract.py`: **PASS** (`CONTRACT_VALID`, `Ran 27 tests in 1.102s OK`)
- `pytest`: not installed in the local Python environment (`sim/tests` and `e2e` pytest suites not executed via `pytest`).

## Remaining & Newly Observed Findings

### [CRITICAL-1] PCB Still Fails DRC with 9 Violations & 4 Unconnected Nets (Including `/PMIC_VSET2` and `/I2C0_SCL_1V8_P1.03`)
- **Files:** `hardware/kicad/drc_report.json` (`2026-11-29T14:13:38`), `drc_report.json` (`2026-11-29T14:13:38`)
- **Evidence:**
  - **4 Unconnected Items:**
    1. `U2` Pad `16` (`/PMIC_VSET2`) — floating `VSET2` leaves `nPM1300` `BUCK1` (`VDD_1V8`) voltage selection undefined.
    2. `U1` Pad `AF2` (`/I2C0_SCL_1V8_P1.03`) — disconnects `I2C0` clock from `U5` (`MMC5983MA`), `U6` (`LPS22DFTR`), and `U8`.
    3. `U1` Pad `T2` (`/GND`) — missing connection to `/GND` track on `F.Cu`.
    4. `U1` Pad `AD2` (`/ADXL_INT2_P0.07`) to `U4` Pad `9` (low impact while `U4` is DNP).
  - **9 DRC Violations:**
    - **7 `clearance` errors** (`0.0745–0.0873 mm` actual vs `0.0900 mm` min)
    - **1 `track_dangling` warning**
    - **1 `lib_footprint_mismatch` warning** (`USB_C_Receptacle_GCT_USB4105-GF-A`)

### [HIGH-1] Zephyr Thread-Safety Race Between BLE `nus_rx_write()` and `main()` Loop
- **Files:** `firmware/app/src/main.c` (lines 56–82, 136–205)
- **Evidence:**
  - `nus_rx_write()` executes in Zephyr's Bluetooth RX context and directly calls `hks_protocol_feed_bytes(&g_proto, ...)`, which reads/mutates `g_proto` and `g_flash_log` (including `scratch_frame`, `scratch_payload`, `scratch_page`, and SPI3 NAND transactions) while `main()` concurrently runs `hks_flash_log_append_*()` and `hks_protocol_poll_usb(&g_proto)` with **no mutex (`k_mutex`) or message queue** serialization.

### [MEDIUM-1] Turnkey PCBA ZIP (`hockey_sensor_turnkey_pcba_package.zip`) Dropped STEP/ODB++/IPC-2581/PDFs
- **Files:** `hardware/kicad/production/hockey_sensor_turnkey_pcba_package.zip`
- **Evidence:**
  - Shrinks from `13` files (`1.97 MB`) to `7` files (`171 KB`), omitting `hockey_sensor_pcba.step`, `hockey_sensor_odb.zip`, `hockey_sensor_ipc2581.xml`, and the schematic/PCB PDFs (while `FAB_NOTES.txt` inside still carries the `2026-11-26` timestamp).

### [LOW-1] `base_flags` in `main.c:117-118` Still Unconditionally Sets `HKS_FLAG_HIGH_G_ACTIVE` When `U4` Is Present
- **Files:** `firmware/app/src/main.c` (lines 117–118)
- **Evidence:** `base_flags` sets `HKS_FLAG_HIGH_G_ACTIVE` whenever `hks_hal_highg_is_present()` is true rather than gating on actual high-g takeover (`step_out.frame_flags`). (Currently benign on `0–15 g` builds where `U4` is DNP.)
