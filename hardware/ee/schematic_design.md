# `hockey_sensor` — Electrical Engineering Schematic & PCB Design Specification

**Document ID:** `HKS-EE-1.0.0`  
**Contract Authority:** [`../../INTERFACE_CONTRACT.json`](../../INTERFACE_CONTRACT.json) (`v1.0.0`)  
**System Specification:** [`../../PROJECT_SPEC.md`](../../PROJECT_SPEC.md)  
**Pinmux & Bus Map:** [`pinmux_and_buses.json`](./pinmux_and_buses.json)  
**Electrical BOM:** [`bom.csv`](./bom.csv)

---

## 1. Anchor-Free & Zero-GPS Architecture Verification

`hockey_sensor` operates **100% autonomously on the player's chest** inside indoor ice rinks. By design and hardware exclusion:
- **Zero GPS/GNSS**: No GNSS receiver IC, no L1/L5 active/passive patch antenna, no LNA, no SAW filter (`uses_gps = false`).
- **Zero External Anchors / Beacons / UWB**: No UWB transceiver (`DW3000`/`SR150`), no Time-of-Flight ranging radio, no rink-side anchor sync circuitry (`uses_external_anchors = false`, `uses_uwb = false`).
- **On-Body Sensing Suite (100% Live In-Stock JLCPCB Turnkey SMT Parts)**: Nordic `nRF5340-QKAA` SoC (`C3606967`), `NPM1300-CAAA-R7` WLCSP-35 PMIC/charger/fuel gauge (`C25346894`), `LSM6DSOXTR` 6-DOF IMU (`SPIM4`, `C481766`), `MMC5603NJ` WLCSP-4 native `1.8 V` 3-axis magnetometer (`TWIM0`, `0x30`, `C404328`), `LPS22HHTR` barometer (`TWIM0`, `0x5D`, `C2827824`), and `W25N01GWZEIG` 128 MiB SLC SPI NAND with on-die ECC (`QSPI`/`SPIM3`, `C2940194`, verified pin-compatible alternate `GD5F1GQ5REYIGR` `C2927042`).
- **Native 1.8 V Sensor Simplification**: Upgrading `U5` to `MEMSIC MMC5603NJ` (`WLCSP-4`, `VDD = 1.62–3.6 V`) eliminates the `3.0 V` magnetometer level-translation stage completely. `U8` (`PCA9306DCUR`), `U9` (`SN74AXC1T45DRLR`), `R15`, `R16`, `R17`, `R20`, `C17`, and `C18` are permanently removed from the schematic, PCB, BOMs, and CPLs, while `C15` is upgraded to `4.7 µF 25 V 0603` (`GRM188R61E475KE11D`, `C90057`) on `/VDD_1V8` directly beside `U5` to meet the official MEMSIC `>= 2.2 µF` minimum bypass requirement.
- **High-g IMU Removal (Rev 1.0 Single-IMU Baseline)**: `U4` (`ADXL372BCCZ-RL7`), `C14` (`/ADXL_BYP`), and `R10` (`10 kΩ` `CS_HIGHG_N` pull-up) are **completely removed** from the Rev 1.0 schematic, PCB, BOMs, and CPLs. Freed `nRF5340` `SPIM1`/INT pins (`P0.19–P0.22`, `P0.06–P0.07` / balls `AB2, AD2, AK16, AK18, AL13, AL15`) and spare `P1.01` (`ball P2`, formerly `MAG_INT`) are cleanly terminated with `(no_connect)` markers, leaving `U3` (`LSM6DSOXTR`) on dedicated `SPIM4` as the single active IMU.

---

## 2. Dual-Buck Power Tree & Charging Architecture (`NPM1300-CAAA-R7`, WLCSP-35)

`INTERFACE_CONTRACT.json` defines `system_voltage_v = 1.8 V` for the SoC, digital buses, primary IMU, magnetometer, barometer, and QSPI NAND flash. Operating `nRF5340-QKAA` in `1.8 V` Normal Voltage Mode enforces an absolute maximum GPIO input voltage of `VDD + 0.3 V = 2.1 V`. While every active sensor and memory IC now runs natively at `1.8 V` (`BUCK1`), the green/red status LEDs `LD1`/`LD2` ($V_F = 2.0\text{–}2.4\text{ V}$) still require a `3.0 V` anode supply (`BUCK2`), switched on the low side by `Q1` (`NTZD3154NT1G`).

The design utilizes **both integrated buck converters** of `U2` (**`NPM1300-CAAA-R7`**, `WLCSP-35`, `3.08 × 2.38 mm` body, **5 rows `A–E` × 7 cols `1–7`** anisotropic pitch `0.419 mm (X) × 0.440 mm (Y)`, LCSC `C25346894`, POFV via-in-pad on active inner balls only):

```text
  [USB-C VBUS 5V] ---> [D1 TVS + C19 4.7uF 25V] ---> [NPM1300-CAAA-R7 VBUS B1/B2] (22 V OVP, 500 mA USB limit; VBUSOUT C3 w/ C31 1.0uF)
                                           |
  [402025 200 mAh LiPo] <----------------->+ (VBAT D1/D2 w/ C30 4.7uF 25V; VSYS C1/C2 w/ C29 10uF + PVDD C7 w/ C35/C36 2x10uF; JEITA 0..45 C via BT1 10k NTC -> D3; RT1 DNI)
  (R_int=180mOhm@25C, 540mOhm@0C)          |
                                           +---> [BUCK1: 1.8 V] (SW1 B7 -> L1 2.2 uH -> VOUT1 B6 / VDDIO E4, R1 R_VSET1=47 kOhm on E2, C20=10uF)
                                           |       |--> nRF5340-QKAA (VDD=VDDH=1.8V Normal Mode; DCCH J1 N.C.)
                                           |       |--> W25N01GWZEIG (VCC=1.8V, on-die 1-bit/528B ECC)
                                           |       |--> LSM6DSOXTR (VDD=VDDIO=1.8V, WHO_AM_I=0x6C)
                                           |       |--> MMC5603NJ (VDD=1.8V direct I2C0 0x30, local C15=4.7uF 0603 >=2.2uF)
                                           |       |--> LPS22HHTR (VDD=VDDIO=1.8V, SDO/CS=1V8 -> 0x5D, WHO_AM_I=0xB3, Pin 7 INT_DRDY -> P1.04)
                                           |       +--> Q1 (NTZD3154NT1G) 1.8 V Gates (P1.07/P1.08)
                                           |
                                           +---> [BUCK2: 3.0 V] (SW2 D7 -> L2 2.2 uH -> VOUT2 C6, R2 R_VSET2=150 kOhm on E1, C21=10uF, C16=100nF)
                                                   +--> Status LEDs (LD1 Green, LD2 Red/Amber via 1 kOhm R18/R19 + Q1 low-side N-MOSFET)
```

### 2.1 `NPM1300-CAAA-R7` (WLCSP-35) Configuration & Fuel Gauging
- **WLCSP-35 Ball Map (`A1..E7`, `0.419 × 0.440 mm` pitch, 27 connected balls, 8 NC balls; all 35 pads uniform SMD `Ø0.220 mm`)**:
  - Power inputs/outputs (paired power balls bridged on `F.Cu`): `VBUS` (`B1, B2`), `VSYS` (`C1, C2`), `PVDD` (`C7`), `VBAT` (`D1, D2`), `VBUSOUT` (`C3`), `SW1` (`B7`), `VOUT1` (`B6`), `SW2` (`D7`), `VOUT2` (`C6`), `VDDIO` (`E4`).
  - Ground balls: `AVSS` (`A6`), `PVSS1` (`A7`), `PVSS2` (`E7`), plus unused load-switch pins `LSOUT1/2` (`A4, A5`) and `LSIN1/2` (`B4, B5`) tied to `/GND` per `U2_nPM1300-QEAA.pdf` Fig. 59 p. 160 -> `/GND` (`In1.Cu`).
  - Control/I2C/IRQ balls: `VSET1` (`E2`), `VSET2` (`E1`), `SCL` (`E3`), `SDA` (`E5`), `NTC` (`D3`), `SHPHLD` (`D4`), `GPIO0` (`D6` -> `PMIC_INT`).
  - Unused NC balls (no vias, no traces): `A1–A3` (`LED0–LED2`), `B3` (`CC2`), `C4–C5` (`GPIO3/2`), `D5` (`CC1`), `E6` (`GPIO1`).
- **`BUCK1` (`1.8 V` System Rail)**:
  - Programmed at hardware reset via `R1` (`R_VSET1 = 47 kΩ` ±1%, 0402, `0402WGF4702TCE`, LCSC `C25792`) from `VSET1` (`E2`) to `GND`.
  - Inductor `L1 = 2.2 µH` (shielded 2016, `MWTC201608S2R2MT`, LCSC `C2840987`), output cap `C20` (`10 µF` `25 V` X5R 0603, `Samsung CL10A106MA8NRNC`, LCSC `C96446`).
  - Efficiency `η ≈ 90%` across `1–20 mA` active logging range (`Mode = Auto` hysteretic/PWM).
- **`BUCK2` (`3.0 V` Status LED Auxiliary Rail)**:
  - Programmed at hardware reset via `R2` (`R_VSET2 = 150 kΩ` ±1%, 0402, `0402WGF1503TCE`, LCSC `C25755`) from `VSET2` (`E1`) to `GND`.
  - Inductor `L2 = 2.2 µH` (identical to `L1`), output cap `C21` (`10 µF` `25 V` X5R 0603, `Samsung CL10A106MA8NRNC`, LCSC `C96446`) + local `C16` (`100 nF` `0402`, `C1525`).
  - Supplies the anodes of status LEDs `LD1` (`LTST-C191KGKT`, green, $V_F \approx 2.0\text{ V}$ typ / $2.4\text{ V}$ max) and `LD2` (`LTST-C191KRKT`, red/amber) via `1 kΩ` current-limiting resistors (`R18`/`R19`). Because `MMC5603NJ` now runs natively on `BUCK1` (`1.8 V`), `BUCK2` carries zero continuous sensor load and can be software-disabled via PMIC I2C whenever LEDs are off or during deep standby (`Mode 5a/5b`).
- **Status LED Low-Side Driver (`Q1` `NTZD3154NT1G`) & Polarity Standardization**:
  - Because `LTST-C191KGKT` has $V_F = 2.0\text{ V}$ typ ($2.4\text{ V}$ max), it cannot illuminate reliably on a `1.8 V` rail at `0 °C`. Therefore `LD1`/`LD2` anodes connect to **`BUCK2 = 3.0 V`** through `1 kΩ` resistors (`R18`/`R19`), and their cathodes are switched on the low side by **`Q1`** (`onsemi NTZD3154NT1G`, LCSC `C145189`, active dual logic-level N-MOSFET, $V_{GS(\text{th})} \le 1.0\text{ V}$, $R_{DS(\text{on})} \le 0.90\ \Omega$ @ $1.8\text{ V}$, ESD-protected gates, `SOT-563`; drop-in alternates `SSM6N56FE,LM` `C146449` / `SI1024X-T1-GE3` `C86784` / `DMG1024UV-7` `C2759893`). `nRF5340` `1.8 V` GPIOs `P1.07` (`LED_STATUS_G`) and `P1.08` (`LED_STATUS_R`) drive the `Q1A`/`Q1B` gates (with `100 kΩ` gate pulldowns `R12`/`R13`), keeping `nRF5340` GPIOs strictly `<= 1.8 V` (`<< 2.1 V` AbsMax).
  - `LD1` and `LD2` follow KiCad/IPC-7351 standard diode polarity (**Pin 1 = Cathode `K`**, **Pin 2 = Anode `A`**) placed at **`0°` rotation** on the PCB (Cathode on Left facing `Q1` with `F.SilkS` cathode bar on Left; Anode on Right facing `R18`/`R19`) for clean, uncrossed `F.Cu` routing.
- **JEITA Cold-Safe LiPo Charging, Dedicated `VSYS`/`PVDD` Decoupling & Fuel Gauge**:
  - `BT1`: `402025` `3.7 V` `200 mAh` LiPo pouch cell (`4.0 × 20 × 25 mm`, `4.20 g`) with integrated protection PCM (`2.80 V` HW UVLO, over-current, short-circuit) and integrated `10 kΩ` (`B = 3380 K`) NTC thermistor wired directly to `NPM1300-CAAA-R7 NTC` (`Ball D3`; `RT1` `NCU15XH103F60RC` on PCB is `DNI`, unpopulated backup footprint). `BT1` wire-solder pads have `F.Paste` removed (`NoPaste` DNP) for hand-soldering post-SMT.
  - Mandatory PMIC bulk capacitors (per `nPM1300` Product Specification Fig. 54, p. 157):
    - **`VSYS`/`PVDD` (3× `10 µF` `25 V` X5R 0603, `Samsung CL10A106MA8NRNC`, LCSC `C96446`)**: `C29` local to `VSYS` (`C1/C2`), plus dedicated **`C35`** (`10uF_25V_PVDD1`) and **`C36`** (`10uF_25V_PVDD2`) local to `PVDD` (`C7`) and `PVSS1/2` (`A7/E7`).
    - **`VBAT` / `VBUSIN` / `VBUSOUT` / Bucks**: `C30` (`4.7 µF` `25 V` 0603 on `VBAT` `D1/D2`), `C31` (`1.0 µF` `25 V` 0402 placed `2.4 mm` from `VBUSOUT` `C3`), `C19` (`4.7 µF` `25 V` 0603 on `VBUS` `B1/B2`), and `C20`/`C21` (`10 µF` `25 V` 0603 on `BUCK1`/`BUCK2`).
  - Charge current configured via I2C to **`100 mA` (`0.5 C`)** (`BCHGISETMSB = 0x19`, `LSB = 0x00`). JEITA profile inhibits charging `< 0 °C` (critical after cold rink sessions until pod warms to locker-room temperature) and derates/terminates cleanly across `0–45 °C`.
  - System low-battery UVLO threshold set to **`3,000 mV` (`3.0 V`)** in PMIC/firmware (`> 538 mV` above `0 °C` 10% SOC loaded terminal voltage).
  - Fuel gauge reads `VBAT`, `IBAT` (via internal sense), and `NTC` temperature over I2C (`0x6B`) at `1 Hz` (`±3%` SOC accuracy, `±10 mV` voltage).
- **`SHPHLD` Ship Mode & Button Control**:
  - Tactile dome switch `SW1` (`Alps Alpine SKRPABE010`, `4.2 × 3.2 × 2.5 mm`, LCSC `C115360`) pulls `NPM1300-CAAA-R7 SHPHLD` (`Ball D4`) to `GND`. Because `nPM1300 SHPHLD` is pulled up internally to `VBAT` (`3.7–4.35 V > 2.1 V` SoC GPIO AbsMax) and `nPM1300 GPIOMODE[n]` has no hardware `SHPHLD`-mirror mode, `P1.06 BTN_USER_N` is isolated from `SW1`/`SHPHLD` by passive Schottky diode **`D2`** (`Diodes Incorporated BAT54WS-7-F`, `SOD-323`, LCSC `C124205`: cathode to `SW1`/`SHPHLD`, anode to `P1.06` with `100 kΩ` pull-up resistor `R14` / `R_BTN_1V8_100K` to `1.8 V`). When `SW1` is open, `VBAT` reverse-biases `D2` so `P1.06` remains safely at `1.8 V`; when `SW1` is pressed to `GND`, `D2` conducts ($V_F \approx 0.20\text{ V}$ at $16\text{ }\mu\text{A}$ and $\approx 0.25\text{–}0.35\text{ V}$ even at $-40\text{ }^\circ\text{C} \ll V_{IL,\max} = 0.54\text{ V}$), pulling `P1.06` cleanly LOW while `nPM1300 GPIO0` (`Ball D6`, `GPOIRQ -> P1.05 PMIC_INT`) also signals `EVENTSSHPHLD` over `TWIM2`. `nPM1300 GPIO1` (`Ball E6`) is left spare/unconnected. Pressing wakes pod from `370 nA` Ship Mode; long press enters Ship Mode; short press during active mode emits `0x05 EVENT_MARKER` (`BUTTON_MARK`) or starts/stops session.

---

## 3. `nRF5340-QKAA` Core, Decoupling & Clocks

### 3.1 `1.8 V` Normal Voltage Mode & Decoupling (Nordic Config. 2)
- **Supply Mode**: `VDD` and `VDDH` (`U1.E1`) are tied together to **`BUCK1` (`1.8 V`)**, placing `nRF5340-QKAA` in Normal Voltage Mode (`VREGH` bypassed), while **`DCCH` (`U1.J1`) is left unconnected (N.C.)** per `nRF5340` Product Specification v1.2 Figure 14 (p. 51) and Configuration 2, Figure 258 (pp. 803–804).
- **USB `VBUS` Connection**: Even in `1.8 V` Normal Voltage Mode, `nRF5340 VBUS` (`U1.A5`) connects to regulated `/VBUSOUT` from `NPM1300-CAAA-R7` (`Ball C3`) with a dedicated local **`4.7 µF` `25 V` X5R `0603` decoupling capacitor (`C34`, `Murata GRM188R61E475KE11D`, LCSC `C90057`)** directly at `U1.A5`. This powers the internal `USBREG` LDO (`3.3 V` USB transceiver signaling) with a **`4.7 µF` `25 V` `0603` ceramic capacitor (`C22`) on `DECUSB` (`U1.B6`)**. (Because `/VBUSOUT` is regulated by `nPM1300` rather than raw USB hot-plug, no series `2.2 Ω` resistor is required.)
- **DC/DC Inductors**: On `nRF5340-QKAA`, **`DCCD` (Ball `B10`, decoupled at `DECD` `A15`)** is `VREGMAIN` and **`DCC` (Ball `A21`, decoupled at `DECR` `A27` + `DECRF` `G31`)** is `VREGRADIO`. These independent DC/DC buck stages each require a **`10 µH`** `0603` power inductor (`L3 = 10 µH` on `VREGMAIN`/`DCCD` [Ball `B10`], and `L4 = 10 µH` on `VREGRADIO`/`DCC` [Ball `A21`]; primary `Murata LQM18DN100M70L`, LCSC `C713281`, alternate `Sunlord MPH160809S100MT`, LCSC `C6807729`) per Nordic's `nRF5340` Product Specification reference circuitry.
- **Nordic Config. 2 Decoupling Network**:
  - **`DECR` (`U1.A27`) + `DECRF` (`U1.G31`) Radio Supply Node (`/DECR`)**: Tied together directly per Nordic PS v1.2 Figure 258 (p. 803), fed by `L4` (`10 µH`) and decoupled by `C25 = 1.0 µF` `25 V` X5R `0402` (`Samsung CL05A105KA5NQNC`, LCSC `C52923`) at `U1.A27`/`L4.2` plus **`C2 = 2.2 nF` `50 V` X7R `0402`** (`FH 0402B222K500NT`, LCSC `C1531`) placed tight at `U1.G31` (`0.95 mm` `F.Cu` trace, bridged to `L4.2`/`C25.1` on `B.Cu` cleanly beneath the `HFXO` crystal traces).
  - **`DECN` (`U1.A23`)**: `C1 = 100 nF` `10 V` X5R `0402` (`Samsung CL05B104KO5NNNC`, LCSC `C1525`).
  - **`DECD` (`U1.A15`) & `DECA` (`U1.A13`)**: `C24`, `C26 = 1.0 µF` `25 V` X5R `0402` (`Samsung CL05A105KA5NQNC`, LCSC `C52923`).
  - **Local Buck-Input `VDD_1V8` Decoupling**: `C32 = 1.0 µF` `25 V` `0402` local to `U1.A19` (`VDD`) and `C33 = 1.0 µF` `25 V` `0402` local to `U1.B8` (`VDD`).
  - **Redistributed `VDD_1V8` & Rail Decoupling**: 13× `100 nF` `0402` MLCCs (`C1`, `C3`–`C13`, `C16`; `C14` removed with `U4`, `C15` upgraded to `4.7 µF 0603` for `U5` `MMC5603NJ`, `C18` removed with `U8`/`U9`) distributed locally around `U1`'s North, South, East, and West `VDD` banks and adjacent components (`U3`, `U6`, `U7`, and `BUCK2` `3.0 V` LED rail `C16`), paired with `C23` (`4.7 µF` `0603`) `VDD` bulk capacitance.

### 3.2 Clocks (`+/- 50 ppm` Timestamp Compliance)
`INTERFACE_CONTRACT.json §units_and_tolerances.timestamp` mandates `<= ±50 ppm` (`<= 0.36 s` drift over 2 hours). Internal `LFRC` (`~500 ppm`) cannot meet this requirement.
- **`Y2` (`32.768 kHz` Low-ESR LFXO Crystal)**: **`Micro Crystal CM8V-T1A-32.768KHZ-9PF-20PPM-TA-QC`** (`2012` 2-pin SMD, LCSC `C5142652`) connected to `P0.00` (`XL1`, ball `N1`) and `P0.01` (`XL2`, ball `R1`). Tolerance `<= ±20 ppm` (`-40..+85 °C`), `C_L = 9 pF` (matched to `nRF5340` internal programmable `INTCAP = C9PF`), and **max `ESR = 70 kΩ`** (`20 kΩ` margin below `nRF5340`'s `90 kΩ` LFXO max ESR limit for guaranteed cold-rink startup). Guarantees `<= 0.144 s` drift over 2 hours, comfortably inside the `±50 ppm` (`0.36 s`) contract limit.
- **`Y1` (`32 MHz` HFXO Crystal)**: **`NDK NX2016SA-32MHZ-STD-CZS-5`** (`2016` 4-pin SMD, LCSC `C843260`) connected to `XC1` (`C31`) and `XC2` (`B30`), `±10 ppm`, required for BLE 5.3 2M PHY and USB 2.0 Full-Speed (`12 Mbps`) clock accuracy. Footprint `HKS:Crystal_SMD_2016-4Pin_2.0x1.6mm` is verified **Top View CCW** (`Pin 1 = BL` `/HFXO_XC1`, `Pin 2 = BR` `/GND`, `Pin 3 = TR` `/HFXO_XC2`, `Pin 4 = TL` `/GND`, positive CCW signed area) with zero vias on `XC1`/`XC2` and a clear `F.SilkS` Pin-1 dot.

---

## 4. Isolated Peripheral Bus Topology & Silicon Erratum Resolution

### 4.1 Critical `nRF5340` Shared Peripheral ID 9 Resolution (`SPIM1` vs. `TWIM1`)
On `nRF5340-QKAA`, serial peripherals share hardware resource IDs and base addresses on the Application Core:
- **ID 8 (`0x40008000`)**: `SPIM0` / `TWIM0`
- **ID 9 (`0x40009000`)**: `SPIM1` / `TWIM1` *(mutually exclusive — CANNOT be active simultaneously!)*
- **ID 10 (`0x4000A000`)**: `SPIM4` (dedicated high-speed instance)
- **ID 11 (`0x4000B000`)**: `SPIM2` / `TWIM2`

`INTERFACE_CONTRACT.json §hardware_abstraction` logically labels the high-g bus `"SPIM1"` and the `nPM1300` PMIC bus `"TWIM1"`. To maintain zero peripheral ID 9 collision even if a future revision repopulates `SPIM1`:
- **Resolution**: Route the `nPM1300` PMIC I2C bus (`P0.23 SDA`, `P0.24 SCL`) via the `nRF5340` GPIO crossbar to physical silicon instance **`TWIM2` (ID 11, `0x4000B000`)**.
- In `hardware/ee/pinmux_and_buses.json`, `"TWIM1"` is retained as the JSON bus key for 1-to-1 `INTERFACE_CONTRACT.json` parity, explicitly annotated with `"silicon_instance": "TWIM2"`, `"peripheral_id": 11`, `"base_address": "0x4000B000"`, and `"silicon_erratum_note"`.
- **Every active bus occupies a unique peripheral ID**: `TWIM0` (ID 8), `SPIM4` (ID 10), `TWIM2` (ID 11), `SPIM3` (ID 12, driving `W25N01GWZEIG` on dedicated `QSPI` pins `P0.13..P0.18`).

### 4.2 Bus Assignments & Speeds
1. **`SPIM4` (`8 MHz` nominal, `10 MHz` max, Mode 0/3, `1.8 V`, ID 10)**:
   - **Device**: `U3` (`LSM6DSOXTR`, LGA-14L `3.0×2.5 mm` ST `DM00249496_5` Top-View CCW footprint: 4-pin sides `1–4` & `8–11`, 3-pin sides `5–7` & `12–14`, Pin 1 = TL; `WHO_AM_I = 0x6C`, up to `10 MHz` SPI).
   - **Pins**: `P0.08` (`SCK`, `H0H1`), `P0.09` (`MOSI`, `H0H1`), `P0.10` (`MISO`), `P0.11` (`CS_IMU_N`, `10 kΩ` PU `R9` to `1.8 V`).
   - **Firmware Note**: Default Zephyr `cpunet` DTS maps `uart0` to `P0.10/P0.11`; board DTS overlay must set `status = "disabled"` on `cpunet` `uart0` so `SPIM4` operates cleanly.
   - **Interrupts**: `IMU_INT1` (`P0.04`), `IMU_INT2` (`P0.05`).
2. **`SPIM1` (ID 9 — Unpopulated / Removed in Rev 1.0)**:
   - `U4` (`ADXL372BCCZ-RL7`), `C14`, and `R10` are **removed** from Rev 1.0 schematic, PCB, and BOMs. `P0.19–P0.22` and `P0.06–P0.07` are terminated as `(no_connect)` on `U1`; `pinmux_and_buses.json` retains the `"SPIM1"` contract schema entry only for M1/M2 contract test parity.
3. **`TWIM0` (`400 kHz` Fast Mode, Direct `1.8 V`, ID 8)**:
   - **Pins**: `P1.02` (`I2C0_SDA`, high-drive `S0D1/E0E1`), `P1.03` (`I2C0_SCL`, `S0D1/E0E1`), **`2.2 kΩ`** Fast-Mode 400 kHz pull-ups (`R5`/`R6`, `0402WGF2201TCE`, LCSC `C25879`) to `1.8 V`.
   - **`U5` (`MMC5603NJ`, LCSC `C404328`)**: Native `1.8 V` WLCSP-4 (`0.82×0.82 mm`, `0.40 mm` pitch, `HKS:MEMSIC_WLCSP-4_0.8x0.8mm_P0.4mm`) connected directly on `1.8 V` `I2C0` with **zero level shifters**: `A1 = VSA (/GND)`, `A2 = SCL (/I2C0_SCL_1V8_P1.03)`, `B1 = VDD (/VDD_1V8)`, `B2 = SDA (/I2C0_SDA_1V8_P1.02)`. Fixed 7-bit I2C address **`0x30`** (Product ID reg `0x39 = 0x10`), ±30 G 20-bit sensing (`BW=10`, `~0.65 mA` @ 50 Hz). Local bypass capacitor **`C15` (`4.7 µF 25 V 0603`, `GRM188R61E475KE11D`, `C90057`)** sits directly beside `U5` to satisfy the MEMSIC `>= 2.2 µF` minimum bypass requirement for internal SET/RESET coil pulses. `U5` has no `CAP` pin and no I2C `INT` pin (`P1.01` / ball `P2` is spare/NC; firmware polls at `50 Hz`). Placed at KiCad `(131.80, 84.50)` (`+15.50, -1.80 mm` in Frame `S`), **`7.0 mm` clear of the `402025` LiPo cell edge** and `>= 20 mm` from `L1`/`L2`/`U2` to minimize magnetic interference.
   - **`U6` (`LPS22HHTR`, LCSC `C2827824`)**: Direct on `1.8 V` `I2C0`; 100% pin-to-pin drop-in on ST `DM00386636_1` `HKS:LGA-10_2.0x2.0mm_P0.5mm` (Top View CCW: 2-pin edges `(1, 2)` and `(6, 7)`, 3-pin edges `(3, 4, 5)` and `(8, 9, 10)`). **`SDO/SA0` (Pin 5) & `CS` (Pin 6) tied to `1.8 V`** -> 7-bit I2C address **`0x5D`** (`0x5C` if `GND`), **`WHO_AM_I (0x0F) = 0xB3`**, configured in low-noise `ODR/20` mode (`0.65 Pa` RMS @ 25 Hz); **`INT_DRDY` (Pin 7) -> `P1.04`** (`BARO_INT`, 25 Hz); **`RES` (Pin 3) & `GND` (Pins 8, 9) -> `GND`**.
4. **`TWIM1` (Contract) / `TWIM2` (Silicon ID 11, `400 kHz`, `1.8 V`)**:
   - **Pins**: `P0.23` (`I2C2_SDA`, `S0D1`), `P0.24` (`I2C2_SCL`, `S0D1`), `4.7 kΩ` pull-ups (`R7`/`R8`) to `1.8 V`.
   - **Device**: `U2` (`NPM1300-CAAA-R7`, WLCSP-35, 7-bit address **`0x6B`**, 16-bit register addressing).
   - **Signals**: `PMIC_INT` (`P1.05`, `nPM1300 GPIO0` Ball `D6` `GPOIRQ`), `BTN_USER_N` (`P1.06`, isolated from `SW1`/`SHPHLD` Ball `D4` via Schottky `D2` `BAT54WS-7-F` + `100 kΩ` `1.8 V` pull-up `R14`; `nPM1300 GPIO1` Ball `E6` spare).
5. **`QSPI` Contract Bus / `SPIM3` Silicon (`8 MHz` 1-bit SPI NAND, `1.8 V`, ID 12 `0x4000C000`)**:
   - **Pins**: Dedicated `P0.13–P0.16` (`IO0`/`MOSI`, `IO1`/`MISO`, `IO2`/`/WP = 1V8`, `IO3`/`/HOLD = 1V8`, `H0H1`), `P0.17` (`SCK`, `H0H1`), `P0.18` (`FLASH_CS_N`, `10 kΩ` PU `R11` to `1.8 V`).
   - **Device**: `U7` (`Winbond W25N01GWZEIG`, LCSC `C2940194`, 1 Gbit / 128 MiB `1.8 V` SLC SPI NAND with on-die 1-bit/528B ECC, JEDEC ID `0xEF 0xBA 0x21`, WSON-8-EP `8×6 mm`, EP tied to `/GND`; verified pin-compatible in-stock alternate `GigaDevice GD5F1GQ5REYIGR`, LCSC `C2927042`).
   - **M3 Firmware Note**: `W25N01GWZEIG` is an SLC SPI NAND (not NOR XIP). Firmware drives it over `P0.13..P0.18` using **`SPIM3` (Peripheral ID 12, `0x4000C000`, `8 MHz` 1-bit SPI NAND mode with `P0.15 /WP = 1V8` and `P0.16 /HOLD = 1V8` driven HIGH)** with bad-block skip/ECC management across the `998` usable blocks. Contract JSON key `"QSPI"` is retained in `pinmux_and_buses.json` for `INTERFACE_CONTRACT.json` parity.

---

## 5. USB-C FS, ESD Protection, 2.4 GHz RF & SWD Debug

### 5.1 USB-C Full-Speed (`12 Mbps` CDC-ACM) & ESD
- **Receptacle (`J1`)**: `Korean Hroparts TYPE-C-31-M-12` (`LCSC C165948`) 16-pin top-mount USB-C receptacle with 4 THT oval shield slots (`2× 0.60×1.70 mm + 2× 0.60×1.20 mm`) and `2× 0.65 mm` NPTH alignment holes (mechanical enclosure updated for top-mount sealing).
- **USB-C Configuration Channel (`CC1`, `CC2`)**: Dedicated `5.1 kΩ` (±1%, 0402, `R3`/`R4`, LCSC `C25905`) `Rd` pulldown resistors on both `CC1` and `CC2` to `GND` (ensuring compliant USB-C host/cable `5 V` VBUS presentation).
- **ESD / Surge Protection**:
  - `U10` (`TPD4E05U06DQAR`, USON-10 `2.50×1.00 mm`, `0.50 mm` pitch, genuine TI LCSC `C138714`, alt `C22390021`): Ultra-low capacitance (`0.42–0.5 pF`) flow-through ESD clamp placed `< 8 mm` from `J1` on `D+`/`D-` (`90 Ω` differential impedance pair).
  - `D1` (`onsemi ESD5Z5.0T1G`, SOD-523, LCSC `C82044`): Placed directly at `J1 VBUS` pin to clamp hot-plug transients before `NPM1300-CAAA-R7 VBUS` (`B1/B2`), paired with **`C_VBUS`** (`C19`, `Murata GRM188R61E475KE11D`, `4.7 µF` `25 V` X5R `0603`) rated safely above `5 V` nominal `VBUS`, `ESD5Z5.0T1G` clamping (`11.6–18.6 V`), and `nPM1300` `22 V` OVP.

### 5.2 2.4 GHz BLE 5.3 Chip Antenna & RF Keepout
- **Antenna (`A1`)**: **`Walsin RFANT3216120A5T`** (`3.2 × 1.6 × 1.2 mm`, LCSC `C127629`) mounted at top-edge corner of PCB (`+X_S` edge, away from chest/battery copper) on dedicated 2-pad Walsin footprint **`HKS:Antenna_Walsin_RFANT3216120A5T`** matching `ASC_RFANT3216120A5T_V05` pp. 2–3 (`Pad 1` = Feed `/RF_ANT_FEED` at `(-1.55, 0.00) mm`, `Pad 2` = floating `ANCHOR_NC` at `(+1.55, 0.00) mm`, `0.80 × 1.66 mm` pads, `3.10 mm` pitch, zero center pad / zero center paste).
- **Feed & Matching**: `50 Ω` microstrip (`0.16 mm` width on `F.Cu` over `In1.Cu` `GND`, `~50.4 Ω` nominal on `JLC04081H-3313` `0.10 mm` 3313 prepreg) from `nRF5340 ANT` (`L31`, with `VSS_PA` `J31` tied directly to `U1.EP`) through the **Nordic Config. 2 low-pass PA harmonic filter** (`C28` `0.8 pF` 50 V C0G 0402 **populated** shunt directly at `U1.L31`, `GRM1555C1HR80WA01D`, LCSC `C85589` → `L5` `2.2 nH` 0402 **series**, `Murata LQG15HS2N2S02D`, LCSC `C86061`) into the **Walsin `A1` matching stage** (`C27` `1.2 pF` **DNI `NoPaste`** shunt tuning pad, `TCC0402COG1R2C500AT`, LCSC `C880658` → `L6` `6.8 nH` 0402 **series**, `Murata LQG15HS6N8J02D`, LCSC `C77110`) — tuned with VNA inside final PC+ABS/TPU housing.
- **4-Layer RF Keepout**: Strict **copper-free keepout zone (`8.0 × 8.0 mm`) across all 4 PCB layers (`L1–L4`)** directly beneath and around `A1`, bordered by a `0.60 mm` (bottom) / `0.65 mm` (left) pitch F.Cu-linked ground-stitch via fence.
- **Near-Radio Pin Discipline**: `nRF5340` datasheet-designated near-radio pins (`P1.01`, `P1.04`, `P1.05`, `P1.06`, `P1.07`, `P1.08`) are restricted solely to `S0S1` standard drive and low-frequency signals **`<= 10 kHz`** (`P1.01` spare/NC, `25 Hz` `BARO_INT`, `<= 1 Hz` `PMIC_INT`, `BTN_USER_N`, status LEDs) to prevent RF desense.

### 5.3 SWD Factory Programming & Debug Header
- **Footprint (`J2`)**: Tag-Connect `TC2050-IDC-NL` (zero-mass PCB pad footprint, no connector installed in production, no solder paste).
- **Signals**: `SWDIO` (`AA31`), `SWDCLK` (`W31`), `NRESET` (`AC31`), `VDD_1V8` sense, `GND`.

---

## 6. 4-Layer PCB Stackup, Layout Rules & Frame `S` Orientation

- **Dimensions & Finish**: `38.0 × 28.0 × 0.80 mm` (`±0.08 mm`), 4-layer FR4 (`Tg >= 170 °C`, JLCPCB `JLC04081H-3313` stackup: `0.10 mm` 3313 prepreg / `0.55 mm` core / `0.10 mm` 3313 prepreg), `ENIG` finish, **Green LPI solder mask ONLY** (`0.030 mm` expansion, `>= 0.110 mm` minimum solder mask web across `U5` WLCSP-4 and uniform SMD `Ø0.220 mm` pads on all 35 `U2` WLCSP-35 balls), POFV Type VII via-in-pad (enabled on `U1` aQFN-94 uniform SMD `Ø0.200 mm` inner signal balls and `U2` WLCSP-35 active inner balls, plus `U1`/`U7` thermal EPs; 4 mechanical N.C. corner pads `A1/A31/AL1/AL31` present on `U1`; 0 via-in-pad on `U5`), single-sided top assembly (`L1` populated, flat `L4` over battery Poron pad), with **opaque black capillary epoxy underfill** (`Loctite 3513` / `Namics U8410`) on `U2` WLCSP-35 and `U5` WLCSP-4 for ambient light shielding and `>200 g` shock survivability.
- **Layer Stackup**:
  - `L1 (F.Cu / Top)`: High-speed SPI/QSPI/USB traces, `50 Ω` RF microstrip, `LSM6DSOXTR`, `MMC5603NJ`, `LPS22HHTR`, `nRF5340`, `NPM1300-CAAA-R7`, `W25N01GWZEIG`, and all passive/discrete SMT parts.
  - `L2 (In1.Cu / Inner 1)`: Solid unbroken `/GND` reference plane (`0` signal tracks; voided only under `8.0 × 8.0 mm` RF keepout and `>= 0.25 mm` NPTH antipads).
  - `L3 (In2.Cu / Inner 2)`: `/VDD_1V8` power plane + low-speed IRQ/I2C routing (voided under `8.0 × 8.0 mm` RF keepout).
  - `L4 (B.Cu / Bottom)`: Flat bottom signal routing only (no `B.Cu` `/GND` pour; no bottom SMT components; `J2` pogo pads accessible on top).
- **Frame `S` (`R_BS`) Physical Alignment**:
  - `LSM6DSOXTR` (`U3`) and `MMC5603NJ` (`U5`) are placed away from `M1.4` mounting bosses to minimize board-flex stress (and `U5` is kept `>= 20 mm` from `L1`/`L2`/`U2`/`BT1` high-current magnetic sources).
  - Both 3-axis sensors are placed at `rot=0°` on `F.Cu` and remapped in HAL (`hks_remap_lsm6dsox_to_frame_s`, `hks_remap_mmc5603_to_frame_s`, each `det = +1`) into canonical right-handed **Sensor Frame `S`**:
    - **`+X_S`**: Up along `38.0 mm` PCB axis (`-Y_kicad` = `+Z_B` toward head)
    - **`+Y_S`**: Left on `F.Cu` (`-X_kicad` = Player Right = `-Y_B`)
    - **`+Z_S`**: Outward normal away from chest (`+Z_out` = `+X_B`, right-hand rule `+X_S × +Y_S = +Z_S`)
  - Yielding $R_{BS} = \begin{bmatrix} 0 & 0 & 1 \\ 0 & -1 & 0 \\ 1 & 0 & 0 \end{bmatrix}$ ($\det(R_{BS}) = +1$). Silkscreen on `L1` marks right-handed `+X^ +Y< +Z.` triad and `F.SilkS` Pin-1/cathode marks on all polarized components.
- **Acoustic/Baro Port**: `LPS22HHTR` (`U6`) sits directly underneath the enclosure's `Ø2.5 mm` recessed `ePTFE` Gore vent port above a non-contact `PC+ABS` acoustic baffle (`0.40 mm` air gap above `U6` package top; zero mechanical preload on `U6`).
