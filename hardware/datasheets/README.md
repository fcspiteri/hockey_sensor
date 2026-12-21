# Hardware Component Datasheets

Downloaded official PDF datasheets for `hardware/kicad/production/hockey_sensor_pcba_bom.csv`. Every downloaded file was verified to start with `%PDF-` and end cleanly (`%%EOF`).

> **Note on Core IC Upgrades (100% JLCPCB SMT In-Stock):**
> - **`U2` (`NPM1300-CAAA-R7`, `C25346894`)**: Uses existing [`U2_nPM1300-QEAA.pdf`](./U2_nPM1300-QEAA.pdf) (`4490_483 v1.1`), which covers both QFN-32 and WLCSP-35 (`CAAA`, Pages 19, 152–158, 163–164, 167–169: 5×7 ball grid `A1..E7`, anisotropic pitch `0.419 mm` X × `0.440 mm` Y, `3.0775×2.3775 mm` body, light-sensitive side/ball faces).
> - **`U5` (`MMC5603NJ`, `C404328`)**: Native 1.8 V I2C (`0x30`, WLCSP-4 `0.82×0.82 mm`, `0.40 mm` pitch, `A1=VSA`, `A2=SCL`, `B1=VDD`, `B2=SDA`, no `CAP` or I2C `INT` pin). Eliminates `U8`/`U9` level shifters. Datasheet Page 5 recommends `≥ 2.2 µF` bypass capacitor close to `VDD`.
> - **`U6` (`LPS22HHTR`, `C2827824`)**: 100% pin-to-pin drop-in on ST `DM00386636_1` HLGA-10L (`SA0=1 → 0x5D`, `CS=1`, `RES=GND`, `INT_DRDY` Pin 7, `WHO_AM_I=0xB3`).
> - **`U7` (`W25N01GWZEIG`, `C2940194`)**: 100% pin-to-pin drop-in on WSON-8-EP `8×6 mm` (`1.70–1.95 V`, 1 Gbit SLC NAND with on-die 1-bit ECC, JEDEC ID `0xEF 0xBA 0x21`, EP internally isolated — tie to GND or float). Verified alternate: `GD5F1GQ5REYIGR` (`C2927042`).

---

## BOM Datasheet Inventory

| Designator | MPN | Manufacturer | JLCPCB # | Package | Local PDF | Size (bytes) | Status / Notes |
|---|---|---|---|---|---|---:|---|
| `U1` | `NRF5340-QKAA-R7` | Nordic Semiconductor | `C3606967` | aQFN-94 (7x7) | [`U1_NRF5340-QKAA.pdf`](./U1_NRF5340-QKAA.pdf) | 14,995,752 | Downloaded (LCSC CDN `C3606967`) |
| `U2` | `NPM1300-CAAA-R7` | Nordic Semiconductor | `C25346894` | WLCSP-35 (2.4x3.1) | [`U2_nPM1300-QEAA.pdf`](./U2_nPM1300-QEAA.pdf) | 5,333,959 | Verified (`4490_483 v1.1`, covers both QEAA QFN-32 and CAAA WLCSP-35 `A1..E7`, `0.419×0.440 mm` pitch) |
| `U3` | `LSM6DSOXTR` | STMicroelectronics | `C481766` | LGA-14 (2.5x3) | [`U3_LSM6DSOXTR.pdf`](./U3_LSM6DSOXTR.pdf) | 8,980,012 | Downloaded (`st.com`) |
| `U4` *(Removed)* | `ADXL372BCCZ-RL7` | Analog Devices | `C579465` | LGA-16 (3x3.3) | [`U4_ADXL372BCCZ-RL7.pdf`](./U4_ADXL372BCCZ-RL7.pdf) | 993,760 | Archived reference (removed from PCB/BOM) |
| `U5` | `MMC5603NJ` | MEMSIC | `C404328` | WLCSP-4 (0.8x0.8) | [`U5_MMC5603NJ.pdf`](./U5_MMC5603NJ.pdf) | 329,584 | Downloaded & verified (MEMSIC Rev. B, LCSC CDN `C404328`; replaces archived [`U5_MMC5983MA.pdf`](./U5_MMC5983MA.pdf)) |
| `U6` | `LPS22HHTR` | STMicroelectronics | `C2827824` | HLGA-10 (2x2) | [`U6_LPS22HHTR.pdf`](./U6_LPS22HHTR.pdf) | 1,273,328 | Downloaded & verified (ST `DocID030890 Rev 2`, `DM00386636_1`, LCSC CDN `C2827824`; replaces archived [`U6_LPS22DFTR.pdf`](./U6_LPS22DFTR.pdf)) |
| `U7` | `W25N01GWZEIG` | Winbond | `C2940194` | WSON-8-EP (8x6) | [`U7_W25N01GWZEIG.pdf`](./U7_W25N01GWZEIG.pdf) | 1,687,415 | Downloaded & verified (Winbond Rev. F, LCSC CDN `C2940194`; replaces archived [`U7_MX35UF1G24AD-Z4I.pdf`](./U7_MX35UF1G24AD-Z4I.pdf); verified alternate `GD5F1GQ5REYIGR` `C2927042`) |
| `U8` *(Removed)* | `PCA9306DCUR` | Texas Instruments | `C33196` | VSSOP-8 | [`U8_PCA9306DCUR.pdf`](./U8_PCA9306DCUR.pdf) | 1,546,898 | Archived reference (eliminated by 1.8 V native `U5` `MMC5603NJ`) |
| `U9` *(Removed)* | `SN74AXC1T45DRLR` | Texas Instruments | `C191003` | SOT-563 | [`U9_SN74AXC1T45DRLR.pdf`](./U9_SN74AXC1T45DRLR.pdf) | 1,840,072 | Archived reference (eliminated by 1.8 V native `U5` `MMC5603NJ`) |
| `U10` | `TPD4E05U06DQAR` | Texas Instruments | `C138714` | USON-10 (1x2.5) | [`U10_TPD4E05U06DQAR.pdf`](./U10_TPD4E05U06DQAR.pdf) | 2,800,803 | Downloaded (`ti.com`; genuine TI `C138714`, alt `C22390021`) |
| `J1` | `TYPE-C-31-M-12` | Korean Hroparts Elec | `C165948` | USB-C-16P-TopMnt | [`J1_TYPE-C-31-M-12.pdf`](./J1_TYPE-C-31-M-12.pdf) | 118,176 | Downloaded (LCSC CDN `C165948`) |
| `J2` *(DNP)* | `TC2050-IDC-NL` | Tag-Connect | `—` | Tag-Connect-10P | `—` | `—` | Not downloaded automatically (`tag-connect.com` PDF URL returned 404/dynamic `bsk-pdf-manager`) |
| `A1` | `RFANT3216120A5T` | Walsin | `C127629` | 1206 (3.2x1.6) | [`A1_RFANT3216120A5T.pdf`](./A1_RFANT3216120A5T.pdf) | 566,190 | Downloaded official Walsin Approval Sheet `ASC_RFANT3216120A5T_V05` (LCSC CDN `C127629`; 2-pad 1206: Pad 1 Feed, Pad 2 isolated anchor, no center pad) |
| `Y1` | `NX2016SA-32MHZ-STD-CZS-5` | NDK | `C843260` | SMD2016-4P | [`Y1_NX2016SA-32MHZ-STD-CZS-5.pdf`](./Y1_NX2016SA-32MHZ-STD-CZS-5.pdf) | 488,772 | Downloaded (LCSC CDN `C843260`) |
| `Y2` | `CM8V-T1A-32.768KHZ-9PF-20PPM-TA-QC` | Micro Crystal | `C5142652` | SMD2012-2P | `—` | `—` | Active Rev 1.0 LFXO (`C_L=9 pF`, `±20 ppm`, max `ESR=70 kΩ < 90 kΩ` nRF5340 limit; replaces archived YXC [`Y2_X201232768KLD2SI.pdf`](./Y2_X201232768KLD2SI.pdf)) |
| `SW1` | `SKRPABE010` | Alps Alpine | `C115360` | SMD 4.2x3.2 | [`SW1_SKRPABE010.pdf`](./SW1_SKRPABE010.pdf) | 393,368 | Downloaded (LCSC CDN `C115360`) |
| `D1` | `ESD5Z5.0T1G` | onsemi | `C82044` | SOD-523 | [`D1_ESD5Z5.0T1G.pdf`](./D1_ESD5Z5.0T1G.pdf) | 264,102 | Downloaded (`onsemi.com` `esd5z2.5t1-d.pdf`) |
| `D2` | `BAT54WS-7-F` | Diodes Incorporated | `C124205` | SOD-323 | [`D2_BAT54WS.pdf`](./D2_BAT54WS.pdf) | 357,960 | Downloaded official Diodes Inc `DS30098 Rev. 14 - 2` BAT54WS Schottky datasheet (LCSC CDN `C124205`; replaces prior erroneous `DS30097` 1N4148WS PDF) |
| `Q1` | `NTZD3154NT1G` | onsemi | `C145189` | SOT-563 | [`Q1_NTZD3154NT1G.pdf`](./Q1_NTZD3154NT1G.pdf) | 72,584 | Downloaded & verified (onsemi Rev. 3 `NTZD3154N/D`, JLCPCB `C145189`, 20 V 540 mA dual N-ch, $V_{GS(\text{th})} \le 1.0\text{ V}$, $R_{DS(\text{on})} \le 0.90\ \Omega$ @ 1.8 V; replaces archived [`Q1_DMG1024UV-7.pdf`](./Q1_DMG1024UV-7.pdf); alts `SSM6N56FE,LM` `C146449`, `SI1024X-T1-GE3` `C86784`) |
| `LD1` | `LTST-C191KGKT` | Lite-On | `C125098` | 0603 | [`LD1_LTST-C191KGKT.pdf`](./LD1_LTST-C191KGKT.pdf) | 512,208 | Downloaded (LCSC CDN `C125098`) |
| `LD2` | `LTST-C191KRKT` | Lite-On | `C125099` | 0603 | [`LD2_LTST-C191KRKT.pdf`](./LD2_LTST-C191KRKT.pdf) | 442,921 | Downloaded (LCSC CDN `C125099`) |
| `L1, L2` | `MWTC201608S2R2MT` | Sunlord | `C2840987` | 0806 (2016) | `—` | `—` | Not downloaded automatically (no LCSC PDF for `C2840987`) |
| `L3, L4` | `LQM18DN100M70L` | Murata Electronics | `C713281` | 0603 (1608) | [`L3_L4_MPH160809S100MT.pdf`](./L3_L4_MPH160809S100MT.pdf) | 2,607,625 | Primary `Murata LQM18DN100M70L` (`C713281`, 10 µH); local PDF is verified drop-in alternate `Sunlord MPH160809S100MT` (`C6807729`) |
| `L5` | `LQG15HS2N2S02D` | Murata | `C86061` | 0402 | `—` | `—` | Nordic Config. 2 PA low-pass harmonic filter (`2.2 nH` series; Murata site JS-gated) |
| `L6` | `LQG15HS6N8J02D` | Murata | `C77110` | 0402 | `—` | `—` | Walsin `A1` series match (`6.8 nH`; Murata site JS-gated) |
| `C27` *(DNP)* | `TCC0402COG1R2C500AT` | CCTC | `C880658` | 0402 | [`C27_TCC0402COG1R2C500AT.pdf`](./C27_TCC0402COG1R2C500AT.pdf) | 614,222 | Downloaded (LCSC CDN `C880658`; DNP `NoPaste` RF shunt tuning pad) |
| `C28` | `GRM1555C1HR80WA01D` | Murata | `C85589` | 0402 | `—` | `—` | **Populated** Nordic Config. 2 `0.8 pF` PA shunt cap at `U1.L31` (Murata site JS-gated) |
| `RT1` *(DNP)* | `NCU15XH103F60RC` | Murata | `C237326` | 0402 | [`RT1_NCU15XH103F60RC.pdf`](./RT1_NCU15XH103F60RC.pdf) | 984,432 | Downloaded (LCSC CDN `C237326`; DNP `NoPaste` backup NTC — `BT1` pack has integrated `10 kΩ B=3380 K` NTC) |
| `R1–R9, R11–R14, R18–R19` | `0402WGF*TCE` series | UNI-ROYAL | `C25741`–`C25905`, `C11702` | 0402 | [`R_0402WGF_Series.pdf`](./R_0402WGF_Series.pdf) | 467,557 | Downloaded (`0402WGF` series datasheet via `C25900`; `R10`, `R15–R17`, `R20` removed with `U4`/`U8`/`U9`) |
| `C15, C19, C22, C23, C30, C34` | `GRM188R61E475KE11D` | Murata | `C90057` | 0603 | [`C_GRM188R61E475KE11D.pdf`](./C_GRM188R61E475KE11D.pdf) | 4,426,361 | Downloaded (LCSC CDN `C90057`; `4.7 µF 25 V` X5R) |
| `C20, C21, C29, C35, C36` | `CL10A106MA8NRNC` | Samsung | `C96446` | 0603 | [`C_CL10A106KP8NNNC.pdf`](./C_CL10A106KP8NNNC.pdf) | 7,856,403 | `10 µF 25 V` X5R (`C96446`); local PDF is Samsung CL MLCC series catalog covering `CL10A106MA8NRNC` and 10 V alt `CL10A106KP8NNNC` (`C19702`) |
| `C24, C25, C26, C31, C32, C33` | `CL05A105KA5NQNC` | Samsung | `C52923` | 0402 | [`C_CL05A105KA5NQNC.pdf`](./C_CL05A105KA5NQNC.pdf) | 7,856,403 | Downloaded (Samsung CL MLCC catalog via `C52923`; `1.0 µF 25 V` X5R) |
| `C1, C3–C13, C16` | `CL05B104KO5NNNC` | Samsung | `C1525` | 0402 | [`C_CL05B104KO5NNNC.pdf`](./C_CL05B104KO5NNNC.pdf) | 7,856,403 | Downloaded (Samsung CL MLCC catalog via `C1525`; `100 nF 16 V` X7R; `C14`/`C17`/`C18` removed with `U4`/`U8`/`U9`) |
| `C2` | `0402B222K500NT` | FH | `C1531` | 0402 | `—` | `—` | `2.2 nF 50 V` X7R on `U1.G31` (`DECRF` tied to `/DECR` per Nordic Config. 2 Fig. 258) |
| `BT1` *(DNP)* | `402025-200mAh-LiPo` | Generic LiPo | `—` | Off-board | `—` | `—` | Off-board `3.7 V 200 mAh` `402025` LiPo cell + integrated PCM & `10 kΩ` (`B=3380 K`) NTC (bare `NoPaste` wire-solder pads on PCB) |
