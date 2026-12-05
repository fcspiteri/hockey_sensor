# Hardware Component Datasheets

Downloaded official PDF datasheets for `hardware/kicad/production/hockey_sensor_pcba_bom.csv`. Every downloaded file was verified to start with `%PDF-` and end cleanly (`%%EOF`).

> **Note on `U5` (`MMC5983MA`) Review:** See [`U5_MMC5983MA.pdf`](./U5_MMC5983MA.pdf) Pages 9–11 and Page 20 before authorizing schematic/PCB pinout changes:
> - **Pin 16 (`SDA/SPI_SDI`)**: I2C Serial Data (currently `NC` on PCB; `/I2C0_SDA_3V0` is currently on Pin 5 `SPI_SDO`).
> - **Pin 10 (`CAP`)**: Requires a minimum **`10 µF` low-ESR** capacitor to GND (currently `C17` = `100 nF`).
> - **Pin 6 (`NC`)**: Marked Not Connected (currently tied to `/GND`).

---

## BOM Datasheet Inventory

| Designator | MPN | Manufacturer | JLCPCB # | Package | Local PDF | Size (bytes) | Status / Notes |
|---|---|---|---|---|---|---:|---|
| `U1` | `NRF5340-QKAA-R7` | Nordic Semiconductor | `C3606967` | aQFN-94 (7x7) | [`U1_NRF5340-QKAA.pdf`](./U1_NRF5340-QKAA.pdf) | 14,995,752 | Downloaded (LCSC CDN `C3606967`) |
| `U2` | `nPM1300-QEAA-R7` | Nordic Semiconductor | `C7501206` | QFN-32 (5x5) | [`U2_nPM1300-QEAA.pdf`](./U2_nPM1300-QEAA.pdf) | 5,333,959 | Downloaded (LCSC CDN `C7501206`) |
| `U3` | `LSM6DSOXTR` | STMicroelectronics | `C481766` | LGA-14 (2.5x3) | [`U3_LSM6DSOXTR.pdf`](./U3_LSM6DSOXTR.pdf) | 8,980,012 | Downloaded (`st.com`) |
| `U4` *(DNP)* | `ADXL372BCCZ-RL7` | Analog Devices | `C579465` | LGA-16 (3x3.3) | [`U4_ADXL372BCCZ-RL7.pdf`](./U4_ADXL372BCCZ-RL7.pdf) | 993,760 | Downloaded (LCSC CDN `C579465`) |
| `U5` | `MMC5983MA` | MEMSIC | `C404329` | LGA-16 (3x3) | [`U5_MMC5983MA.pdf`](./U5_MMC5983MA.pdf) | 684,517 | Downloaded & inspected (LCSC CDN `C404329`) |
| `U6` | `LPS22DFTR` | STMicroelectronics | `C3253714` | HLGA-10 (2x2) | [`U6_LPS22DFTR.pdf`](./U6_LPS22DFTR.pdf) | 2,579,694 | Downloaded (`st.com`) |
| `U7` | `MX35UF1G24AD-Z4I` | Macronix | `C20099991` | WSON-8 (8x6) | [`U7_MX35UF1G24AD-Z4I.pdf`](./U7_MX35UF1G24AD-Z4I.pdf) | 1,314,549 | Downloaded (LCSC CDN `C20099991`) |
| `U8` | `PCA9306DCUR` | Texas Instruments | `C33196` | VSSOP-8 | [`U8_PCA9306DCUR.pdf`](./U8_PCA9306DCUR.pdf) | 1,546,898 | Downloaded (`ti.com`) |
| `U9` | `SN74AXC1T45DRLR` | Texas Instruments | `C191003` | SOT-563 | [`U9_SN74AXC1T45DRLR.pdf`](./U9_SN74AXC1T45DRLR.pdf) | 1,840,072 | Downloaded (`ti.com`) |
| `U10` | `TPD4E05U06DQAR` | Texas Instruments / DOWO | `C22390021` | DFN2510-10L | [`U10_TPD4E05U06DQAR.pdf`](./U10_TPD4E05U06DQAR.pdf) | 2,800,803 | Downloaded (`ti.com`) |
| `J1` | `TYPE-C-31-M-12` | Korean Hroparts Elec | `C165948` | USB-C-16P-TopMnt | [`J1_TYPE-C-31-M-12.pdf`](./J1_TYPE-C-31-M-12.pdf) | 118,176 | Downloaded (LCSC CDN `C165948`) |
| `J2` *(DNP)* | `TC2050-IDC-NL` | Tag-Connect | `—` | Tag-Connect-10P | `—` | `—` | Not downloaded automatically (`tag-connect.com` PDF URL returned 404/dynamic `bsk-pdf-manager`) |
| `A1` | `RFANT3216120A5T` | Walsin | `C72009` | 1206 (3.2x1.6) | `—` | `—` | Not downloaded automatically (`passivecomponent.com` 502; no LCSC PDF for `C72009`; Mouser WAF 403) |
| `Y1` | `NX2016SA-32MHZ-STD-CZS-5` | NDK | `C843260` | SMD2016-4P | [`Y1_NX2016SA-32MHZ-STD-CZS-5.pdf`](./Y1_NX2016SA-32MHZ-STD-CZS-5.pdf) | 488,772 | Downloaded (LCSC CDN `C843260`) |
| `Y2` | `X201232768KLD2SI` | YXC | `C383842` | SMD2012-2P | [`Y2_X201232768KLD2SI.pdf`](./Y2_X201232768KLD2SI.pdf) | 425,854 | Downloaded (LCSC CDN `C383842`) |
| `SW1` | `SKRPABE010` | Alps Alpine | `C115360` | SMD 4.2x3.2 | [`SW1_SKRPABE010.pdf`](./SW1_SKRPABE010.pdf) | 393,368 | Downloaded (LCSC CDN `C115360`) |
| `D1` | `ESD5Z5.0T1G` | onsemi | `C82044` | SOD-523 | [`D1_ESD5Z5.0T1G.pdf`](./D1_ESD5Z5.0T1G.pdf) | 264,102 | Downloaded (`onsemi.com` `esd5z2.5t1-d.pdf`) |
| `D2` | `BAT54WS` | Diodes Inc / CJ | `C2128` | SOD-323 | [`D2_BAT54WS.pdf`](./D2_BAT54WS.pdf) | 329,151 | Downloaded (`diodes.com` `ds30097.pdf`) |
| `Q1` | `DMG1024UV-7` | Diodes Incorporated | `C2759893` | SOT-563 | [`Q1_DMG1024UV-7.pdf`](./Q1_DMG1024UV-7.pdf) | 163,588 | Downloaded (LCSC CDN `C2759893`) |
| `LD1` | `LTST-C191KGKT` | Lite-On | `C125098` | 0603 | [`LD1_LTST-C191KGKT.pdf`](./LD1_LTST-C191KGKT.pdf) | 512,208 | Downloaded (LCSC CDN `C125098`) |
| `LD2` | `LTST-C191KRKT` | Lite-On | `C125099` | 0603 | [`LD2_LTST-C191KRKT.pdf`](./LD2_LTST-C191KRKT.pdf) | 442,921 | Downloaded (LCSC CDN `C125099`) |
| `L1, L2` | `MWTC201608S2R2MT` | Sunlord | `C2840987` | 0806 (2016) | `—` | `—` | Not downloaded automatically (no LCSC PDF for `C2840987`) |
| `L3, L4` | `MPH160809S100MT` | Sunlord | `C6807729` | 0603 (1608) | [`L3_L4_MPH160809S100MT.pdf`](./L3_L4_MPH160809S100MT.pdf) | 2,607,625 | Downloaded (LCSC CDN `C6807729`) |
| `L5` | `LQG15HS2N7S02D` | Murata | `C16779` | 0402 | `—` | `—` | Not downloaded automatically (no LCSC PDF for `C16779`; Murata site JS-gated) |
| `L6` | `LQG15HS3N3S02D` | Murata | `C14718` | 0402 | `—` | `—` | Not downloaded automatically (no LCSC PDF for `C14718`; Murata site JS-gated) |
| `C27` | `TCC0402COG1R2C500AT` | CCTC | `C880658` | 0402 | [`C27_TCC0402COG1R2C500AT.pdf`](./C27_TCC0402COG1R2C500AT.pdf) | 614,222 | Downloaded (LCSC CDN `C880658`) |
| `C28` *(DNP)* | `GRM1555C1HR80WA01D` | Murata | `C85589` | 0402 | `—` | `—` | Not downloaded automatically (no LCSC PDF for `C85589`; Murata site JS-gated) |
| `RT1` *(DNP)* | `NCU15XH103F60RC` | Murata | `C237326` | 0402 | [`RT1_NCU15XH103F60RC.pdf`](./RT1_NCU15XH103F60RC.pdf) | 984,432 | Downloaded (LCSC CDN `C237326`) |
| `R1–R19` | `0402WGF*TCE` series | UNI-ROYAL | `C25741`–`C25905`, `C11702` | 0402 | [`R_0402WGF_Series.pdf`](./R_0402WGF_Series.pdf) | 467,557 | Downloaded (`0402WGF` series datasheet via `C25900`) |
| `C19, C22–C26, C30` | `GRM188R61E475KE11D` | Murata | `C90057` | 0603 | [`C_GRM188R61E475KE11D.pdf`](./C_GRM188R61E475KE11D.pdf) | 4,426,361 | Downloaded (LCSC CDN `C90057`) |
| `C20, C21, C29` | `CL10A106KP8NNNC` | Samsung | `C19702` | 0603 | [`C_CL10A106KP8NNNC.pdf`](./C_CL10A106KP8NNNC.pdf) | 7,856,403 | Downloaded (Samsung CL MLCC catalog via `C19702`) |
| `C31` | `CL05A105KA5NQNC` | Samsung | `C52923` | 0402 | [`C_CL05A105KA5NQNC.pdf`](./C_CL05A105KA5NQNC.pdf) | 7,856,403 | Downloaded (Samsung CL MLCC catalog via `C52923`) |
| `C1–C18` | `CL05B104KO5NNNC` | Samsung | `C1525` | 0402 | [`C_CL05B104KO5NNNC.pdf`](./C_CL05B104KO5NNNC.pdf) | 7,856,403 | Downloaded (Samsung CL MLCC catalog via `C1525`) |
| `BT1` *(DNP)* | `502535-450mAh-LiPo` | Generic LiPo | `—` | Off-board | `—` | `—` | Off-board 3.7 V 450 mAh LiPo cell + integrated PCM/NTC |
