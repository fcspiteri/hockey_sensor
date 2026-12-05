# Design change log

Electrical changes made after the schematic redraw (commit `7beddfc`). The redraw only moved
and renamed things, so any connection difference from that commit is a deliberate change
listed here.

Each entry gives the change, why it was made, and its status in the schematic and the PCB.

---

## 1. U5 MMC5983MA: I2C SDA moved to the correct pin

**Change**
- `I2C0_SDA_3V0` moves from U5 pin 5 to pin 16.
- Pin 5 is now unconnected.
- Pin 6 is taken off GND and left unconnected.

**Why**
- The datasheet pin table (MEMSIC MMC5983MA Rev. A, p. 9) defines these pins:
  - pin 5 is `SPI_SDO`, an output used only in SPI mode;
  - pin 16 is `SDA/SPI_SDI`, the only I2C data pin;
  - pin 6 is `NC`.
- As built, the magnetometer could not be read over I2C at all.
- The datasheet's reference circuits (p. 10) leave pin 6 unconnected, so it now matches them.

**Status**
- Schematic: done (Sensors sheet).
- PCB: **not yet rerouted.** The board still has SDA on pad 5 and GND on pad 6, so DRC
  reports 3 schematic-parity mismatches until it is rerouted.

---

## 2. C17 (U5 CAP reservoir): 100 nF 0402 → 22 µF 16 V 0805

**Change**

| | Before | After |
|---|---|---|
| Value | 100 nF 10 V | 22 µF 16 V, X5R, ±20 % |
| Part | Murata GRM155R61A104KA01D | Murata GRM21BR61C226ME44L |
| Package | 0402 | 0805 |

**Why**
- The datasheet asks for a 10 µF capacitor on pin 10 (CAP) "for SET/RESET" (p. 9). All three
  reference circuits show 10 µF there (p. 10).
- This capacitor stores the energy for the pulse that resets the sensor after a strong field.
  At 100 nF the pulse is far weaker than intended, so recovery after a nearby magnet is
  unreliable.
- A ceramic capacitor loses part of its value under DC voltage. A nominal 10 µF part would
  be well under 10 µF at the 3.0 V rail:

  | Option considered | Rough value left at 3 V | Verdict |
  |---|---|---|
  | 10 µF 6.3 V 0402 | ~3–4 µF | Rejected |
  | 10 µF 10 V 0603 | ~5–6 µF | Rejected: misses 10 µF |
  | 22 µF 6.3–10 V 0603 | ~9–12 µF | Rejected: borderline, little voltage margin |
  | **22 µF 16 V 0805** | **~14–16 µF** | **Chosen** |

- The chosen part stays above 10 µF even at −20 % tolerance.
- The datasheet does not give the voltage CAP charges to. The 16 V rating leaves margin if
  the chip pumps CAP above VDD.
- The figures above are estimates. **Confirm them** with Murata's capacitance-vs-voltage tool
  (SimSurfing) before ordering.
- **Worth measuring on the first boards:** CAP voltage and droop on a scope during a SET command.

**Status**
- Schematic: done.
- New footprint: `HKS.pretty/C_0805_2012Metric.kicad_mod`, with IPC pads the same as KiCad's
  stock 0805.
- PCB:
  - C17 moved from (141.9, 94.8) to (142.95, 93.85) and rotated 90° (vertical, next to the right
    board edge). Pad edge to board edge is 0.33 mm (rule: 0.25 mm).
  - CAP trace: U5 pin 10 → existing via → B.Cu → new via at (141.55, 94.75) → 0.2 mm F.Cu
    trace → C17 pad 1.
  - GND: C17 pad 2 → 0.2 mm F.Cu trace to C15's existing GND via. C17's old GND via at
    (142.95, 94.8) was removed because it would have sat under the new pad.
  - C15's silkscreen label moved above the part so the new pad doesn't cover it.
  - DRC (with zones refilled): 0 violations and 0 unconnected; the only open parity
    mismatches are change 1's.
- BOM: adds one new line item. The other 100 nF parts are unchanged.

---

## 3. C18 (U8 PCA9306 EN/VREF2): 100 nF → 100 pF C0G

**Change**

| | Before | After |
|---|---|---|
| Value | 100 nF 10 V X5R | 100 pF 50 V C0G, ±5 % |
| Part | Murata GRM155R61A104KA01D | FH (Fenghua) 0402CG101J500NT (LCSC C1546) |
| Symbol | generic `HKS:C`, fields typed per part | library part `HKS:C_100p_0402` |
| Package | 0402 | 0402 (unchanged) |

**Why**
- TI's datasheet (PCA9306, SCPS113O, application section) recommends a 100 pF filter
  capacitor on VREF2. VREF2 is tied to EN and pulled up to 3.0 V through R17 (200 kΩ).
- With 100 nF, R17 × C18 ≈ 20 ms. The level shifter stays disabled for that long after
  power-up, so early sensor I2C traffic on the 3.0 V side could fail.
- With 100 pF the time constant is 20 µs, which is effectively instant.
- The capacitor is kept rather than removed. VREF2 is a high-impedance node next to switching
  SCL/SDA lines, and it sets the switch gate bias. The filter keeps bus edges from coupling in.
- C0G keeps its value under DC bias and over temperature, which X5R does not.
- Part choice: a high-volume commodity C0G part (about 1.6 million in stock at LCSC) rather than a
  specific Murata part. C0G parts are interchangeable for this job.

**Status**
- Schematic: done.
- PCB: value and part number only; same footprint, placement and routing.
- BOM: adds one new line item (100 pF C0G). C18 leaves the 100 nF line.

---

## 4. C15 (U5 VDD/VDDIO decoupling): 100 nF → 1 µF

**Change**

| | Before | After |
|---|---|---|
| Value | 100 nF 10 V | 1 µF 25 V X5R, ±10 % |
| Part | Murata GRM155R61A104KA01D | Samsung CL05A105KA5NQNC (LCSC C52923) |
| Package | 0402 | 0402 (unchanged) |
| Symbol | generic `HKS:C`, fields typed per part | library part `HKS:C_1u_0402` |

**Why**
- The MMC5983MA reference circuits (datasheet p. 10) show 1 µF on the supply. U5 had only
  100 nF locally.
- C15 is the capacitor next to U5 on the PCB. C16, the other 100 nF on `VDD_3V0`, sits about
  11 mm away near U6, so it isn't local to U5. It is unchanged.
- The 25 V rating keeps the capacitance close to 1 µF at 3 V. Lower-voltage 0402 parts lose
  more to DC bias.
- It is the same part already used for C31, so it adds no BOM line.

**How**
- C15 now uses the library part `HKS:C_1u_0402`. Its value, footprint, MPN, manufacturer and
  LCSC fields all come from that entry rather than being typed on the part.
- This is the first part moved to library-defined fields. See "Part data" below.

**Status**
- Schematic: done.
- PCB: not yet synced. It still shows C15 as 100 nF until Update PCB from Schematic (F8) is
  run. Same footprint, so no layout change.

---

## 5. USB-C CC1/CC2: optional link to the nPM1300 (R20/R21, fitted as original)

**Change**
- Added R20 and R21, 0 Ω links (`HKS:R_0R_0402`, UNI-ROYAL 0402WGF0000TCE, LCSC C17168):
  - R20 links `USB_CC1` to nPM1300 pin 23 (CC1);
  - R21 links `USB_CC2` to nPM1300 pin 24 (CC2).
- R20 and R21 are **DNP** (not fitted).
- R3/R4 (5.1 kΩ Rd to GND) stay **fitted**.

**Why**
- **Original intent is unchanged.** As built, R3/R4 are the USB-C sink pull-downs and the
  nPM1300's CC pins are unused. With R20/R21 not fitted, the board behaves exactly as before:
  - chargers see a USB-C sink and supply 5 V;
  - the nPM1300 runs at its default 100 mA VBUS limit until firmware raises it over I2C.
- **It adds an option.** The nPM1300 can detect the charger type itself, as default USB, 1.5 A
  or 3 A. It has **internal 5.1 kΩ Rd** pull-downs on CC1/CC2 (nPM1300 spec v0.7, §6.1.3 and
  Table 10, pp. 18–19: "These pins have internal pull-downs with resistance equal to Rd",
  Rd = 5.1 kΩ). Detection needs the CC pins "connected directly to the USB connector".
- **Never fit both sets.** With R20/R21 and R3/R4 fitted together, each CC line sees
  5.1 kΩ ∥ 5.1 kΩ ≈ 2.55 kΩ. The CC voltage halves:

  | Source | CC voltage with 5.1 kΩ | With 2.55 kΩ | nPM1300 threshold | Effect |
  |---|---|---|---|---|
  | Default USB (80 µA) | ~0.41 V | ~0.20 V | 0.2 V connect | Marginal; source may not enable VBUS |
  | 1.5 A (180 µA) | ~0.92 V | ~0.46 V | 0.66 V | Read as default USB |
  | 3 A (330 µA) | ~1.68 V | ~0.84 V | 1.23 V | Read as 1.5 A |

  (Source currents are the USB-C spec's Rp current-source values.)

**Fitting options**

| Option | R20/R21 | R3/R4 | Result |
|---|---|---|---|
| **As built (current)** | DNP | Fitted | Original behaviour; the nPM1300 does no charger detection |
| PMIC detection | Fitted | DNP | The nPM1300 detects the charger type; firmware reads `USBCDETECTSTATUS` and sets the limit |

**Open question**
- The nPM1300 spec doesn't say whether its internal Rd is present when the chip is unpowered
  (flat battery).
- If you switch to PMIC detection, test charging from a fully flat battery first.
- The as-built option doesn't depend on this, because R3/R4 are passive.

**Status**
- Schematic: done (Power sheet).
- PCB: R20/R21 still need footprints placed and routed. Update PCB from Schematic (F8), then
  place them close to J1/U2.

---

## Part data: moving to library-defined parts

The original design stores each part's value, MPN and manufacturer as fields typed onto that
one placed part, on top of a generic `R`/`C`/`L` symbol. The order BOM was produced
separately, and the two have drifted. For example, the resistors are Panasonic in the
schematic but ordered as UNI-ROYAL, and the 100 nF parts are Murata 10 V in the schematic but
ordered as Samsung 16 V.

Going forward, each orderable part is one entry in `HKS.kicad_sym` with all of its fields,
including the LCSC number. Placed parts point at that entry, and fields are refreshed from the
library, never typed. Entries so far:

| Library part | Value | MPN | LCSC |
|---|---|---|---|
| `HKS:R_0R_0402` | 0R | UNI-ROYAL 0402WGF0000TCE | C17168 |
| `HKS:C_1u_0402` | 1u 25V | Samsung CL05A105KA5NQNC | C52923 |
| `HKS:C_100p_0402` | 100p 50V C0G | FH (Fenghua) 0402CG101J500NT | C1546 |

KiCad notes:
- Use **Change Symbol** to switch a part to a different library entry, with **Value**
  ticked in the field list. It is unticked by default.
- Use **Update Symbols from Library**, again with Value ticked, to pull library edits into
  parts already on that entry.
- Don't run Update on parts still on the generic `HKS:C`/`HKS:R`: it would reset their
  values to plain "C"/"R".

---

## Still to do on the PCB / outputs

- [ ] Reroute U5 for change 1: SDA to pad 16, free pad 5, remove the GND stub on pad 6.
- [ ] Run Update PCB from Schematic (F8) to bring in changes 1, 3, 4 and 5.
- [ ] Place and route R20/R21 (change 5) near J1/U2.
- [ ] Regenerate the production files from the final board: BOM, pick-and-place, Gerbers,
      IPC-2581, ODB++ and the turnkey zip. The BOM and pick-and-place still show C17 and
      C18 as 100 nF.
