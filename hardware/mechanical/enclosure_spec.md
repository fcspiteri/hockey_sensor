# `hockey_sensor` — Low-Profile Under-Jersey Mechanical & Environmental Enclosure Specification

**Document ID:** `HKS-ME-2.1.0`  
**Contract Authority:** [`../../INTERFACE_CONTRACT.json`](../../INTERFACE_CONTRACT.json) (`v1.0.0`)  
**System Specification:** [`../../PROJECT_SPEC.md`](../../PROJECT_SPEC.md)  
**Production PCBA Baseline:** [`../kicad/production/FAB_NOTES.txt`](../kicad/production/FAB_NOTES.txt) (`HKS REV1.0`, Green LPI 4-Layer FR-4 ENIG)  
**Dimensional JSON:** [`dimensions.json`](./dimensions.json)  
**Mechanical BOM:** [`bom.csv`](./bom.csv)

---

## 1. Ergonomic Envelope & Under-Jersey Packaging

The `hockey_sensor` pod is engineered to sit unobtrusively over the player's sternum under standard hockey shoulder pads and jersey, eliminating rib/sternum pressure points during board collisions and body checks while housing the finalized **Rev 1.0 PCBA (`HKS REV1.0`)**:
- **Outer Envelope**: **`52.0 × 36.0 × 11.6 mm`** (`±0.15 mm`), within the `55.0 × 40.0 × 12.0 mm` hard design ceiling (`X_S ∈ [-24.00, +28.00] mm`, `Y_S ∈ [-18.00, +18.00] mm`, `Z ∈ [0.00, 11.60] mm`) and substantially thinner/lighter than a regulation hockey puck (`76 × 25 mm`, `170 g`).
- **Profile & Edge Relief**: **`R3.0 mm`** rounded planform corner fillets and **`R2.0 mm`** chest-facing perimeter bevel prevent garment snagging and soft-tissue bruising under compression.
- **Mass Budget**:
  - **Pod Assembly (`pod_battery + pod_ee + pod_me`)**: **`18.97 g`** (`4.20 g` `402025` `200 mAh` LiPo battery + `3.77 g` populated Rev 1.0 PCBA + `11.00 g` enclosure/seals/fasteners), giving **`9.03 g` margin** below the **`<= 28.0 g`** spec ceiling.
  - **Optional Chest Strap (`accessory_strap`)**: **`14.50 g`** (`25 mm` flat elastic strap with anti-slip silicone grip and low-profile acetal buckle), yielding **`33.47 g`** total worn mass (`<= 40.0 g` contract hard ceiling).

---

## 2. Finalized Rev 1.0 PCBA Mechanical Interface Control (Right-Handed Frame `S`)

All enclosure features register directly to the finalized Rev 1.0 PCBA geometry (`38.00 × 28.00 × 0.80 mm`, KiCad `Edge.Cuts` `X ∈ [116.0, 144.0]`, `Y ∈ [81.0, 119.0]`, origin `(130.0, 100.0)`), mapped to **true right-handed Sensor Frame `S`**:
- **`+X_S = 100.0 - Y_kicad ∈ [-19.0, +19.0] mm`** (UP toward player head = `+Z_B`)
- **`+Y_S = 130.0 - X_kicad ∈ [-14.0, +14.0] mm`** (LEFT when viewing `F.Cu` front face = player's right = `-Y_B`)
- **`+Z_S = +Z_out`** (`F.Cu` outward normal away from chest = `+X_B`; `+X_S × +Y_S = +Z_S`, $\det = +1$)

| Feature / RefDes | Component / Spec | Right-Handed Frame `S` `(X_S, Y_S)` (`mm`) | Height / Protrusion (`mm`) | Mechanical Enclosure Interface |
|---|---|---|---|---|
| **`J1` USB-C** | Korean Hroparts `TYPE-C-31-M-12` (top-mount, non-IP67) | `(-16.85, 0.00)` (mouth at `X_S = -20.55`) | `+3.26` above `F.Cu`; `-0.21` THT shield legs below `B.Cu` | Recessed `PC+ABS` stepped bore with **`0.65 mm` rigid `PC+ABS` structural bridge directly over `J1`** (`+0.39 mm` nom / `+0.23 mm` WC clearance) + `0.60 mm` continuous TPU; sealed by dual-lip captive TPU plug + internal silicone neck cuff; rear legs isolated in `2.0 mm` bay behind `X_S = -12.10` bulkhead |
| **`SW1` Button** | Alps Alpine `SKRPABE010` (`4.2 × 3.2 mm`, IP20) | `(-9.20, -9.50)` | `+2.50` above `F.Cu` (`0.20 mm` travel, `1.57 N`) | Recessed `Ø6.0 mm` Shore `70A` `TPU` diaphragm (`0.65 mm` thick, `0.15 mm` preload gap) in rigid `PC+ABS` collar; sealed to `IP67` |
| **`U6` Barometer** | ST `LPS22HHTR` (`HLGA-10`, `2.0 × 2.0 mm`) | `(-5.50, -8.50)` | `+0.73` typ (`0.80` max) above `F.Cu` | Recessed `Ø2.5 mm` front port + `GAW334` `ePTFE` membrane + ST AN5209 **non-contact internal acoustic baffle** (`ID 2.4 / OD 3.2 mm`, `0.40 mm` above `U6`, clearing `C4` at `(-3.50, -8.50)`) |
| **`LD1` / `LD2` LEDs** | Lite-On `LTST-C191KGKT` (Green) / `LTST-C191KRKT` (Red) | `(-13.00, -8.80)` / `(-14.60, -8.80)` | `+0.55` above `F.Cu` | Dual-channel clear `PC` optical light pipe (`2× Ø1.2 mm` rods on `1.60 mm` pitch, `0.35 mm` above LEDs) with `0.40 mm` opaque black `PC+ABS` septum |
| **`A1` BLE Antenna** | Walsin `RFANT3216120A5T` (`3.2 × 1.6 mm`) | `(+17.80, -8.50)` | `+1.20` typ (`1.30` max) above `F.Cu` | Inside `8.0 × 8.0 mm` 4-layer RF keepout (`X_S ∈ [+11.0, +19.0], Y_S ∈ [-14.0, -6.0]`); **`+2.50 mm` clear of `402025` LiPo**; zero metal fasteners nearby |
| **`U5` Magnetometer** | MEMSIC `MMC5603NJ` (`0.8 × 0.8 mm` WLCSP-4) | `(+15.50, -1.80)` | `+0.50` above `F.Cu` | Relocated **`7.00 mm` past `402025` LiPo cell edge** (`X_S <= +8.50 mm`) and `> 26 mm` from `L1/L2` switching inductors |
| **`BT1` Battery Pads** | 3-pin wire solder pads (`VBAT / NTC / GND`, DNP no-paste) | `(-15.50, +7.50)` | Top-side `F.Cu` bare ENIG pads | `28 AWG` silicone leads exit `-X_S/+Y_S` PCM through `3.5 × 1.5 mm` bulkhead slot (`Y_S ∈ [+6.0, +9.5]`), route between `MH2` and `J1`, and wrap around `-X_S` PCB edge |
| **`J2` Debug Port** | `TC2050-IDC-NL` (DNP bare ENIG pads) | `(+16.90, +4.80)` | `0.00` (flush pads) | Accessed pre-weld on open PCBA for firmware flashing & `SET_FACTORY_CAL`; hermetically enclosed after ultrasonic weld |
| **`MH1` Mounting Hole** | `Ø1.50 mm` NPTH (top `+X_S/+Y_S`) | `(+16.80, +11.80)` | `FID1` at `3.31 mm` | **Rear-shell** integral metal-free `PC+ABS` standoff + `Ø1.42 mm` heat-stake pin (`7.0 mm` clear of `402025` pocket); staked from open top pre-weld |
| **`MH2` Mounting Hole** | `Ø1.50 mm` NPTH (bottom `-X_S/+Y_S`) | `(-16.80, +11.80)` | `C21` at `3.45 mm` | **Rear-shell** `PC+ABS` standoff + `M1.4` brass insert + `M1.4 × 4.0 mm` ISO 14580 SS316 screw (`Ø2.2 mm` head); driven from open top pre-weld |
| **`MH3` Mounting Hole** | `Ø1.50 mm` NPTH (bottom `-X_S/-Y_S`) | `(-16.80, -11.80)` | `R19` at `2.28 mm` | **Rear-shell** `PC+ABS` standoff + `M1.4` brass insert + `M1.4 × 4.0 mm` ISO 14580 SS316 screw (`Ø2.2 mm` head clears `R19`); reacts USB-C plug force |
| **`MH4` Mounting Hole** | `Ø1.50 mm` NPTH (keyed inset `+X_S/-Y_S`) | `(+12.20, -5.20)` | `Y1` at `2.75 mm` | **Rear-shell** keyed integral metal-free `PC+ABS` standoff + `Ø1.42 mm` heat-stake pin (`2.4 mm` clear of `402025` pocket; zero metal near `A1`/`U5`); staked from open top pre-weld |

---

## 3. Dual-Material Construction & IP67 Environmental Sealing

Hockey equipment is exposed to continuous sweat saturation, ice-melt spray, and post-game locker-room washdowns. Because the Rev 1.0 PCBA uses a non-waterproof top-mount `TYPE-C-31-M-12` receptacle (`J1`), a non-sealed `SKRPABE010` switch (`SW1`), and an open-port `LPS22HHTR` barometer (`U6`), the enclosure provides **100% of the `IP67` (`1.0 m` immersion for `30 min`, dust-tight) environmental barrier**:

1. **Rigid Inner Structural Shell (`PC+ABS` + Clear `PC` Light Pipe, `4.35 g`)**:
   - Two-piece injection-molded polycarbonate/ABS chassis (`E_flex ≈ 2.3 GPa`) ultrasonically or laser-welded along a tongue-and-groove perimeter shear joint.
   - Provides continuous structural crush resistance — including a **`0.65 mm` rigid `PC+ABS` bridge directly over `J1`** (`Z ∈ [10.35, 11.00] mm`) and **`1.05 mm` `PC+ABS` general front roof** (`Z ∈ [9.95, 11.00] mm`) — and isolates the `0.80 mm` 4-layer FR-4 PCB via a **rigid rear-shell Z-datum standoff ledge** at `Z = 5.90 mm`.
   - Houses the co-molded / press-fit **dual-channel clear polycarbonate (`PC`) light pipe** (`2× Ø1.2 mm` channels on `1.60 mm` pitch) directly over `LD1` and `LD2` with an opaque `0.40 mm` septum to prevent optical bleed.
2. **Perimeter Silicone O-Ring (`0.40 g`)**:
   - Secondary compression elastomer O-ring (`Silicone 50A`) seated inside the inner shell gland for redundant moisture protection around the weld seam.
3. **Shock-Absorbing Outer Overmold (Shore `70A` `TPU`, `4.70 g`)**:
   - Low-durometer thermoplastic polyurethane overmolded over the `PC+ABS` core (`0.60 mm` rear Z face, **`0.60 mm` continuous front Z face over rigid `PC+ABS`**, `1.50 mm` X/Y perimeter bumpers).
   - Seals the recessed `SW1` tactile dome button (`0.65 mm` active diaphragm recessed `0.15 mm` below the front plane with internal actuator boss reaching to `0.15 mm` preload gap above `SW1`), encapsulates the dual light-pipe window (`LD1/LD2`), and eliminates all exposed sharp edges or metal fasteners against the sternum.
4. **Waterproof `USB-C` Enclosure Seal (`TYPE-C-31-M-12` + Dual-Lip Captive TPU Plug + Internal Cuff, `0.65 g`)**:
   - At `X_S = -24.00 mm`, the `PC+ABS` chassis forms a stepped recessed port bore (`12.2 × 4.85 mm` outer TPU cable-boot clearance stepping down to a monolithic `9.40 × 3.80 mm` `PC+ABS` sealing gland bore `Z ∈ [6.30, 10.10]` entirely inside the upper shell above the `Z = 5.90 mm` weld seam, `0.40 mm` clear of `J1`'s mouth at `X_S = -20.55 mm`).
   - An internal closed-cell silicone neck cuff compresses radially around the steel shell neck of `J1` inside the chassis.
   - During on-ice play, a **captive tethered Shore `70A` `TPU` dual-lip interference plug** (`0.35 mm` radial interference against the smooth `PC+ABS` bore) seals flush with the `-X_S` bumper profile to deliver **`IP67`** immersion protection.
5. **Barometer Hydrophobic/Oleophobic `ePTFE` Vent & Non-Contact Baffle (`0.10 g`)**:
   - Recessed `Ø2.5 mm` pressure port centered at Frame `S` `(-5.50, -8.50)` directly above `U6` (`LPS22HHTR`) covered by an adhesive-backed `IP67` oleophobic/hydrophobic `ePTFE` membrane (`Gore` / `Donaldson GAW334`).
   - Beneath the membrane, an integral `PC+ABS` **non-contact acoustic baffle chimney** (`ID 2.4 mm`, `OD 3.2 mm`) terminates **`0.40 mm` above `U6`** (`Z = 7.90 mm`, clearing neighboring `C4` at `(-3.50, -8.50)`). This avoids mechanical compression on the `LPS22HHTR` MEMS port (per ST AN5209) while delivering the `LPS22HHTR` low-noise pressure floor (**`0.65 Pa` RMS**, `~5.4 cm` altitude equivalent) for bench step-over detection.

---

## 4. >200 g Impact Survivability, LiPo Puncture Isolation, RF/Mag Exclusion & Swell Protection

The pod is designed to survive **`> 200 g`** peak impact shocks (slapshots, board impacts, and direct body checks transmitted through shoulder pad chest plates):
- **Right-Sized `402025` (`200 mAh`, `4.0 × 20.0 × 25.0 mm`) LiPo Cell Placement**:
  - Oriented `20.0 mm` along `X_S` (`X_S ∈ [-11.50, +8.50] mm`, cavity `[-11.70, +9.80] mm`) and `25.0 mm` along `Y_S` (`[-12.50, +12.50] mm`, cavity `[-13.25, +13.25] mm`), delivering **`> 100 h` nominal / `> 40 h` worst-case runtime at `0 °C`** (`> 20×` the `2 h` requirement) while eliminating ALL battery-to-RF, battery-to-magnetometer, battery-to-boss, and Z-height pinch conflicts simultaneously:
    1. **J1 THT Puncture Isolation**: Separated from `J1`'s THT shield legs (`X_S ∈ [-18.50, -12.67] mm`, protruding `0.21 mm` below `B.Cu`) by a **`0.80 mm` thick `PC+ABS` transverse bulkhead rib at `X_S = -12.10 mm`** (`[-12.50, -11.70] mm`) and a `2.0 mm` deep pin-relief bay.
    2. **100% RF Keepout Clearance**: Cell ends at `X_S = +8.50 mm` (`+2.50 mm` air gap / `+1.20 mm` wall clearance from the `8.0 × 8.0 mm` `A1` RF keepout starting at `X_S = +11.00 mm`).
    3. **100% Magnetometer Clearance**: Cell ends **`7.00 mm`** clear of relocated `U5` (`MMC5603NJ` at `X_S = +15.50 mm`), eliminating LiPo steel-tab soft-iron distortion.
    4. **100% Clear of All 4 Mounting Bosses**: All four PCB bosses (`MH1..MH4`) lie strictly outside the battery cavity (`X_S ∈ [-11.70, +9.80] mm`), enabling single-sided top-down rear-shell retention.
- **Single-Fixture Top-Down Rear-Shell PCB Retention & Frame `S` Keying**:
  - **`MH2` (`-16.80, +11.80`) & `MH3` (`-16.80, -11.80`)**: Rear-shell `PC+ABS` standoffs with `M1.4` brass inserts + `2× M1.4 × 4.0 mm` low-profile SS316 screws (`Ø2.2 mm` head) driven from the open top to react USB-C plug insertion forces.
  - **`MH1` (`+16.80, +11.80`) & `MH4` (`+12.20, -5.20`)**: Rear-shell integral metal-free `PC+ABS` standoffs + `Ø1.42 mm` staking pins rising cleanly through the PCB and heat-staked from the open top **before** installing and ultrasonically welding the front shell — 100% physically buildable with zero metal near `A1`/`U5`.
  - `LSM6DSOXTR` (`U3`) sits at `(0.00, 0.00)` in the low-strain center zone away from all four mounting bosses.
- **Poron Shock Pad & Swell Margin**:
  - A **`0.35 mm` Rogers Poron 4701-30 pad + `0.05 mm` Kapton dielectric film** isolates `B.Cu` from the `402025` LiPo pouch inside the rigid-datum **`4.60 mm`** pocket (`4.35 mm` EOL swollen cell + `0.15 mm` compressed Poron/Kapton = `4.50 mm < 4.60 mm`, zero pinch and zero outer-wall bulge).

---

## 5. Dimensional Tolerance Stackups (Z-Axis & X/Y Plane)

### 5.1 Z-Axis Rigid-Datum Thickness Stackup (`-Z_S` Chest Face to `+Z_S` Front Face)
| Z-Stack Layer | Nominal (`mm`) | Plus Tol (`mm`) | Minus Tol (`mm`) | Z Span (`mm`) | Engineering Notes |
|---|---:|---:|---:|---|---|
| Rear Shore `70A` `TPU` overmold | `0.60` | `+0.05` | `-0.05` | `0.00 – 0.60` | `R2.0 mm` chest-facing bevel + anti-slip grip |
| Rear `PC+ABS` structural wall | `0.70` | `+0.06` | `-0.06` | `0.60 – 1.30` | Rigid chest-side structural plate + `2.0 mm` `J1` leg bay |
| Battery pocket (rigid PCB datum) | `4.60` | `+0.06` | `-0.06` | `1.30 – 5.90` | Rigid `PC+ABS` PCB datum ledges; houses `4.00 mm` (`4.35 mm` EOL) `402025` LiPo + `0.35 mm` Poron + `0.05 mm` Kapton (`4.50 < 4.60 mm`) |
| 4-layer FR-4 PCB (`ENIG`, Green LPI) | `0.80` | `+0.08` | `-0.08` | `5.90 – 6.70` | Single-sided top SMT; flat `B.Cu` under battery (`J1` THT legs isolated behind `X_S = -12.10 mm` bulkhead) |
| Front `J1` USB-C & IC cavity | `3.65` | `+0.05` | `-0.05` | `6.70 – 10.35` | Clears `J1` `TYPE-C-31-M-12` (`3.26 mm` -> `9.96 mm`) by **`+0.39 mm` nom / `+0.23 mm` WC**; clears `SW1` (`9.20 mm`), `A1` (`8.00 mm`), `U3/U6/U1/U7` (`<= 7.56 mm`) |
| Front `PC+ABS` structural bridge over `J1` | `0.65` | `+0.05` | `-0.05` | `10.35 – 11.00` | Continuous rigid `PC+ABS` structural roof directly over `J1` (steps to `1.05 mm` thick `[9.95 – 11.00]` over main PCBA) |
| Front Shore `70A` `TPU` overmold | `0.60` | `+0.04` | `-0.04` | `11.00 – 11.60` | Continuous flush Shore `70A` `TPU` outer impact jacket over rigid `PC+ABS` |
| **Total Pod Thickness (Z)** | **`11.60`** | **RSS `+0.15` / WC `+0.39`** | **RSS `-0.15` / WC `-0.39`** | **`0.00 – 11.60`** | **RSS Max `11.75 mm`; Worst-Case `11.99 mm <= 12.00 mm`** |

### 5.2 X/Y Planform Cavity Stackup
- **Length (`X_S`, `52.0 mm`, `[-24.00, +28.00] mm`)**:
  - `-X_S` USB-C nose (`[-24.00, -19.00]`, `5.00 mm`): houses `1.55 mm` `J1` overhang (`-20.55 mm`), `2.00 mm` captive TPU plug engagement bore, and `1.45 mm` outer flange/TPU lip.
  - PCB zone (`[-19.00, +19.00]`, `38.00 mm`): houses `38.00 mm` PCB; `402025` battery (`20.0 mm` along `X_S`) sits cleanly inside `[-11.50, +8.50] mm` (pocket `[-11.70, +9.80] mm`), leaving the entire `+X_S` upper deck (`X_S > +9.80 mm`) open for `MH1`, `MH4`, `U5`, and `A1`'s `8.0 × 8.0 mm` RF keepout!
  - `+X_S` upper wall & internal shock zone (`[+19.00, +28.00]`): `1.50 mm` TPU bumper + `1.50 mm` `PC+ABS` structural wall/O-ring gland + unobstructed RF clearance zone above `A1`.
- **Width (`Y_S`, `36.0 mm`, `[-18.00, +18.00] mm`)**:
  - `2 × (1.50 mm TPU + 1.20 mm PC+ABS + 0.80 mm internal weld/O-ring rib) = 7.00 mm` wall budget + `29.00 mm` internal cavity, housing the `28.00 mm` wide PCB (`0.50 mm` lateral clearance per side) and `25.00 mm` wide `402025` battery (`25.50 mm` swollen max inside `26.50 mm` pocket).

---

## 6. Dual Retention Options (`STERNUM_POCKET` & `CHEST_STRAP`)

Both retention modes defined in `INTERFACE_CONTRACT.json §schemas.flash_session_header.properties.mount_location` are supported with zero exposed metal hardware:
1. **`STERNUM_POCKET` (Recommended)**: Pod slides into a snug, moisture-wicking sewn sternum pocket integrated into a hockey compression base-layer shirt, minimizing garment bounce and keeping pod mass at **`18.97 g`**.
2. **`CHEST_STRAP` (`25 mm` Flat Elastic Strap)**: Two low-profile molded `TPU/PC+ABS` strap slots along the pod perimeter accept a `25 mm` wide flat elastic chest strap (`14.50 g`) lined with medical-grade anti-slip silicone ribs and a flat acetal side-release buckle positioned laterally under the arm (never over the spine or sternum), totaling **`33.47 g`**.

---

## 7. Coordinate Frame `S` Orientation, Keyed Assembly & Exterior Markings

To guarantee `canonical_R_BS` ($\det = +1$) alignment between the physical sensors and the host ES-EKF pipeline (`INTERFACE_CONTRACT.json §coordinate_frames.frames.S`), both the enclosure exterior and internal PCB carry permanent right-handed orientation cues (`+X^ +Y< +Z.`):
- **`+X_S` (`+Z_B`, Up)**: Aligned with the `52.0 mm` long axis toward the player's head. Marked by a molded/laser-etched **`TOP / +X_S ↑`** chevron on the front TPU face (opposite the `-X_S` USB-C port).
- **`+Y_S` (`-Y_B`, Player Right)**: Aligned with the `36.0 mm` width axis toward the player's right when worn vertically on the sternum (pointing LEFT when looking directly at the front `+Z_S` face; button `SW1`, vent `U6`, and LEDs `LD1/LD2` sit on the `-Y_S` viewer-right / player-left side).
- **`+Z_S` (`+X_B`, Outward)**: Normal to the front face away from the chest (`+X_S × +Y_S = +Z_S`). Front face is embossed **`FRONT (+Z_S) — OUTWARD`**; chest-facing beveled back face is embossed **`CHEST SIDE (-Z_S)`**.
- **Rotation Matrix Verification**:
  $$R_{BS} = \begin{bmatrix} 0 & 0 & 1 \\ 0 & -1 & 0 \\ 1 & 0 & 0 \end{bmatrix}, \quad R_{BS}^T R_{BS} = I_3, \quad \det(R_{BS}) = +1$$
- **Single-Fixture Top-Down Assembly Sequence (100% Buildable)**:
  1. Seat `402025` `200 mAh` LiPo pouch into the rear `PC+ABS` tray pocket (`X_S ∈ [-11.7, +9.8] mm`) behind the `X_S = -12.10 mm` bulkhead rib, route the 3-wire silicone lead through the `Y_S ∈ [+6.0, +9.5]` slot, and apply `0.35 mm` Poron + `0.05 mm` Kapton over the cell.
  2. Solder battery leads to `BT1` (`(-15.50, +7.50)`), flash firmware & factory calibration via `J2` (`(+16.90, +4.80)`), and slip the internal silicone cuff onto `J1`.
  3. Drop the PCBA directly onto the **rear `PC+ABS` tray** over the asymmetric locating pins (`MH1`, keyed `MH4`) and brass-insert standoffs (`MH2`, `MH3`); **from the open top**, drive `2× M1.4 × 4.0 mm` SS316 screws into `MH2/MH3` and heat-stake `MH1/MH4` `PC+ABS` pins flush (`<= 0.40 mm` above `F.Cu`).
  4. Seat the perimeter silicone O-ring, place the front `PC+ABS/TPU` shell (with pre-installed `GAW334` `ePTFE` vent and clear `PC` light pipe) onto the rear tray, ultrasonically weld the perimeter seam, verify IP67 pressure decay, and snap the captive Shore `70A` `TPU` USB-C plug into the `-X_S` port bore.
