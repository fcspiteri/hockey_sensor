# `hockey_sensor` — Low-Profile Under-Jersey Mechanical & Environmental Enclosure Specification

**Document ID:** `HKS-ME-2.0.0`  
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
  - **Pod Assembly (`pod_battery + pod_ee + pod_me`)**: **`23.97 g`** (`9.20 g` LiPo battery + `3.77 g` populated Rev 1.0 PCBA + `11.00 g` enclosure/seals/fasteners), meeting the `24.0 g` contract nominal and **`<= 28.0 g`** spec ceiling.
  - **Optional Chest Strap (`accessory_strap`)**: **`14.50 g`** (`25 mm` flat elastic strap with anti-slip silicone grip and low-profile acetal buckle), yielding **`38.47 g`** total worn mass (`<= 40.0 g` contract hard ceiling).

---

## 2. Finalized Rev 1.0 PCBA Mechanical Interface Control (Frame `S`)

All enclosure features register directly to the immutable Rev 1.0 PCBA geometry (`38.00 × 28.00 × 0.80 mm`, KiCad `Edge.Cuts` `X ∈ [116.0, 144.0]`, `Y ∈ [81.0, 119.0]`, origin `(130.0, 100.0)`), mapped to Sensor Frame `S` (`X_S = 100.0 - Y_kicad ∈ [-19.0, +19.0]`, `Y_S = X_kicad - 130.0 ∈ [-14.0, +14.0]`):

| Feature / RefDes | Component / Spec | Frame `S` `(X_S, Y_S)` (`mm`) | Height / Protrusion (`mm`) | Mechanical Enclosure Interface |
|---|---|---|---|---|
| **`J1` USB-C** | Korean Hroparts `TYPE-C-31-M-12` (top-mount, non-IP67) | `(-16.85, 0.00)` (mouth at `X_S = -20.55`) | `+3.26` above `F.Cu`; `-0.21` THT shield legs below `B.Cu` | Recessed `PC+ABS` stepped bore + `3-sided U-arch` collar bridged by `0.55 mm` TPU; sealed by dual-lip captive TPU plug + internal silicone neck cuff; rear legs isolated in `2.0 mm` bay behind `X_S = -12.10` bulkhead |
| **`SW1` Button** | Alps Alpine `SKRPABE010` (`4.2 × 3.2 mm`, IP20) | `(-9.20, +9.50)` | `+2.50` above `F.Cu` (`0.20 mm` travel, `1.57 N`) | Lower-right recessed `Ø6.0 mm` Shore `70A` `TPU` diaphragm (`0.65 mm` thick, `0.15 mm` preload gap) in rigid `PC+ABS` collar; sealed to `IP67` |
| **`U6` Barometer** | ST `LPS22HHTR` (`HLGA-10`, `2.0 × 2.0 mm`) | `(-5.50, +8.50)` | `+0.73` typ (`0.80` max) above `F.Cu` | Recessed `Ø2.5 mm` front port + `GAW334` `ePTFE` membrane + ST AN5209 **non-contact internal acoustic baffle** (`ID 2.4 / OD 3.2 mm`, `0.40 mm` above `U6`, clearing `C4` at `(-3.50, +8.50)`) |
| **`LD1` / `LD2` LEDs** | Lite-On `LTST-C191KGKT` (Green) / `LTST-C191KRKT` (Red) | `(-13.00, +8.80)` / `(-14.60, +8.80)` | `+0.55` above `F.Cu` | Dual-channel clear `PC` optical light pipe (`2× Ø1.2 mm` rods on `1.60 mm` pitch, `0.35 mm` above LEDs) with `0.40 mm` opaque black `PC+ABS` septum |
| **`A1` BLE Antenna** | Walsin `RFANT3216120A5T` (`3.2 × 1.6 mm`) | `(+17.80, +8.50)` | `+1.20` typ (`1.30` max) above `F.Cu` | Inside `8.0 × 8.0 mm` 4-layer RF keepout (`X_S ∈ [+11.0, +19.0], Y_S ∈ [+6.0, +14.0]`); zero metal fasteners or conductive elastomer nearby |
| **`BT1` Battery Pads** | 3-pin wire solder pads (`VBAT / NTC / GND`) | `(-15.50, -7.50)` | Top-side `F.Cu` pads | `28 AWG` silicone leads exit `-X_S/-Y_S` PCM through `3.5 × 1.5 mm` bulkhead slot, route between `MH2` and `J1`, and wrap around `-X_S` PCB edge (`3.2 mm` channel) |
| **`J2` Debug Port** | `TC2050-IDC-NL` (DNP bare ENIG pads) | `(+16.90, -4.80)` | `0.00` (flush pads) | Accessed pre-weld on open PCBA for firmware flashing & `SET_FACTORY_CAL`; hermetically enclosed after ultrasonic weld |
| **`MH1` Mounting Hole** | `Ø1.50 mm` NPTH (top-left) | `(+16.80, -11.80)` | `FID1` at `3.31 mm` | Integral metal-free front-shell `PC+ABS` pin (`Ø1.42 mm` heat-staked flush `<= 0.20 mm` below `B.Cu`, over Kapton/Poron above battery) |
| **`MH2` Mounting Hole** | `Ø1.50 mm` NPTH (bottom-left) | `(-16.80, -11.80)` | `C21` at `3.45 mm` | Rear-shell `PC+ABS` standoff + `M1.4` brass insert + `M1.4 × 4.0 mm` ISO 14580 SS316 screw (`Ø2.2 mm` head); 100% clear of battery |
| **`MH3` Mounting Hole** | `Ø1.50 mm` NPTH (bottom-right) | `(-16.80, +11.80)` | `R19` at `2.28 mm` | Rear-shell `PC+ABS` standoff + `M1.4` brass insert + `M1.4 × 4.0 mm` ISO 14580 SS316 screw (`Ø2.2 mm` head clears `R19`); reacts USB-C plug force |
| **`MH4` Mounting Hole** | `Ø1.50 mm` NPTH (inset top-right) | `(+12.20, +5.20)` | `Y1` at `2.75 mm` | Keyed asymmetrical integral metal-free front-shell `PC+ABS` pin (`Ø2.8 mm` shoulder clears `Y1` by `0.55 mm`; heat-staked flush `<= 0.20 mm` below `B.Cu`) |

---

## 3. Dual-Material Construction & IP67 Environmental Sealing

Hockey equipment is exposed to continuous sweat saturation, ice-melt spray, and post-game locker-room washdowns. Because the Rev 1.0 PCBA uses a non-waterproof top-mount `TYPE-C-31-M-12` receptacle (`J1`), a non-sealed `SKRPABE010` switch (`SW1`), and an open-port `LPS22HHTR` barometer (`U6`), the enclosure provides **100% of the `IP67` (`1.0 m` immersion for `30 min`, dust-tight) environmental barrier**:

1. **Rigid Inner Structural Shell (`PC+ABS` + Clear `PC` Light Pipe, `4.35 g`)**:
   - Two-piece injection-molded polycarbonate/ABS chassis (`E_flex ≈ 2.3 GPa`) ultrasonically or laser-welded along a tongue-and-groove perimeter shear joint.
   - Provides structural crush resistance during high-energy checks and isolates the `0.80 mm` 4-layer FR-4 PCB from housing deflection via a **rigid Z-datum standoff ledge** at `Z = 6.90 mm`.
   - Houses the co-molded / press-fit **dual-channel clear polycarbonate (`PC`) light pipe** (`2× Ø1.2 mm` channels on `1.60 mm` pitch) directly over `LD1` and `LD2` with an opaque `0.40 mm` septum to prevent optical bleed.
2. **Perimeter Silicone O-Ring (`0.40 g`)**:
   - Secondary compression elastomer O-ring (`Silicone 50A`) seated inside the inner shell gland for redundant moisture protection around the weld seam.
3. **Shock-Absorbing Outer Overmold (Shore `70A` `TPU`, `4.70 g`)**:
   - Low-durometer thermoplastic polyurethane overmolded over the `PC+ABS` core (`0.60 mm` rear Z face, `0.55 mm` bridge over `J1` U-arch, `0.65 mm` general front Z face, `1.50 mm` X/Y perimeter bumpers).
   - Seals the lower-right `SW1` tactile dome button (`0.65 mm` active diaphragm recessed `0.15 mm` below the front plane to prevent false triggers from shoulder pads), encapsulates the dual light-pipe window (`LD1/LD2`), and eliminates all exposed sharp edges or metal fasteners against the sternum.
4. **Waterproof `USB-C` Enclosure Seal (`TYPE-C-31-M-12` + Dual-Lip Captive TPU Plug + Internal Cuff, `0.65 g`)**:
   - At `X_S = -24.00 mm`, the `PC+ABS` chassis forms a stepped recessed port bore (`12.2 × 6.2 mm` outer cable-boot clearance stepping down to `9.4 × 3.7 mm` around `J1`'s mouth at `X_S = -20.55 mm`).
   - An internal closed-cell silicone neck cuff compresses radially around the steel shell neck of `J1` inside the chassis.
   - During on-ice play, a **captive tethered Shore `70A` `TPU` dual-lip interference plug** (`0.35 mm` radial interference against the smooth `PC+ABS` bore) seals flush with the `-X_S` bumper profile to deliver **`IP67`** immersion protection.
5. **Barometer Hydrophobic/Oleophobic `ePTFE` Vent & Non-Contact Baffle (`0.10 g`)**:
   - Recessed `Ø2.5 mm` pressure port centered at Frame `S` `(-5.50, +8.50)` directly above `U6` (`LPS22HHTR`) covered by an adhesive-backed `IP67` oleophobic/hydrophobic `ePTFE` membrane (`Gore` / `Donaldson GAW334`).
   - Beneath the membrane, an integral `PC+ABS` **non-contact acoustic baffle chimney** (`ID 2.4 mm`, `OD 3.2 mm`) terminates **`0.40 mm` above `U6`** (`Z = 8.83 mm`, clearing neighboring `C4` at `(-3.50, +8.50)` by `0.65 mm` vertically and `0.15 mm` radially). This avoids mechanical compression on the `LPS22HHTR` MEMS port (per ST AN5209) while ensuring rapid pressure tracking (`< 0.1 Pa` RMS) for bench step-over detection.

---

## 4. >200 g Impact Survivability, LiPo Puncture Isolation & Battery Swell Protection

The pod is designed to survive **`> 200 g`** peak impact shocks (slapshots, board impacts, and direct body checks transmitted through shoulder pad chest plates):
- **LiPo Puncture Isolation (`J1` THT Shield Legs vs. `502535` Cell)**:
  - `TYPE-C-31-M-12` (`J1`) has four soldered through-hole shield legs (`S1..S4`) spanning `X_S ∈ [-18.50, -12.67] mm` (copper pads; drill slots end at `-12.87 mm`) that protrude `0.21 mm` (`~0.50 mm` max incl. solder fillet) below `B.Cu`.
  - To guarantee **zero mechanical contact or puncture hazard** against the `502535` LiPo pouch under `> 200 g` sternum impacts, the battery cell (`35.0 × 25.0 × 5.0 mm`) is shifted **`+6.0 mm` along `+X_S`** (`X_S ∈ [-11.50, +23.50] mm`) inside a `36.7 × 26.5 × 5.60 mm` pocket, separated from `J1` by an **`0.80 mm` thick `PC+ABS` transverse bulkhead rib at `X_S = -12.10 mm`** (`[-12.50, -11.70] mm`). Beneath `J1` (`X_S < -12.50 mm`), the lower shell forms a `2.0 mm` deep pin-relief bay with zero battery material present.
- **Hybrid 4-Point PCB Retention & Frame `S` Keying**:
  - **`MH2` (`-16.80, -11.80`) & `MH3` (`-16.80, +11.80`)**: Located inside the USB-C relief zone completely clear of the shifted battery; anchored by `2× M1.4 × 4.0 mm` low-profile SS316 screws (`Ø2.2 mm` head) into brass heat-set inserts in the rear `PC+ABS` standoffs to react USB-C cable insertion/extraction forces.
  - **`MH1` (`+16.80, -11.80`) & `MH4` (`+12.20, +5.20`)**: Located over the battery pouch and near `A1`/`U5`; retained by metal-free integral `PC+ABS` heat-stake pins extending from the front `PC+ABS` shell (flanged flush `<= 0.20 mm` beneath `B.Cu`), eliminating magnetic/RF interference near `MMC5603NJ` and `RFANT3216120A5T` and eliminating screw tips above the LiPo cell.
  - `LSM6DSOXTR` (`U3`) sits at `(0.00, 0.00)` in the low-strain center zone away from all four mounting bosses.
- **Poron Shock Pad & Swell Margin**:
  - A **`0.35 mm` Rogers Poron 4701-30 pad + `0.05 mm` Kapton dielectric film** separates `B.Cu` (and the flush `MH1/MH4` stake domes) from the `502535` LiPo pouch inside the rigid-datum **`5.60 mm`** pocket (`5.40 mm` EOL swollen cell + `0.15 mm` compressed Poron/Kapton = `5.55 mm < 5.60 mm`, zero pinch and zero outer-wall bulge).

---

## 5. Dimensional Tolerance Stackups (Z-Axis & X/Y Plane)

### 5.1 Z-Axis Rigid-Datum Thickness Stackup (`-Z_S` Chest Face to `+Z_S` Front Face)
| Z-Stack Layer | Nominal (`mm`) | Plus Tol (`mm`) | Minus Tol (`mm`) | Z Span (`mm`) | Engineering Notes |
|---|---:|---:|---:|---|---|
| Rear Shore `70A` `TPU` overmold | `0.60` | `+0.05` | `-0.05` | `0.00 – 0.60` | `R2.0 mm` chest-facing bevel + anti-slip grip |
| Rear `PC+ABS` structural wall | `0.70` | `+0.06` | `-0.06` | `0.60 – 1.30` | Rigid chest-side structural plate + `2.0 mm` `J1` leg bay |
| Battery pocket (rigid PCB datum) | `5.60` | `+0.06` | `-0.06` | `1.30 – 6.90` | Rigid `PC+ABS` PCB datum ledges; houses `5.00 mm` (`5.40 mm` EOL) `502535` LiPo + `0.35 mm` Poron + `0.05 mm` Kapton (`5.55 < 5.60 mm`) |
| 4-layer FR-4 PCB (`ENIG`, Green LPI) | `0.80` | `+0.08` | `-0.08` | `6.90 – 7.70` | Single-sided top SMT; flat `B.Cu` under battery (`J1` THT legs isolated behind `X_S = -12.10 mm` bulkhead) |
| Front `J1` USB-C & IC cavity | `3.35` | `+0.08` | `-0.08` | `7.70 – 11.05` | Clears `J1` `TYPE-C-31-M-12` (`3.26 mm` -> `10.96 mm`), `SW1` `SKRPABE010` (`2.50 mm` -> `10.20 mm`), `A1` (`1.20 mm`), `U3/U6/U1/U7` (`<= 0.86 mm`) |
| Front `TPU` bridge over `J1` U-arch | `0.55` | `+0.06` | `-0.06` | `11.05 – 11.60` | Flush Shore `70A` `TPU` over `J1` `PC+ABS` U-arch; elsewhere front wall is `0.95 mm` `PC+ABS` + `0.65 mm` `TPU` |
| **Total Pod Thickness (Z)** | **`11.60`** | **RSS `+0.16` / WC `+0.39`** | **RSS `-0.16` / WC `-0.39`** | **`0.00 – 11.60`** | **RSS Max `11.76 mm`; Worst-Case `11.99 mm <= 12.00 mm`** |

### 5.2 X/Y Planform Cavity Stackup
- **Length (`X_S`, `52.0 mm`, `[-24.00, +28.00] mm`)**:
  - `-X_S` USB-C nose (`[-24.00, -19.00]`, `5.00 mm`): houses `1.55 mm` `J1` overhang (`-20.55 mm`), `2.00 mm` captive TPU plug engagement bore, and `1.45 mm` outer flange/TPU lip.
  - PCB zone (`[-19.00, +19.00]`, `38.00 mm`): houses `38.00 mm` PCB; `502535` battery (`35.0 mm`) spans `[-11.50, +23.50] mm`, extending `4.50 mm` past the `+X_S` PCB edge into the upper cavity (`[-11.70, +25.00] mm` pocket).
  - `+X_S` wall (`[+25.00, +28.00]`, `3.00 mm`): `1.50 mm` TPU bumper + `1.50 mm` `PC+ABS` structural wall and O-ring gland.
- **Width (`Y_S`, `36.0 mm`, `[-18.00, +18.00] mm`)**:
  - `2 × (1.50 mm TPU + 1.20 mm PC+ABS + 0.80 mm internal weld/O-ring rib) = 7.00 mm` wall budget + `29.00 mm` internal cavity, housing the `28.00 mm` wide PCB (`0.50 mm` lateral clearance per side) and `25.00 mm` wide battery (`25.50 mm` swollen max inside `26.50 mm` pocket).

---

## 6. Dual Retention Options (`STERNUM_POCKET` & `CHEST_STRAP`)

Both retention modes defined in `INTERFACE_CONTRACT.json §schemas.flash_session_header.properties.mount_location` are supported with zero exposed metal hardware:
1. **`STERNUM_POCKET` (Recommended)**: Pod slides into a snug, moisture-wicking sewn sternum pocket integrated into a hockey compression base-layer shirt, minimizing garment bounce and keeping pod mass at `23.97 g`.
2. **`CHEST_STRAP` (`25 mm` Flat Elastic Strap)**: Two low-profile molded `TPU/PC+ABS` strap slots along the pod perimeter accept a `25 mm` wide flat elastic chest strap (`14.50 g`) lined with medical-grade anti-slip silicone ribs and a flat acetal side-release buckle positioned laterally under the arm (never over the spine or sternum).

---

## 7. Coordinate Frame `S` Orientation, Assembly & Exterior Markings

To guarantee `canonical_R_BS` ($\det = +1$) alignment between the physical sensors and the host ES-EKF pipeline (`INTERFACE_CONTRACT.json §coordinate_frames.frames.S`), both the enclosure exterior and internal PCB carry permanent orientation cues:
- **`+X_S` (`+Z_B`, Up)**: Aligned with the `52.0 mm` long axis toward the player's head. Marked by a molded/laser-etched **`TOP / +X_S ↑`** chevron on the front TPU face (opposite the `-X_S` USB-C port).
- **`+Y_S` (`-Y_B`, Player Right)**: Aligned with the `36.0 mm` width axis toward the player's right when worn vertically on the sternum (button `SW1`, vent `U6`, and LEDs `LD1/LD2` sit on the `+Y_S` lower-right side).
- **`+Z_S` (`+X_B`, Outward)**: Normal to the front face away from the chest (`+X_S × +Y_S = +Z_S`). Front face is embossed **`FRONT (+Z_S) — OUTWARD`**; chest-facing beveled back face is embossed **`CHEST SIDE (-Z_S)`**.
- **Rotation Matrix Verification**:
  $$R_{BS} = \begin{bmatrix} 0 & 0 & 1 \\ 0 & -1 & 0 \\ 1 & 0 & 0 \end{bmatrix}, \quad R_{BS}^T R_{BS} = I_3, \quad \det(R_{BS}) = +1$$
- **Keyed Assembly Sequence**:
  1. Seat `502535` LiPo pouch into the shifted `+X_S` pocket behind the `X_S = -12.10 mm` bulkhead rib, routing the 3-wire lead through the `Y_S ∈ [-9.5, -6.0]` slot, and apply `0.35 mm` Poron + `0.05 mm` Kapton over the cell.
  2. Solder battery leads to `BT1` (`(-15.50, -7.50)`), flash firmware & factory calibration via `J2` (`(+16.90, -4.80)`), and slip the internal silicone cuff onto `J1`.
  3. Seat PCBA onto the front `PC+ABS` shell's asymmetric locating pins (`MH1`, keyed `MH4`), heat-stake `MH1/MH4` pins flush (`<= 0.20 mm`), and drop the subassembly onto the rear `PC+ABS` tray with `2× M1.4` SS316 screws at `MH2/MH3`.
  4. Seat the perimeter silicone O-ring, ultrasonically weld the `PC+ABS` seam, verify IP67 pressure decay, and snap the captive Shore `70A` `TPU` USB-C plug into the `-X_S` port bore.
