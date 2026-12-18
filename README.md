# Hockey Sensor (`HKS`) — Chest-Worn Indoor Ice Hockey Player Tracking System

Production-grade hardware, firmware, and host sensor-fusion suite for a discrete chest-worn indoor ice hockey player tracker (`52.0 × 36.0 × 11.6 mm`, `18.97 g`, IP67) operating **without GPS/GNSS or external rink-side anchors/beacons**.

## Tracked Metrics
- **2D On-Ice Position (`x_m`, `y_m`) & Trajectory Reconstruction** in Rink Frame $W$ (`60.96 × 25.91 m` NHL or `60.0 × 30.0 m` IIHF)
- **Skating Speed & Peak/Mean Speed** (`m/s`, `km/h`)
- **3-Axis Linear Acceleration & Impact Events** ($\pm 16\,g$ primary `LSM6DSOXTR` IMU covering `0–15 g`; optional $\pm 200\,g$ `ADXL372` DNP on Rev 1.0)
- **Shift Detection, On-Ice vs. Bench Gating & Shift Length** (`s`)
- **Total & Per-Shift Distance Skated** (`m`)

---

## Hardware & Industrial Design Renders

### 1. Chest-Worn Enclosure Concept (`52.0 × 36.0 × 11.6 mm`, `18.97 g`, IP67)
![Chest-Worn Enclosure Concept Render](docs/plots/enclosure_concept_render.jpg)

### 2. Exploded Assembly Stack-Up (`BT1` 402025 200 mAh LiPo Battery Underneath PCBA)
![Exploded Battery & PCBA Stack-Up Render](docs/plots/exploded_battery_stackup_render.jpg)

### 3. Mechanical Enclosure CAD Orthographic & Cross-Section Drawings (`HKS-ME-2.0.0`)
![Mechanical Enclosure CAD Drawings](docs/plots/enclosure_mechanical_drawings.png)

### 4. Populated 4-Layer PCBA Concept (`38.0 × 28.0 × 0.80 mm`)
![Populated PCBA Concept Render](docs/plots/pcba_concept_render.jpg)

### 5. Bare 4-Layer FR4 ENIG PCB Concept & KiCad 3D Raytraced Layout
| Bare 4-Layer PCB Concept | KiCad 3D Raytraced Routed PCB |
| :---: | :---: |
| ![Bare PCB Concept Render](docs/plots/pcb_concept_render.jpg) | ![KiCad 3D Raytraced PCB](docs/plots/kicad_3d_pcb_render.png) |

---

## Sample Session Telemetry & Sensor Fusion Output
| Raw Sensor Telemetry (`LSM6DSOXTR`, `MMC5603NJ`, `LPS22HHTR`) | Fused Speed, Shifts, Distance & Acceleration |
| :---: | :---: |
| ![Raw Sensor Telemetry](docs/plots/raw_sensor_telemetry.png) | ![Fusion Metrics Timeline](docs/plots/fusion_metrics_timeline.png) |

![2D Rink Trajectories](docs/plots/rink_2d_trajectories.png)

---

## Repository Structure

| Path | Description |
| :--- | :--- |
| [`PROJECT_SPEC.md`](PROJECT_SPEC.md) | System requirements, coordinate frames ($W, B, S$), budgets, and validation gates |
| [`INTERFACE_CONTRACT.json`](INTERFACE_CONTRACT.json) | Single source of truth for `.hks` binary flash format, USB/BLE protocol, pinmux, and JSON output schema |
| [`docs/`](docs/) | System architecture (`architecture.md`), Rev 1.0 bring-up guide &amp; low-cost equipment BOM (`BOARD_BRINGUP.md`), contract validator (`validate_contract.py`), and sample telemetry plots (`docs/plots/`) |
| [`tools/bringup_app/`](tools/bringup_app/) | Interactive local Rev 1.0 board bring-up, DMM rail checklist, BLE/USB protocol test, and sensor motion verification console (`python3 -m tools.bringup_app`) |
| [`hardware/ee/`](hardware/ee/) | Detailed schematic design (`schematic_design.md`), nRF5340 pinmux (`pinmux_and_buses.json`), and EE BOM (`bom.csv`) |
| [`hardware/mechanical/`](hardware/mechanical/) | IP67 `PC+ABS` + Shore `70A` `TPU` overmolded chest pod specification (`enclosure_spec.md`), dimensions (`dimensions.json`), CAD (`cad/*.stl`), and mechanical BOM (`bom.csv`) |
| [`hardware/kicad/`](hardware/kicad/) | Routed 4-layer KiCad 8/10 project (`hockey_sensor.kicad_pro`, `hockey_sensor.kicad_sch`, `hockey_sensor.kicad_pcb`), Specctra DSN/SES (`board.dsn`, `board.ses`), DRC report (`drc_report.json`), and turnkey JLCPCB/PCBWay production files (`production/`) |
| [`hardware/power_budget.py`](hardware/power_budget.py) | $0\,^\circ\text{C}$ LiPo battery runtime, flash storage, and mass budget verifier |
| [`firmware/`](firmware/) | Freestanding C11 firmware suite (`libhks_fw.a`), 2048-byte SLC NAND page logger, CRC32-IEEE/SHA-256 integrity, USB CDC-ACM / BLE 5.3 transfer engine, and CLI simulator |
| [`sim/`](sim/) | 3200 Hz skating physics truth generator (`physics_sim.py`), `.hks` binary codec (`flash_codec.py`), USB/BLE downloader (`downloader.py`), and 6-layer Error-State EKF + RTS backward smoother (`fusion_pipeline.py`) |
| [`e2e/`](e2e/) | 151-test end-to-end verification suite and 21-check 5-pillar production-readiness rubric (`run_e2e.py`) |

---

## Quick Start & Verification

```zsh
# 1. Validate interface contract & schema parity (28 checks)
python3 docs/validate_contract.py

# 2. Run hardware power, mass, storage, and pinmux unit tests (8 tests)
python3 -m unittest discover -s hardware/tests -v

# 3. Build and test freestanding C11 firmware (17 tests + ARM Cortex-M33 stub)
make -C firmware all test

# 4. Run Python simulation, BLE NUS & 6-layer ES-EKF + RTS fusion unit tests
python3 -m unittest discover -s sim/tests -v

# 5. Run full end-to-end test suite & 5-pillar rubric (151 tests, 21 rubric checks)
python3 e2e/run_e2e.py
```
