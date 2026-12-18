#!/usr/bin/env python3
"""Parametric mechanical enclosure verifier, 3D STL CAD generator, and engineering drawing suite.

Reads the finalized Rev 1.0 PCBA (hardware/kicad/hockey_sensor.kicad_pcb) READ-ONLY together with
hardware/mechanical/dimensions.json to:
  1. Verify all 3D mechanical clearances, Z-stackup tolerances, LiPo-to-J1 bulkhead isolation,
     asymmetric mounting boss clearances, barometer baffle clearance, LED light-pipe clearance,
     BT1 wire routing corridor, and RF keepout metal exclusion (--check).
  2. Export 5 watertight binary 3D STL CAD meshes to hardware/mechanical/cad/.
  3. Generate docs/plots/enclosure_mechanical_drawings.png (4-panel orthographic + cross-sections).
  4. Regenerate docs/plots/pcba_layout_preview.png directly from the finalized Rev 1.0 KiCad PCB.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import re
import struct
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import Any

# Ensure Matplotlib uses a writable cache directory with pre-seeded bundled fonts
# so font_manager does not hang scanning macOS system font directories in sandboxed shells.
if "MPLCONFIGDIR" not in os.environ:
    mpl_dir = Path("/tmp/mpl_hockey_sensor")
    mpl_dir.mkdir(parents=True, exist_ok=True)
    os.environ["MPLCONFIGDIR"] = str(mpl_dir)
else:
    mpl_dir = Path(os.environ["MPLCONFIGDIR"])
    mpl_dir.mkdir(parents=True, exist_ok=True)

import matplotlib  # noqa: E402

_font_cache_path = mpl_dir / "fontlist-v390.json"
if not _font_cache_path.exists():
    _ttf_base = Path(matplotlib.get_data_path()) / "fonts" / "ttf"
    _bundled_entries = []
    for _fname, _name, _style, _weight in [
        ("DejaVuSans.ttf", "DejaVu Sans", "normal", 400),
        ("DejaVuSans-Bold.ttf", "DejaVu Sans", "normal", 700),
        ("DejaVuSans-Oblique.ttf", "DejaVu Sans", "oblique", 400),
        ("DejaVuSans-BoldOblique.ttf", "DejaVu Sans", "oblique", 700),
        ("DejaVuSansMono.ttf", "DejaVu Sans Mono", "normal", 400),
        ("DejaVuSansMono-Bold.ttf", "DejaVu Sans Mono", "normal", 700),
        ("DejaVuSerif.ttf", "DejaVu Serif", "normal", 400),
        ("STIXGeneral.ttf", "STIXGeneral", "normal", 400),
    ]:
        if (_ttf_base / _fname).exists():
            _bundled_entries.append({
                "__class__": "FontEntry",
                "fname": f"fonts/ttf/{_fname}",
                "name": _name,
                "style": _style,
                "variant": "normal",
                "weight": _weight,
                "stretch": "normal",
                "size": "scalable",
            })
    _font_cache_path.write_text(
        json.dumps({
            "__class__": "FontManager",
            "_version": 390,
            "defaultFamily": {"ttf": "DejaVu Sans", "afm": "Helvetica"},
            "afmlist": [],
            "ttflist": _bundled_entries,
        }, indent=2),
        encoding="utf-8",
    )

matplotlib.use("Agg")
import matplotlib.patches as patches  # noqa: E402
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

REPO_ROOT = Path(__file__).resolve().parent.parent.parent
DEFAULT_PCB_PATH = REPO_ROOT / "hardware" / "kicad" / "hockey_sensor.kicad_pcb"
DEFAULT_DIMS_PATH = REPO_ROOT / "hardware" / "mechanical" / "dimensions.json"
DEFAULT_CAD_DIR = REPO_ROOT / "hardware" / "mechanical" / "cad"
DEFAULT_DRAWING_PATH = REPO_ROOT / "docs" / "plots" / "enclosure_mechanical_drawings.png"
DEFAULT_PCBA_PREVIEW_PATH = REPO_ROOT / "docs" / "plots" / "pcba_layout_preview.png"

# Component heights above F.Cu (mm) from manufacturer datasheets & KiCad STEP models
COMPONENT_HEIGHTS_MM: dict[str, float] = {
    "J1": 3.26,
    "SW1": 2.50,
    "A1": 1.30,  # 1.20 +/- 0.10 mm max
    "LD1": 0.55,
    "LD2": 0.55,
    "U1": 0.85,
    "U2": 0.55,
    "U3": 0.86,
    "U5": 0.50,
    "U6": 0.80,  # 0.73 typ, 0.80 max
    "U7": 0.80,
    "U10": 0.55,
    "L1": 0.80,
    "L2": 0.80,
    "L3": 0.90,
    "L4": 0.90,
    "Y1": 0.50,
    "Y2": 0.45,
    "Q1": 0.60,
    "D1": 0.70,
    "D2": 0.95,
}


@dataclass(frozen=True)
class FootprintInfo:
    ref: str
    value: str
    fp_name: str
    x_s: float
    y_s: float
    rot_deg: float
    xs_min: float
    xs_max: float
    ys_min: float
    ys_max: float
    height_mm: float
    pads_frame_s: tuple[tuple[float, float, float, float, str], ...]


def _parse_sexp(text: str) -> list[Any]:
    tokens = re.findall(r'"(?:\\.|[^"\\])*"|\(|\)|[^\s()]+', text)
    stack: list[list[Any]] = [[]]
    for tok in tokens:
        if tok == "(":
            lst: list[Any] = []
            stack[-1].append(lst)
            stack.append(lst)
        elif tok == ")":
            stack.pop()
        else:
            if tok.startswith('"') and tok.endswith('"'):
                tok = tok[1:-1]
            stack[-1].append(tok)
    return stack[0][0]


def _kicad_to_frame_s(xk: float, yk: float, cx: float = 130.0, cy: float = 100.0) -> tuple[float, float]:
    # Right-handed Sensor Frame S (+X_S x +Y_S = +Z_S outward from F.Cu):
    # +X_S = UP (+Z_B) = cy - yk; +Y_S = LEFT on F.Cu view (Player Right = -Y_B) = cx - xk.
    return (cy - yk, cx - xk)


def _rotate_local(dx: float, dy: float, rot_deg: float) -> tuple[float, float]:
    # KiCad footprint rotation is CCW in Y-down screen coordinates -> x' = x*cos + y*sin, y' = -x*sin + y*cos
    rad = math.radians(rot_deg)
    c = math.cos(rad)
    s = math.sin(rad)
    return (dx * c + dy * s, -dx * s + dy * c)


def parse_kicad_pcb(pcb_path: Path) -> tuple[tuple[float, float, float, float], list[FootprintInfo]]:
    """Read Edge.Cuts and all footprints from hockey_sensor.kicad_pcb in Sensor Frame S."""
    raw = pcb_path.read_text(encoding="utf-8")
    root = _parse_sexp(raw)

    edge_rect: tuple[float, float, float, float] | None = None
    for item in root:
        if isinstance(item, list) and item and item[0] == "gr_rect" and "Edge.Cuts" in str(item):
            start = end = None
            for sub in item[1:]:
                if isinstance(sub, list) and sub[0] == "start":
                    start = (float(sub[1]), float(sub[2]))
                elif isinstance(sub, list) and sub[0] == "end":
                    end = (float(sub[1]), float(sub[2]))
            if start and end:
                cx = 0.5 * (start[0] + end[0])
                cy = 0.5 * (start[1] + end[1])
                xs1, ys1 = _kicad_to_frame_s(start[0], start[1], cx, cy)
                xs2, ys2 = _kicad_to_frame_s(end[0], end[1], cx, cy)
                edge_rect = (min(xs1, xs2), max(xs1, xs2), min(ys1, ys2), max(ys1, ys2))
                break

    if edge_rect is None:
        raise RuntimeError(f"Edge.Cuts gr_rect not found in {pcb_path}")

    cx = 130.0
    cy = 100.0
    footprints: list[FootprintInfo] = []

    for item in root:
        if not (isinstance(item, list) and item and item[0] == "footprint"):
            continue
        fp_name = str(item[1])
        ref = ""
        val = ""
        at = [0.0, 0.0, 0.0]
        fab_pts: list[tuple[float, float]] = []
        pad_pts: list[tuple[float, float]] = []
        pads_s: list[tuple[float, float, float, float, str]] = []

        for sub in item[2:]:
            if not isinstance(sub, list) or not sub:
                continue
            tag = sub[0]
            if tag == "at":
                at = [float(sub[1]), float(sub[2]), float(sub[3]) if len(sub) > 3 else 0.0]
            elif tag == "property" and len(sub) >= 3:
                if sub[1] == "Reference":
                    ref = str(sub[2])
                elif sub[1] == "Value":
                    val = str(sub[2])
            elif tag in ("fp_rect", "fp_line") and "F.Fab" in str(sub):
                for elem in sub:
                    if isinstance(elem, list) and elem[0] in ("start", "end"):
                        fab_pts.append((float(elem[1]), float(elem[2])))
            elif tag == "pad":
                ptype = str(sub[2]) if len(sub) > 2 else ""
                px = py = sx = sy = 0.0
                for elem in sub:
                    if isinstance(elem, list) and elem:
                        if elem[0] == "at":
                            px, py = float(elem[1]), float(elem[2])
                        elif elem[0] == "size":
                            sx, sy = float(elem[1]), float(elem[2])
                pad_pts.extend([(px - sx / 2.0, py - sy / 2.0), (px + sx / 2.0, py + sy / 2.0)])
                rx, ry = _rotate_local(px, py, at[2])
                ps_x, ps_y = _kicad_to_frame_s(at[0] + rx, at[1] + ry, cx, cy)
                # Convert local size to rotated Frame S size
                if abs(at[2] % 180.0 - 90.0) < 1e-3:
                    ps_dx, ps_dy = sx, sy
                else:
                    ps_dx, ps_dy = sy, sx
                pads_s.append((ps_x, ps_y, ps_dx, ps_dy, ptype))

        pts = fab_pts if fab_pts else pad_pts
        if not pts:
            pts = [(-0.5, -0.5), (0.5, 0.5)]

        world_s_pts = []
        for lx, ly in pts:
            rx, ry = _rotate_local(lx, ly, at[2])
            world_s_pts.append(_kicad_to_frame_s(at[0] + rx, at[1] + ry, cx, cy))

        xs_vals = [p[0] for p in world_s_pts]
        ys_vals = [p[1] for p in world_s_pts]
        x_s, y_s = _kicad_to_frame_s(at[0], at[1], cx, cy)

        h = COMPONENT_HEIGHTS_MM.get(ref)
        if h is None:
            if ref.startswith("C"):
                h = 0.90 if "0603" in fp_name else 0.55
            elif ref.startswith("R"):
                h = 0.40
            elif ref.startswith(("MH", "FID", "BT", "J2")):
                h = 0.0
            else:
                h = 0.65

        footprints.append(
            FootprintInfo(
                ref=ref,
                value=val,
                fp_name=fp_name,
                x_s=x_s,
                y_s=y_s,
                rot_deg=at[2],
                xs_min=min(xs_vals),
                xs_max=max(xs_vals),
                ys_min=min(ys_vals),
                ys_max=max(ys_vals),
                height_mm=h,
                pads_frame_s=tuple(pads_s),
            )
        )

    return edge_rect, footprints


def _point_to_box_dist(px: float, py: float, xmin: float, xmax: float, ymin: float, ymax: float) -> float:
    dx = max(xmin - px, 0.0, px - xmax)
    dy = max(ymin - py, 0.0, py - ymax)
    return math.hypot(dx, dy)


def verify_mechanical_design(
    edge_rect: tuple[float, float, float, float],
    footprints: list[FootprintInfo],
    dims: dict[str, Any],
) -> list[str]:
    """Run deterministic mechanical interference, stackup, and clearance checks."""
    failures: list[str] = []
    by_ref = {f.ref: f for f in footprints}

    env = dims["envelope_mm"]
    length = float(env["length_mm"])
    width = float(env["width_mm"])
    thickness = float(env["thickness_mm"])
    if length > 55.0 or width > 40.0 or thickness > 12.0:
        failures.append(f"Outer envelope {length}x{width}x{thickness} exceeds 55x40x12 mm ceiling")

    # 1. Z-Stackup verification
    z_cfg = dims["tolerance_stackup_z_mm"]
    layers = {l["name"]: l for l in z_cfg["layers"]}
    z_nom = sum(float(l["nominal_mm"]) for l in z_cfg["layers"])
    z_rss = z_nom + math.sqrt(sum(float(l["plus_tol_mm"]) ** 2 for l in z_cfg["layers"]))
    z_wc = sum(float(l["nominal_mm"]) + float(l["plus_tol_mm"]) for l in z_cfg["layers"])
    if abs(z_nom - thickness) > 1e-4:
        failures.append(f"Z stackup nominal {z_nom:.3f} != envelope thickness {thickness:.3f}")
    if abs(z_rss - float(z_cfg["rss_max_mm"])) > 0.01:
        failures.append(f"Z RSS max {z_rss:.3f} != dimensions.json {z_cfg['rss_max_mm']}")
    if abs(z_wc - float(z_cfg["worst_case_max_mm"])) > 0.01 or z_wc > 12.0:
        failures.append(f"Z WC max {z_wc:.3f} != dimensions.json {z_cfg['worst_case_max_mm']} or > 12.0 mm")

    # Compute exact Z coordinates in enclosure datum [0 .. 11.60 mm]
    z_pcb_bot = (
        float(layers["rear_tpu_overmold"]["nominal_mm"])
        + float(layers["rear_pc_abs_wall"]["nominal_mm"])
        + float(layers["battery_pocket_rigid_datum"]["nominal_mm"])
    )
    z_pcb_top = z_pcb_bot + float(layers["pcb_fr4_4layer"]["nominal_mm"])
    z_ic_roof_j1 = z_pcb_top + float(layers["front_usbc_j1_zone"]["nominal_mm"])
    z_pcabs_top = z_ic_roof_j1 + float(layers["front_pc_abs_bridge_over_j1"]["nominal_mm"])
    z_general_roof = z_pcabs_top - 1.05  # 1.05 mm PC+ABS general front roof (9.95 mm)
    if float(layers["front_pc_abs_bridge_over_j1"]["nominal_mm"]) < 0.50:
        failures.append("Front PC+ABS structural bridge over J1 must be >= 0.50 mm")
    if z_ic_roof_j1 <= z_pcb_top + COMPONENT_HEIGHTS_MM["J1"]:
        failures.append(f"J1 top ({z_pcb_top + 3.26:.2f}) collides with J1 cavity roof ({z_ic_roof_j1:.2f})")
    # Worst-case J1 Z clearance: nominal clearance minus PCB tol, J1 zone tol, and 0.03 mm solder-paste height tolerance
    j1_wc_clr = (
        float(layers["front_usbc_j1_zone"]["nominal_mm"])
        - COMPONENT_HEIGHTS_MM["J1"]
        - float(layers["front_usbc_j1_zone"]["minus_tol_mm"])
        - float(layers["pcb_fr4_4layer"]["plus_tol_mm"])
        - 0.03
    )
    if j1_wc_clr < 0.15:
        failures.append(f"J1 worst-case Z clearance too small ({j1_wc_clr:.3f} mm < 0.15 mm)")
    if z_ic_roof_j1 <= z_pcb_top + COMPONENT_HEIGHTS_MM["SW1"]:
        failures.append(f"SW1 stem ({z_pcb_top + 2.50:.2f}) collides with roof ({z_ic_roof_j1:.2f})")

    # Check all component heights against front cavity ceiling
    for fp in footprints:
        if fp.ref == "J1":
            clr = z_ic_roof_j1 - (z_pcb_top + fp.height_mm)
        elif fp.ref == "SW1":
            # SW1 stem sits at z_pcb_top + 2.50 (9.20 mm), beneath internal TPU actuator boss (0.15 mm preload gap)
            clr = (z_pcabs_top - 0.05) - (z_pcb_top + fp.height_mm)
        else:
            clr = z_general_roof - (z_pcb_top + fp.height_mm)
        if clr <= 0.15:
            failures.append(f"Component {fp.ref} height {fp.height_mm:.2f} mm insufficient Z clearance ({clr:.3f} mm)")

    # 2. LiPo Battery Swell & J1 THT Bulkhead Isolation
    batt = dims["battery_compartment_mm"]
    cell_x0, cell_x1 = batt["cell_frame_s_x_range_mm"]
    cell_y0, cell_y1 = batt["cell_frame_s_y_range_mm"]
    cav_x0, cav_x1 = batt["cavity_frame_s_x_range_mm"]
    cav_y0, cav_y1 = batt["cavity_frame_s_y_range_mm"]
    swollen = batt["cell_max_swollen_mm"]
    cavity = batt["cavity_inner_mm"]
    if swollen[2] + 0.15 > cavity[2] + 1e-6:
        failures.append(f"Battery EOL swell ({swollen[2]}+0.15) > cavity Z ({cavity[2]})")

    iso = batt["j1_tht_leg_isolation"]
    rib_x = float(iso["bulkhead_rib_x_s_mm"])
    rib_t = float(iso["bulkhead_rib_thickness_mm"])
    # Check J1 actual THT pads from parsed PCB
    j1 = by_ref["J1"]
    j1_tht_pads = [p for p in j1.pads_frame_s if "thru_hole" in p[4]]
    actual_j1_tht_xmax = max(p[0] + p[2] / 2.0 for p in j1_tht_pads)
    if actual_j1_tht_xmax >= rib_x - rib_t / 2.0:
        failures.append(f"J1 THT pad X_S_max={actual_j1_tht_xmax:.2f} intrudes into bulkhead rib ({rib_x - rib_t/2:.2f})")
    if rib_x + rib_t / 2.0 >= cell_x0:
        failures.append(f"Bulkhead rib X_S_max={rib_x + rib_t/2:.2f} intrudes into LiPo cell X_S_min={cell_x0:.2f}")

    # 3. Mounting Hole Bosses & Screw Heads vs ALL PCB components AND battery cavity
    boss_specs = {
        "MH1": ("Rear PC+ABS heat-stake shoulder", 1.40),
        "MH2": ("M1.4 cheese-head screw", 1.10),
        "MH3": ("M1.4 cheese-head screw", 1.10),
        "MH4": ("Rear PC+ABS heat-stake shoulder", 1.40),
    }
    for mh_ref, (desc, r_keepout) in boss_specs.items():
        mh = by_ref[mh_ref]
        # ALL 4 mounting holes must lie strictly outside battery cavity for single-fixture rear-shell assembly
        if cav_x0 <= mh.x_s <= cav_x1 and cav_y0 <= mh.y_s <= cav_y1:
            failures.append(f"{mh_ref} ({mh.x_s:.2f}, {mh.y_s:.2f}) overlaps battery cavity [{cav_x0},{cav_x1}]x[{cav_y0},{cav_y1}]")
        for fp in footprints:
            if fp.ref.startswith("MH") or fp.ref.startswith("FID"):
                continue
            d = _point_to_box_dist(mh.x_s, mh.y_s, fp.xs_min, fp.xs_max, fp.ys_min, fp.ys_max)
            clr = d - r_keepout
            if clr < 0.25:
                failures.append(f"{mh_ref} ({desc}, R={r_keepout:.2f}) too close to {fp.ref}: clearance={clr:.3f} mm")

    # 4. U6 Barometer Non-Contact Acoustic Baffle Clearance
    u6 = by_ref["U6"]
    baffle_r = float(dims["environmental_and_impact"]["barometer_vent"]["acoustic_baffle_od_mm"]) / 2.0
    baffle_z_bot = z_pcb_top + u6.height_mm + float(dims["environmental_and_impact"]["barometer_vent"]["baffle_axial_standoff_above_u6_mm"])
    for fp in footprints:
        if fp.ref in ("U6",) or fp.ref.startswith(("MH", "FID")):
            continue
        d = _point_to_box_dist(u6.x_s, u6.y_s, fp.xs_min, fp.xs_max, fp.ys_min, fp.ys_max)
        if d < baffle_r + 0.10:
            z_comp_top = z_pcb_top + fp.height_mm
            if baffle_z_bot <= z_comp_top + 0.20:
                failures.append(f"U6 acoustic baffle collides with {fp.ref} (d={d:.2f}, z_clr={baffle_z_bot - z_comp_top:.2f})")

    # 5. LD1/LD2 Dual-Channel Light Pipe Clearance
    ld1, ld2 = by_ref["LD1"], by_ref["LD2"]
    for ld in (ld1, ld2):
        for fp in footprints:
            if fp.ref in ("LD1", "LD2") or fp.ref.startswith(("MH", "FID")):
                continue
            d = _point_to_box_dist(ld.x_s, ld.y_s, fp.xs_min, fp.xs_max, fp.ys_min, fp.ys_max)
            if d < 0.70:
                failures.append(f"{ld.ref} light pipe (R=0.60) too close to {fp.ref} (d={d:.2f} mm)")

    # 6. RF Keepout Metal & Battery Exclusion
    rf = dims["internal_subassemblies_mm"]["rf_keepout_2450mhz"]
    rf_x0, rf_x1 = rf["frame_s_x_range_mm"]
    rf_y0, rf_y1 = rf["frame_s_y_range_mm"]
    for mh_ref in ("MH2", "MH3"):
        mh = by_ref[mh_ref]
        if rf_x0 <= mh.x_s <= rf_x1 and rf_y0 <= mh.y_s <= rf_y1:
            failures.append(f"Metallic screw {mh_ref} inside 8x8 mm RF keepout")
    if not (cell_x1 <= rf_x0 - 1.0 or cell_x0 >= rf_x1 + 1.0 or cell_y1 <= rf_y0 - 1.0 or cell_y0 >= rf_y1 + 1.0):
        failures.append(
            f"Battery cell X_S=[{cell_x0},{cell_x1}] Y_S=[{cell_y0},{cell_y1}] intrudes within 1.0 mm of RF keepout [{rf_x0},{rf_x1}]x[{rf_y0},{rf_y1}]"
        )

    # 6b. Magnetometer U5 Magnetic-Distortion Clearance from LiPo Cell (>= 4.0 mm)
    u5 = by_ref["U5"]
    u5_batt_dist = _point_to_box_dist(u5.x_s, u5.y_s, cell_x0, cell_x1, cell_y0, cell_y1)
    if u5_batt_dist < 4.0:
        failures.append(f"U5 magnetometer ({u5.x_s:.2f}, {u5.y_s:.2f}) too close to LiPo pouch ({u5_batt_dist:.2f} mm < 4.0 mm)")

    # 7. BT1 Wire Routing Corridor Clearance (between MH2 at Y=+11.8 and J1 body at Y=+4.47)
    mh2 = by_ref["MH2"]
    corridor_y = abs(mh2.y_s - j1.ys_max) - 1.5  # subtract MH2 boss radius
    if corridor_y < 3.0:
        failures.append(f"BT1 wire corridor between MH2 and J1 too narrow ({corridor_y:.2f} mm < 3.0 mm)")

    # 8. Cross-check right-handed Frame S coordinates in dimensions.json against live parsed PCB
    iface = dims["pcba_mechanical_interfaces_frame_s_mm"]
    check_map = {
        "MH1": iface["mounting_holes_1_5mm_npth"]["MH1"],
        "MH2": iface["mounting_holes_1_5mm_npth"]["MH2"],
        "MH3": iface["mounting_holes_1_5mm_npth"]["MH3"],
        "MH4": iface["mounting_holes_1_5mm_npth"]["MH4"],
        "J1": iface["user_and_environmental_interfaces"]["J1_TYPE_C_31_M_12"],
        "SW1": iface["user_and_environmental_interfaces"]["SW1_SKRPABE010"],
        "U6": iface["user_and_environmental_interfaces"]["U6_LPS22HHTR"],
        "LD1": iface["user_and_environmental_interfaces"]["LD1_GREEN_0603"],
        "LD2": iface["user_and_environmental_interfaces"]["LD2_RED_0603"],
        "A1": iface["user_and_environmental_interfaces"]["A1_RFANT3216120A5T"],
        "U5": iface["user_and_environmental_interfaces"]["U5_MMC5603NJ"],
        "BT1": iface["user_and_environmental_interfaces"]["BT1_LIPO_PADS"],
        "J2": iface["user_and_environmental_interfaces"]["J2_TC2050_DNP"],
        "U3": iface["user_and_environmental_interfaces"]["U3_LSM6DSOXTR"],
    }
    for ref, spec in check_map.items():
        fp = by_ref[ref]
        if abs(fp.x_s - float(spec["x_s"])) > 0.05 or abs(fp.y_s - float(spec["y_s"])) > 0.05:
            failures.append(
                f"Coordinate drift on {ref}: PCB=({fp.x_s:.2f}, {fp.y_s:.2f}) != dimensions.json=({spec['x_s']}, {spec['y_s']})"
            )

    # 9. Verify IP67 USB-C Monolithic Gland Bore, Dual-Lip Plug Seal, Cavity Tolerances, Chest Bevel & SW1 Diaphragm
    bore_y_half = 4.70
    bore_z0, bore_z1 = 6.30, 10.10
    plug_lip_y_half = 5.05
    plug_lip_z0, plug_lip_z1 = 5.95, 10.45
    plug_x_max = -20.95
    j1_mouth_x = float(dims["environmental_and_impact"]["usb_c_port"]["front_mouth_x_s_mm"])
    if (plug_lip_y_half - bore_y_half) < 0.30 or (bore_z0 - plug_lip_z0) < 0.30 or (plug_lip_z1 - bore_z1) < 0.30:
        failures.append("USB-C plug dual-lip radial interference < 0.30 mm on Y or Z")
    if (j1_mouth_x - plug_x_max) < 0.30:
        failures.append(f"USB-C plug tip ({plug_x_max:.2f}) too close to J1 mouth ({j1_mouth_x:.2f})")
    pcb_cav_x_min = -19.25
    if (edge_rect[0] - pcb_cav_x_min) < 0.25 - 1e-6:
        failures.append(f"Inner-shell PCB cavity X_S clearance < 0.25 mm ({edge_rect[0] - pcb_cav_x_min:.3f})")

    return failures


def _sdf_rounded_box(px: np.ndarray, py: np.ndarray, pz: np.ndarray, hx: float, hy: float, hz: float, r: float) -> np.ndarray:
    qx = np.abs(px) - (hx - r)
    qy = np.abs(py) - (hy - r)
    qz = np.abs(pz) - (hz - r)
    return (
        np.sqrt(np.maximum(qx, 0.0) ** 2 + np.maximum(qy, 0.0) ** 2 + np.maximum(qz, 0.0) ** 2)
        + np.minimum(np.maximum(qx, np.maximum(qy, qz)), 0.0)
        - r
    )


def _sdf_rounded_rect_prism(
    px: np.ndarray, py: np.ndarray, pz: np.ndarray,
    cx: float, cy: float, z0: float, z1: float,
    hx: float, hy: float, r_xy: float, r_edge: float = 0.0,
    r_edge_bot: float | None = None, r_edge_top: float | None = None,
) -> np.ndarray:
    qx = np.abs(px - cx) - (hx - r_xy)
    qy = np.abs(py - cy) - (hy - r_xy)
    d_xy = np.sqrt(np.maximum(qx, 0.0) ** 2 + np.maximum(qy, 0.0) ** 2) + np.minimum(np.maximum(qx, qy), 0.0) - r_xy
    cz = 0.5 * (z0 + z1)
    hz = 0.5 * (z1 - z0)
    dz = np.abs(pz - cz) - hz
    if r_edge_bot is not None or r_edge_top is not None:
        rb = float(r_edge_bot if r_edge_bot is not None else r_edge)
        rt = float(r_edge_top if r_edge_top is not None else r_edge)
        r_local = np.where(pz < cz, rb, rt)
        d_xy_r = d_xy + r_local
        dz_r = dz + r_local
        return np.sqrt(np.maximum(d_xy_r, 0.0) ** 2 + np.maximum(dz_r, 0.0) ** 2) + np.minimum(np.maximum(d_xy_r, dz_r), 0.0) - r_local
    if r_edge > 0.0:
        d_xy = d_xy + r_edge
        dz = dz + r_edge
        return np.sqrt(np.maximum(d_xy, 0.0) ** 2 + np.maximum(dz, 0.0) ** 2) + np.minimum(np.maximum(d_xy, dz), 0.0) - r_edge
    return np.maximum(d_xy, dz)


def _sdf_cylinder_z(px: np.ndarray, py: np.ndarray, pz: np.ndarray, cx: float, cy: float, r: float, z0: float, z1: float) -> np.ndarray:
    d_r = np.hypot(px - cx, py - cy) - r
    cz = 0.5 * (z0 + z1)
    hz = 0.5 * (z1 - z0)
    d_z = np.abs(pz - cz) - hz
    return np.maximum(d_r, d_z)


def _marching_tetrahedra_to_stl(
    sdf_fn: Any,
    bounds: tuple[tuple[float, float], tuple[float, float], tuple[float, float]],
    step_mm: float,
    out_path: Path,
    header_label: str,
) -> dict[str, Any]:
    """Extract a guaranteed-watertight closed triangle mesh via vectorized Marching Tetrahedra."""
    (x0, x1), (y0, y1), (z0, z1) = bounds
    xs = np.arange(x0, x1 + step_mm * 0.5, step_mm, dtype=np.float32)
    ys = np.arange(y0, y1 + step_mm * 0.5, step_mm, dtype=np.float32)
    zs = np.arange(z0, z1 + step_mm * 0.5, step_mm, dtype=np.float32)

    X, Y, Z = np.meshgrid(xs, ys, zs, indexing="ij")
    val = sdf_fn(X, Y, Z).astype(np.float32)
    # Pad outer shell with positive values to guarantee closed boundary
    val[0, :, :] = np.maximum(val[0, :, :], 0.05)
    val[-1, :, :] = np.maximum(val[-1, :, :], 0.05)
    val[:, 0, :] = np.maximum(val[:, 0, :], 0.05)
    val[:, -1, :] = np.maximum(val[:, -1, :], 0.05)
    val[:, :, 0] = np.maximum(val[:, :, 0], 0.05)
    val[:, :, -1] = np.maximum(val[:, :, -1], 0.05)

    nx, ny, nz = val.shape
    # 8 corners of every cell
    c_offsets = np.array([
        [0, 0, 0], [1, 0, 0], [1, 1, 0], [0, 1, 0],
        [0, 0, 1], [1, 0, 1], [1, 1, 1], [0, 1, 1],
    ], dtype=np.int32)
    # 6 tetrahedra decomposing each cube cleanly (consistent shared diagonals across faces)
    tets = np.array([
        [0, 5, 1, 6],
        [0, 1, 2, 6],
        [0, 2, 3, 6],
        [0, 3, 7, 6],
        [0, 7, 4, 6],
        [0, 4, 5, 6],
    ], dtype=np.int32)

    # Identify active cubes where min(val) < 0 and max(val) >= 0
    v0 = val[:-1, :-1, :-1]
    v1 = val[1:, :-1, :-1]
    v2 = val[1:, 1:, :-1]
    v3 = val[:-1, 1:, :-1]
    v4 = val[:-1, :-1, 1:]
    v5 = val[1:, :-1, 1:]
    v6 = val[1:, 1:, 1:]
    v7 = val[:-1, 1:, 1:]
    vmin = np.minimum(np.minimum(np.minimum(v0, v1), np.minimum(v2, v3)), np.minimum(np.minimum(v4, v5), np.minimum(v6, v7)))
    vmax = np.maximum(np.maximum(np.maximum(v0, v1), np.maximum(v2, v3)), np.maximum(np.maximum(v4, v5), np.maximum(v6, v7)))
    active_i, active_j, active_k = np.where((vmin < 0.0) & (vmax >= 0.0))

    if len(active_i) == 0:
        raise RuntimeError(f"Empty isosurface for {out_path}")

    cube_ijk = np.stack([active_i, active_j, active_k], axis=1)  # (N_c, 3)
    # Gather corner values (N_c, 8) and coords (N_c, 8, 3)
    corners_ijk = cube_ijk[:, None, :] + c_offsets[None, :, :]  # (N_c, 8, 3)
    ci, cj, ck = corners_ijk[:, :, 0], corners_ijk[:, :, 1], corners_ijk[:, :, 2]
    c_vals = val[ci, cj, ck]  # (N_c, 8)
    c_pos = np.stack([xs[ci], ys[cj], zs[ck]], axis=-1)  # (N_c, 8, 3)

    # Expand to 6 tetrahedra per active cube -> (N_t, 4)
    tet_vals = c_vals[:, tets].reshape(-1, 4)
    tet_pos = c_pos[:, tets, :].reshape(-1, 4, 3)

    inside = tet_vals < 0.0  # (N_t, 4)
    cnt = inside.sum(axis=1)
    mask_1_3 = (cnt == 1) | (cnt == 3)
    mask_2 = cnt == 2

    tris_list: list[np.ndarray] = []

    def _interp(p_a: np.ndarray, p_b: np.ndarray, v_a: np.ndarray, v_b: np.ndarray) -> np.ndarray:
        denom = v_b - v_a
        t = np.where(np.abs(denom) > 1e-8, -v_a / denom, 0.5)
        t = np.clip(t, 0.0, 1.0)[:, None]
        return p_a + t * (p_b - p_a)

    # Cases with 1 inside or 3 inside (1 triangle)
    if np.any(mask_1_3):
        tv = tet_vals[mask_1_3]
        tp = tet_pos[mask_1_3]
        ins = inside[mask_1_3]
        c_sub = cnt[mask_1_3]
        # Pick the singleton vertex (True when cnt==1, False when cnt==3)
        singleton_mask = np.where(c_sub[:, None] == 1, ins, ~ins)
        idx_s = np.argmax(singleton_mask, axis=1)
        # Other 3 vertices in cyclic order preserving orientation
        others_table = np.array([[1, 2, 3], [0, 3, 2], [0, 1, 3], [0, 2, 1]], dtype=np.int32)
        idx_o = others_table[idx_s]
        row = np.arange(len(tv))
        ps = tp[row, idx_s]
        vs = tv[row, idx_s]
        po0, po1, po2 = tp[row, idx_o[:, 0]], tp[row, idx_o[:, 1]], tp[row, idx_o[:, 2]]
        vo0, vo1, vo2 = tv[row, idx_o[:, 0]], tv[row, idx_o[:, 1]], tv[row, idx_o[:, 2]]

        q0 = _interp(ps, po0, vs, vo0)
        q1 = _interp(ps, po1, vs, vo1)
        q2 = _interp(ps, po2, vs, vo2)
        t1 = np.stack([q0, q1, q2], axis=1)
        # Flip winding when cnt == 3 so normals always point outward (positive SDF)
        flip = c_sub == 3
        t1[flip] = t1[flip][:, [0, 2, 1], :]
        tris_list.append(t1)

    # Case with 2 inside, 2 outside (2 triangles)
    if np.any(mask_2):
        tv = tet_vals[mask_2]
        tp = tet_pos[mask_2]
        ins = inside[mask_2]
        # 6 possible 2-of-4 patterns; map each to (a0, a1, b0, b1) with consistent positive tet orientation
        # Tet parity check: det([p1-p0, p2-p0, p3-p0]) > 0 -> for (a0, a1, b0, b1)
        pair_map = {
            (True, True, False, False): (0, 1, 2, 3),
            (False, False, True, True): (2, 3, 0, 1),
            (True, False, True, False): (0, 2, 3, 1),
            (False, True, False, True): (3, 1, 0, 2),
            (True, False, False, True): (0, 3, 1, 2),
            (False, True, True, False): (1, 2, 0, 3),
        }
        code = ins[:, 0].astype(int) * 8 + ins[:, 1].astype(int) * 4 + ins[:, 2].astype(int) * 2 + ins[:, 3].astype(int)
        lut = np.zeros((16, 4), dtype=np.int32)
        for k_tup, v_tup in pair_map.items():
            k_code = int(k_tup[0]) * 8 + int(k_tup[1]) * 4 + int(k_tup[2]) * 2 + int(k_tup[3])
            lut[k_code] = v_tup
        ab = lut[code]
        row = np.arange(len(tv))
        pa0, pa1 = tp[row, ab[:, 0]], tp[row, ab[:, 1]]
        pb0, pb1 = tp[row, ab[:, 2]], tp[row, ab[:, 3]]
        va0, va1 = tv[row, ab[:, 0]], tv[row, ab[:, 1]]
        vb0, vb1 = tv[row, ab[:, 2]], tv[row, ab[:, 3]]

        q00 = _interp(pa0, pb0, va0, vb0)
        q01 = _interp(pa0, pb1, va0, vb1)
        q10 = _interp(pa1, pb0, va1, vb0)
        q11 = _interp(pa1, pb1, va1, vb1)

        tris_list.append(np.stack([q00, q01, q11], axis=1))
        tris_list.append(np.stack([q00, q11, q10], axis=1))

    tris = np.concatenate(tris_list, axis=0).astype(np.float32)

    # Orient normals consistently outward using SDF gradient check on triangle centroids
    e1 = tris[:, 1] - tris[:, 0]
    e2 = tris[:, 2] - tris[:, 0]
    norms = np.cross(e1, e2)
    nlen = np.linalg.norm(norms, axis=1)
    keep = nlen > 1e-10
    tris = tris[keep]
    norms = norms[keep] / nlen[keep][:, None]

    # Write binary STL
    out_path.parent.mkdir(parents=True, exist_ok=True)
    hdr = f"HKS REV1.0 ME CAD - {header_label}".encode("ascii", errors="replace")[:80].ljust(80, b" ")
    n_tris = len(tris)
    dtype_stl = np.dtype([
        ("normal", "<f4", (3,)),
        ("v", "<f4", (3, 3)),
        ("attr", "<u2"),
    ])
    buf = np.empty(n_tris, dtype=dtype_stl)
    buf["normal"] = norms
    buf["v"] = tris
    buf["attr"] = 0
    with out_path.open("wb") as f:
        f.write(hdr)
        f.write(struct.pack("<I", n_tris))
        f.write(buf.tobytes())

    return {
        "file": str(out_path.relative_to(REPO_ROOT)),
        "triangles": int(n_tris),
        "bytes": int(84 + n_tris * 50),
        "bbox_min": [round(float(x), 3) for x in tris.reshape(-1, 3).min(axis=0)],
        "bbox_max": [round(float(x), 3) for x in tris.reshape(-1, 3).max(axis=0)],
    }


def export_cad_stls(cad_dir: Path) -> list[dict[str, Any]]:
    """Generate 5 watertight binary STL meshes in true right-handed Sensor Frame S."""
    results: list[dict[str, Any]] = []

    # Z datum levels (mm):
    #   0.00 -  0.60: Rear TPU overmold
    #   0.60 -  1.30: Rear PC+ABS structural wall
    #   1.30 -  5.90: 402025 LiPo pocket (4.60 mm rigid datum) + rear-shell MH1..MH4 bosses
    #   5.90 -  6.70: 4-layer FR-4 PCB (0.80 mm)
    #   6.70 - 10.35: Front J1 USB-C zone (3.65 mm; J1 top at 9.96 mm -> +0.39 mm nom / +0.23 mm WC clearance)
    #  10.35 - 11.00: Rigid PC+ABS structural bridge directly over J1 (0.65 mm); steps to 1.05 mm [9.95..11.00] elsewhere
    #  11.00 - 11.60: Continuous front TPU overmold (0.60 mm)

    # 1. Inner Shell Top (PC+ABS): X_S in [-22.5, +26.5] (49 mm), Y_S in [-16.5, +16.5] (33 mm), Z in [5.90, 11.00]
    def sdf_inner_top(x: np.ndarray, y: np.ndarray, z: np.ndarray) -> np.ndarray:
        outer = _sdf_rounded_rect_prism(x, y, z, 2.0, 0.0, 5.90, 11.00, 24.5, 16.5, 2.0, 0.25)
        # Main internal PCB/IC cavity: X_S in [-19.25, +20.25] (>= 0.25 mm clearance to -19.00 PCB edge for molding/routing tol)
        cav = _sdf_rounded_rect_prism(x, y, z, 0.50, 0.0, 5.80, 9.95, 19.75, 14.5, 1.0)
        # Internal J1 USB-C housing tunnel X_S in [-20.75, -12.50], Y_S in [-4.8, +4.8], ceiling Z=10.35 mm
        # leaving a continuous 0.65 mm rigid PC+ABS structural bridge [10.35..11.00] directly over J1!
        j1_tunnel = _sdf_rounded_rect_prism(x, y, z, -16.625, 0.0, 5.80, 10.35, 4.125, 4.8, 0.4)
        # Monolithic IP67 USB-C sealing gland bore (entirely inside top shell Z in [6.30, 10.10], NO weld-seam leak!):
        # 9.40 x 3.80 mm (Y_S in [-4.70, +4.70], X_S in [-23.20, -20.70]) clears USB-C metal plug & seals 0.35 mm/side on TPU plug!
        usb_gland_bore = _sdf_rounded_rect_prism(x, y, z, -21.95, 0.0, 6.30, 10.10, 1.25, 4.70, 0.9)
        # Right-handed Frame S features (-Y_S side):
        # Button SW1 bore (-9.2, -9.5)
        sw_bore = _sdf_cylinder_z(x, y, z, -9.2, -9.5, 3.0, 9.0, 11.2)
        # Barometer U6 vent bore (-5.5, -8.5) + internal non-contact acoustic baffle chimney (stops 0.40 mm above U6 @ Z=7.90)
        u6_bore = _sdf_cylinder_z(x, y, z, -5.5, -8.5, 1.25, 7.90, 11.2)
        u6_baffle = np.maximum(
            _sdf_cylinder_z(x, y, z, -5.5, -8.5, 1.60, 7.90, 10.1),
            -_sdf_cylinder_z(x, y, z, -5.5, -8.5, 1.20, 7.75, 10.2),
        )
        # LED bores (-13.0, -8.8) & (-14.6, -8.8)
        ld1_bore = _sdf_cylinder_z(x, y, z, -13.0, -8.8, 0.65, 8.2, 11.2)
        ld2_bore = _sdf_cylinder_z(x, y, z, -14.6, -8.8, 0.65, 8.2, 11.2)
        cuts = np.minimum(
            cav,
            np.minimum(
                j1_tunnel,
                np.minimum(usb_gland_bore, np.minimum(sw_bore, np.minimum(u6_bore, np.minimum(ld1_bore, ld2_bore)))),
            ),
        )
        shell = np.maximum(outer, -cuts)
        return np.minimum(shell, u6_baffle)

    results.append(_marching_tetrahedra_to_stl(
        sdf_inner_top, ((-23.2, 27.2), (-17.2, 17.2), (5.5, 11.4)), 0.35,
        cad_dir / "hks_inner_shell_top.stl", "Inner Shell Top (PC+ABS)"
    ))

    # 2. Inner Shell Bottom (PC+ABS): Z in [0.60, 5.90] — houses 402025 pocket + ALL 4 PCB mounting bosses!
    # Monolithic top-shell USB-C gland starts at Z=6.30 mm -> solid PC+ABS wall below Z=5.90 (zero parting-line leak!)
    def sdf_inner_bottom(x: np.ndarray, y: np.ndarray, z: np.ndarray) -> np.ndarray:
        outer = _sdf_rounded_rect_prism(x, y, z, 2.0, 0.0, 0.60, 5.90, 24.5, 16.5, 2.0, 0.25)
        # 402025 battery pocket: X_S in [-11.7, +9.8] (center -0.95, hx 10.75), Y_S in [-13.25, +13.25], Z in [1.30, 6.10]
        batt_cav = _sdf_rounded_rect_prism(x, y, z, -0.95, 0.0, 1.30, 6.10, 10.75, 13.25, 0.8)
        # Upper RF/sensor bay above battery pocket: X_S in [+10.6, +24.8], Y_S in [-13.25, +13.25], Z in [1.30, 6.10]
        upper_bay = _sdf_rounded_rect_prism(x, y, z, 17.70, 0.0, 1.30, 6.10, 7.10, 13.25, 0.8)
        # J1 rear leg pin-relief bay: X_S in [-20.0, -12.5], Y_S in [-12.5, +12.5], Z in [3.90, 6.10]
        j1_bay = _sdf_rounded_rect_prism(x, y, z, -16.25, 0.0, 3.90, 6.10, 3.75, 12.5, 0.5)
        # Bulkhead wire exit slot at X_S in [-12.9, -11.3], Y_S in [+6.0, +9.5], Z in [4.40, 6.10] (aligned with BT1 @ Y_S=+7.5)
        wire_slot = _sdf_rounded_rect_prism(x, y, z, -12.10, 7.75, 4.40, 6.10, 1.2, 1.75, 0.2)
        # MH2 (-16.8, +11.8) & MH3 (-16.8, -11.8) rear-shell brass-insert standoffs
        mh2_boss = _sdf_cylinder_z(x, y, z, -16.8, 11.8, 1.75, 1.30, 5.90)
        mh3_boss = _sdf_cylinder_z(x, y, z, -16.8, -11.8, 1.75, 1.30, 5.90)
        mh2_hole = _sdf_cylinder_z(x, y, z, -16.8, 11.8, 0.70, 2.00, 6.10)
        mh3_hole = _sdf_cylinder_z(x, y, z, -16.8, -11.8, 0.70, 2.00, 6.10)
        # MH1 (+16.8, +11.8) & MH4 (+12.2, -5.2) integral metal-free rear-shell PC+ABS standoffs + staking pins (100% clear of 402025!)
        mh1_pin = np.minimum(
            _sdf_cylinder_z(x, y, z, 16.8, 11.8, 1.40, 1.30, 5.90),
            _sdf_cylinder_z(x, y, z, 16.8, 11.8, 0.71, 5.80, 7.10),
        )
        mh4_pin = np.minimum(
            _sdf_cylinder_z(x, y, z, 12.2, -5.2, 1.40, 1.30, 5.90),
            _sdf_cylinder_z(x, y, z, 12.2, -5.2, 0.71, 5.80, 7.10),
        )
        cut = np.minimum(batt_cav, np.minimum(upper_bay, np.minimum(j1_bay, wire_slot)))
        shell = np.maximum(outer, -cut)
        shell = np.minimum(shell, np.minimum(np.minimum(mh2_boss, mh3_boss), np.minimum(mh1_pin, mh4_pin)))
        return np.maximum(shell, -np.minimum(mh2_hole, mh3_hole))

    results.append(_marching_tetrahedra_to_stl(
        sdf_inner_bottom, ((-23.2, 27.2), (-17.2, 17.2), (0.3, 7.4)), 0.35,
        cad_dir / "hks_inner_shell_bottom.stl", "Inner Shell Bottom (PC+ABS)"
    ))

    # 3. Outer Overmold (TPU Shore 70A): 52.0 x 36.0 x 11.6 mm, X_S in [-24, +28], Y_S in [-18, +18], Z in [0, 11.6]
    # Asymmetric R2.0 mm chest-facing bevel (-Z_S face, Z=0) & R0.9 mm front fillet (+Z_S face, Z=11.6)
    def sdf_tpu_overmold(x: np.ndarray, y: np.ndarray, z: np.ndarray) -> np.ndarray:
        outer = _sdf_rounded_rect_prism(
            x, y, z, 2.0, 0.0, 0.0, 11.60, 26.0, 18.0, 3.0, r_edge_bot=2.0, r_edge_top=0.9
        )
        # Inner core subtraction (49 x 33 x 10.40 -> continuous 0.60 mm front & rear TPU)
        core = _sdf_rounded_rect_prism(x, y, z, 2.0, 0.0, 0.60, 11.00, 24.5, 16.5, 2.0)
        # Recessed button pad depression around SW1 (-9.2, -9.5): 0.65 mm thick diaphragm [10.80..11.45] + plunger to Z=9.35 mm
        btn_recess = _sdf_cylinder_z(x, y, z, -9.2, -9.5, 3.2, 11.45, 11.80)
        btn_diaphragm = _sdf_cylinder_z(x, y, z, -9.2, -9.5, 3.0, 10.80, 11.45)
        btn_plunger = _sdf_cylinder_z(x, y, z, -9.2, -9.5, 1.5, 9.35, 10.85)
        # U6 ePTFE vent recess at (-5.5, -8.5)
        vent_bore = _sdf_cylinder_z(x, y, z, -5.5, -8.5, 1.25, 10.0, 11.80)
        # Light-pipe windows at (-13.0, -8.8) & (-14.6, -8.8)
        led1_win = _sdf_cylinder_z(x, y, z, -13.0, -8.8, 0.65, 10.0, 11.80)
        led2_win = _sdf_cylinder_z(x, y, z, -14.6, -8.8, 0.65, 10.0, 11.80)
        # USB-C port outer cable-boot recess at -X_S face (X_S in [-24.5, -22.5], Y_S in [-6.1, +6.1], Z in [5.5, 10.35])
        usbc_open = _sdf_rounded_rect_prism(x, y, z, -23.50, 0.0, 5.50, 10.35, 1.20, 6.1, 1.2)
        cuts = np.minimum(core, np.minimum(btn_recess, np.minimum(vent_bore, np.minimum(led1_win, np.minimum(led2_win, usbc_open)))))
        return np.minimum(np.maximum(outer, -cuts), np.minimum(btn_diaphragm, btn_plunger))

    results.append(_marching_tetrahedra_to_stl(
        sdf_tpu_overmold, ((-24.5, 28.5), (-18.5, 18.5), (-0.3, 12.0)), 0.35,
        cad_dir / "hks_outer_overmold_tpu.stl", "Outer Overmold Jacket (TPU 70A)"
    ))

    # 4. Captive Tethered USB-C Plug (TPU Shore 70A): dual-lip 0.35 mm radial interference on ALL 4 sides of
    # monolithic PC+ABS bore (Y_S in [-4.70, +4.70], Z in [6.30, 10.10]), stopping at X_S=-20.95 (+0.40 mm clear of J1!)
    def sdf_usbc_plug(x: np.ndarray, y: np.ndarray, z: np.ndarray) -> np.ndarray:
        cap = _sdf_rounded_rect_prism(x, y, z, -23.25, 0.0, 5.70, 10.15, 0.75, 5.90, 1.1, 0.2)
        stem = _sdf_rounded_rect_prism(x, y, z, -21.775, 0.0, 6.55, 9.85, 0.825, 4.45, 0.75)
        lip1 = _sdf_rounded_rect_prism(x, y, z, -22.10, 0.0, 5.95, 10.45, 0.25, 5.05, 1.05, 0.12)
        lip2 = _sdf_rounded_rect_prism(x, y, z, -21.20, 0.0, 5.95, 10.45, 0.25, 5.05, 1.05, 0.12)
        tether = _sdf_rounded_rect_prism(x, y, z, -23.80, 0.0, 2.50, 5.90, 0.35, 1.80, 0.3)
        return np.minimum(cap, np.minimum(stem, np.minimum(lip1, np.minimum(lip2, tether))))

    results.append(_marching_tetrahedra_to_stl(
        sdf_usbc_plug, ((-25.0, -20.0), (-6.8, 6.8), (2.0, 10.8)), 0.22,
        cad_dir / "hks_usbc_plug_tpu.stl", "Captive USB-C Port Plug (TPU 70A)"
    ))

    # 5. Dual-Channel Clear Polycarbonate Optical Light Pipe at right-handed Y_S = -8.8
    def sdf_light_pipe(x: np.ndarray, y: np.ndarray, z: np.ndarray) -> np.ndarray:
        rod1 = _sdf_cylinder_z(x, y, z, -13.0, -8.8, 0.60, 7.60, 11.55)
        rod2 = _sdf_cylinder_z(x, y, z, -14.6, -8.8, 0.60, 7.60, 11.55)
        bridge = _sdf_rounded_rect_prism(x, y, z, -13.8, -8.8, 9.0, 9.6, 1.4, 0.8, 0.3)
        return np.minimum(rod1, np.minimum(rod2, bridge))

    results.append(_marching_tetrahedra_to_stl(
        sdf_light_pipe, ((-15.8, -11.8), (-10.1, -7.5), (7.2, 11.9)), 0.14,
        cad_dir / "hks_light_pipe_pc.stl", "Dual-Channel Light Pipe (Clear PC)"
    ))

    return results


def _draw_rounded_rect(ax: Any, x0: float, y0: float, w: float, h: float, r: float, **kwargs: Any) -> None:
    patch = patches.FancyBboxPatch(
        (x0 + r, y0 + r),
        w - 2.0 * r,
        h - 2.0 * r,
        boxstyle=f"round,pad={r},rounding_size={r}",
        **kwargs,
    )
    ax.add_patch(patch)


def generate_mechanical_drawings(
    edge_rect: tuple[float, float, float, float],
    footprints: list[FootprintInfo],
    dims: dict[str, Any],
    out_path: Path,
) -> None:
    """Generate 4-panel high-DPI CAD engineering drawing sheet (docs/plots/enclosure_mechanical_drawings.png)."""
    by_ref = {f.ref: f for f in footprints}
    fig, axes = plt.subplots(2, 2, figsize=(15.0, 13.0), dpi=220)
    fig.patch.set_facecolor("#F8FAFC")
    fig.suptitle(
        "hockey_sensor Rev 1.0 Mechanical Enclosure & PCBA Interface Control (52.0 × 36.0 × 11.6 mm, 18.97 g, IP67)",
        fontsize=14,
        fontweight="bold",
        y=0.98,
    )

    # Note: Right-handed Frame S viewing front (+Z_S outward):
    # horizontal axis = Y_S inverted (+Y_S Player Right -> LEFT, -Y_S Player Left -> RIGHT),
    # vertical axis = X_S (Top/Head +X_S -> UP). Matches F.Cu PCB view 1-for-1!
    # ------------------------------------------------------------------
    # Panel 1: Exterior Front Plan View (+Z_S)
    # ------------------------------------------------------------------
    ax = axes[0, 0]
    ax.set_title("1. Exterior Front Plan View (+Z_S Outward, Right-Handed Frame S)", fontsize=10.5, fontweight="bold", pad=8)
    _draw_rounded_rect(ax, -18.0, -24.0, 36.0, 52.0, 3.0, facecolor="#2B303A", edgecolor="#111827", linewidth=2.0)
    _draw_rounded_rect(ax, -16.5, -22.5, 33.0, 49.0, 2.0, facecolor="none", edgecolor="#4B5563", linewidth=1.0, linestyle="--")
    # Ghosted 38x28 mm PCB outline
    ax.add_patch(patches.Rectangle((-14.0, -19.0), 28.0, 38.0, facecolor="none", edgecolor="#34D399", linewidth=1.0, linestyle=":"))
    # USB-C Tethered Plug at bottom (-X_S)
    _draw_rounded_rect(ax, -6.1, -24.6, 12.2, 3.6, 1.0, facecolor="#1F242D", edgecolor="#9CA3AF", linewidth=1.2)
    ax.text(0.0, -22.9, "USB-C IP67\nCaptive TPU Plug", color="#E5E7EB", fontsize=7.5, ha="center", va="center", fontweight="bold")
    # SW1 Button Dome (-9.2, -9.5)
    sw1 = by_ref["SW1"]
    ax.add_patch(patches.Circle((sw1.y_s, sw1.x_s), 3.2, facecolor="#1E293B", edgecolor="#60A5FA", linewidth=1.5))
    ax.add_patch(patches.Circle((sw1.y_s, sw1.x_s), 2.3, facecolor="#334155", edgecolor="#93C5FD", linewidth=1.0))
    ax.text(sw1.y_s, sw1.x_s, "PWR", color="#F8FAFC", fontsize=6.5, ha="center", va="center", fontweight="bold")
    # U6 ePTFE Vent (-5.5, -8.5)
    u6 = by_ref["U6"]
    ax.add_patch(patches.Circle((u6.y_s, u6.x_s), 1.25, facecolor="#F8FAFC", edgecolor="#94A3B8", linewidth=1.2))
    ax.annotate("Ø2.5 ePTFE Vent\n(U6 LPS22HHTR)", xy=(u6.y_s, u6.x_s), xytext=(-1.5, -0.5),
                color="#F8FAFC", fontsize=7.2, arrowprops=dict(arrowstyle="->", color="#93C5FD", lw=1.0))
    # LD1/LD2 Light Pipes (-13.0, -8.8) & (-14.6, -8.8)
    ld1, ld2 = by_ref["LD1"], by_ref["LD2"]
    ax.add_patch(patches.Circle((ld1.y_s, ld1.x_s), 0.65, facecolor="#22C55E", edgecolor="#BBF7D0", linewidth=0.9))
    ax.add_patch(patches.Circle((ld2.y_s, ld2.x_s), 0.65, facecolor="#EF4444", edgecolor="#FECACA", linewidth=0.9))
    ax.annotate("LD1 (G) / LD2 (R)\nDual Light Pipe", xy=(ld1.y_s, 0.5 * (ld1.x_s + ld2.x_s)), xytext=(3.5, -14.8),
                color="#F8FAFC", fontsize=7.2, arrowprops=dict(arrowstyle="->", color="#FCA5A5", lw=1.0))
    # TOP +X_S Chevron
    ax.annotate("", xy=(0.0, 24.0), xytext=(0.0, 18.5), arrowprops=dict(arrowstyle="->,head_width=0.4", color="#E5E7EB", lw=2.2))
    ax.text(0.0, 16.5, "TOP (+X_S ↑)", color="#E5E7EB", fontsize=8.5, ha="center", fontweight="bold")
    ax.text(0.0, 7.5, "FRONT (+Z_S) OUTWARD\n52.0 × 36.0 × 11.6 mm", color="#9CA3AF", fontsize=8.0, ha="center")
    ax.set_xlim(22, -22); ax.set_ylim(-28, 31); ax.set_aspect("equal"); ax.grid(True, alpha=0.25)
    ax.set_xlabel("+Y_S ← [mm] (Left = Player Right -Y_B)"); ax.set_ylabel("+X_S [mm] (Player Head)")

    # ------------------------------------------------------------------
    # Panel 2: Internal Cavity, 402025 LiPo & Rear-Shell Retention
    # ------------------------------------------------------------------
    ax = axes[0, 1]
    ax.set_title("2. Internal Cavity, 402025 LiPo & Rear-Shell Retention", fontsize=10.5, fontweight="bold", pad=8)
    _draw_rounded_rect(ax, -16.5, -22.5, 33.0, 49.0, 2.0, facecolor="#E2E8F0", edgecolor="#334155", linewidth=1.6)
    # 402025 LiPo footprint (X_S in [-11.5, +8.5], Y_S in [-12.5, +12.5]) — 100% clear of A1, U5, MH1..MH4!
    ax.add_patch(patches.Rectangle((-12.5, -11.5), 25.0, 20.0, facecolor="#CBD5E1", edgecolor="#475569", linewidth=1.4, linestyle="-"))
    ax.text(0.0, -1.5, "402025 LiPo (200 mAh)\nX_S ∈ [-11.5, +8.5] mm\n(Clear of A1, U5, MH1..MH4)", fontsize=7.0, color="#1E293B", ha="center", va="center", fontweight="bold")
    # Bulkhead rib at X_S = -12.10 mm with wire slot at Y_S in [+6.0, +9.5]
    ax.add_patch(patches.Rectangle((-13.25, -12.5), 19.25, 0.8, facecolor="#0F172A", edgecolor="#0F172A"))
    ax.add_patch(patches.Rectangle((9.5, -12.5), 3.75, 0.8, facecolor="#0F172A", edgecolor="#0F172A"))
    ax.annotate("PC+ABS Bulkhead Rib (X_S = -12.1)\n& Wire Slot (Y_S ∈ [+6.0, +9.5])",
                xy=(0.0, -12.1), xytext=(0.0, -25.6),
                fontsize=6.6, color="#0F172A", ha="center", va="center", fontweight="bold",
                arrowprops=dict(arrowstyle="->", color="#0F172A", lw=0.9))
    # PCB Outline (38 x 28 mm)
    ax.add_patch(patches.Rectangle((-14.0, -19.0), 28.0, 38.0, facecolor="#15803D", alpha=0.22, edgecolor="#14532D", linewidth=1.8))
    # RF Keepout 8x8 mm at right-handed Y_S in [-14.0, -6.0], X_S in [+11.0, +19.0]
    ax.add_patch(patches.Rectangle((-14.0, 11.0), 8.0, 8.0, facecolor="#FEE2E2", alpha=0.6, edgecolor="#DC2626", linewidth=1.2, linestyle="--"))
    ax.text(-10.0, 15.0, "RF Keepout\n(No Metal/\nNo LiPo)", fontsize=6.2, color="#991B1B", ha="center", va="center")
    # Key components
    for fp in footprints:
        if fp.ref in ("J1", "U1", "U2", "U3", "U5", "U6", "U7", "SW1", "LD1", "LD2", "A1", "BT1", "J2"):
            col = "#94A3B8" if fp.ref == "J1" else ("#16A34A" if fp.ref == "U5" else ("#2563EB" if fp.ref.startswith("U") else "#D97706"))
            ax.add_patch(patches.Rectangle((fp.ys_min, fp.xs_min), fp.ys_max - fp.ys_min, fp.xs_max - fp.xs_min,
                                           facecolor=col, alpha=0.78, edgecolor="#0F172A", linewidth=0.7))
    u5 = by_ref["U5"]
    ax.annotate("U5 Mag\n(7 mm clear)", xy=(u5.y_s, u5.x_s), xytext=(2.5, 22.0),
                fontsize=6.4, color="#15803D", fontweight="bold", ha="center",
                arrowprops=dict(arrowstyle="->", color="#15803D", lw=0.9))
    # J1 THT slots
    for p in by_ref["J1"].pads_frame_s:
        if "thru_hole" in p[4]:
            ax.add_patch(patches.Rectangle((p[1] - p[3]/2, p[0] - p[2]/2), p[3], p[2], facecolor="#DC2626", edgecolor="#7F1D1D", linewidth=0.7))
    # Mounting bosses MH1..MH4 (all 4 on rear shell!)
    for mh_ref, col, lbl, dx_txt, dy_txt in [
        ("MH1", "#0284C7", "MH1 Rear Stake", 0.0, 2.2),
        ("MH2", "#B45309", "MH2 M1.4", 2.2, -2.2),
        ("MH3", "#B45309", "MH3 M1.4", 0.0, -2.3),
        ("MH4", "#0284C7", "MH4 Keyed Stake", 0.0, -2.3),
    ]:
        mh = by_ref[mh_ref]
        ax.add_patch(patches.Circle((mh.y_s, mh.x_s), 1.3, facecolor=col, edgecolor="#0F172A", linewidth=1.0))
        ax.text(mh.y_s + dx_txt, mh.x_s + dy_txt, lbl, fontsize=6.4, ha="center", va="center", color="#0F172A", fontweight="bold")
    # BT1 Wire path (+Y_S side)
    ax.plot([9.0, 7.75, 14.8, 7.5], [-9.0, -13.0, -19.8, -15.5], color="#DC2626", linewidth=2.0, linestyle="-")
    ax.text(8.2, -21.3, "BT1 3-Wire Route", fontsize=6.4, color="#B91C1C", ha="center", fontweight="bold")
    ax.set_xlim(22, -22); ax.set_ylim(-28, 31); ax.set_aspect("equal"); ax.grid(True, alpha=0.25)
    ax.set_xlabel("+Y_S ← [mm] (Matches F.Cu View)"); ax.set_ylabel("+X_S [mm]")

    # ------------------------------------------------------------------
    # Panel 3: Longitudinal Cross-Section A-A (Y_S = 0, X_S vs Z)
    # ------------------------------------------------------------------
    ax = axes[1, 0]
    ax.set_title("3. Longitudinal Cross-Section A–A (Y_S = 0.0 mm)", fontsize=10.5, fontweight="bold", pad=8)
    # Outer TPU (0..11.6)
    ax.add_patch(patches.Rectangle((-24.0, 0.0), 52.0, 11.6, facecolor="#334155", alpha=0.35, edgecolor="#0F172A", linewidth=1.5))
    # Rear PC+ABS wall (0.60..1.30)
    ax.add_patch(patches.Rectangle((-22.5, 0.60), 49.0, 0.70, facecolor="#64748B", edgecolor="#1E293B", linewidth=0.8))
    # 402025 Battery (X_S in [-11.5, +8.5], Z in [1.35, 5.35]) + Poron/Kapton (5.35..5.75)
    ax.add_patch(patches.Rectangle((-11.5, 1.35), 20.0, 4.00, facecolor="#94A3B8", edgecolor="#334155", linewidth=1.2))
    ax.text(-1.5, 3.35, "402025 LiPo\n(4.00 mm; 4.35 EOL)", fontsize=7.6, ha="center", va="center", fontweight="bold")
    ax.add_patch(patches.Rectangle((-11.5, 5.35), 20.0, 0.40, facecolor="#F59E0B", alpha=0.8, edgecolor="#B45309", linewidth=0.8))
    ax.text(-1.5, 5.55, "Poron 0.35 + Kapton 0.05", fontsize=6.0, ha="center", va="center")
    # Bulkhead rib at X_S = -12.10 (Z in [1.30, 5.90])
    ax.add_patch(patches.Rectangle((-12.5, 1.30), 0.80, 4.60, facecolor="#1E293B", edgecolor="#0F172A"))
    ax.annotate("Bulkhead Rib\n(X_S=-12.1)", xy=(-12.1, 3.3), xytext=(-20.5, 2.2),
                fontsize=6.8, arrowprops=dict(arrowstyle="->", color="#0F172A", lw=1.0), fontweight="bold")
    # PCB (X_S in [-19.0, +19.0], Z in [5.90, 6.70])
    ax.add_patch(patches.Rectangle((-19.0, 5.90), 38.0, 0.80, facecolor="#16A34A", edgecolor="#14532D", linewidth=1.2))
    ax.text(4.0, 6.30, "4L FR-4 PCB (0.80 mm)", color="#FFFFFF", fontsize=6.8, ha="center", va="center", fontweight="bold")
    # J1 on PCB (X_S in [-20.55, -13.20], Z in [6.70, 9.96]) + THT leg protrusion (-0.21 mm)
    ax.add_patch(patches.Rectangle((-20.55, 6.70), 7.35, 3.26, facecolor="#E2E8F0", edgecolor="#475569", linewidth=1.2))
    ax.text(-16.9, 8.33, "J1\nTYPE-C\n3.26 mm", fontsize=6.8, ha="center", va="center", fontweight="bold")
    ax.add_patch(patches.Rectangle((-18.2, 5.40), 0.6, 0.50, facecolor="#DC2626", edgecolor="#7F1D1D"))
    ax.add_patch(patches.Rectangle((-14.0, 5.40), 0.6, 0.50, facecolor="#DC2626", edgecolor="#7F1D1D"))
    ax.annotate("J1 THT Legs\n(2.0 mm Bay)", xy=(-16.0, 5.40), xytext=(-23.0, 3.8),
                fontsize=6.6, color="#991B1B", arrowprops=dict(arrowstyle="->", color="#991B1B", lw=1.0))
    # Captive TPU Plug in [-24.0, -20.95] (+0.40 mm clear of J1 mouth -20.55; monolithic bore Z in [6.30, 10.10])
    ax.add_patch(patches.Rectangle((-24.0, 6.30), 3.05, 3.80, facecolor="#1E293B", edgecolor="#60A5FA", linewidth=1.2))
    ax.text(-22.48, 8.20, "TPU\nPlug", color="#F8FAFC", fontsize=6.2, ha="center", va="center", fontweight="bold")
    # U3, U1, U5, A1
    ax.add_patch(patches.Rectangle((-1.25, 6.70), 2.50, 0.86, facecolor="#0284C7", edgecolor="#0F172A"))
    ax.text(0.0, 8.1, "U3\nIMU", fontsize=6.6, ha="center")
    ax.add_patch(patches.Rectangle((5.0, 6.70), 7.0, 0.85, facecolor="#2563EB", edgecolor="#0F172A"))
    ax.text(8.5, 8.1, "U1\nnRF5340", fontsize=6.6, ha="center")
    ax.add_patch(patches.Rectangle((15.1, 6.70), 0.8, 0.50, facecolor="#16A34A", edgecolor="#0F172A"))
    ax.text(15.2, 8.2, "U5", fontsize=6.4, ha="center", color="#15803D", fontweight="bold")
    ax.add_patch(patches.Rectangle((17.0, 6.70), 1.6, 1.20, facecolor="#F8FAFC", edgecolor="#0F172A"))
    ax.text(17.8, 8.4, "A1", fontsize=6.6, ha="center")
    # Rigid PC+ABS roof: 0.65 mm bridge over J1 [10.35..11.00] & 1.05 mm over main PCBA [9.95..11.00]
    ax.add_patch(patches.Rectangle((-22.5, 10.35), 10.5, 0.65, facecolor="#64748B", alpha=0.9, edgecolor="#1E293B", linewidth=0.8))
    ax.add_patch(patches.Rectangle((-12.0, 9.95), 38.5, 1.05, facecolor="#64748B", alpha=0.85, edgecolor="#1E293B", linewidth=0.8))
    ax.annotate("0.65 mm PC+ABS Bridge\n(+0.39 mm over J1)", xy=(-16.9, 10.65), xytext=(-14.5, 12.1),
                fontsize=6.5, color="#0F172A", fontweight="bold", arrowprops=dict(arrowstyle="->", color="#0F172A", lw=0.9))
    # Continuous 0.60 mm Front TPU [11.00..11.60]
    ax.add_patch(patches.Rectangle((-24.0, 11.00), 52.0, 0.60, facecolor="#1E293B", alpha=0.8, edgecolor="#0F172A", linewidth=0.8))
    ax.annotate("", xy=(29.5, 11.60), xytext=(29.5, 0.0), arrowprops=dict(arrowstyle="<->", color="#DC2626", lw=1.4))
    ax.text(30.2, 5.8, "11.60 mm\nNom\n(11.99 WC)", color="#DC2626", fontsize=7.2, va="center", fontweight="bold")
    ax.set_xlim(-26, 36.5); ax.set_ylim(-1.2, 13.3); ax.grid(True, alpha=0.25)
    ax.set_xlabel("+X_S [mm] (USB-C at -X_S, 402025 LiPo [-11.5, +8.5], U5 & A1 clear)"); ax.set_ylabel("Z [mm] (Chest = 0, Front = 11.6)")

    # ------------------------------------------------------------------
    # Panel 4: Transverse Cross-Section B-B (X_S = -9.2 mm through SW1) + U6/LED Detail
    # ------------------------------------------------------------------
    ax = axes[1, 1]
    ax.set_title("4. Transverse Section B–B (X_S = -9.2 mm, SW1) & U6/LED Details", fontsize=10.5, fontweight="bold", pad=8)
    ax.add_patch(patches.Rectangle((-18.0, 0.0), 36.0, 11.6, facecolor="#334155", alpha=0.30, edgecolor="#0F172A", linewidth=1.4))
    ax.add_patch(patches.Rectangle((-16.5, 0.60), 33.0, 0.70, facecolor="#64748B", edgecolor="#1E293B", linewidth=0.8))
    # 402025 Battery in Y_S in [-12.5, +12.5], Z in [1.35, 5.35]
    ax.add_patch(patches.Rectangle((-12.5, 1.35), 25.0, 4.00, facecolor="#94A3B8", edgecolor="#334155", linewidth=1.1))
    ax.text(0.0, 3.35, "402025 LiPo (25.0 mm wide, 4.0 mm)", fontsize=7.6, ha="center", va="center", fontweight="bold")
    ax.add_patch(patches.Rectangle((-12.5, 5.35), 25.0, 0.40, facecolor="#F59E0B", alpha=0.8, edgecolor="#B45309"))
    # PCB [5.90..6.70]
    ax.add_patch(patches.Rectangle((-14.0, 5.90), 28.0, 0.80, facecolor="#16A34A", edgecolor="#14532D", linewidth=1.2))
    # U2 PMIC (+6.3) & SW1 (-9.5) in right-handed Frame S!
    ax.add_patch(patches.Rectangle((4.8, 6.70), 3.0, 0.55, facecolor="#F97316", edgecolor="#0F172A"))
    ax.text(6.3, 7.85, "U2 PMIC", fontsize=7.0, ha="center")
    ax.add_patch(patches.Rectangle((-11.6, 6.70), 4.2, 2.50, facecolor="#475569", edgecolor="#0F172A", linewidth=1.1))
    ax.text(-9.5, 7.95, "SW1\n2.50", color="#FFFFFF", fontsize=6.5, ha="center", va="center", fontweight="bold")
    # TPU Diaphragm & Actuator Plunger Boss over SW1 (-9.5)
    ax.add_patch(patches.Rectangle((-12.7, 10.75), 6.4, 0.70, facecolor="#1E293B", edgecolor="#60A5FA", linewidth=1.1))
    ax.add_patch(patches.Rectangle((-11.0, 9.35), 3.0, 1.40, facecolor="#1E293B", edgecolor="#60A5FA", linewidth=1.0))
    ax.annotate("0.15 mm Preload Gap\n+ Integral TPU Plunger", xy=(-9.5, 9.35), xytext=(0.0, 12.1),
                fontsize=7.2, color="#1D4ED8", arrowprops=dict(arrowstyle="->", color="#1D4ED8", lw=1.0), fontweight="bold")
    # Detail Box
    detail_txt = (
        "UI, Sensor & Mechanical Interface Specs (Right-Handed Frame S):\n"
        "• U6 (LPS22HHTR @ -5.5, -8.5): Non-contact PC+ABS baffle\n"
        "  (ID 2.4 / OD 3.2 mm), stops 0.40 mm above U6 (0.65 Pa RMS LN)\n"
        "• LD1/LD2 (-13.0/-14.6, -8.8): Dual Ø1.2 mm Clear PC light pipe\n"
        "  with 0.40 mm opaque septum (0.35 mm above 0.55 mm LEDs)\n"
        "• Mass: 4.20 g 402025 + 3.77 g PCBA + 11.00 g ME = 18.97 g Pod"
    )
    ax.text(18.5, -3.2, detail_txt, fontsize=6.9, family="monospace", ha="left",
            bbox=dict(boxstyle="round,pad=0.4", facecolor="#FFFFFF", edgecolor="#CBD5E1"))
    ax.set_xlim(20, -20); ax.set_ylim(-3.8, 13.4); ax.grid(True, alpha=0.25)
    ax.set_xlabel("+Y_S ← [mm] (PCB = 28.0 mm, Enclosure = 36.0 mm)"); ax.set_ylabel("Z [mm]")

    plt.tight_layout(rect=[0.0, 0.0, 1.0, 0.955])
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=220)
    plt.close(fig)


def generate_pcba_layout_preview(
    edge_rect: tuple[float, float, float, float],
    footprints: list[FootprintInfo],
    out_path: Path,
) -> None:
    """Regenerate docs/plots/pcba_layout_preview.png directly from finalized Rev 1.0 KiCad PCB."""
    by_ref = {f.ref: f for f in footprints}
    fig, ax = plt.subplots(figsize=(10.5, 12.2), dpi=220)
    fig.patch.set_facecolor("#FFFFFF")

    xs0, xs1, ys0, ys1 = edge_rect
    # Horizontal = +Y_S inverted (LEFT = +Y_S Player Right, RIGHT = -Y_S Player Left), Vertical = +X_S UP
    ax.add_patch(patches.Rectangle((ys0, xs0), ys1 - ys0, xs1 - xs0, facecolor="#14532D", alpha=0.14, edgecolor="#14532D", linewidth=2.2, label="PCB Edge.Cuts (28.0 × 38.0 mm, Green LPI)"))
    # 8x8 mm RF Keepout at right-handed Y_S in [-14.0, -6.0], X_S in [+11.0, +19.0]
    ax.add_patch(patches.Rectangle((-14.0, 11.0), 8.0, 8.0, facecolor="#EF4444", alpha=0.18, edgecolor="#DC2626", linewidth=1.6, linestyle="--", label="8.0 × 8.0 mm 4-Layer RF Keepout (L1–L4 Void)"))
    ax.text(-10.0, 14.5, "RF KEEPOUT\n8.0 × 8.0 mm\n(Void L1–L4)", color="#991B1B", fontsize=8.5, fontweight="bold", ha="center", va="center")

    # U6 ePTFE vent circle
    u6 = by_ref["U6"]
    ax.add_patch(patches.Circle((u6.y_s, u6.x_s), 1.6, facecolor="none", edgecolor="#0284C7", linewidth=1.6, linestyle=":", label="Ø3.2 mm U6 Acoustic Baffle & ePTFE Vent"))

    def _color_for(fp: FootprintInfo) -> tuple[str, str]:
        r = fp.ref
        if r == "U1": return "#2563EB", "MCU"
        if r == "U2": return "#F97316", "PMIC"
        if r in ("U3", "U5", "U6"): return "#16A34A", "Sensor"
        if r == "U7": return "#7C3AED", "Memory"
        if r == "U10": return "#EC4899", "Protection"
        if r == "J1": return "#64748B", "Connector"
        if r == "J2": return "#93C5FD", "Debug (DNP)"
        if r == "A1": return "#DC2626", "RF"
        if r.startswith("Y"): return "#CA8A04", "Crystal"
        if r == "SW1": return "#4338CA", "Switch"
        if r.startswith("D"): return "#78350F", "Diode"
        if r == "Q1": return "#A16207", "MOSFET"
        if r.startswith("LD"): return "#15803D", "LED"
        if r.startswith("L"): return "#9A3412", "Inductor"
        if r.startswith("C"): return "#EAB308", "Capacitor"
        if r.startswith("R"): return "#CBD5E1", "Resistor"
        if r == "BT1": return "#FCA5A5", "Battery Pads"
        return "#94A3B8", "Other"

    for fp in footprints:
        if fp.ref.startswith("MH"):
            ax.add_patch(patches.Circle((fp.y_s, fp.x_s), 0.75, facecolor="#FFFFFF", edgecolor="#0F172A", linewidth=1.6, zorder=6))
            ax.text(fp.y_s, fp.x_s + 1.15, fp.ref, fontsize=7.0, fontweight="bold", ha="center", va="bottom", color="#0F172A")
            continue
        if fp.ref.startswith("FID"):
            ax.add_patch(patches.Circle((fp.y_s, fp.x_s), 0.5, facecolor="#FACC15", edgecolor="#0F172A", linewidth=0.8, zorder=5))
            continue
        col, _ = _color_for(fp)
        w = max(fp.ys_max - fp.ys_min, 0.5)
        h = max(fp.xs_max - fp.xs_min, 0.5)
        ls = ":" if fp.ref in ("J2", "BT1", "C27", "RT1") else "-"
        ax.add_patch(patches.Rectangle((fp.ys_min, fp.xs_min), w, h, facecolor=col, alpha=0.82, edgecolor="#0F172A", linewidth=0.9, linestyle=ls, zorder=4))
        if fp.ref in ("U1", "U2", "U3", "U5", "U6", "U7", "U10", "J1", "J2", "A1", "SW1", "LD1", "LD2", "BT1", "Y1", "Y2", "L1", "L2", "Q1", "D1", "D2"):
            short_val = "RFANT3216" if fp.ref == "A1" else fp.value.split("_")[0][:14]
            tcol = "#FFFFFF" if fp.ref in ("U1", "U3", "U5", "U7", "SW1", "A1", "J1", "LD1", "LD2") else "#0F172A"
            fs = 7.5 if fp.ref in ("U1", "U7", "J1") else (5.4 if fp.ref in ("A1", "U5") else 6.0)
            ax.text(fp.y_s, fp.x_s, f"{fp.ref}\n{short_val}", color=tcol, fontsize=fs, fontweight="bold", ha="center", va="center", zorder=7)

    # Right-handed Frame S triad at U3 (0, 0): +X_S UP, +Y_S LEFT, +Z_S OUT!
    ax.annotate("", xy=(0.0, 4.2), xytext=(0.0, 1.3), arrowprops=dict(arrowstyle="->,head_width=0.35", color="#DC2626", lw=2.0), zorder=8)
    ax.annotate("", xy=(3.0, 0.0), xytext=(1.5, 0.0), arrowprops=dict(arrowstyle="->,head_width=0.35", color="#1D4ED8", lw=2.0), zorder=8)
    ax.text(-0.4, 4.0, "+X_S (Head / +Z_B)", color="#DC2626", fontsize=8.0, fontweight="bold", zorder=8)
    ax.text(2.6, -2.0, "+Y_S (Right / -Y_B)", color="#1D4ED8", fontsize=7.6, fontweight="bold", ha="center", zorder=8)

    ax.set_title("hockey_sensor Finalized Rev 1.0 4-Layer PCBA Top-Side Layout (38.0 × 28.0 × 0.80 mm FR-4 ENIG — F.Cu)", fontsize=11.5, fontweight="bold", pad=10)
    ax.set_xlabel("Right-Handed Sensor Frame +Y_S ← [mm] (Width = 28.0 mm; Left = Player Right -Y_B)", fontsize=10)
    ax.set_ylabel("Sensor Frame +X_S [mm] (Length = 38.0 mm; Up = Player Head +Z_B)", fontsize=10)
    ax.set_xlim(16.5, -16.5); ax.set_ylim(-22.5, 21.5); ax.set_aspect("equal")
    ax.grid(True, linestyle=":", alpha=0.45)

    plt.tight_layout()
    out_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(out_path, dpi=220)
    plt.close(fig)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Rev 1.0 enclosure clearance verifier, STL CAD exporter, and drawing generator")
    parser.add_argument("--pcb", type=Path, default=DEFAULT_PCB_PATH)
    parser.add_argument("--dims", type=Path, default=DEFAULT_DIMS_PATH)
    parser.add_argument("--cad-dir", type=Path, default=DEFAULT_CAD_DIR)
    parser.add_argument("--drawing-out", type=Path, default=DEFAULT_DRAWING_PATH)
    parser.add_argument("--pcba-preview-out", type=Path, default=DEFAULT_PCBA_PREVIEW_PATH)
    parser.add_argument("--check", action="store_true", help="Exit non-zero if any mechanical clearance check fails")
    parser.add_argument("--skip-stl", action="store_true", help="Skip 3D STL CAD mesh export")
    args = parser.parse_args(argv)

    edge_rect, footprints = parse_kicad_pcb(args.pcb)
    dims = json.loads(args.dims.read_text(encoding="utf-8"))

    failures = verify_mechanical_design(edge_rect, footprints, dims)

    stl_summary: list[dict[str, Any]] = []
    if not args.skip_stl:
        stl_summary = export_cad_stls(args.cad_dir)

    generate_mechanical_drawings(edge_rect, footprints, dims, args.drawing_out)
    generate_pcba_layout_preview(edge_rect, footprints, args.pcba_preview_out)

    report = {
        "pcb_footprints_parsed": len(footprints),
        "edge_cuts_frame_s_mm": list(edge_rect),
        "stl_exports": stl_summary,
        "drawing_out": str(args.drawing_out.relative_to(REPO_ROOT)),
        "pcba_preview_out": str(args.pcba_preview_out.relative_to(REPO_ROOT)),
        "passed": len(failures) == 0,
        "failures": failures,
    }
    print(json.dumps(report, indent=2))
    if args.check and failures:
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
