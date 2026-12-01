#!/usr/bin/env python3
"""Export Specctra DSN or import Specctra SES (with post-import GND/VDD copper pours) for hockey_sensor.kicad_pcb."""

import math
import re
import sys
import uuid
from pathlib import Path
import pcbnew


def export_dsn(pcb_path: Path, dsn_path: Path) -> None:
    board = pcbnew.LoadBoard(str(pcb_path))
    ok = pcbnew.ExportSpecctraDSN(board, str(dsn_path))
    if not ok or not dsn_path.exists():
        raise RuntimeError(f"ExportSpecctraDSN failed for {pcb_path} -> {dsn_path}")
    # 1. Strip (pins ...) from /GND (connected post-route by dedicated GND vias + In1.Cu/B.Cu/F.Cu GND planes, S-C2)
    dsn_text = dsn_path.read_text(encoding="utf-8")
    dsn_text = dsn_text.replace(
        '    (padstack "Via[0-3]_400:300_um"\n'
        '      (shape (circle F.Cu 400))\n'
        '      (shape (circle In1.Cu 400))\n'
        '      (shape (circle In2.Cu 400))\n'
        '      (shape (circle B.Cu 400))',
        '    (padstack "Via[0-3]_400:300_um"\n'
        '      (shape (circle F.Cu 500))\n'
        '      (shape (circle In1.Cu 500))\n'
        '      (shape (circle In2.Cu 500))\n'
        '      (shape (circle B.Cu 500))',
    )
    dsn_text = dsn_text.replace('(use_via "Via[0-3]_400:300_um")', '(use_via "Via[0-3]_500:300_um")')
    dsn_text = dsn_text.replace('(use_via "Via[0-3]_400:200_um")', '(use_via "Via[0-3]_500:300_um")')
    pwr_nets_dsn = ["/VBAT", "/VSYS", "/VDD_3V0", "/VBUS_5V", "/VBUSOUT", "/SW1_BUCK1", "/SW2_BUCK2"]
    v18_nets_dsn = ["/VDD_1V8"]
    usb_nets_dsn = ["/USB_D_P", "/USB_D_N"]
    cls_idx = dsn_text.find("(class kicad_default")
    wire_idx = dsn_text.find("  (wiring", cls_idx)
    if cls_idx >= 0 and wire_idx > cls_idx:
        cls_block = dsn_text[cls_idx:wire_idx]
        for pn in pwr_nets_dsn + v18_nets_dsn + usb_nets_dsn:
            cls_block = re.sub(rf"(?<=\s){re.escape(pn)}(?=\s|$|\))", "", cls_block)
        pwr_class_block = (
            "    (class Power_1V8_3V0_VBAT /VBAT /VSYS /VDD_3V0 /VBUS_5V /VBUSOUT /SW1_BUCK1 /SW2_BUCK2\n"
            "      (circuit\n"
            '        (use_via "Via[0-3]_500:300_um")\n'
            "      )\n"
            "      (rule\n"
            "        (width 200)\n"
            "        (clearance 90)\n"
            "      )\n"
            "    )\n"
            "    (class Power_VDD_1V8 /VDD_1V8\n"
            "      (circuit\n"
            '        (use_via "Via[0-3]_500:300_um")\n'
            "      )\n"
            "      (rule\n"
            "        (width 150)\n"
            "        (clearance 90)\n"
            "      )\n"
            "    )\n"
            "    (class USB_90R_Diff /USB_D_P /USB_D_N\n"
            "      (circuit\n"
            '        (use_via "Via[0-3]_500:300_um")\n'
            "      )\n"
            "      (rule\n"
            "        (width 150)\n"
            "        (clearance 90)\n"
            "      )\n"
            "    )\n"
        )
        # Insert Power_1V8_3V0_VBAT before the closing "  )" of (network ...)
        net_end = cls_block.rfind("  )")
        if net_end >= 0:
            cls_block = cls_block[:net_end] + pwr_class_block + cls_block[net_end:]
        dsn_text = dsn_text[:cls_idx] + cls_block + dsn_text[wire_idx:]
    dsn_text = re.sub(r"\(net /GND\s+\(pins[^)]*\)\s*\)", "(net /GND)", dsn_text, flags=re.DOTALL)
    dsn_path.write_text(dsn_text, encoding="utf-8")
    print(f"EXPORT_DSN_OK pcb={pcb_path} dsn={dsn_path} bytes={dsn_path.stat().st_size}")


def _add_copper_pour_zones(pcb_path: Path) -> None:
    """Append F.Cu (GND), In1.Cu (GND), B.Cu (GND), and In2.Cu (VDD_1V8) copper pour zones around the 8x8mm top-right RF keepout."""
    text = pcb_path.read_text(encoding="utf-8")
    # Look up net IDs for /GND and /VDD_1V8 from top-level (net <id> "<name>") lines
    gnd_id = 1
    v18_id = 5
    for line in text.splitlines():
        s = line.strip()
        parts = s.split()
        if len(parts) == 3 and parts[0] == "(net" and parts[1].isdigit():
            if parts[2] in ('"GND")', '"/GND")'):
                gnd_id = int(parts[1])
            elif parts[2] in ('"VDD_1V8")', '"/VDD_1V8")'):
                v18_id = int(parts[1])

    # L-shaped polygon covering the 38x28 mm board (x: 116.3..143.7, y: 81.3..118.7)
    # while carving out the 8.0x8.0 mm top-right RF keepout (x: 136.0..144.0, y: 81.0..89.0)
    poly_pts = (
        "(xy 116.300 81.300) (xy 135.800 81.300) (xy 135.800 89.200) "
        "(xy 143.700 89.200) (xy 143.700 118.700) (xy 116.300 118.700)"
    )
    zones_sexpr = []
    for z_uuid, z_layer, z_net_id, z_net_name, z_name in [
        ("11111111-2222-3333-4444-555555550001", "In1.Cu", gnd_id, "/GND", "zone_pour_in1_gnd"),
        ("11111111-2222-3333-4444-555555550002", "B.Cu", gnd_id, "/GND", "zone_pour_B.Cu"),
        ("11111111-2222-3333-4444-555555550003", "In2.Cu", v18_id, "/VDD_1V8", "zone_pour_In2.Cu"),
    ]:
        if z_name in text:
            continue
        zones_sexpr.extend([
            "  (zone",
            f"    (net {z_net_id})",
            f'    (net_name "{z_net_name}")',
            f'    (layer "{z_layer}")',
            f'    (uuid "{z_uuid}")',
            f'    (name "{z_name}")',
            "    (hatch edge 0.5)",
            "    (connect_pads yes (clearance 0.15))",
            "    (min_thickness 0.2)",
            "    (filled_areas_thickness no)",
            "    (fill yes (thermal_gap 0.20) (thermal_bridge_width 0.25))",
            "    (polygon",
            "      (pts",
            f"        {poly_pts}",
            "      )",
            "    )",
            "  )",
        ])
    if not zones_sexpr:
        return
    idx = text.rfind(")")
    new_text = text[:idx] + "\n" + "\n".join(zones_sexpr) + "\n)\n"
    pcb_path.write_text(new_text, encoding="utf-8")


def _seg_dist(px: float, py: float, x1: float, y1: float, x2: float, y2: float) -> float:
    dx = x2 - x1
    dy = y2 - y1
    if dx == 0.0 and dy == 0.0:
        return math.hypot(px - x1, py - y1)
    t = max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / (dx * dx + dy * dy)))
    return math.hypot(px - (x1 + t * dx), py - (y1 + t * dy))


def _place_post_route_gnd_vias(board: "pcbnew.BOARD") -> int:
    """Place a dedicated 0.40/0.20 mm GND or VDD_1V8 via + short F.Cu stub at every GND and non-U1 VDD_1V8 pad after signal routing completes (S-C2)."""
    gnd_net = board.FindNet("/GND") or board.FindNet("GND")
    v18_net = board.FindNet("/VDD_1V8") or board.FindNet("VDD_1V8")
    if not gnd_net or not v18_net:
        return 0
    gnd_code = gnd_net.GetNetCode()
    v18_code = v18_net.GetNetCode()

    # Collect existing pads, tracks, and all vias/holes in mm
    pads_info = []
    npth_holes = []
    target_pads = []
    for fp in board.GetFootprints():
        ref = fp.GetReference()
        for pad in fp.Pads():
            pos = pad.GetPosition()
            px = pcbnew.ToMM(pos.x)
            py = pcbnew.ToMM(pos.y)
            sz = pad.GetSize()
            pw = pcbnew.ToMM(sz.x)
            ph = pcbnew.ToMM(sz.y)
            pnet = pad.GetNetCode()
            if pad.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH:
                npth_holes.append((px, py, pcbnew.ToMM(pad.GetDrillSize().x) / 2.0))
                continue
            pads_info.append((ref, pad.GetNumber(), px, py, pw, ph, pnet))
            if pnet == gnd_code:
                target_pads.append((ref, pad.GetNumber(), px, py, pw, ph, gnd_code))

    tracks_info = []
    vias_info = []
    for trk in board.GetTracks():
        if trk.GetClass() == "PCB_VIA":
            vpos = trk.GetPosition()
            vias_info.append((pcbnew.ToMM(vpos.x), pcbnew.ToMM(vpos.y), pcbnew.ToMM(trk.GetWidth(pcbnew.F_Cu)) / 2.0, trk.GetNetCode()))
        else:
            s = trk.GetStart()
            e = trk.GetEnd()
            tracks_info.append((
                pcbnew.ToMM(s.x),
                pcbnew.ToMM(s.y),
                pcbnew.ToMM(e.x),
                pcbnew.ToMM(e.y),
                pcbnew.ToMM(trk.GetWidth()) / 2.0,
                trk.GetNetCode(),
                trk.GetLayer(),
            ))

    def _seg_dist(px: float, py: float, x1: float, y1: float, x2: float, y2: float) -> float:
        dx = x2 - x1
        dy = y2 - y1
        if dx == 0.0 and dy == 0.0:
            return math.hypot(px - x1, py - y1)
        t = max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / (dx * dx + dy * dy)))
        return math.hypot(px - (x1 + t * dx), py - (y1 + t * dy))

    def _via_clear(vx: float, vy: float, self_ref: str, self_pad: str, net_code: int, is_ep: bool = False) -> bool:
        if not (116.5 <= vx <= 143.5 and 81.5 <= vy <= 118.5):
            return False
        # Stay out of 8x8mm top-right RF keepout (x >= 136.0, y <= 89.0)
        if vx >= 135.75 and vy <= 89.25:
            return False
        for hx, hy, hr in npth_holes:
            if math.hypot(vx - hx, vy - hy) < hr + 0.45:
                return False
        for ovx, ovy, ovr, onet in vias_info:
            min_v_dist = 0.55 if onet == net_code else 0.61
            if math.hypot(vx - ovx, vy - ovy) < min_v_dist:
                return False
        for oref, opad, opx, opy, opw, oph, opnet in pads_info:
            if is_ep and oref == self_ref and opad == self_pad:
                continue
            if opnet == net_code and oref == self_ref and opad == self_pad:
                continue
            dx_g = max(0.0, abs(vx - opx) - opw / 2.0)
            dy_g = max(0.0, abs(vy - opy) - oph / 2.0)
            if oref.startswith("FID"):
                min_p_gap = 1.25
            else:
                min_p_gap = 0.05 if opnet == net_code else 0.355
            if math.hypot(dx_g, dy_g) < min_p_gap:
                return False
        for x1, y1, x2, y2, tr, tnet, _tlayer in tracks_info:
            if tnet == net_code:
                continue
            if _seg_dist(vx, vy, x1, y1, x2, y2) < tr + 0.358:
                return False
        return True

    def _add_pwr_via(vx: float, vy: float, net_code: int, px=None, py=None) -> None:
        via = pcbnew.PCB_VIA(board)
        via.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(vx), pcbnew.FromMM(vy)))
        via.SetWidth(pcbnew.FromMM(0.50))
        via.SetDrill(pcbnew.FromMM(0.30))
        via.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu)
        via.SetNetCode(net_code)
        board.Add(via)
        vias_info.append((vx, vy, 0.25, net_code))
        if px is not None and py is not None and math.hypot(vx - px, vy - py) > 0.01:
            trk = pcbnew.PCB_TRACK(board)
            trk.SetStart(pcbnew.VECTOR2I(pcbnew.FromMM(px), pcbnew.FromMM(py)))
            trk.SetEnd(pcbnew.VECTOR2I(pcbnew.FromMM(vx), pcbnew.FromMM(vy)))
            trk.SetWidth(pcbnew.FromMM(0.12))
            trk.SetLayer(pcbnew.F_Cu)
            trk.SetNetCode(net_code)
            board.Add(trk)
            tracks_info.append((px, py, vx, vy, 0.06, net_code, pcbnew.F_Cu))

    added = 0
    pad_xy = {(ref, pnum): (px, py, pnet) for ref, pnum, px, py, _pw, _ph, pnet in pads_info}
    for (r1, p1), (r2, p2) in [(("U4", "12"), ("U4", "13"))]:
        if (r1, p1) in pad_xy and (r2, p2) in pad_xy and pad_xy[(r1, p1)][2] == gnd_code and pad_xy[(r2, p2)][2] == gnd_code:
            x1, y1, _ = pad_xy[(r1, p1)]
            x2, y2, _ = pad_xy[(r2, p2)]
            trk = pcbnew.PCB_TRACK(board)
            trk.SetStart(pcbnew.VECTOR2I(pcbnew.FromMM(x1), pcbnew.FromMM(y1)))
            trk.SetEnd(pcbnew.VECTOR2I(pcbnew.FromMM(x2), pcbnew.FromMM(y2)))
            trk.SetWidth(pcbnew.FromMM(0.15))
            trk.SetLayer(pcbnew.F_Cu)
            trk.SetNetCode(gnd_code)
            board.Add(trk)
            tracks_info.append((x1, y1, x2, y2, 0.075, gnd_code, pcbnew.F_Cu))
    unplaced_pads = []
    connected_pads = []
    for ref, pnum, px, py, pw, ph, net_code in target_pads:
        if pnum in ("EP", "9") and pw >= 1.8 and ph >= 1.8:
            step = 0.65 if pw <= 2.2 else 1.0
            for gx in (-step, 0.0, step):
                for gy in (-step, 0.0, step):
                    vx = round(px + gx, 3)
                    vy = round(py + gy, 3)
                    if _via_clear(vx, vy, ref, pnum, net_code, is_ep=True):
                        _add_pwr_via(vx, vy, net_code)
                        added += 1
            connected_pads.append((px, py, net_code))
            continue
        if any(math.hypot(px - ovx, py - ovy) < 0.05 and onet == net_code for ovx, ovy, _ovr, onet in vias_info):
            connected_pads.append((px, py, net_code))
            continue
        if _via_clear(px, py, ref, pnum, net_code, is_ep=True):
            _add_pwr_via(px, py, net_code)
            added += 1
            connected_pads.append((px, py, net_code))
            continue
        # Search concentric rings around the GND / VDD_1V8 pad across 16 angles for a DRC-clean via spot
        found = False
        for dist in (0.40, 0.48, 0.56, 0.65, 0.78, 0.92, 1.08, 1.25, 1.45, 1.70, 2.00):
            if found:
                break
            rx = round(pw / 2.0 + dist - 0.20, 3)
            ry = round(ph / 2.0 + dist - 0.20, 3)
            cand_pts = [
                (round(px + rx, 3), py),
                (round(px - rx, 3), py),
                (px, round(py + ry, 3)),
                (px, round(py - ry, 3)),
                (round(px + rx, 3), round(py + ry, 3)),
                (round(px - rx, 3), round(py + ry, 3)),
                (round(px + rx, 3), round(py - ry, 3)),
                (round(px - rx, 3), round(py - ry, 3)),
                (round(px + rx, 3), round(py + 0.5 * ry, 3)),
                (round(px - rx, 3), round(py + 0.5 * ry, 3)),
                (round(px + rx, 3), round(py - 0.5 * ry, 3)),
                (round(px - rx, 3), round(py - 0.5 * ry, 3)),
                (round(px + 0.5 * rx, 3), round(py + ry, 3)),
                (round(px - 0.5 * rx, 3), round(py + ry, 3)),
                (round(px + 0.5 * rx, 3), round(py - ry, 3)),
                (round(px - 0.5 * rx, 3), round(py - ry, 3)),
            ]
            for vx, vy in cand_pts:
                # Ensure stub on F.Cu doesn't cross any foreign-net F.Cu track, pad, or via
                stub_ok = True
                for s_i in range(1, 20):
                    s_t = s_i / 20.0
                    sx = px + s_t * (vx - px)
                    sy = py + s_t * (vy - py)
                    for x1, y1, x2, y2, tr, tnet, tlayer in tracks_info:
                        if tnet == net_code or tlayer != pcbnew.F_Cu:
                            continue
                        if _seg_dist(sx, sy, x1, y1, x2, y2) < 0.06 + tr + 0.105:
                            stub_ok = False
                            break
                    if not stub_ok:
                        break
                    for ovx, ovy, ovr, onet in vias_info:
                        if onet == net_code:
                            continue
                        if math.hypot(sx - ovx, sy - ovy) < 0.06 + ovr + 0.15:
                            stub_ok = False
                            break
                    if not stub_ok:
                        break
                    for oref, opad, opx, opy, opw, oph, opnet in pads_info:
                        if opnet == net_code:
                            continue
                        dx_g = max(0.0, abs(sx - opx) - opw / 2.0)
                        dy_g = max(0.0, abs(sy - opy) - oph / 2.0)
                        if math.hypot(dx_g, dy_g) < 0.16:
                            stub_ok = False
                            break
                    if not stub_ok:
                        break
                if stub_ok and _via_clear(vx, vy, ref, pnum, net_code):
                    _add_pwr_via(vx, vy, net_code, px, py)
                    added += 1
                    connected_pads.append((px, py, net_code))
                    found = True
                    break
        if not found:
            unplaced_pads.append((ref, pnum, px, py, pw, ph, net_code))

    # Second pass (1-hop, L-shaped, and Z-shaped F.Cu fallback): connect any remaining unplaced GND pads to the nearest placed same-net via or already-connected pad!
    def _seg_fcu_ok(ax: float, ay: float, bx: float, by: float, net_code: int) -> bool:
        x_lo = min(ax, bx) - 0.50
        x_hi = max(ax, bx) + 0.50
        y_lo = min(ay, by) - 0.50
        y_hi = max(ay, by) + 0.50
        local_trks = [
            (x1, y1, x2, y2, tr)
            for x1, y1, x2, y2, tr, tnet, tlayer in tracks_info
            if tnet != net_code and tlayer == pcbnew.F_Cu and max(x1, x2) >= x_lo and min(x1, x2) <= x_hi and max(y1, y2) >= y_lo and min(y1, y2) <= y_hi
        ]
        local_vias = [
            (ovx, ovy, ovr)
            for ovx, ovy, ovr, onet in vias_info
            if onet != net_code and x_lo <= ovx <= x_hi and y_lo <= ovy <= y_hi
        ]
        local_pads = [
            (opx, opy, opw, oph)
            for _oref, _opad, opx, opy, opw, oph, opnet in pads_info
            if opnet != net_code and x_lo - opw <= opx <= x_hi + opw and y_lo - oph <= opy <= y_hi + oph
        ]
        for s_t in (0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9):
            sx = ax + s_t * (bx - ax)
            sy = ay + s_t * (by - ay)
            for x1, y1, x2, y2, tr in local_trks:
                if _seg_dist(sx, sy, x1, y1, x2, y2) < 0.05 + tr + 0.10:
                    return False
            for ovx, ovy, ovr in local_vias:
                if math.hypot(sx - ovx, sy - ovy) < 0.05 + ovr + 0.10:
                    return False
            for opx, opy, opw, oph in local_pads:
                dx_g = max(0.0, abs(sx - opx) - opw / 2.0)
                dy_g = max(0.0, abs(sy - opy) - oph / 2.0)
                if math.hypot(dx_g, dy_g) < 0.145:
                    return False
        return True

    def _seg_layer_ok(ax: float, ay: float, bx: float, by: float, net_code: int, layer_id: int) -> bool:
        x_lo = min(ax, bx) - 0.50
        x_hi = max(ax, bx) + 0.50
        y_lo = min(ay, by) - 0.50
        y_hi = max(ay, by) + 0.50
        local_trks = [
            (x1, y1, x2, y2, tr)
            for x1, y1, x2, y2, tr, tnet, tlayer in tracks_info
            if tnet != net_code and tlayer == layer_id and max(x1, x2) >= x_lo and min(x1, x2) <= x_hi and max(y1, y2) >= y_lo and min(y1, y2) <= y_hi
        ]
        local_vias = [
            (ovx, ovy, ovr)
            for ovx, ovy, ovr, onet in vias_info
            if onet != net_code and x_lo <= ovx <= x_hi and y_lo <= ovy <= y_hi
        ]
        local_pads = [
            (opx, opy, opw, oph)
            for _oref, _opad, opx, opy, opw, oph, opnet in pads_info
            if layer_id == pcbnew.F_Cu and opnet != net_code and x_lo - opw <= opx <= x_hi + opw and y_lo - oph <= opy <= y_hi + oph
        ]
        same_pads_box = [
            (opx, opy, opw, oph)
            for _oref, _opad, opx, opy, opw, oph, opnet in pads_info
            if layer_id == pcbnew.F_Cu and opnet == net_code and x_lo - opw <= opx <= x_hi + opw and y_lo - oph <= opy <= y_hi + oph
        ]
        for s_t in (0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9):
            sx = ax + s_t * (bx - ax)
            sy = ay + s_t * (by - ay)
            for x1, y1, x2, y2, tr in local_trks:
                if _seg_dist(sx, sy, x1, y1, x2, y2) < 0.045 + tr + 0.092:
                    return False
            for ovx, ovy, ovr in local_vias:
                if math.hypot(sx - ovx, sy - ovy) < 0.045 + ovr + 0.103:
                    return False
            inside_same_pad = any(
                abs(sx - spx) <= spw / 2.0 + 0.035 and abs(sy - spy) <= sph / 2.0 + 0.035
                for spx, spy, spw, sph in same_pads_box
            )
            if not inside_same_pad:
                for opx, opy, opw, oph in local_pads:
                    dx_g = max(0.0, abs(sx - opx) - opw / 2.0)
                    dy_g = max(0.0, abs(sy - opy) - oph / 2.0)
                    if math.hypot(dx_g, dy_g) < 0.137:
                        return False
        return True

    for _pass in range(3):
        still_unplaced = []
        for ref, pnum, px, py, pw, ph, net_code in unplaced_pads:
            same_targets = [
                (ovx, ovy) for ovx, ovy, _ovr, onet in vias_info if onet == net_code
            ] + [
                (cpx, cpy) for cpx, cpy, cnet in connected_pads if cnet == net_code
            ] + [
                (x1, y1) for x1, y1, _x2, _y2, _tr, tnet, tlay in tracks_info if tnet == net_code and tlay == pcbnew.F_Cu
            ] + [
                (x2, y2) for _x1, _y1, x2, y2, _tr, tnet, tlay in tracks_info if tnet == net_code and tlay == pcbnew.F_Cu
            ]
            same_targets.sort(key=lambda pt: math.hypot(pt[0] - px, pt[1] - py))
            linked = False
            for tx, ty in same_targets[:12]:
                if math.hypot(tx - px, ty - py) > 3.2:
                    continue
                if _seg_layer_ok(px, py, tx, ty, net_code, pcbnew.F_Cu):
                    trk = pcbnew.PCB_TRACK(board)
                    trk.SetStart(pcbnew.VECTOR2I(pcbnew.FromMM(px), pcbnew.FromMM(py)))
                    trk.SetEnd(pcbnew.VECTOR2I(pcbnew.FromMM(tx), pcbnew.FromMM(ty)))
                    trk.SetWidth(pcbnew.FromMM(0.10))
                    trk.SetLayer(pcbnew.F_Cu)
                    trk.SetNetCode(net_code)
                    board.Add(trk)
                    tracks_info.append((px, py, tx, ty, 0.05, net_code, pcbnew.F_Cu))
                    connected_pads.append((px, py, net_code))
                    linked = True
                    break
                mid_candidates = [
                    (tx, py), (px, ty),
                    (px - 0.50, py), (px + 0.50, py),
                    (px, py - 0.50), (px, py + 0.50),
                    (px - 0.90, py), (px + 0.90, py),
                    (px, py - 0.90), (px, py + 0.90),
                    (px - 1.35, py), (px + 1.35, py),
                    (px, py - 1.35), (px, py + 1.35),
                ]
                for mx, my in mid_candidates:
                    if not _seg_layer_ok(px, py, mx, my, net_code, pcbnew.F_Cu):
                        continue
                    if _seg_layer_ok(mx, my, tx, ty, net_code, pcbnew.F_Cu):
                        for ax, ay, bx, by in [(px, py, mx, my), (mx, my, tx, ty)]:
                            trk = pcbnew.PCB_TRACK(board)
                            trk.SetStart(pcbnew.VECTOR2I(pcbnew.FromMM(ax), pcbnew.FromMM(ay)))
                            trk.SetEnd(pcbnew.VECTOR2I(pcbnew.FromMM(bx), pcbnew.FromMM(by)))
                            trk.SetWidth(pcbnew.FromMM(0.10))
                            trk.SetLayer(pcbnew.F_Cu)
                            trk.SetNetCode(net_code)
                            board.Add(trk)
                            tracks_info.append((ax, ay, bx, by, 0.05, net_code, pcbnew.F_Cu))
                        connected_pads.append((px, py, net_code))
                        linked = True
                        break
                    for m2x, m2y in [(tx, my), (mx, ty)]:
                        if _seg_layer_ok(mx, my, m2x, m2y, net_code, pcbnew.F_Cu) and _seg_layer_ok(m2x, m2y, tx, ty, net_code, pcbnew.F_Cu):
                            for ax, ay, bx, by in [(px, py, mx, my), (mx, my, m2x, m2y), (m2x, m2y, tx, ty)]:
                                trk = pcbnew.PCB_TRACK(board)
                                trk.SetStart(pcbnew.VECTOR2I(pcbnew.FromMM(ax), pcbnew.FromMM(ay)))
                                trk.SetEnd(pcbnew.VECTOR2I(pcbnew.FromMM(bx), pcbnew.FromMM(by)))
                                trk.SetWidth(pcbnew.FromMM(0.10))
                                trk.SetLayer(pcbnew.F_Cu)
                                trk.SetNetCode(net_code)
                                board.Add(trk)
                                tracks_info.append((ax, ay, bx, by, 0.05, net_code, pcbnew.F_Cu))
                            connected_pads.append((px, py, net_code))
                            linked = True
                            break
                    if linked:
                        break
                if linked:
                    break
            if not linked:
                still_unplaced.append((ref, pnum, px, py, pw, ph, net_code))
        unplaced_pads = still_unplaced

    # Third pass: for any remaining unplaced GND pad, hop on F.Cu to a nearby open coordinate (mx, my) within 2.5 mm and drop a 0.40/0.20 mm GND via there, then run one final linking pass!
    still_after_hop = []
    for ref, pnum, px, py, pw, ph, net_code in unplaced_pads:
        placed_hop = False
        for dist_h in (0.50, 0.65, 0.85, 1.05, 1.30, 1.60, 1.95, 2.35):
            if placed_hop:
                break
            for ang_i in range(16):
                theta = ang_i * (2.0 * math.pi / 16.0)
                vx = round(px + dist_h * math.cos(theta), 3)
                vy = round(py + dist_h * math.sin(theta), 3)
                if not _via_clear(vx, vy, ref, pnum, net_code):
                    continue
                if _seg_layer_ok(px, py, vx, vy, net_code, pcbnew.F_Cu):
                    _add_pwr_via(vx, vy, net_code, px, py)
                    added += 1
                    connected_pads.append((px, py, net_code))
                    placed_hop = True
                    break
                for mx, my in [(vx, py), (px, vy)]:
                    if _seg_layer_ok(px, py, mx, my, net_code, pcbnew.F_Cu) and _seg_layer_ok(mx, my, vx, vy, net_code, pcbnew.F_Cu):
                        trk = pcbnew.PCB_TRACK(board)
                        trk.SetStart(pcbnew.VECTOR2I(pcbnew.FromMM(px), pcbnew.FromMM(py)))
                        trk.SetEnd(pcbnew.VECTOR2I(pcbnew.FromMM(mx), pcbnew.FromMM(my)))
                        trk.SetWidth(pcbnew.FromMM(0.10))
                        trk.SetLayer(pcbnew.F_Cu)
                        trk.SetNetCode(net_code)
                        board.Add(trk)
                        tracks_info.append((px, py, mx, my, 0.05, net_code, pcbnew.F_Cu))
                        _add_pwr_via(vx, vy, net_code, mx, my)
                        added += 1
                        connected_pads.append((px, py, net_code))
                        placed_hop = True
                        break
                if placed_hop:
                    break
        if not placed_hop:
            still_after_hop.append((ref, pnum, px, py, pw, ph, net_code))
    # Also connect any open signal net (e.g. /HFXO_XC2, /PCA9306_EN, /USB_D_N) BEFORE placing the dense GND stitching grid so signal paths aren't boxed in by stitching vias!
    for snet_name, sx_a, sy_a, sx_b, sy_b in [
        ("/HFXO_XC2", 129.30, 88.70, 132.90, 89.50),
        ("/PCA9306_EN", 139.55, 97.95, 140.75, 98.40),
        ("/USB_D_N", 131.15, 111.20, 128.85, 111.20),
    ]:
        sn_obj = board.FindNet(snet_name) or board.FindNet(snet_name.lstrip("/"))
        if not sn_obj:
            continue
        snet = sn_obj.GetNetCode()
        s_targets = [
            (sx_b, sy_b)
        ] + [
            (x1, y1) for x1, y1, _x2, _y2, _tr, tnet, tlay in tracks_info if tnet == snet and tlay == pcbnew.F_Cu and math.hypot(x1 - sx_a, y1 - sy_a) > 0.65
        ] + [
            (x2, y2) for _x1, _y1, x2, y2, _tr, tnet, tlay in tracks_info if tnet == snet and tlay == pcbnew.F_Cu and math.hypot(x2 - sx_a, y2 - sy_a) > 0.65
        ]
        step_g = 0.06
        visited = {(0, 0): None}
        queue = [(0, 0)]
        found_goal = None
        via_spots_a = []
        q_idx = 0
        while q_idx < len(queue) and q_idx < 16000 and found_goal is None:
            ix, iy = queue[q_idx]
            q_idx += 1
            cx = round(sx_a + ix * step_g, 3)
            cy = round(sy_a + iy * step_g, 3)
            if (ix != 0 or iy != 0) and len(via_spots_a) < 35 and _via_clear(cx, cy, "SIGA", "0", snet):
                if all(math.hypot(cx - vx0, cy - vy0) >= 0.18 for _n0, (vx0, vy0) in via_spots_a):
                    via_spots_a.append(((ix, iy), (cx, cy)))
            for tx_s, ty_s in s_targets:
                if math.hypot(tx_s - cx, ty_s - cy) <= 0.30 and _seg_layer_ok(cx, cy, tx_s, ty_s, snet, pcbnew.F_Cu):
                    found_goal = ((ix, iy), (tx_s, ty_s))
                    break
            if found_goal is not None:
                break
            for dx_i, dy_i in [(-1, 0), (1, 0), (0, -1), (0, 1), (-1, -1), (-1, 1), (1, -1), (1, 1)]:
                nx_i, ny_i = ix + dx_i, iy + dy_i
                if (nx_i, ny_i) in visited or abs(nx_i) > 95 or abs(ny_i) > 95:
                    continue
                nx_mm = round(sx_a + nx_i * step_g, 3)
                ny_mm = round(sy_a + ny_i * step_g, 3)
                if _seg_layer_ok(cx, cy, nx_mm, ny_mm, snet, pcbnew.F_Cu):
                    visited[(nx_i, ny_i)] = (ix, iy)
                    queue.append((nx_i, ny_i))
        if found_goal is not None:
            cur_node, (tx, ty) = found_goal
            pts_path = [(tx, ty)]
            while cur_node is not None:
                pts_path.append((round(sx_a + cur_node[0] * step_g, 3), round(sy_a + cur_node[1] * step_g, 3)))
                cur_node = visited[cur_node]
            pts_path.reverse()
            for s_i in range(len(pts_path) - 1):
                ax_p, ay_p = pts_path[s_i]
                bx_p, by_p = pts_path[s_i + 1]
                trk = pcbnew.PCB_TRACK(board)
                trk.SetStart(pcbnew.VECTOR2I(pcbnew.FromMM(ax_p), pcbnew.FromMM(ay_p)))
                trk.SetEnd(pcbnew.VECTOR2I(pcbnew.FromMM(bx_p), pcbnew.FromMM(by_p)))
                trk.SetWidth(pcbnew.FromMM(0.09))
                trk.SetLayer(pcbnew.F_Cu)
                trk.SetNetCode(snet)
                board.Add(trk)
                tracks_info.append((ax_p, ay_p, bx_p, by_p, 0.045, snet, pcbnew.F_Cu))
        else:
            visited_b = {(0, 0): None}
            queue_b = [(0, 0)]
            via_spots_b = []
            if _via_clear(sx_b, sy_b, "SIGB", "0", snet):
                via_spots_b.append(((0, 0), (sx_b, sy_b)))
            qb_idx = 0
            while qb_idx < len(queue_b) and qb_idx < 4000 and len(via_spots_b) < 25:
                ix, iy = queue_b[qb_idx]
                qb_idx += 1
                cx = round(sx_b + ix * step_g, 3)
                cy = round(sy_b + iy * step_g, 3)
                if (ix != 0 or iy != 0) and _via_clear(cx, cy, "SIGB", "0", snet):
                    if all(math.hypot(cx - vx0, cy - vy0) >= 0.20 for _n0, (vx0, vy0) in via_spots_b):
                        via_spots_b.append(((ix, iy), (cx, cy)))
                for dx_i, dy_i in [(-1, 0), (1, 0), (0, -1), (0, 1), (-1, -1), (-1, 1), (1, -1), (1, 1)]:
                    nx_i, ny_i = ix + dx_i, iy + dy_i
                    if (nx_i, ny_i) in visited_b or abs(nx_i) > 40 or abs(ny_i) > 40:
                        continue
                    nx_mm = round(sx_b + nx_i * step_g, 3)
                    ny_mm = round(sy_b + ny_i * step_g, 3)
                    if _seg_layer_ok(cx, cy, nx_mm, ny_mm, snet, pcbnew.F_Cu):
                        visited_b[(nx_i, ny_i)] = (ix, iy)
                        queue_b.append((nx_i, ny_i))
            bridged_via = False
            for node_a, (vxa, vya) in via_spots_a:
                if bridged_via:
                    break
                for node_b, (vxb, vyb) in via_spots_b:
                    if math.hypot(vxa - vxb, vya - vyb) < 0.51:
                        continue
                    for hop_lay in (pcbnew.B_Cu, pcbnew.In2_Cu, pcbnew.In1_Cu):
                        hop_pts = None
                        if _seg_layer_ok(vxa, vya, vxb, vyb, snet, hop_lay):
                            hop_pts = [(vxa, vya), (vxb, vyb)]
                        else:
                            for mhx, mhy in [(vxa, vyb), (vxb, vya)]:
                                if _seg_layer_ok(vxa, vya, mhx, mhy, snet, hop_lay) and _seg_layer_ok(mhx, mhy, vxb, vyb, snet, hop_lay):
                                    hop_pts = [(vxa, vya), (mhx, mhy), (vxb, vyb)]
                                    break
                        if hop_pts is not None:
                            cur_a = node_a
                            pts_a = []
                            while cur_a is not None:
                                pts_a.append((round(sx_a + cur_a[0] * step_g, 3), round(sy_a + cur_a[1] * step_g, 3)))
                                cur_a = visited[cur_a]
                            pts_a.reverse()
                            for s_i in range(len(pts_a) - 1):
                                ax_p, ay_p = pts_a[s_i]
                                bx_p, by_p = pts_a[s_i + 1]
                                trk = pcbnew.PCB_TRACK(board)
                                trk.SetStart(pcbnew.VECTOR2I(pcbnew.FromMM(ax_p), pcbnew.FromMM(ay_p)))
                                trk.SetEnd(pcbnew.VECTOR2I(pcbnew.FromMM(bx_p), pcbnew.FromMM(by_p)))
                                trk.SetWidth(pcbnew.FromMM(0.09))
                                trk.SetLayer(pcbnew.F_Cu)
                                trk.SetNetCode(snet)
                                board.Add(trk)
                                tracks_info.append((ax_p, ay_p, bx_p, by_p, 0.045, snet, pcbnew.F_Cu))
                            _add_pwr_via(vxa, vya, snet)
                            cur_b = node_b
                            pts_b = []
                            while cur_b is not None:
                                pts_b.append((round(sx_b + cur_b[0] * step_g, 3), round(sy_b + cur_b[1] * step_g, 3)))
                                cur_b = visited_b[cur_b]
                            pts_b.reverse()
                            for s_i in range(len(pts_b) - 1):
                                ax_p, ay_p = pts_b[s_i]
                                bx_p, by_p = pts_b[s_i + 1]
                                trk = pcbnew.PCB_TRACK(board)
                                trk.SetStart(pcbnew.VECTOR2I(pcbnew.FromMM(ax_p), pcbnew.FromMM(ay_p)))
                                trk.SetEnd(pcbnew.VECTOR2I(pcbnew.FromMM(bx_p), pcbnew.FromMM(by_p)))
                                trk.SetWidth(pcbnew.FromMM(0.09))
                                trk.SetLayer(pcbnew.F_Cu)
                                trk.SetNetCode(snet)
                                board.Add(trk)
                                tracks_info.append((ax_p, ay_p, bx_p, by_p, 0.045, snet, pcbnew.F_Cu))
                            _add_pwr_via(vxb, vyb, snet)
                            for s_i in range(len(hop_pts) - 1):
                                ax_p, ay_p = hop_pts[s_i]
                                bx_p, by_p = hop_pts[s_i + 1]
                                trk = pcbnew.PCB_TRACK(board)
                                trk.SetStart(pcbnew.VECTOR2I(pcbnew.FromMM(ax_p), pcbnew.FromMM(ay_p)))
                                trk.SetEnd(pcbnew.VECTOR2I(pcbnew.FromMM(bx_p), pcbnew.FromMM(by_p)))
                                trk.SetWidth(pcbnew.FromMM(0.09))
                                trk.SetLayer(hop_lay)
                                trk.SetNetCode(snet)
                                board.Add(trk)
                                tracks_info.append((ax_p, ay_p, bx_p, by_p, 0.045, snet, hop_lay))
                            bridged_via = True
                            break
                    if bridged_via:
                        break
            if not bridged_via:
                print(f"UNPLACED_SIG_NET {snet_name} ({sx_a:.3f},{sy_a:.3f})->({sx_b:.3f},{sy_b:.3f})")

    # Now connect any remaining unplaced GND pads BEFORE placing the 2mm background stitching grid
    for ref, pnum, px, py, pw, ph, net_code in still_after_hop:
        same_targets = [
            (ovx, ovy) for ovx, ovy, _ovr, onet in vias_info if onet == net_code
        ] + [
            (cpx, cpy) for cpx, cpy, cnet in connected_pads if cnet == net_code
        ] + [
            (x1, y1) for x1, y1, _x2, _y2, _tr, tnet, tlay in tracks_info if tnet == net_code and tlay == pcbnew.F_Cu
        ] + [
            (x2, y2) for _x1, _y1, x2, y2, _tr, tnet, tlay in tracks_info if tnet == net_code and tlay == pcbnew.F_Cu
        ]
        same_targets.sort(key=lambda pt: math.hypot(pt[0] - px, pt[1] - py))
        linked_final = False
        for tx, ty in same_targets[:12]:
            if math.hypot(tx - px, ty - py) > 3.2:
                continue
            if _seg_layer_ok(px, py, tx, ty, net_code, pcbnew.F_Cu):
                trk = pcbnew.PCB_TRACK(board)
                trk.SetStart(pcbnew.VECTOR2I(pcbnew.FromMM(px), pcbnew.FromMM(py)))
                trk.SetEnd(pcbnew.VECTOR2I(pcbnew.FromMM(tx), pcbnew.FromMM(ty)))
                trk.SetWidth(pcbnew.FromMM(0.10))
                trk.SetLayer(pcbnew.F_Cu)
                trk.SetNetCode(net_code)
                board.Add(trk)
                tracks_info.append((px, py, tx, ty, 0.05, net_code, pcbnew.F_Cu))
                connected_pads.append((px, py, net_code))
                linked_final = True
                break
        if not linked_final:
            step_g = 0.05
            target_set = [(tx, ty) for tx, ty in same_targets[:32] if math.hypot(tx - px, ty - py) <= 5.5]
            visited = {(0, 0): None}
            queue = [(0, 0)]
            found_goal = None
            found_via_spot = None
            q_idx = 0
            while q_idx < len(queue) and q_idx < 10000 and found_goal is None and found_via_spot is None:
                ix, iy = queue[q_idx]
                q_idx += 1
                cx = round(px + ix * step_g, 3)
                cy = round(py + iy * step_g, 3)
                if (ix != 0 or iy != 0) and _via_clear(cx, cy, ref, pnum, net_code):
                    found_via_spot = ((ix, iy), (cx, cy))
                    break
                for tx, ty in target_set:
                    if math.hypot(tx - cx, ty - cy) <= 0.30 and _seg_layer_ok(cx, cy, tx, ty, net_code, pcbnew.F_Cu):
                        found_goal = ((ix, iy), (tx, ty))
                        break
                if found_goal is not None:
                    break
                for dx_i, dy_i in [(-1, 0), (1, 0), (0, -1), (0, 1), (-1, -1), (-1, 1), (1, -1), (1, 1)]:
                    nx_i, ny_i = ix + dx_i, iy + dy_i
                    if (nx_i, ny_i) in visited or abs(nx_i) > 75 or abs(ny_i) > 75:
                        continue
                    nx_mm = round(px + nx_i * step_g, 3)
                    ny_mm = round(py + ny_i * step_g, 3)
                    if _seg_layer_ok(cx, cy, nx_mm, ny_mm, net_code, pcbnew.F_Cu):
                        visited[(nx_i, ny_i)] = (ix, iy)
                        queue.append((nx_i, ny_i))
            if found_via_spot is not None:
                cur_node, (vx_s, vy_s) = found_via_spot
                pts_path = []
                while cur_node is not None:
                    pts_path.append((round(px + cur_node[0] * step_g, 3), round(py + cur_node[1] * step_g, 3)))
                    cur_node = visited[cur_node]
                pts_path.reverse()
                for s_i in range(len(pts_path) - 1):
                    ax_p, ay_p = pts_path[s_i]
                    bx_p, by_p = pts_path[s_i + 1]
                    trk = pcbnew.PCB_TRACK(board)
                    trk.SetStart(pcbnew.VECTOR2I(pcbnew.FromMM(ax_p), pcbnew.FromMM(ay_p)))
                    trk.SetEnd(pcbnew.VECTOR2I(pcbnew.FromMM(bx_p), pcbnew.FromMM(by_p)))
                    trk.SetWidth(pcbnew.FromMM(0.09))
                    trk.SetLayer(pcbnew.F_Cu)
                    trk.SetNetCode(net_code)
                    board.Add(trk)
                    tracks_info.append((ax_p, ay_p, bx_p, by_p, 0.045, net_code, pcbnew.F_Cu))
                _add_pwr_via(vx_s, vy_s, net_code)
                added += 1
                connected_pads.append((px, py, net_code))
                linked_final = True
            elif found_goal is not None:
                cur_node, (tx, ty) = found_goal
                pts_path = [(tx, ty)]
                while cur_node is not None:
                    pts_path.append((round(px + cur_node[0] * step_g, 3), round(py + cur_node[1] * step_g, 3)))
                    cur_node = visited[cur_node]
                pts_path.reverse()
                for s_i in range(len(pts_path) - 1):
                    ax_p, ay_p = pts_path[s_i]
                    bx_p, by_p = pts_path[s_i + 1]
                    trk = pcbnew.PCB_TRACK(board)
                    trk.SetStart(pcbnew.VECTOR2I(pcbnew.FromMM(ax_p), pcbnew.FromMM(ay_p)))
                    trk.SetEnd(pcbnew.VECTOR2I(pcbnew.FromMM(bx_p), pcbnew.FromMM(by_p)))
                    trk.SetWidth(pcbnew.FromMM(0.09))
                    trk.SetLayer(pcbnew.F_Cu)
                    trk.SetNetCode(net_code)
                    board.Add(trk)
                    tracks_info.append((ax_p, ay_p, bx_p, by_p, 0.045, net_code, pcbnew.F_Cu))
                connected_pads.append((px, py, net_code))
                linked_final = True
        if not linked_final:
            print(f"UNPLACED_GND_PAD {ref}.{pnum} ({px:.3f}, {py:.3f}) visited={len(visited)}")

    # Finally add GCPW stitching via fence along the F.Cu RF feed trace + dense GND plane stitching grid AFTER all signal and pad escapes are placed
    stitch_pts = [
        (130.50, 89.70), (131.50, 89.70), (132.50, 89.70), (133.10, 89.70),
        (130.50, 91.30), (131.50, 91.30), (132.50, 91.30), (133.50, 91.30), (134.50, 91.30),
        (133.10, 88.50), (133.10, 87.50), (133.10, 86.50), (133.10, 85.50), (133.10, 84.50), (133.10, 83.50), (133.10, 82.50),
        (134.60, 88.50), (134.60, 87.50), (134.60, 86.50), (134.60, 85.50), (134.60, 84.50), (134.60, 83.80),
        (135.00, 84.10),
    ]
    for sx_i in range(117, 144, 2):
        for sy_i in range(82, 119, 2):
            stitch_pts.append((float(sx_i), float(sy_i)))
            stitch_pts.append((float(sx_i) + 1.0, float(sy_i) + 1.0))
    for gvx, gvy in stitch_pts:
        if _via_clear(gvx, gvy, "GCPW", "0", gnd_code):
            _add_pwr_via(gvx, gvy, gnd_code)
            added += 1
    return added


def _fix_drc_residuals(board: "pcbnew.BOARD") -> None:
    """Resolve residual post-autoroute clearances, dangling vias, and unrouted pins."""
    def _add_seg(netname: str, x1: float, y1: float, x2: float, y2: float, layer: int, width: float = 0.10) -> None:
        net = board.FindNet(netname)
        if not net:
            return
        t = pcbnew.PCB_TRACK(board)
        t.SetStart(pcbnew.VECTOR2I(pcbnew.FromMM(x1), pcbnew.FromMM(y1)))
        t.SetEnd(pcbnew.VECTOR2I(pcbnew.FromMM(x2), pcbnew.FromMM(y2)))
        t.SetWidth(pcbnew.FromMM(width))
        t.SetLayer(layer)
        t.SetNetCode(net.GetNetCode())
        board.Add(t)

    def _add_via(netname: str, vx: float, vy: float) -> None:
        net = board.FindNet(netname)
        if not net:
            return
        v = pcbnew.PCB_VIA(board)
        v.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(vx), pcbnew.FromMM(vy)))
        v.SetWidth(pcbnew.FromMM(0.50))
        v.SetDrill(pcbnew.FromMM(0.30))
        v.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu)
        v.SetNetCode(net.GetNetCode())
        board.Add(v)

    # 1. Nudge specific Freerouting vertices with < 0.090 mm clearance
    nudges = [
        ("/DECUSB", pcbnew.B_Cu, 122.9222, 88.485, 0.0, -0.035),
        ("/DECUSB", pcbnew.B_Cu, 123.0486, 88.6114, 0.0, -0.035),
        ("/USB_CC1", pcbnew.F_Cu, 128.5045, 111.6211, -0.025, 0.0),
        ("/USB_CC1", pcbnew.F_Cu, 128.4751, 111.5917, -0.015, 0.0),
        ("/IMU_INT1_P0.04", pcbnew.F_Cu, 124.150, 91.520, 0.0, 0.100),
        ("/ADXL_INT1_P0.06", pcbnew.F_Cu, 124.150, 92.400, 0.0, -0.030),
        ("/SPI4_CS_IMU_N_P0.11", pcbnew.F_Cu, 124.580, 93.000, -0.025, 0.175),
        ("/SPI4_CS_IMU_N_P0.11", pcbnew.In1_Cu, 124.580, 93.000, -0.025, 0.175),
        ("/QSPI_IO2_WP_P0.15", pcbnew.F_Cu, 125.300, 93.000, 0.040, 0.228),
        ("/QSPI_IO2_WP_P0.15", pcbnew.In1_Cu, 125.300, 93.000, 0.040, 0.228),
        ("/PMIC_NTC", pcbnew.In1_Cu, 126.1617, 110.2159, -0.312, 0.0),
        ("/SPI4_CS_IMU_N_P0.11", pcbnew.F_Cu, 124.1, 94.3, -0.021, 0.0),
        ("/USB_D_P", pcbnew.F_Cu, 133.6313, 112.1881, 0.035, 0.0),
        ("/USB_D_P", pcbnew.F_Cu, 133.6313, 113.8618, 0.035, 0.0),
    ]
    for trk in list(board.GetTracks()):
        if trk.GetClass() == "PCB_VIA":
            if trk.GetNetname() == "/SPI4_CS_IMU_N_P0.11":
                vp = trk.GetPosition()
                if math.hypot(pcbnew.ToMM(vp.x) - 124.580, pcbnew.ToMM(vp.y) - 93.000) < 0.06:
                    trk.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(124.555), pcbnew.FromMM(93.175)))
            elif trk.GetNetname() == "/QSPI_IO2_WP_P0.15":
                vp = trk.GetPosition()
                if math.hypot(pcbnew.ToMM(vp.x) - 125.300, pcbnew.ToMM(vp.y) - 93.000) < 0.06:
                    trk.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(125.340), pcbnew.FromMM(93.228)))
            continue
        nname = trk.GetNetname()
        lay = trk.GetLayer()
        s = trk.GetStart()
        e = trk.GetEnd()
        sx, sy = pcbnew.ToMM(s.x), pcbnew.ToMM(s.y)
        ex, ey = pcbnew.ToMM(e.x), pcbnew.ToMM(e.y)
        # Remove cramped /USB_D_P In2.Cu segments between QSPI_IO2_WP and QSPI_SCK vias so A* can route cleanly around them
        if nname == "/USB_D_P" and lay == pcbnew.In2_Cu and 125.25 <= sx <= 125.75 and 92.25 <= sy <= 94.40 and 125.25 <= ex <= 125.75 and 92.25 <= ey <= 94.40:
            board.Remove(trk)
            continue
        if nname == "/QSPI_IO2_WP_P0.15" and lay == pcbnew.F_Cu and 125.25 <= sx <= 125.40 and 92.95 <= sy <= 94.35:
            board.Remove(trk)
            continue
        for nn, nl, tx, ty, dx, dy in nudges:
            if nname == nn and lay == nl:
                if math.hypot(sx - tx, sy - ty) < 0.025:
                    trk.SetStart(pcbnew.VECTOR2I(pcbnew.FromMM(sx + dx), pcbnew.FromMM(sy + dy)))
                    if nn in ("/USB_CC1", "/SPI4_CS_IMU_N_P0.11", "/IMU_INT1_P0.04", "/ADXL_INT1_P0.06", "/QSPI_IO2_WP_P0.15"):
                        trk.SetWidth(pcbnew.FromMM(0.090))
                    break
        for nn, nl, tx, ty, dx, dy in nudges:
            if nname == nn and lay == nl:
                if math.hypot(ex - tx, ey - ty) < 0.025:
                    trk.SetEnd(pcbnew.VECTOR2I(pcbnew.FromMM(ex + dx), pcbnew.FromMM(ey + dy)))
                    if nn in ("/USB_CC1", "/SPI4_CS_IMU_N_P0.11", "/IMU_INT1_P0.04", "/ADXL_INT1_P0.06", "/QSPI_IO2_WP_P0.15"):
                        trk.SetWidth(pcbnew.FromMM(0.090))
                    break

    # 2. Obstacle-aware 0.10 mm grid A* router for remaining unconnected items
    import heapq
    STEP = 0.10
    LAYERS = (pcbnew.F_Cu, pcbnew.In2_Cu, pcbnew.B_Cu)

    def _snap(v: float) -> int:
        return int(round(v / STEP))

    def _collect_obstacles(self_nc: int):
        pads_obs = []
        for fp in board.GetFootprints():
            for p in fp.Pads():
                if p.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH:
                    pos = p.GetPosition()
                    pads_obs.append((pcbnew.ToMM(pos.x), pcbnew.ToMM(pos.y), pcbnew.ToMM(p.GetDrillSize().x) / 2.0, pcbnew.ToMM(p.GetDrillSize().y) / 2.0, -1, True))
                    continue
                if p.GetNetCode() == self_nc:
                    continue
                pos = p.GetPosition()
                sz = p.GetSize()
                is_th = p.GetAttribute() == pcbnew.PAD_ATTRIB_PTH
                pads_obs.append((pcbnew.ToMM(pos.x), pcbnew.ToMM(pos.y), pcbnew.ToMM(sz.x) / 2.0, pcbnew.ToMM(sz.y) / 2.0, p.GetNetCode(), is_th))
        vias_obs = []
        same_vias = []
        trks_obs = {l: [] for l in LAYERS + (pcbnew.In1_Cu,)}
        for t in board.GetTracks():
            if t.GetClass() == "PCB_VIA":
                vp = t.GetPosition()
                if t.GetNetCode() == self_nc:
                    same_vias.append((pcbnew.ToMM(vp.x), pcbnew.ToMM(vp.y)))
                else:
                    vias_obs.append((pcbnew.ToMM(vp.x), pcbnew.ToMM(vp.y), pcbnew.ToMM(t.GetWidth(pcbnew.F_Cu)) / 2.0))
                continue
            if t.GetNetCode() == self_nc:
                continue
            if t.GetLayer() in trks_obs:
                s, e = t.GetStart(), t.GetEnd()
                trks_obs[t.GetLayer()].append((pcbnew.ToMM(s.x), pcbnew.ToMM(s.y), pcbnew.ToMM(e.x), pcbnew.ToMM(e.y), pcbnew.ToMM(t.GetWidth()) / 2.0))
        return pads_obs, vias_obs, same_vias, trks_obs

    def _pt_clear(x: float, y: float, li: int, is_via: bool, pads_obs, vias_obs, same_vias, trks_obs, sx_mm: float = 0.0, sy_mm: float = 0.0, gx_mm: float = 0.0, gy_mm: float = 0.0) -> bool:
        if not (116.6 <= x <= 143.4 and 81.6 <= y <= 118.4):
            return False
        if x >= 135.75 and y <= 89.25:
            return False
        r = 0.25 if is_via else 0.048
        clr = 0.094
        near_endpoint = (math.hypot(x - sx_mm, y - sy_mm) < 0.62) or (math.hypot(x - gx_mm, y - gy_mm) < 0.62)
        for ovx, ovy, ovr in vias_obs:
            if math.hypot(x - ovx, y - ovy) < r + ovr + clr:
                return False
        if is_via:
            for svx, svy in same_vias:
                if math.hypot(x - svx, y - svy) < 0.52:
                    return False
        if not near_endpoint or is_via:
            for px, py, pw, ph, _pn, is_th in pads_obs:
                if is_via or is_th or li == 0:
                    dx_g = max(0.0, abs(x - px) - pw)
                    dy_g = max(0.0, abs(y - py) - ph)
                    if math.hypot(dx_g, dy_g) < r + clr:
                        return False
        check_layers = (pcbnew.F_Cu, pcbnew.In1_Cu, pcbnew.In2_Cu, pcbnew.B_Cu) if is_via else (LAYERS[li],)
        for lay in check_layers:
            for x1, y1, x2, y2, tr in trks_obs[lay]:
                if _seg_dist(x, y, x1, y1, x2, y2) < r + tr + clr:
                    return False
        return True

    def _astar_route(netname: str, sx_mm: float, sy_mm: float, sli: int, gx_mm: float, gy_mm: float, gli: int) -> bool:
        net = board.FindNet(netname)
        if not net:
            return False
        nc = net.GetNetCode()
        pads_obs, vias_obs, same_vias, trks_obs = _collect_obstacles(nc)
        sx_i, sy_i = _snap(sx_mm), _snap(sy_mm)
        gx_i, gy_i = _snap(gx_mm), _snap(gy_mm)
        start = (sx_i, sy_i, sli)
        goal = (gx_i, gy_i, gli)
        pq = [(abs(gx_i - sx_i) + abs(gy_i - sy_i), 0.0, start)]
        came = {start: None}
        gscore = {start: 0.0}
        visited = set()
        iters = 0
        while pq and iters < 60000:
            iters += 1
            _, cost, cur = heapq.heappop(pq)
            if cur in visited:
                continue
            visited.add(cur)
            cx, cy, cli = cur
            if cur == goal or (cli == gli and abs(cx - gx_i) <= 1 and abs(cy - gy_i) <= 1):
                if cur != goal:
                    came[goal] = cur
                    cur = goal
                path = []
                while cur is not None:
                    path.append(cur)
                    cur = came[cur]
                path.reverse()
                # Emit segments and vias (snapping exact start/end)
                pts_mm = [(sx_mm, sy_mm, sli)] + [(px * STEP, py * STEP, pli) for px, py, pli in path[1:-1]] + [(gx_mm, gy_mm, gli)]
                for (ax, ay, al), (bx, by, bl) in zip(pts_mm, pts_mm[1:]):
                    if al != bl:
                        _add_via(netname, ax, ay)
                    elif math.hypot(bx - ax, by - ay) > 0.005:
                        _add_seg(netname, ax, ay, bx, by, LAYERS[al], 0.090)
                print(f"ASTAR_OK {netname} iters={iters} steps={len(pts_mm)}")
                return True
            # Planar moves (orthogonal + 45-degree diagonals to escape 0.40 mm BGA/aQFN pitch)
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
                nx, ny = cx + dx, cy + dy
                nxt = (nx, ny, cli)
                if nxt in visited:
                    continue
                if (nx, ny, cli) != goal and not _pt_clear(nx * STEP, ny * STEP, cli, False, pads_obs, vias_obs, same_vias, trks_obs, sx_mm, sy_mm, gx_mm, gy_mm):
                    continue
                ncost = cost + (1.414 if (dx != 0 and dy != 0) else 1.0)
                if ncost < gscore.get(nxt, 1e18):
                    gscore[nxt] = ncost
                    came[nxt] = cur
                    heapq.heappush(pq, (ncost + math.hypot(gx_i - nx, gy_i - ny), ncost, nxt))
            # Layer switch via
            if _pt_clear(cx * STEP, cy * STEP, cli, True, pads_obs, vias_obs, same_vias, trks_obs, sx_mm, sy_mm, gx_mm, gy_mm):
                for nli in (0, 1, 2):
                    if nli == cli:
                        continue
                    nxt = (cx, cy, nli)
                    if nxt in visited:
                        continue
                    ncost = cost + 8.0
                    if ncost < gscore.get(nxt, 1e18):
                        gscore[nxt] = ncost
                        came[nxt] = cur
                        heapq.heappush(pq, (ncost + abs(gx_i - cx) + abs(gy_i - cy), ncost, nxt))
        print(f"ASTAR_FAIL {netname} iters={iters}")
        return False

    # Connect U2.6 -> U2.EP on F.Cu (inside U2 package) and route remaining items
    _add_seg("/GND", 121.100, 109.250, 122.100, 109.250, pcbnew.F_Cu, 0.15)
    _astar_route("/GND", 119.950, 110.200, 0, 121.100, 109.250, 0)
    _astar_route("/GND", 123.700, 91.500, 0, 124.200, 89.900, 0)
    _astar_route("/GND", 128.100, 111.600, 0, 128.850, 111.600, 0)
    _astar_route("/GND", 128.850, 111.600, 0, 131.150, 111.600, 0)
    _add_seg("/QSPI_IO2_WP_P0.15", 125.300, 94.300, 125.300, 93.700, pcbnew.F_Cu, 0.090)
    _add_seg("/QSPI_IO2_WP_P0.15", 125.300, 93.700, 125.340, 93.220, pcbnew.F_Cu, 0.090)
    _astar_route("/USB_D_P", 125.305, 94.3251, 1, 125.700, 92.2830, 1)
    # Escape U2.16 (/PMIC_VSET2) rightward, drop via in open pocket (125.950, 110.780), A* on B.Cu to R2.1's B.Cu pad/track
    _add_seg("/PMIC_VSET2", 125.250, 110.900, 125.950, 110.780, pcbnew.F_Cu, 0.090)
    _add_via("/PMIC_VSET2", 125.950, 110.780)
    _astar_route("/PMIC_VSET2", 125.950, 110.780, 2, 118.5852, 110.6648, 2)
    # Route U1.T2 (/GND) past nudged V2 (/IMU_INT1_P0.04) directly to F.Cu /GND trunk at (124.800, 90.450)
    _add_seg("/GND", 123.700, 91.500, 123.950, 91.430, pcbnew.F_Cu, 0.090)
    _add_seg("/GND", 123.950, 91.430, 124.250, 91.402, pcbnew.F_Cu, 0.090)
    _add_seg("/GND", 124.250, 91.402, 124.450, 91.350, pcbnew.F_Cu, 0.090)
    _add_seg("/GND", 124.450, 91.350, 124.750, 91.150, pcbnew.F_Cu, 0.090)
    _add_seg("/GND", 124.750, 91.150, 124.800, 91.000, pcbnew.F_Cu, 0.090)
    _add_seg("/GND", 124.800, 91.000, 124.800, 90.450, pcbnew.F_Cu, 0.090)
    # Escape U1.AD2 & U1.AF2 between Via [/ADXL_INT1] (125.15,92.28) and Via [/QSPI_IO2_WP] (125.315,93.210); route AF2 before AD2
    _add_seg("/ADXL_INT2_P0.07", 123.700, 93.100, 124.100, 92.630, pcbnew.F_Cu, 0.090)
    _add_seg("/ADXL_INT2_P0.07", 124.100, 92.630, 124.560, 92.570, pcbnew.F_Cu, 0.090)
    _add_seg("/ADXL_INT2_P0.07", 124.560, 92.570, 124.980, 92.663, pcbnew.F_Cu, 0.090)
    _add_seg("/ADXL_INT2_P0.07", 124.980, 92.663, 125.220, 92.666, pcbnew.F_Cu, 0.090)
    _add_seg("/ADXL_INT2_P0.07", 125.220, 92.666, 125.600, 92.550, pcbnew.F_Cu, 0.090)
    _add_seg("/ADXL_INT2_P0.07", 125.600, 92.550, 126.050, 92.150, pcbnew.F_Cu, 0.090)
    _add_seg("/I2C0_SCL_1V8_P1.03", 123.700, 93.500, 124.150, 93.420, pcbnew.F_Cu, 0.090)
    _add_seg("/I2C0_SCL_1V8_P1.03", 124.150, 93.420, 124.150, 92.855, pcbnew.F_Cu, 0.090)
    _add_seg("/I2C0_SCL_1V8_P1.03", 124.150, 92.855, 124.540, 92.780, pcbnew.F_Cu, 0.090)
    _add_seg("/I2C0_SCL_1V8_P1.03", 124.540, 92.780, 124.980, 92.853, pcbnew.F_Cu, 0.090)
    _add_seg("/I2C0_SCL_1V8_P1.03", 124.980, 92.853, 125.245, 92.852, pcbnew.F_Cu, 0.090)
    _add_seg("/I2C0_SCL_1V8_P1.03", 125.245, 92.852, 125.750, 92.700, pcbnew.F_Cu, 0.090)
    _add_seg("/I2C0_SCL_1V8_P1.03", 125.750, 92.700, 126.100, 92.580, pcbnew.F_Cu, 0.090)
    _add_seg("/I2C0_SCL_1V8_P1.03", 126.100, 92.580, 126.550, 92.550, pcbnew.F_Cu, 0.090)
    _astar_route("/I2C0_SCL_1V8_P1.03", 126.550, 92.550, 0, 131.6073, 98.2745, 2)
    _astar_route("/ADXL_INT2_P0.07", 126.050, 92.150, 0, 135.000, 101.925, 0)
    _astar_route("/I2C0_SCL_1V8_P1.03", 137.700, 105.500, 0, 136.818, 98.974, 2)

    # 6. Remove dangling non-power vias connected on <= 1 copper layer
    gnd_net = board.FindNet("/GND") or board.FindNet("GND")
    v18_net = board.FindNet("/VDD_1V8") or board.FindNet("VDD_1V8")
    pwr_codes = {
        gnd_net.GetNetCode() if gnd_net else -1,
        v18_net.GetNetCode() if v18_net else -1,
    }
    pad_pts = [
        (pcbnew.ToMM(p.GetPosition().x), pcbnew.ToMM(p.GetPosition().y), p.GetNetCode())
        for fp in board.GetFootprints()
        for p in fp.Pads()
        if p.GetAttribute() != pcbnew.PAD_ATTRIB_NPTH
    ]
    all_trks = list(board.GetTracks())
    for item in all_trks:
        if item.GetClass() != "PCB_VIA" or item.GetNetCode() in pwr_codes:
            continue
        vp = item.GetPosition()
        vx, vy = pcbnew.ToMM(vp.x), pcbnew.ToMM(vp.y)
        vn = item.GetNetCode()
        layers = set()
        if any(pn == vn and math.hypot(vx - px, vy - py) < 0.18 for px, py, pn in pad_pts):
            layers.add(pcbnew.F_Cu)
        for trk in all_trks:
            if trk.GetClass() == "PCB_VIA" or trk.GetNetCode() != vn:
                continue
            s, e = trk.GetStart(), trk.GetEnd()
            if (math.hypot(vx - pcbnew.ToMM(s.x), vy - pcbnew.ToMM(s.y)) < 0.08 or
                    math.hypot(vx - pcbnew.ToMM(e.x), vy - pcbnew.ToMM(e.y)) < 0.08):
                layers.add(trk.GetLayer())
        if len(layers) <= 1:
            board.Remove(item)


def _remove_dangling_vias(board: "pcbnew.BOARD") -> None:
    """Remove dangling non-power vias connected on <= 1 copper layer."""
    gnd_net = board.FindNet("/GND") or board.FindNet("GND")
    v18_net = board.FindNet("/VDD_1V8") or board.FindNet("VDD_1V8")
    pwr_codes = {
        gnd_net.GetNetCode() if gnd_net else -1,
        v18_net.GetNetCode() if v18_net else -1,
    }
    pad_pts = [
        (pcbnew.ToMM(p.GetPosition().x), pcbnew.ToMM(p.GetPosition().y), p.GetNetCode())
        for fp in board.GetFootprints()
        for p in fp.Pads()
        if p.GetAttribute() != pcbnew.PAD_ATTRIB_NPTH
    ]
    all_trks = list(board.GetTracks())
    for item in all_trks:
        if item.GetClass() != "PCB_VIA" or item.GetNetCode() in pwr_codes:
            continue
        vp = item.GetPosition()
        vx, vy = pcbnew.ToMM(vp.x), pcbnew.ToMM(vp.y)
        vn = item.GetNetCode()
        layers = set()
        if any(pn == vn and math.hypot(vx - px, vy - py) < 0.18 for px, py, pn in pad_pts):
            layers.add(pcbnew.F_Cu)
        for trk in all_trks:
            if trk.GetClass() == "PCB_VIA" or trk.GetNetCode() != vn:
                continue
            s, e = trk.GetStart(), trk.GetEnd()
            if (math.hypot(vx - pcbnew.ToMM(s.x), vy - pcbnew.ToMM(s.y)) < 0.08 or
                    math.hypot(vx - pcbnew.ToMM(e.x), vy - pcbnew.ToMM(e.y)) < 0.08):
                layers.add(trk.GetLayer())
        if len(layers) <= 1:
            board.Remove(item)


def import_ses(pcb_path: Path, ses_path: Path) -> None:
    # Normalize FreeRouting 0.75x neckdown widths (e.g. path <layer> 674 -> 900) so all imported tracks >= 0.090 mm
    # and move In2.Cu routed signal segments to In1.Cu during import (we swap In1.Cu/In2.Cu roles or move In2.Cu to B.Cu/In1.Cu? Wait: S-M4 requires In1.Cu to be the solid GND plane under F.Cu!)
    # Wait: if FreeRouting routed on In1.Cu, we want In1.Cu to have 0 signal tracks!
    # Wait: why did zone_pour_In2.Cu split earlier? Because we replaced (path In1.Cu with (path In2.Cu, which doubled the track density on In2.Cu!
    # Wait: what if we keep FreeRouting's tracks on In2.Cu, and instead route /VDD_1V8 as a net in FreeRouting OR connect /VDD_1V8 vias on In2.Cu?
    ses_text = ses_path.read_text(encoding="utf-8")
    ses_fixed = re.sub(
        r"\(path\s+(F\.Cu|In1\.Cu|In2\.Cu|B\.Cu)\s+([0-8]\d\d)\b",
        r"(path \1 900",
        ses_text,
    )
    if ses_fixed != ses_text:
        ses_path.write_text(ses_fixed, encoding="utf-8")
    else:
        ses_path.write_text(ses_text, encoding="utf-8")
    board = pcbnew.LoadBoard(str(pcb_path))
    ok = pcbnew.ImportSpecctraSES(board, str(ses_path))
    if not ok:
        raise RuntimeError(f"ImportSpecctraSES failed for {ses_path} -> {pcb_path}")
    # Enforce min 0.090 mm width on any track and >= 0.50 mm diameter / 0.30 mm drill on all vias
    min_w = pcbnew.FromMM(0.09)
    min_via_d = pcbnew.FromMM(0.50)
    for trk in board.GetTracks():
        if trk.GetClass() == "PCB_VIA":
            if trk.GetWidth() < min_via_d:
                trk.SetWidth(min_via_d)
            trk.SetDrill(pcbnew.FromMM(0.30))
        elif trk.GetWidth() < min_w:
            trk.SetWidth(min_w)
    pcbnew.SaveBoard(str(pcb_path), board)
    board = pcbnew.LoadBoard(str(pcb_path))
    added_vias = _place_post_route_gnd_vias(board)
    _remove_dangling_vias(board)
    pcbnew.SaveBoard(str(pcb_path), board)
    # Add and fill the solid F.Cu (GND), In1.Cu (GND), B.Cu (GND), and In2.Cu (VDD_1V8) copper pours
    _add_copper_pour_zones(pcb_path)
    board2 = pcbnew.LoadBoard(str(pcb_path))
    filler = pcbnew.ZONE_FILLER(board2)
    filler.Fill(board2.Zones())
    pcbnew.SaveBoard(str(pcb_path), board2)
    print(f"IMPORT_SES_OK ses={ses_path} pcb={pcb_path} tracks={len(board2.GetTracks())} gnd_vias_added={added_vias} zones={len(board2.Zones())}")


def main() -> None:
    if len(sys.argv) != 4 or sys.argv[1] not in ("export-dsn", "import-ses"):
        print("Usage: route_pcb.py <export-dsn|import-ses> <pcb_path> <dsn_or_ses_path>", file=sys.stderr)
        sys.exit(2)
    cmd = sys.argv[1]
    pcb_path = Path(sys.argv[2]).resolve()
    target_path = Path(sys.argv[3]).resolve()
    if cmd == "export-dsn":
        export_dsn(pcb_path, target_path)
    else:
        import_ses(pcb_path, target_path)


if __name__ == "__main__":
    main()
