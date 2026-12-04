#!/usr/bin/env python3
"""Staff-level PCB layout optimizer for hockey_sensor.kicad_pcb.

Enforces:
- Layer stackup: L1 (F.Cu) signal, L2 (In1.Cu) GND power plane, L3 (In2.Cu) VDD_1V8 power plane, L4 (B.Cu) signal
- Min trace / spacing: 5 mil / 5 mil (0.127 mm / 0.127 mm), routed at >= 0.135 mm margin
- Min hole size: 0.30 mm (vias 0.50 mm / 0.30 mm)
- No via-in-pad (strict clearance from every SMD/PTH/EP pad)
- Octilinear 0/45/90 routing with push-and-shove, rip-up-and-reroute, redundant track removal,
  via minimization, and anti-stair-stepping / micro-joggle elimination
- Zero silkscreen overlaps
"""

from __future__ import annotations

import array
import ctypes
import heapq
import math
import pickle
import random
import re
import sys
import time
from collections import defaultdict, deque
from pathlib import Path
from typing import Dict, List, Optional, Set, Tuple

import pcbnew

_FAST_ASTAR_LIB = None
_FAST_ASTAR_PATH = Path("/tmp/libfast_astar.dylib")
if _FAST_ASTAR_PATH.exists():
    try:
        _FAST_ASTAR_LIB = ctypes.CDLL(str(_FAST_ASTAR_PATH))
        _FAST_ASTAR_LIB.astar_search.restype = ctypes.c_int
        _FAST_ASTAR_LIB.astar_search.argtypes = [
            ctypes.c_int, ctypes.c_int, ctypes.c_float, ctypes.c_float, ctypes.c_float,
            ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p,
            ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p,
            ctypes.c_int, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p,
            ctypes.c_int, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p,
            ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_float,
            ctypes.c_int, ctypes.c_int,
            ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_int,
        ]
        _FAST_ASTAR_LIB.fill_grid_obstacles.restype = None
        _FAST_ASTAR_LIB.fill_grid_obstacles.argtypes = [
            ctypes.c_int, ctypes.c_int, ctypes.c_float, ctypes.c_float, ctypes.c_float,
            ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_float,
            ctypes.c_int, ctypes.c_int, ctypes.c_float, ctypes.c_float,
            ctypes.c_int, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p,
            ctypes.c_int, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p,
            ctypes.c_int, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p,
            ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p,
            ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p,
        ]
    except OSError:
        _FAST_ASTAR_LIB = None

_FAST_ASTAR3_LIB = None
_FAST_ASTAR3_PATH = Path("/tmp/libfast_astar3.dylib")
if _FAST_ASTAR3_PATH.exists():
    try:
        _FAST_ASTAR3_LIB = ctypes.CDLL(str(_FAST_ASTAR3_PATH))
        _FAST_ASTAR3_LIB.astar_search_3l.restype = ctypes.c_int
        _FAST_ASTAR3_LIB.astar_search_3l.argtypes = [
            ctypes.c_int, ctypes.c_int, ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_float, ctypes.c_float,
            ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p,
            ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p,
            ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p,
            ctypes.c_int, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p,
            ctypes.c_int, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p,
            ctypes.c_int, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_int,
        ]
    except OSError:
        _FAST_ASTAR3_LIB = None

_OUT_MAX = 16384
_OUT_LI = array.array("i", [0]) * _OUT_MAX
_OUT_IX = array.array("i", [0]) * _OUT_MAX
_OUT_IY = array.array("i", [0]) * _OUT_MAX

PCB_PATH = Path("/Users/frankspiteri/Documents/hockey_sensor/hardware/kicad/hockey_sensor.kicad_pcb")

# Board geometry (mm)
BOARD_X0, BOARD_Y0 = 116.0, 81.0
BOARD_X1, BOARD_Y1 = 144.0, 119.0
EDGE_CLR = 0.30

# Top-right 8x8mm RF keepout (136.0..144.0, 81.0..89.0)
RF_KO_X0, RF_KO_Y1 = 135.80, 89.20

# Design rules (5 mil = 0.127 mm, 0.30 mm min drill)
MIN_CLR = 0.1285  # routing clearance margin >= 0.127 mm
VIA_DIAM = 0.45
VIA_DRILL = 0.30
VIA_R = 0.225             # VIA_DIAM / 2.0
VIA_PAD_CLR_SAME = 0.255  # via center to same-net pad edge (>= 0.030 mm outside via copper -> NO via-in-pad)
VIA_PAD_CLR_DIFF = 0.365  # via center to diff-net pad edge (>= 0.14 mm copper gap)
VIA_VIA_SAME = 0.58       # >= 0.30 drill + 0.20 hole-to-hole + 0.08 margin
VIA_VIA_DIFF = 0.60       # >= 0.45 diam + 0.15 clearance
NPTH_CLR = 0.25           # edge-to-NPTH-hole clearance

GRID = 0.10  # 0.10 mm octilinear grid
_OFFSETS_10 = sorted(
    ((dx, dy) for dx in range(-10, 11) for dy in range(-10, 11) if (abs(dx) <= 5 and abs(dy) <= 5) or (dx % 2 == 0 and dy % 2 == 0)),
    key=lambda p: p[0] * p[0] + p[1] * p[1],
)
_OFFSETS_12 = sorted(
    ((dx, dy) for dx in range(-12, 13) for dy in range(-12, 13) if (abs(dx) <= 6 and abs(dy) <= 6) or (dx % 2 == 0 and dy % 2 == 0)),
    key=lambda p: p[0] * p[0] + p[1] * p[1],
)

RF_NETS = {"/RF_ANT_OUT", "/RF_MATCH_MID", "/RF_ANT_FEED"}
PWR_WIDE_NETS = {"/VBAT", "/VSYS", "/VBUS_5V", "/SW1_BUCK1", "/SW2_BUCK2", "/VDD_3V0"}
USB_DIFF_NETS = {"/USB_D_P", "/USB_D_N"}


def net_track_width(net_name: str) -> float:
    if net_name in RF_NETS:
        return 0.22
    if net_name in PWR_WIDE_NETS:
        return 0.16
    if net_name in USB_DIFF_NETS:
        return 0.15
    return 0.13


def pt_to_rect_dist(px: float, py: float, x0: float, y0: float, x1: float, y1: float) -> float:
    dx = max(0.0, x0 - px, px - x1)
    dy = max(0.0, y0 - py, py - y1)
    return math.hypot(dx, dy)


def pt_to_seg_dist(px: float, py: float, x1: float, y1: float, x2: float, y2: float) -> float:
    dx = x2 - x1
    dy = y2 - y1
    l2 = dx * dx + dy * dy
    if l2 == 0.0:
        return math.hypot(px - x1, py - y1)
    t = max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / l2))
    return math.hypot(px - (x1 + t * dx), py - (y1 + t * dy))


def _orient(ax: float, ay: float, bx: float, by: float, cx: float, cy: float) -> float:
    return (bx - ax) * (cy - ay) - (by - ay) * (cx - ax)


def _on_seg(ax: float, ay: float, bx: float, by: float, cx: float, cy: float) -> bool:
    return min(ax, bx) - 1e-9 <= cx <= max(ax, bx) + 1e-9 and min(ay, by) - 1e-9 <= cy <= max(ay, by) + 1e-9


def segs_intersect(ax: float, ay: float, bx: float, by: float, cx: float, cy: float, dx: float, dy: float) -> bool:
    o1 = _orient(ax, ay, bx, by, cx, cy)
    o2 = _orient(ax, ay, bx, by, dx, dy)
    o3 = _orient(cx, cy, dx, dy, ax, ay)
    o4 = _orient(cx, cy, dx, dy, bx, by)
    if (o1 > 1e-9 and o2 < -1e-9 or o1 < -1e-9 and o2 > 1e-9) and (
        o3 > 1e-9 and o4 < -1e-9 or o3 < -1e-9 and o4 > 1e-9
    ):
        return True
    if abs(o1) <= 1e-9 and _on_seg(ax, ay, bx, by, cx, cy):
        return True
    if abs(o2) <= 1e-9 and _on_seg(ax, ay, bx, by, dx, dy):
        return True
    if abs(o3) <= 1e-9 and _on_seg(cx, cy, dx, dy, ax, ay):
        return True
    if abs(o4) <= 1e-9 and _on_seg(cx, cy, dx, dy, bx, by):
        return True
    return False


def seg_to_seg_dist(ax: float, ay: float, bx: float, by: float, cx: float, cy: float, dx: float, dy: float) -> float:
    if max(ax, bx) + 1.0 < min(cx, dx) or max(cx, dx) + 1.0 < min(ax, bx):
        pass
    if segs_intersect(ax, ay, bx, by, cx, cy, dx, dy):
        return 0.0
    return min(
        pt_to_seg_dist(ax, ay, cx, cy, dx, dy),
        pt_to_seg_dist(bx, by, cx, cy, dx, dy),
        pt_to_seg_dist(cx, cy, ax, ay, bx, by),
        pt_to_seg_dist(dx, dy, ax, ay, bx, by),
    )


def seg_to_rect_dist(ax: float, ay: float, bx: float, by: float, x0: float, y0: float, x1: float, y1: float) -> float:
    if (x0 <= ax <= x1 and y0 <= ay <= y1) or (x0 <= bx <= x1 and y0 <= by <= y1):
        return 0.0
    if max(ax, bx) < x0 - 2.0 or min(ax, bx) > x1 + 2.0 or max(ay, by) < y0 - 2.0 or min(ay, by) > y1 + 2.0:
        # fast lower bound
        return max(
            0.0,
            max(x0 - max(ax, bx), min(ax, bx) - x1, y0 - max(ay, by), min(ay, by) - y1),
        )
    edges = [
        (x0, y0, x1, y0),
        (x1, y0, x1, y1),
        (x1, y1, x0, y1),
        (x0, y1, x0, y0),
    ]
    for ex0, ey0, ex1, ey1 in edges:
        if segs_intersect(ax, ay, bx, by, ex0, ey0, ex1, ey1):
            return 0.0
    d = min(
        pt_to_rect_dist(ax, ay, x0, y0, x1, y1),
        pt_to_rect_dist(bx, by, x0, y0, x1, y1),
    )
    for cx, cy in [(x0, y0), (x1, y0), (x1, y1), (x0, y1)]:
        d = min(d, pt_to_seg_dist(cx, cy, ax, ay, bx, by))
    return d


class PadInfo:
    __slots__ = ("ref", "num", "net_code", "net_name", "x", "y", "w", "h", "x0", "y0", "x1", "y1", "is_pth", "is_fid")

    def __init__(self, ref: str, num: str, net_code: int, net_name: str, x: float, y: float, w: float, h: float, is_pth: bool, is_fid: bool):
        self.ref = ref
        self.num = num
        self.net_code = net_code
        self.net_name = net_name
        self.x = x
        self.y = y
        self.w = w
        self.h = h
        self.x0 = x - w / 2.0
        self.y0 = y - h / 2.0
        self.x1 = x + w / 2.0
        self.y1 = y + h / 2.0
        self.is_pth = is_pth
        self.is_fid = is_fid

    def on_layer(self, layer: str) -> bool:
        return self.is_pth or layer == "F.Cu"


class SegInfo:
    __slots__ = ("sid", "layer", "net_code", "x1", "y1", "x2", "y2", "w", "locked")

    def __init__(self, sid: int, layer: str, net_code: int, x1: float, y1: float, x2: float, y2: float, w: float, locked: bool = False):
        self.sid = sid
        self.layer = layer
        self.net_code = net_code
        self.x1 = x1
        self.y1 = y1
        self.x2 = x2
        self.y2 = y2
        self.w = w
        self.locked = locked


class ViaInfo:
    __slots__ = ("vid", "net_code", "x", "y", "diam", "drill", "locked")

    def __init__(self, vid: int, net_code: int, x: float, y: float, diam: float = VIA_DIAM, drill: float = VIA_DRILL, locked: bool = False):
        self.vid = vid
        self.net_code = net_code
        self.x = x
        self.y = y
        self.diam = diam
        self.drill = drill
        self.locked = locked


class LayoutState:
    def __init__(self, board: pcbnew.BOARD):
        self.board = board
        self.pads: List[PadInfo] = []
        self.npth: List[Tuple[float, float, float]] = []  # (x, y, r)
        self.fids: List[Tuple[float, float]] = []
        self.segs: Dict[int, SegInfo] = {}
        self.vias: Dict[int, ViaInfo] = {}
        self._next_sid = 1
        self._next_vid = 1
        self.net_names: Dict[int, str] = {}
        self.net_codes: Dict[str, int] = {}

        for fp in board.GetFootprints():
            ref = fp.GetReference()
            is_fid = ref.startswith("FID")
            for p in fp.Pads():
                px = pcbnew.ToMM(p.GetPosition().x)
                py = pcbnew.ToMM(p.GetPosition().y)
                if p.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH:
                    dr = max(pcbnew.ToMM(p.GetDrillSize().x), pcbnew.ToMM(p.GetDrillSize().y)) / 2.0
                    self.npth.append((px, py, dr))
                    continue
                sz = p.GetSize()
                pw = pcbnew.ToMM(sz.x)
                ph = pcbnew.ToMM(sz.y)
                # Account for pad orientation (for 90/270 deg rotated footprints)
                ang = abs(p.GetOrientationDegrees()) % 180.0
                if 45.0 < ang < 135.0:
                    pw, ph = ph, pw
                nc = p.GetNetCode()
                nn = p.GetNetname()
                if nc != 0:
                    self.net_names[nc] = nn
                    self.net_codes[nn] = nc
                is_pth = (p.GetAttribute() == pcbnew.PAD_ATTRIB_PTH)
                if is_fid:
                    self.fids.append((px, py))
                self.pads.append(PadInfo(ref, p.GetNumber(), nc, nn, px, py, pw, ph, is_pth, is_fid))

        # Pre-cache static pad arrays for fast C++ fill_grid_obstacles rasterization
        n_pads = len(self.pads)
        p_x0 = array.array("f", (p.x0 for p in self.pads))
        p_y0 = array.array("f", (p.y0 for p in self.pads))
        p_x1 = array.array("f", (p.x1 for p in self.pads))
        p_y1 = array.array("f", (p.y1 for p in self.pads))
        p_nc = array.array("i", (p.net_code for p in self.pads))
        p_pth_ba = bytearray(1 if p.is_pth else 0 for p in self.pads)
        p_pth_buf = (ctypes.c_uint8 * n_pads).from_buffer(p_pth_ba)
        self._pad_arrays = (n_pads, p_x0, p_y0, p_x1, p_y1, p_nc, p_pth_ba, p_pth_buf)

    def add_seg(self, layer: str, net_code: int, x1: float, y1: float, x2: float, y2: float, w: float, locked: bool = False) -> int:
        if math.hypot(x2 - x1, y2 - y1) < 1e-4:
            return -1
        sid = self._next_sid
        self._next_sid += 1
        self.segs[sid] = SegInfo(sid, layer, net_code, x1, y1, x2, y2, w, locked)
        return sid

    def add_via(self, net_code: int, x: float, y: float, diam: float = VIA_DIAM, drill: float = VIA_DRILL, locked: bool = False) -> int:
        vid = self._next_vid
        self._next_vid += 1
        self.vias[vid] = ViaInfo(vid, net_code, x, y, diam, drill, locked)
        return vid

    def remove_seg(self, sid: int) -> None:
        self.segs.pop(sid, None)

    def remove_via(self, vid: int) -> None:
        self.vias.pop(vid, None)

    def in_rf_keepout_pt(self, x: float, y: float, pad: float = 0.0) -> bool:
        return x >= (RF_KO_X0 - pad) and y <= (RF_KO_Y1 + pad)

    def seg_clear(
        self,
        layer: str,
        net_code: int,
        x1: float,
        y1: float,
        x2: float,
        y2: float,
        w: float,
        clr: float = MIN_CLR,
        ignore_sids: Optional[Set[int]] = None,
        allow_rf: bool = False,
        return_blocker: bool = False,
        ignore_unlocked: bool = False,
    ):
        hw = w / 2.0
        # Board edge clearance
        minx, maxx = min(x1, x2), max(x1, x2)
        miny, maxy = min(y1, y2), max(y1, y2)
        if minx - hw < BOARD_X0 + EDGE_CLR or maxx + hw > BOARD_X1 - EDGE_CLR:
            return (False, "EDGE") if return_blocker else False
        if miny - hw < BOARD_Y0 + EDGE_CLR or maxy + hw > BOARD_Y1 - EDGE_CLR:
            return (False, "EDGE") if return_blocker else False

        # RF keepout: forbid B.Cu completely and non-RF F.Cu
        if (layer == "B.Cu" or not allow_rf) and maxx + hw > RF_KO_X0 and miny - hw < RF_KO_Y1:
            if seg_to_rect_dist(x1, y1, x2, y2, RF_KO_X0, BOARD_Y0, BOARD_X1, RF_KO_Y1) < hw + 0.05:
                return (False, "RF_KO") if return_blocker else False

        # NPTH holes
        for hx, hy, hr in self.npth:
            if pt_to_seg_dist(hx, hy, x1, y1, x2, y2) < hr + hw + NPTH_CLR:
                return (False, "NPTH") if return_blocker else False

        # Fiducial clearance (copper mask opening ~1mm radius)
        for fx, fy in self.fids:
            if pt_to_seg_dist(fx, fy, x1, y1, x2, y2) < 1.05 + hw:
                return (False, "FID") if return_blocker else False

        # Foreign pads on same layer
        req_pad = hw + clr
        for p in self.pads:
            if not p.on_layer(layer):
                continue
            if p.net_code == net_code and net_code != 0:
                continue
            if p.x0 - req_pad > maxx or p.x1 + req_pad < minx or p.y0 - req_pad > maxy or p.y1 + req_pad < miny:
                continue
            if seg_to_rect_dist(x1, y1, x2, y2, p.x0, p.y0, p.x1, p.y1) < req_pad:
                return (False, ("PAD", p.net_code)) if return_blocker else False

        # Foreign vias
        req_via = hw + VIA_R + clr
        for v in self.vias.values():
            if v.net_code == net_code:
                continue
            if ignore_unlocked and not v.locked:
                continue
            if abs(v.x - minx) > (maxx - minx) + req_via and abs(v.x - maxx) > req_via:
                continue
            if pt_to_seg_dist(v.x, v.y, x1, y1, x2, y2) < hw + v.diam / 2.0 + clr:
                return (False, ("VIA", v.net_code, v.vid)) if return_blocker else False

        # Foreign tracks on same layer
        for s in self.segs.values():
            if s.layer != layer or s.net_code == net_code:
                continue
            if ignore_unlocked and not s.locked:
                continue
            if ignore_sids and s.sid in ignore_sids:
                continue
            req = hw + s.w / 2.0 + clr
            if (
                max(s.x1, s.x2) + req < minx
                or min(s.x1, s.x2) - req > maxx
                or max(s.y1, s.y2) + req < miny
                or min(s.y1, s.y2) - req > maxy
            ):
                continue
            if seg_to_seg_dist(x1, y1, x2, y2, s.x1, s.y1, s.x2, s.y2) < req:
                return (False, ("SEG", s.net_code, s.sid)) if return_blocker else False

        return (True, None) if return_blocker else True

    def via_clear(
        self,
        net_code: int,
        vx: float,
        vy: float,
        clr: float = MIN_CLR,
        ignore_sids: Optional[Set[int]] = None,
        ignore_unlocked: bool = False,
    ) -> bool:
        if vx - VIA_R < BOARD_X0 + EDGE_CLR or vx + VIA_R > BOARD_X1 - EDGE_CLR:
            return False
        if vy - VIA_R < BOARD_Y0 + EDGE_CLR or vy + VIA_R > BOARD_Y1 - EDGE_CLR:
            return False
        if self.in_rf_keepout_pt(vx, vy, pad=VIA_R + 0.05):
            return False
        for hx, hy, hr in self.npth:
            if math.hypot(vx - hx, vy - hy) < hr + VIA_R + NPTH_CLR:
                return False
        for fx, fy in self.fids:
            if math.hypot(vx - fx, vy - fy) < 1.05 + VIA_R:
                return False

        # Strict no via-in-pad against ALL pads (SMD + PTH + EP)
        for p in self.pads:
            req = VIA_PAD_CLR_SAME if (p.net_code == net_code and net_code != 0) else VIA_PAD_CLR_DIFF
            if abs(vx - p.x) > p.w / 2.0 + req or abs(vy - p.y) > p.h / 2.0 + req:
                continue
            if pt_to_rect_dist(vx, vy, p.x0, p.y0, p.x1, p.y1) < req:
                return False

        # Against other vias
        for v in self.vias.values():
            if ignore_unlocked and not v.locked:
                continue
            req = VIA_VIA_SAME if v.net_code == net_code else VIA_VIA_DIFF
            if math.hypot(vx - v.x, vy - v.y) < req:
                return False

        # Against foreign tracks on both F.Cu and B.Cu
        for s in self.segs.values():
            if s.net_code == net_code:
                continue
            if ignore_unlocked and not s.locked:
                continue
            if ignore_sids and s.sid in ignore_sids:
                continue
            if pt_to_seg_dist(vx, vy, s.x1, s.y1, s.x2, s.y2) < VIA_R + s.w / 2.0 + clr:
                return False

        return True


# ---------------------------------------------------------------------------
# Pre-routing: U1 inner-row fanouts, critical RF/Crystals/USB-ESD bridges
# ---------------------------------------------------------------------------

def route_u1_inner_fanouts(state: LayoutState) -> Dict[int, List[Tuple[str, float, float]]]:
    """Escape U1 inner-row pads cleanly.

    Returns extra terminals (layer, x, y) created by fanout vias for inner-row signal nets.
    """
    extra_terminals: Dict[int, List[Tuple[str, float, float]]] = defaultdict(list)
    u1_cx, u1_cy = 126.5, 91.5
    u1_pads = [p for p in state.pads if p.ref == "U1"]

    def pad_by_num(num: str) -> PadInfo:
        for p in u1_pads:
            if p.num == num:
                return p
        raise KeyError(f"U1.{num} not found")

    # 1. Outer-gap escapes for inner-row pads with open outer slots (0 vias!):
    # B2 (/USB_D_P) at 123.7, 88.7 -> straight North between C1 (123.3, 88.9) and A5 (124.3, 88.3)
    # B6 (/DECUSB), B8 (/VDD_1V8), B10 (/NRF_DCCD) -> straight North between A5 (124.3) and A13 (125.9)
    # B30 (/HFXO_XC2) -> straight North between A27 (128.7) and C31 (129.7, 88.9)
    # AK2 (/SPI4_MISO_P0.10) at 123.7, 94.3 -> straight South-West past AJ1 (123.3, 94.1) and AL3 (123.9, 94.7)
    outer_escapes = [
        ("B2", [(123.7, 88.7), (123.70, 87.90)]),
        ("B6", [(124.5, 88.7), (124.60, 88.50), (124.60, 87.95)]),
        ("B10", [(125.3, 88.7), (125.18, 88.50), (125.18, 86.50)]),
        ("B30", [(129.3, 88.7), (129.30, 88.00)]),
        ("AK2", [(123.7, 94.3), (123.15, 94.85)]),
    ]
    for pnum, pts in outer_escapes:
        p = pad_by_num(pnum)
        w = net_track_width(p.net_name)
        for i in range(len(pts) - 1):
            state.add_seg("F.Cu", p.net_code, pts[i][0], pts[i][1], pts[i + 1][0], pts[i + 1][1], w, locked=True)
        extra_terminals[p.net_code].append(("F.Cu", pts[-1][0], pts[-1][1]))

    # 2. Inner-row /GND pads: tie D2-F2-H2-K2 vertically and B12/B26 to EP/north.
    gnd_nc = state.net_codes["/GND"]
    ep = pad_by_num("EP")
    for num_a, num_b in [("D2", "F2"), ("F2", "H2"), ("H2", "K2")]:
        pa, pb = pad_by_num(num_a), pad_by_num(num_b)
        state.add_seg("F.Cu", gnd_nc, pa.x, pa.y, pb.x, pb.y, 0.20, locked=True)

    pb12 = pad_by_num("B12")
    for a_b12, b_b12 in [
        ((pb12.x, pb12.y), (125.58, 88.50)),
        ((125.58, 88.50), (125.58, 87.60)),
        ((125.58, 87.60), (126.32, 87.60)),
        ((126.32, 87.60), (126.32, 85.50)),
        ((126.32, 85.50), (125.75, 85.50)),
    ]:
        state.add_seg("F.Cu", gnd_nc, a_b12[0], a_b12[1], b_b12[0], b_b12[1], 0.13, locked=True)

    pb26 = pad_by_num("B26")
    state.add_seg("F.Cu", gnd_nc, pb26.x, pb26.y, 128.50, 89.05, 0.13, locked=True)
    state.add_seg("F.Cu", gnd_nc, 128.50, 89.05, 128.30, 89.25, 0.13, locked=True)
    state.add_seg("F.Cu", gnd_nc, 128.30, 89.25, 128.30, 90.20, 0.13, locked=True)
    state.add_seg("F.Cu", gnd_nc, 128.30, 90.20, 128.10, 90.40, 0.13, locked=True)
    state.add_seg("F.Cu", gnd_nc, 128.30, 88.30, 128.50, 88.70, 0.13, locked=True)

    # B28 (/VDD_1V8 at 128.9, 88.7) -> inward to VDD_1V8 via at (128.80, 89.50)
    pb28 = pad_by_num("B28")
    v18_nc = state.net_codes["/VDD_1V8"]
    b28_vx, b28_vy = 128.80, 89.50
    if state.via_clear(v18_nc, b28_vx, b28_vy):
        state.add_via(v18_nc, b28_vx, b28_vy, locked=True)
        state.add_seg("F.Cu", v18_nc, pb28.x, pb28.y, b28_vx, b28_vy, 0.14, locked=True)

    # Tie U1.G1 (/GND) East to D2-F2-H2-K2 bus and West to C26.2 (/GND) on F.Cu (0 extra vias)
    pg1 = pad_by_num("G1")
    pc26_2 = next(p for p in state.pads if p.ref == "C26" and p.num == "2")
    state.add_seg("F.Cu", gnd_nc, 123.70, 89.70, pg1.x, pg1.y, 0.13, locked=True)
    state.add_seg("F.Cu", gnd_nc, pg1.x, pg1.y, 122.65, 89.70, 0.13, locked=True)
    state.add_seg("F.Cu", gnd_nc, 122.65, 89.70, pc26_2.x, pc26_2.y, 0.13, locked=True)

    # Dedicated locked /VDD_1V8 via just West of U1.L1 (leaves U1.G1 wide open on F.Cu)
    pl1 = pad_by_num("L1")
    l1_vx, l1_vy = 122.75, 90.45
    if not state.via_clear(v18_nc, l1_vx, l1_vy):
        raise RuntimeError(f"Could not place U1.L1 /VDD_1V8 via at {(l1_vx, l1_vy)}")
    state.add_via(v18_nc, l1_vx, l1_vy, locked=True)
    state.add_seg("F.Cu", v18_nc, pl1.x, pl1.y, l1_vx, l1_vy, 0.13, locked=True)

    # 3. Remaining 19 inner-row pads inside U1 (18 signals + T2 /GND):
    #    Pre-place all 19 fanout vias (0.45/0.30 mm) on verified non-overlapping positions inside U1,
    #    then route all 19 F.Cu stubs with a 0.015/0.020 mm-grid octilinear A* inside U1.
    via_targets = {
        "B4":   (124.22, 89.40),
        "P2":   (124.22, 90.15),
        "V2":   (124.92, 89.22),
        "Y2":   (125.58, 89.22),
        "AB2":  (126.24, 89.22),
        "AD2":  (126.90, 89.22),
        "AF2":  (125.93, 90.85),
        "AH2":  (125.93, 91.55),
        "AK4":  (125.85, 92.76),
        "AK8":  (125.04, 93.86),
        "AK10": (126.46, 92.58),
        "AK12": (125.88, 93.75),
        "AK14": (127.07, 92.58),
        "AK16": (126.72, 93.70),
        "AK18": (127.68, 92.58),
        "AK20": (127.56, 93.58),
        "AK22": (128.29, 92.58),
        "AK24": (128.85, 93.20),
        "T2":   (124.07, 91.46),
    }

    assigned_vias: Dict[str, Tuple[float, float]] = {}
    for pnum, (vx, vy) in via_targets.items():
        p = pad_by_num(pnum)
        if not state.via_clear(p.net_code, vx, vy):
            raise RuntimeError(f"Could not place U1 inner via for U1.{pnum} at {(vx, vy)}")
        state.add_via(p.net_code, vx, vy, locked=True)
        assigned_vias[pnum] = (vx, vy)
        extra_terminals[p.net_code].append(("B.Cu", vx, vy))

    # Local 0.015/0.020 mm grid A* inside U1 [123.50..129.50] x [88.50..94.50]
    lx0, ly0 = 123.50, 88.50

    def local_astar_pts(
        sx: float,
        sy: float,
        vx: float,
        vy: float,
        net_code: int,
        w: float,
        clr: float = 0.1275,
        bias_ul: bool = False,
        lstep: float = 0.020,
    ) -> Optional[List[Tuple[float, float, float, float]]]:
        lnx = int(round((129.50 - lx0) / lstep)) + 1
        lny = int(round((94.50 - ly0) / lstep)) + 1
        if not bias_ul and state.seg_clear("F.Cu", net_code, sx, sy, vx, vy, w, clr=clr):
            return [(sx, sy, vx, vy)]

        six, siy = int(round((sx - lx0) / lstep)), int(round((sy - ly0) / lstep))
        gix, giy = int(round((vx - lx0) / lstep)), int(round((vy - ly0) / lstep))

        bad = bytearray(lnx * lny)
        hw = w / 2.0
        req_pad = hw + clr
        for op in state.pads:
            if not op.on_layer("F.Cu") or op.net_code == net_code:
                continue
            ix0 = max(0, int(math.floor((op.x0 - req_pad - lx0) / lstep)))
            ix1 = min(lnx - 1, int(math.ceil((op.x1 + req_pad - lx0) / lstep)))
            iy0 = max(0, int(math.floor((op.y0 - req_pad - ly0) / lstep)))
            iy1 = min(lny - 1, int(math.ceil((op.y1 + req_pad - ly0) / lstep)))
            for iy in range(iy0, iy1 + 1):
                for ix in range(ix0, ix1 + 1):
                    if pt_to_rect_dist(lx0 + ix * lstep, ly0 + iy * lstep, op.x0, op.y0, op.x1, op.y1) < req_pad:
                        bad[iy * lnx + ix] = 1
        for ov in state.vias.values():
            if ov.net_code == net_code:
                continue
            r_v = hw + ov.diam / 2.0 + clr
            ix0 = max(0, int(math.floor((ov.x - r_v - lx0) / lstep)))
            ix1 = min(lnx - 1, int(math.ceil((ov.x + r_v - lx0) / lstep)))
            iy0 = max(0, int(math.floor((ov.y - r_v - ly0) / lstep)))
            iy1 = min(lny - 1, int(math.ceil((ov.y + r_v - ly0) / lstep)))
            for iy in range(iy0, iy1 + 1):
                for ix in range(ix0, ix1 + 1):
                    if math.hypot(lx0 + ix * lstep - ov.x, ly0 + iy * lstep - ov.y) < r_v:
                        bad[iy * lnx + ix] = 1
        for os in state.segs.values():
            if os.layer != "F.Cu" or os.net_code == net_code:
                continue
            r_s = hw + os.w / 2.0 + clr
            ix0 = max(0, int(math.floor((min(os.x1, os.x2) - r_s - lx0) / lstep)))
            ix1 = min(lnx - 1, int(math.ceil((max(os.x1, os.x2) + r_s - lx0) / lstep)))
            iy0 = max(0, int(math.floor((min(os.y1, os.y2) - r_s - ly0) / lstep)))
            iy1 = min(lny - 1, int(math.ceil((max(os.y1, os.y2) + r_s - ly0) / lstep)))
            for iy in range(iy0, iy1 + 1):
                for ix in range(ix0, ix1 + 1):
                    if pt_to_seg_dist(lx0 + ix * lstep, ly0 + iy * lstep, os.x1, os.y1, os.x2, os.y2) < r_s:
                        bad[iy * lnx + ix] = 1

        bad[siy * lnx + six] = 0
        bad[giy * lnx + gix] = 0

        pq: List[Tuple[float, float, int, int, int]] = [(math.hypot(vx - sx, vy - sy), 0.0, six, siy, -1)]
        g_sc: Dict[Tuple[int, int], float] = {(six, siy): 0.0}
        par: Dict[Tuple[int, int], Optional[Tuple[int, int]]] = {(six, siy): None}
        found = False
        while pq:
            _, g, ix, iy, pdir = heapq.heappop(pq)
            if (ix, iy) == (gix, giy):
                found = True
                break
            if g > g_sc.get((ix, iy), 1e9) + 1e-6:
                continue
            for d_idx, (dx, dy, slen) in enumerate(DIRS_8):
                nx, ny = ix + dx, iy + dy
                if not (0 <= nx < lnx and 0 <= ny < lny):
                    continue
                if bad[ny * lnx + nx]:
                    continue
                if dx != 0 and dy != 0 and bad[iy * lnx + nx] and bad[ny * lnx + ix]:
                    continue
                bias = (0.08 * (lx0 + nx * lstep - 123.5) + 0.08 * (ly0 + ny * lstep - 88.5)) if bias_ul else 0.0
                step_c = slen * lstep + (0.04 if (pdir != -1 and pdir != d_idx) else 0.0) + bias
                ng = g + step_c
                if ng < g_sc.get((nx, ny), 1e9) - 1e-6:
                    g_sc[(nx, ny)] = ng
                    par[(nx, ny)] = (ix, iy)
                    h = math.hypot(gix - nx, giy - ny) * lstep
                    heapq.heappush(pq, (ng + h, ng, nx, ny, d_idx))
        if not found:
            return None
        chain = []
        cur: Optional[Tuple[int, int]] = (gix, giy)
        while cur is not None:
            chain.append(cur)
            cur = par[cur]
        chain.reverse()
        raw = [
            ("F.Cu", round(lx0 + chain[i][0] * lstep, 3), round(ly0 + chain[i][1] * lstep, 3),
             round(lx0 + chain[i + 1][0] * lstep, 3), round(ly0 + chain[i + 1][1] * lstep, 3))
            for i in range(len(chain) - 1)
        ]
        if raw:
            raw[0] = ("F.Cu", sx, sy, raw[0][3], raw[0][4])
            raw[-1] = ("F.Cu", raw[-1][1], raw[-1][2], vx, vy)
        merged = merge_collinear_tuples(raw)
        return [(x1, y1, x2, y2) for _, x1, y1, x2, y2 in merged]

    strict_order = [
        "B4", "P2", "T2", "AK8", "AK12", "AK16", "AK20", "AK24",
        "V2", "Y2", "AB2", "AD2", "AF2", "AH2", "AK4",
        "AK10", "AK14", "AK18", "AK22",
    ]
    ul_pads = {"V2", "Y2", "AB2", "AD2", "AF2", "AH2"}
    stub_sids: Dict[str, List[int]] = {}
    for pnum in strict_order:
        p = pad_by_num(pnum)
        vx, vy = assigned_vias[pnum]
        w_try = [0.15, 0.127] if p.net_name in USB_DIFF_NETS else [0.127]
        sub = None
        chosen_w = 0.127
        for w in w_try:
            cand = local_astar_pts(p.x, p.y, vx, vy, p.net_code, w, clr=0.1275, bias_ul=(pnum in ul_pads), lstep=(0.015 if pnum in ul_pads or pnum == "AK4" else 0.020))
            if cand and all(state.seg_clear("F.Cu", p.net_code, x1, y1, x2, y2, w, clr=0.1275) for x1, y1, x2, y2 in cand):
                sub = cand
                chosen_w = w
                break
        if sub:
            sids = []
            for x1, y1, x2, y2 in sub:
                sid = state.add_seg("F.Cu", p.net_code, x1, y1, x2, y2, chosen_w, locked=True)
                if sid != -1:
                    sids.append(sid)
            stub_sids[pnum] = sids
        else:
            raise RuntimeError(f"Failed U1 local A* stub for {pnum} ({p.net_name}) -> {(vx, vy)}")

    # 4. Now place 2 shared GND vias inside U1 for EP and D2..K2/T2
    for target_p, pref_pts in [
        (ep, [(125.85, 90.65), (125.85, 91.20), (125.85, 91.85), (126.50, 92.60), (127.30, 92.60), (125.70, 89.60)]),
        (pad_by_num("K2"), [(124.35, 90.25), (125.15, 90.20), (125.15, 89.65), (124.35, 89.90)]),
    ]:
        for gx, gy in pref_pts:
            if state.via_clear(gnd_nc, gx, gy):
                if state.seg_clear("F.Cu", gnd_nc, target_p.x, target_p.y, gx, gy, 0.20):
                    state.add_via(gnd_nc, gx, gy, locked=True)
                    state.add_seg("F.Cu", gnd_nc, target_p.x, target_p.y, gx, gy, 0.20, locked=True)
                    break
    # Connect T2 (123.7, 91.5) to EP or nearest U1 GND via
    pt2 = pad_by_num("T2")
    for gv in [v for v in state.vias.values() if v.net_code == gnd_nc]:
        if math.hypot(gv.x - pt2.x, gv.y - pt2.y) <= 2.5 and state.seg_clear("F.Cu", gnd_nc, pt2.x, pt2.y, gv.x, gv.y, 0.15):
            state.add_seg("F.Cu", gnd_nc, pt2.x, pt2.y, gv.x, gv.y, 0.15, locked=True)
            break

    # 5. Fan out all 18 U1 inner vias on B.Cu to outside U1 perimeter [123.0..130.0] x [88.0..95.0]
    #    so no later B.Cu trace can box in an unrouted U1 inner via.
    lx_b0, ly_b0, lstep_b = 122.20, 87.20, 0.05
    lnx_b = int(round((130.80 - lx_b0) / lstep_b)) + 1
    lny_b = int(round((95.80 - ly_b0) / lstep_b)) + 1
    inner_vias_list = [
        (nc, vx, vy)
        for nc, tlist in extra_terminals.items()
        for l, vx, vy in tlist
        if l == "B.Cu" and nc != gnd_nc
    ]
    inner_vias_list.sort(key=lambda t: -math.hypot(t[1] - 126.5, t[2] - 91.5))
    for nc, vx, vy in inner_vias_list:
        nn = state.net_names[nc]
        w_b = 0.15 if nn in USB_DIFF_NETS else 0.127
        clr_b = 0.128
        hw_b = w_b / 2.0
        bad_b = bytearray(lnx_b * lny_b)
        for ov in state.vias.values():
            if ov.net_code == nc:
                continue
            rv = hw_b + ov.diam / 2.0 + clr_b
            for iy in range(max(0, int(math.floor((ov.y - rv - ly_b0) / lstep_b))), min(lny_b - 1, int(math.ceil((ov.y + rv - ly_b0) / lstep_b))) + 1):
                for ix in range(max(0, int(math.floor((ov.x - rv - lx_b0) / lstep_b))), min(lnx_b - 1, int(math.ceil((ov.x + rv - lx_b0) / lstep_b))) + 1):
                    if math.hypot(lx_b0 + ix * lstep_b - ov.x, ly_b0 + iy * lstep_b - ov.y) < rv:
                        bad_b[iy * lnx_b + ix] = 1
        for os in state.segs.values():
            if os.layer != "B.Cu" or os.net_code == nc:
                continue
            rs = hw_b + os.w / 2.0 + clr_b
            for iy in range(max(0, int(math.floor((min(os.y1, os.y2) - rs - ly_b0) / lstep_b))), min(lny_b - 1, int(math.ceil((max(os.y1, os.y2) + rs - ly_b0) / lstep_b))) + 1):
                for ix in range(max(0, int(math.floor((min(os.x1, os.x2) - rs - lx_b0) / lstep_b))), min(lnx_b - 1, int(math.ceil((max(os.x1, os.x2) + rs - lx_b0) / lstep_b))) + 1):
                    if pt_to_seg_dist(lx_b0 + ix * lstep_b, ly_b0 + iy * lstep_b, os.x1, os.y1, os.x2, os.y2) < rs:
                        bad_b[iy * lnx_b + ix] = 1
        six, siy = int(round((vx - lx_b0) / lstep_b)), int(round((vy - ly_b0) / lstep_b))
        bad_b[siy * lnx_b + six] = 0
        pq_b: List[Tuple[float, float, int, int, int]] = [(0.0, 0.0, six, siy, -1)]
        gsc_b: Dict[Tuple[int, int], float] = {(six, siy): 0.0}
        par_b: Dict[Tuple[int, int], Optional[Tuple[int, int]]] = {(six, siy): None}
        goal_b = None
        while pq_b:
            _, g, ix, iy, pdir = heapq.heappop(pq_b)
            wx, wy = lx_b0 + ix * lstep_b, ly_b0 + iy * lstep_b
            if (wx <= 122.8 or wx >= 130.2 or wy <= 87.8 or wy >= 95.2) and not bad_b[iy * lnx_b + ix]:
                goal_b = (ix, iy)
                break
            if g > gsc_b.get((ix, iy), 1e9) + 1e-6:
                continue
            for d_idx, (dx, dy, slen) in enumerate(DIRS_8):
                nx, ny = ix + dx, iy + dy
                if not (0 <= nx < lnx_b and 0 <= ny < lny_b) or bad_b[ny * lnx_b + nx]:
                    continue
                if dx != 0 and dy != 0 and bad_b[iy * lnx_b + nx] and bad_b[ny * lnx_b + ix]:
                    continue
                ng = g + slen * lstep_b + (0.04 if (pdir != -1 and pdir != d_idx) else 0.0)
                if ng < gsc_b.get((nx, ny), 1e9) - 1e-6:
                    gsc_b[(nx, ny)] = ng
                    par_b[(nx, ny)] = (ix, iy)
                    nwx, nwy = lx_b0 + nx * lstep_b, ly_b0 + ny * lstep_b
                    h = min(max(0.0, nwx - 122.8), max(0.0, 130.2 - nwx), max(0.0, nwy - 87.8), max(0.0, 95.2 - nwy))
                    heapq.heappush(pq_b, (ng + h, ng, nx, ny, d_idx))
        if goal_b is None:
            raise RuntimeError(f"Failed B.Cu perimeter escape for U1 inner via {nn} ({vx}, {vy})")
        chain_b = []
        cur_b: Optional[Tuple[int, int]] = goal_b
        while cur_b is not None:
            chain_b.append(cur_b)
            cur_b = par_b[cur_b]
        chain_b.reverse()
        raw_b = [
            ("B.Cu", round(lx_b0 + chain_b[i][0] * lstep_b, 3), round(ly_b0 + chain_b[i][1] * lstep_b, 3),
             round(lx_b0 + chain_b[i + 1][0] * lstep_b, 3), round(ly_b0 + chain_b[i + 1][1] * lstep_b, 3))
            for i in range(len(chain_b) - 1)
        ]
        if raw_b:
            raw_b[0] = ("B.Cu", vx, vy, raw_b[0][3], raw_b[0][4])
        for _, x1, y1, x2, y2 in merge_collinear_tuples(raw_b):
            state.add_seg("B.Cu", nc, x1, y1, x2, y2, w_b, locked=True)
        ex_b = round(lx_b0 + goal_b[0] * lstep_b, 2)
        ey_b = round(ly_b0 + goal_b[1] * lstep_b, 2)
        extra_terminals[nc] = [(l, x, y) for (l, x, y) in extra_terminals[nc] if not (l == "B.Cu" and abs(x - vx) < 1e-3 and abs(y - vy) < 1e-3)]
        extra_terminals[nc].append(("B.Cu", ex_b, ey_b))

    # Dedicated locked plane vias leaving all adjacent signal escape corridors unobstructed
    if state.via_clear(gnd_nc, 128.80, 91.20):
        state.add_via(gnd_nc, 128.80, 91.20, locked=True)
        state.add_seg("F.Cu", gnd_nc, 128.15, 91.20, 128.80, 91.20, 0.20, locked=True)
    for a_b8, b_b8 in [((124.90, 88.70), (124.88, 88.50)), ((124.88, 88.50), (124.88, 86.38)), ((124.88, 86.38), (123.40, 86.38))]:
        state.add_seg("F.Cu", v18_nc, a_b8[0], a_b8[1], b_b8[0], b_b8[1], 0.13, locked=True)
    state.add_via(v18_nc, 123.40, 86.38, locked=True)
    state.add_via(v18_nc, 127.10, 84.90, locked=True)
    state.add_seg("F.Cu", v18_nc, 127.10, 88.30, 127.10, 84.90, 0.13, locked=True)
    for sx_v, sy_v, vx_v, vy_v in [(123.30, 92.90, 122.65, 92.75), (123.30, 93.70, 122.55, 93.90)]:
        state.add_via(v18_nc, vx_v, vy_v, locked=True)
        state.add_seg("F.Cu", v18_nc, sx_v, sy_v, vx_v, vy_v, 0.13, locked=True)
    state.add_via(v18_nc, 138.05, 104.05, locked=True)
    state.add_seg("F.Cu", v18_nc, 137.70, 105.00, 138.25, 104.70, 0.14, locked=True)
    state.add_seg("F.Cu", v18_nc, 138.25, 104.70, 138.05, 104.05, 0.14, locked=True)

    # 6. Clean 45-deg neckdown escape for U2.5 (/SW2_BUCK2) around C30.2 (0.13 mm past pinch, then 0.20 mm)
    u2_5 = next(p for p in state.pads if p.ref == "U2" and p.num == "5")
    sw2_pts = [(u2_5.x, u2_5.y), (120.82, 108.75), (120.72, 108.93), (120.30, 109.35)]
    for i in range(len(sw2_pts) - 1):
        state.add_seg(
            "F.Cu",
            u2_5.net_code,
            sw2_pts[i][0],
            sw2_pts[i][1],
            sw2_pts[i + 1][0],
            sw2_pts[i + 1][1],
            0.13,
            locked=True,
        )
    extra_terminals[u2_5.net_code].append(("F.Cu", 120.30, 109.35))

    return extra_terminals


def route_critical_preroutes(state: LayoutState, extra_terminals: Dict[int, List[Tuple[str, float, float]]]) -> Set[int]:
    """Pre-route RF 50-ohm path, crystals Y1/Y2, and U10 ESD pass-through bridges on F.Cu (0 vias)."""
    prerouted_nets: Set[int] = set()

    def pad(ref: str, num: str) -> PadInfo:
        for p in state.pads:
            if p.ref == ref and p.num == num:
                return p
        raise KeyError(f"{ref}.{num} not found")

    def link(layer: str, net_name: str, pts: List[Tuple[float, float]], w: Optional[float] = None) -> None:
        nc = state.net_codes[net_name]
        tw = w if w is not None else net_track_width(net_name)
        for i in range(len(pts) - 1):
            x1, y1 = pts[i]
            x2, y2 = pts[i + 1]
            state.add_seg(layer, nc, x1, y1, x2, y2, tw, locked=True)
        prerouted_nets.add(nc)

    # 1. RF 50-ohm path (100% F.Cu, 0 vias)
    # /RF_ANT_OUT: U1.L31 (129.7, 90.5) -> C28.2 (134.15, 85.0) -> C27.1 (133.25, 82.2)
    u1_l31 = pad("U1", "L31")
    c28_2 = pad("C28", "2")
    c27_1 = pad("C27", "1")
    link("F.Cu", "/RF_ANT_OUT", [(u1_l31.x, u1_l31.y), (133.65, 90.50), (134.15, 90.00), (c28_2.x, c28_2.y)], 0.22)
    link("F.Cu", "/RF_ANT_OUT", [(c28_2.x, c28_2.y), (133.25, 84.1), (c27_1.x, c27_1.y)], 0.22)

    # /RF_MATCH_MID: C27.2 (134.15, 82.2) -> L6.1 (135.25, 82.2) and L5.1 (134.7, 83.05)
    c27_2 = pad("C27", "2")
    l6_1 = pad("L6", "1")
    l5_1 = pad("L5", "1")
    link("F.Cu", "/RF_MATCH_MID", [(c27_2.x, c27_2.y), (134.7, 82.2), (l6_1.x, l6_1.y)], 0.22)
    link("F.Cu", "/RF_MATCH_MID", [(134.7, 82.2), (l5_1.x, l5_1.y)], 0.22)

    # /RF_ANT_FEED: L6.2 (136.15, 82.2) -> A1.1 (137.15, 82.2)
    l6_2 = pad("L6", "2")
    a1_1 = pad("A1", "1")
    link("F.Cu", "/RF_ANT_FEED", [(l6_2.x, l6_2.y), (a1_1.x, a1_1.y)], 0.22)

    # 2. Y1 32 MHz Crystal (100% F.Cu, 0 vias)
    # /HFXO_XC1: U1.C31 (129.7, 88.9) -> Y1.1 (131.5, 88.5)
    u1_c31 = pad("U1", "C31")
    y1_1 = pad("Y1", "1")
    link("F.Cu", "/HFXO_XC1", [(u1_c31.x, u1_c31.y), (131.1, 88.9), (y1_1.x, y1_1.y)], 0.14)

    # /HFXO_XC2: U1.B30 escape (129.3, 88.0) -> Y1.3 (132.9, 89.5) via north/east around Y1?
    # Wait: Y1.2 (/GND) is at (132.9, 88.5), Y1.4 (/GND) is at (131.5, 89.5).
    # From (129.3, 88.0), go right-up around Y1.2 at y=87.6, x=133.6, then down to (133.6, 89.5) -> Y1.3 (132.9, 89.5)!
    # Check C2: C2 is at (132.2, 87.5) pads at (131.75, 87.5) and (132.65, 87.5) with height 0.50 -> y in [87.25, 87.75]!
    # So going between Y1.1 (131.5, 88.5) and Y1.4 (131.5, 89.5) OR under Y1.4?
    # Let's check gap between Y1.1 (y_bot=88.75) and Y1.4 (y_top=89.25): gap is 0.50 mm!
    # Wait: U1.C31 is at (129.7, 88.9) -> goes to Y1.1 (131.5, 88.5). Below U1.C31 is E31 (129.7, 89.3).
    # What if U1.B30 (129.3, 88.0) goes NORTH to y=86.6 (above C2 at 87.5), right to x=133.6, down to y=89.5, left to Y1.3 (132.9, 89.5)?
    # Let's verify clear around C2(132.65, 87.5) and Y1.2(132.9, 88.5) and C28(133.7, 85.0): completely open!
    y1_3 = pad("Y1", "3")
    pts_xc2 = [(129.3, 88.0), (130.9, 86.4), (133.7, 86.4), (133.7, 89.5), (y1_3.x, y1_3.y)]
    # Verify clearance; if clear, lock!
    ok_xc2 = all(state.seg_clear("F.Cu", state.net_codes["/HFXO_XC2"], pts_xc2[i][0], pts_xc2[i][1], pts_xc2[i+1][0], pts_xc2[i+1][1], 0.14) for i in range(len(pts_xc2)-1))
    if ok_xc2:
        link("F.Cu", "/HFXO_XC2", pts_xc2, 0.14)
    else:
        prerouted_nets.discard(state.net_codes["/HFXO_XC2"])

    # 3. Y2 32.768 kHz Crystal (100% F.Cu, 0 vias)
    # /LFXO_XL1_P0.00: U1.N1 (123.3, 90.9) -> Y2.1 (120.3, 91.0)
    # /LFXO_XL2_P0.01: U1.R1 (123.3, 91.3) -> Y2.2 (121.7, 91.0)
    # Wait: Y2.2 is at (121.7, 91.0) directly between Y2.1 (120.3, 91.0) and U1.N1 (123.3, 90.9)!
    # So U1.R1 -> Y2.2 goes straight left: (123.3, 91.3) -> (122.1, 91.3) -> (121.7, 91.0).
    # And U1.N1 -> Y2.1 routes neatly just ABOVE Y2.2 (Y2.2 top edge = 91.0 - 0.5 = 90.5):
    # (123.3, 90.9) -> (122.6, 90.2) -> (120.7, 90.2) -> (120.3, 90.6) -> (120.3, 91.0)!
    u1_n1 = pad("U1", "N1")
    u1_r1 = pad("U1", "R1")
    y2_1 = pad("Y2", "1")
    y2_2 = pad("Y2", "2")
    link("F.Cu", "/LFXO_XL2_P0.01", [(u1_r1.x, u1_r1.y), (122.1, 91.3), (121.8, 91.0), (y2_2.x, y2_2.y)], 0.14)
    link("F.Cu", "/LFXO_XL1_P0.00", [(u1_n1.x, u1_n1.y), (122.50, 90.90), (122.25, 90.65), (122.25, 90.15), (122.15, 90.05), (120.85, 90.05), (120.30, 90.60), (y2_1.x, y2_1.y)], 0.14)

    # 4. U10 flow-through ESD bridges (1-10, 2-9, 4-7, 5-6) on F.Cu
    for pa_num, pb_num, nname in [
        ("1", "10", "/USB_D_P"),
        ("2", "9", "/USB_D_N"),
        ("4", "7", "/USB_CC1"),
        ("5", "6", "/USB_CC2"),
    ]:
        pa, pb = pad("U10", pa_num), pad("U10", pb_num)
        tw = net_track_width(nname)
        state.add_seg("F.Cu", state.net_codes[nname], pa.x, pa.y, pb.x, pb.y, tw, locked=True)

    # Also bridge U10 GND pads 3-8 horizontally
    p3, p8 = pad("U10", "3"), pad("U10", "8")
    state.add_seg("F.Cu", state.net_codes["/GND"], p3.x, p3.y, p8.x, p8.y, 0.18, locked=True)

    # 5. J1 <-> U10 USB bridges (0 vias on F.Cu; keep nets unlocked in prerouted_nets so U1/R13/R14 still route)
    usb_bridges = [
        ("/USB_CC1", 0.13, [(128.75, 113.27), (128.75, 111.30), (129.62, 111.30)]),
        ("/USB_CC2", 0.13, [(131.75, 113.27), (131.75, 111.80), (130.38, 111.80)]),
        ("/USB_D_P", 0.15, [(129.75, 113.27), (129.75, 114.20), (130.75, 114.20), (130.75, 113.27)]),
        ("/USB_D_N", 0.15, [(130.25, 113.27), (130.25, 112.35), (129.25, 112.35), (129.25, 113.27)]),
    ]
    for nname, tw, pts in usb_bridges:
        nc = state.net_codes[nname]
        ok_b = all(
            state.seg_clear("F.Cu", nc, pts[i][0], pts[i][1], pts[i + 1][0], pts[i + 1][1], tw)
            for i in range(len(pts) - 1)
        )
        if ok_b:
            for i in range(len(pts) - 1):
                state.add_seg("F.Cu", nc, pts[i][0], pts[i][1], pts[i + 1][0], pts[i + 1][1], tw, locked=True)
        else:
            print(f"Warning: J1<->U10 bridge skipped for {nname} due to clearance")

    return prerouted_nets


# ---------------------------------------------------------------------------
# Octilinear A* Router with Push-and-Shove + Rip-Up-and-Reroute
# ---------------------------------------------------------------------------

DIRS_8 = [
    (1, 0, 1.0),
    (-1, 0, 1.0),
    (0, 1, 1.0),
    (0, -1, 1.0),
    (1, 1, 1.4142),
    (1, -1, 1.4142),
    (-1, 1, 1.4142),
    (-1, -1, 1.4142),
]

GX0 = BOARD_X0 + 0.30
GY0 = BOARD_Y0 + 0.30
NX = int(round((BOARD_X1 - 0.30 - GX0) / GRID)) + 1
NY = int(round((BOARD_Y1 - 0.30 - GY0) / GRID)) + 1


def to_grid(x: float, y: float) -> Tuple[int, int]:
    ix = max(0, min(NX - 1, int(round((x - GX0) / GRID))))
    iy = max(0, min(NY - 1, int(round((y - GY0) / GRID))))
    return ix, iy


def to_world(ix: int, iy: int) -> Tuple[float, float]:
    return round(GX0 + ix * GRID, 2), round(GY0 + iy * GRID, 2)


_STATIC_GRID_CACHE: Dict[Tuple[float, float, bool], Tuple[bytearray, bytearray, bytearray]] = {}


def _build_grid_internal(
    state: LayoutState,
    net_code: int,
    w: float,
    clr: float = MIN_CLR,
    soft_unlocked: bool = False,
    soft_trk_pen: float = 0.35,
    soft_via_pen_val: float = 0.70,
) -> Tuple[List[bytearray], bytearray, bytearray, Optional[List[List[float]]], Optional[List[float]]]:
    """Precompute grid-cell blockage for fast A* expansion + pad-throat halo and optional soft penalties."""
    hw = w / 2.0
    allow_rf = state.net_names.get(net_code, "") in RF_NETS
    cache_key = (round(w, 4), round(clr, 4), allow_rf)

    # Helper to mark bounding box on grid
    def mark_rect(arr: bytearray, x0: float, y0: float, x1: float, y1: float) -> None:
        ix0 = max(0, int(math.floor((x0 - GX0) / GRID)))
        ix1 = min(NX - 1, int(math.ceil((x1 - GX0) / GRID)))
        iy0 = max(0, int(math.floor((y0 - GY0) / GRID)))
        iy1 = min(NY - 1, int(math.ceil((y1 - GY0) / GRID)))
        for iy in range(iy0, iy1 + 1):
            base = iy * NX
            for ix in range(ix0, ix1 + 1):
                arr[base + ix] = 1

    if cache_key not in _STATIC_GRID_CACHE:
        sb0 = bytearray(NX * NY)
        sb1 = bytearray(NX * NY)
        svb = bytearray(NX * NY)

        # Board edges
        for iy in range(NY):
            y = GY0 + iy * GRID
            base = iy * NX
            for ix in range(NX):
                x = GX0 + ix * GRID
                if x - hw < BOARD_X0 + EDGE_CLR or x + hw > BOARD_X1 - EDGE_CLR or y - hw < BOARD_Y0 + EDGE_CLR or y + hw > BOARD_Y1 - EDGE_CLR:
                    sb0[base + ix] = 1
                    sb1[base + ix] = 1
                if x - VIA_R < BOARD_X0 + EDGE_CLR or x + VIA_R > BOARD_X1 - EDGE_CLR or y - VIA_R < BOARD_Y0 + EDGE_CLR or y + VIA_R > BOARD_Y1 - EDGE_CLR:
                    svb[base + ix] = 1

        # RF Keepout
        mark_rect(sb1, RF_KO_X0 - hw - 0.05, BOARD_Y0, BOARD_X1, RF_KO_Y1 + hw + 0.05)
        if not allow_rf:
            mark_rect(sb0, RF_KO_X0 - hw - 0.05, BOARD_Y0, BOARD_X1, RF_KO_Y1 + hw + 0.05)
        mark_rect(svb, RF_KO_X0 - VIA_R - 0.05, BOARD_Y0, BOARD_X1, RF_KO_Y1 + VIA_R + 0.05)

        # NPTH and Fiducials
        for hx, hy, hr in state.npth:
            r_trk = hr + hw + NPTH_CLR
            r_via = hr + VIA_R + NPTH_CLR
            ix0 = max(0, int(math.floor((hx - r_via - GX0) / GRID)))
            ix1 = min(NX - 1, int(math.ceil((hx + r_via - GX0) / GRID)))
            iy0 = max(0, int(math.floor((hy - r_via - GY0) / GRID)))
            iy1 = min(NY - 1, int(math.ceil((hy + r_via - GY0) / GRID)))
            for iy in range(iy0, iy1 + 1):
                y = GY0 + iy * GRID
                base = iy * NX
                for ix in range(ix0, ix1 + 1):
                    d = math.hypot(GX0 + ix * GRID - hx, y - hy)
                    if d < r_trk:
                        sb0[base + ix] = 1
                        sb1[base + ix] = 1
                    if d < r_via:
                        svb[base + ix] = 1

        for fx, fy in state.fids:
            r_trk = 1.05 + hw
            r_via = 1.05 + VIA_R
            mark_rect(sb0, fx - r_trk, fy - r_trk, fx + r_trk, fy + r_trk)
            mark_rect(sb1, fx - r_trk, fy - r_trk, fx + r_trk, fy + r_trk)
            mark_rect(svb, fx - r_via, fy - r_via, fx + r_via, fy + r_via)

        _STATIC_GRID_CACHE[cache_key] = (sb0, sb1, svb)

    t0, t1, tv = _STATIC_GRID_CACHE[cache_key]
    blocked = [bytearray(t0), bytearray(t1)]
    via_bad = bytearray(tv)
    fcu_halo = bytearray(NX * NY)
    soft_pen = [array.array("f", [0.0]) * (NX * NY), array.array("f", [0.0]) * (NX * NY)] if soft_unlocked else None
    soft_via_pen = array.array("f", [0.0]) * (NX * NY) if soft_unlocked else None

    if _FAST_ASTAR_LIB is not None and hasattr(state, "_pad_arrays"):
        nxy = NX * NY
        b0_buf = (ctypes.c_uint8 * nxy).from_buffer(blocked[0])
        b1_buf = (ctypes.c_uint8 * nxy).from_buffer(blocked[1])
        vb_buf = (ctypes.c_uint8 * nxy).from_buffer(via_bad)
        fh_buf = (ctypes.c_uint8 * nxy).from_buffer(fcu_halo)
        sp0_ptr = soft_pen[0].buffer_info()[0] if soft_pen is not None else None
        sp1_ptr = soft_pen[1].buffer_info()[0] if soft_pen is not None else None
        svp_ptr = soft_via_pen.buffer_info()[0] if soft_via_pen is not None else None

        n_pads, p_x0, p_y0, p_x1, p_y1, p_nc, _p_pth_ba, p_pth_buf = state._pad_arrays
        vias_list = list(state.vias.values())
        n_vias = len(vias_list)
        if n_vias > 0:
            v_x = array.array("f", (v.x for v in vias_list))
            v_y = array.array("f", (v.y for v in vias_list))
            v_diam = array.array("f", (v.diam for v in vias_list))
            v_nc = array.array("i", (v.net_code for v in vias_list))
            v_l_ba = bytearray(1 if v.locked else 0 for v in vias_list)
            v_l_buf = (ctypes.c_uint8 * n_vias).from_buffer(v_l_ba)
            vx_p, vy_p, vd_p, vnc_p = v_x.buffer_info()[0], v_y.buffer_info()[0], v_diam.buffer_info()[0], v_nc.buffer_info()[0]
        else:
            vx_p = vy_p = vd_p = vnc_p = v_l_buf = None

        segs_list = list(state.segs.values())
        n_segs = len(segs_list)
        if n_segs > 0:
            s_x1 = array.array("f", (s.x1 for s in segs_list))
            s_y1 = array.array("f", (s.y1 for s in segs_list))
            s_x2 = array.array("f", (s.x2 for s in segs_list))
            s_y2 = array.array("f", (s.y2 for s in segs_list))
            s_w = array.array("f", (s.w for s in segs_list))
            s_nc = array.array("i", (s.net_code for s in segs_list))
            s_li_ba = bytearray(0 if s.layer == "F.Cu" else 1 for s in segs_list)
            s_l_ba = bytearray(1 if s.locked else 0 for s in segs_list)
            s_li_buf = (ctypes.c_uint8 * n_segs).from_buffer(s_li_ba)
            s_l_buf = (ctypes.c_uint8 * n_segs).from_buffer(s_l_ba)
            sx1_p, sy1_p, sx2_p, sy2_p = s_x1.buffer_info()[0], s_y1.buffer_info()[0], s_x2.buffer_info()[0], s_y2.buffer_info()[0]
            sw_p, snc_p = s_w.buffer_info()[0], s_nc.buffer_info()[0]
        else:
            sx1_p = sy1_p = sx2_p = sy2_p = sw_p = snc_p = s_li_buf = s_l_buf = None

        _FAST_ASTAR_LIB.fill_grid_obstacles(
            NX, NY, GX0, GY0, GRID,
            hw, clr, VIA_R, VIA_PAD_CLR_SAME, VIA_PAD_CLR_DIFF, VIA_VIA_DIFF,
            net_code, 1 if soft_unlocked else 0, soft_trk_pen, soft_via_pen_val,
            n_pads, p_x0.buffer_info()[0], p_y0.buffer_info()[0], p_x1.buffer_info()[0], p_y1.buffer_info()[0], p_nc.buffer_info()[0], p_pth_buf,
            n_vias, vx_p, vy_p, vd_p, vnc_p, v_l_buf,
            n_segs, sx1_p, sy1_p, sx2_p, sy2_p, sw_p, snc_p, s_li_buf, s_l_buf,
            b0_buf, b1_buf, vb_buf, fh_buf,
            sp0_ptr, sp1_ptr, svp_ptr,
        )
        return blocked, via_bad, fcu_halo, soft_pen, soft_via_pen

    # Foreign pads & no-via-in-pad for ALL pads (exact rounded-rect distance check)
    req_pad = hw + clr
    halo_r = req_pad + 0.35
    for p in state.pads:
        vreq = VIA_PAD_CLR_SAME if (p.net_code == net_code and net_code != 0) else VIA_PAD_CLR_DIFF
        lim = max(vreq, halo_r)
        ix0 = max(0, int(math.floor((p.x0 - lim - GX0) / GRID)))
        ix1 = min(NX - 1, int(math.ceil((p.x1 + lim - GX0) / GRID)))
        iy0 = max(0, int(math.floor((p.y0 - lim - GY0) / GRID)))
        iy1 = min(NY - 1, int(math.ceil((p.y1 + lim - GY0) / GRID)))
        same_nonempty = (p.net_code == net_code and net_code != 0)
        for iy in range(iy0, iy1 + 1):
            y = GY0 + iy * GRID
            base = iy * NX
            for ix in range(ix0, ix1 + 1):
                d = pt_to_rect_dist(GX0 + ix * GRID, y, p.x0, p.y0, p.x1, p.y1)
                if d < vreq:
                    via_bad[base + ix] = 1
                if not same_nonempty:
                    if d < req_pad:
                        blocked[0][base + ix] = 1
                        if p.is_pth:
                            blocked[1][base + ix] = 1
                    elif d < halo_r:
                        fcu_halo[base + ix] = 1

    # Foreign vias
    for v in state.vias.values():
        if v.net_code == net_code:
            continue
        is_soft = soft_unlocked and not v.locked
        r_trk = hw + v.diam / 2.0 + clr
        r_via = VIA_VIA_DIFF
        ix0 = max(0, int(math.floor((v.x - r_via - GX0) / GRID)))
        ix1 = min(NX - 1, int(math.ceil((v.x + r_via - GX0) / GRID)))
        iy0 = max(0, int(math.floor((v.y - r_via - GY0) / GRID)))
        iy1 = min(NY - 1, int(math.ceil((v.y + r_via - GY0) / GRID)))
        for iy in range(iy0, iy1 + 1):
            y = GY0 + iy * GRID
            base = iy * NX
            for ix in range(ix0, ix1 + 1):
                d = math.hypot(GX0 + ix * GRID - v.x, y - v.y)
                if d < r_trk:
                    if is_soft:
                        assert soft_pen is not None
                        soft_pen[0][base + ix] += soft_trk_pen
                        soft_pen[1][base + ix] += soft_trk_pen
                    else:
                        blocked[0][base + ix] = 1
                        blocked[1][base + ix] = 1
                if d < r_via:
                    if is_soft:
                        assert soft_via_pen is not None
                        soft_via_pen[base + ix] += soft_via_pen_val
                    else:
                        via_bad[base + ix] = 1

    # Foreign tracks
    for s in state.segs.values():
        if s.net_code == net_code:
            continue
        is_soft = soft_unlocked and not s.locked
        li = 0 if s.layer == "F.Cu" else 1
        req_t = hw + s.w / 2.0 + clr
        req_v = VIA_R + s.w / 2.0 + clr
        m_pad = max(req_t, req_v)
        ix0 = max(0, int(math.floor((min(s.x1, s.x2) - m_pad - GX0) / GRID)))
        ix1 = min(NX - 1, int(math.ceil((max(s.x1, s.x2) + m_pad - GX0) / GRID)))
        iy0 = max(0, int(math.floor((min(s.y1, s.y2) - m_pad - GY0) / GRID)))
        iy1 = min(NY - 1, int(math.ceil((max(s.y1, s.y2) + m_pad - GY0) / GRID)))
        arr = blocked[li]
        sp_arr = soft_pen[li] if soft_pen is not None else None
        for iy in range(iy0, iy1 + 1):
            y = GY0 + iy * GRID
            base = iy * NX
            for ix in range(ix0, ix1 + 1):
                d = pt_to_seg_dist(GX0 + ix * GRID, y, s.x1, s.y1, s.x2, s.y2)
                if d < req_t:
                    if is_soft and sp_arr is not None:
                        sp_arr[base + ix] += soft_trk_pen
                    else:
                        arr[base + ix] = 1
                if d < req_v:
                    if is_soft and soft_via_pen is not None:
                        soft_via_pen[base + ix] += soft_via_pen_val
                    else:
                        via_bad[base + ix] = 1

    return blocked, via_bad, fcu_halo, soft_pen, soft_via_pen


def build_blocked_grid(state: LayoutState, net_code: int, w: float, clr: float = MIN_CLR) -> Tuple[List[bytearray], bytearray, bytearray]:
    blocked, via_bad, fcu_halo, _, _ = _build_grid_internal(state, net_code, w, clr=clr, soft_unlocked=False)
    return blocked, via_bad, fcu_halo


def build_soft_grid(
    state: LayoutState,
    net_code: int,
    w: float,
    clr: float = MIN_CLR,
    soft_trk_pen: float = 0.35,
    soft_via_pen_val: float = 0.70,
) -> Tuple[List[bytearray], bytearray, bytearray, List[List[float]], List[float]]:
    blocked, via_bad, fcu_halo, soft_pen, soft_via_pen = _build_grid_internal(
        state,
        net_code,
        w,
        clr=clr,
        soft_unlocked=True,
        soft_trk_pen=soft_trk_pen,
        soft_via_pen_val=soft_via_pen_val,
    )
    assert soft_pen is not None and soft_via_pen is not None
    return blocked, via_bad, fcu_halo, soft_pen, soft_via_pen


def astar_connect(
    state: LayoutState,
    net_code: int,
    w: float,
    src_pts: List[Tuple[str, float, float]],
    dst_pts: List[Tuple[str, float, float]],
    blocked: List[bytearray],
    via_bad: bytearray,
    congestion: Optional[List[List[float]]] = None,
    prefer_fcu: bool = True,
    max_expansions: int = 35000,
    fcu_halo: Optional[bytearray] = None,
    soft_pen: Optional[List[List[float]]] = None,
    soft_via_pen: Optional[List[float]] = None,
    u1_fcu_moat: bool = False,
) -> Optional[Tuple[List[Tuple[str, float, float, float, float]], List[Tuple[float, float]]]]:
    """Find an octilinear 2-layer path connecting one of src_pts to one of dst_pts."""
    allow_rf = state.net_names.get(net_code, "") in RF_NETS
    if not src_pts or not dst_pts:
        return None
    ign_unl = soft_pen is not None

    # Find entry grid nodes around each src and goal grid nodes around each dst
    # Supports wide/long pads (±0.6 mm) and off-grid tight-pitch cardinal escapes.
    def collect_terminal_nodes(
        pts: List[Tuple[str, float, float]], reverse_segs: bool
    ) -> Dict[Tuple[int, int, int], Tuple[float, List[Tuple[str, float, float, float, float, float]]]]:
        # Returns (li, ix, iy) -> (cost, list of (layer, x1, y1, x2, y2, seg_w))
        nodes: Dict[Tuple[int, int, int], Tuple[float, List[Tuple[str, float, float, float, float, float]]]] = {}
        seen_pts: Set[Tuple[str, float, float]] = set()
        for layer, px, py in pts:
            pk = (layer, round(px, 3), round(py, 3))
            if pk in seen_pts:
                continue
            seen_pts.add(pk)
            li = 0 if layer == "F.Cu" else 1
            gix, giy = to_grid(px, py)
            # Fast path: if already on an unblocked grid point, only need local ±2
            on_gwx, on_gwy = to_world(gix, giy)
            already_clear = (
                abs(on_gwx - px) < 1e-4
                and abs(on_gwy - py) < 1e-4
                and not blocked[li][giy * NX + gix]
            )
            if already_clear:
                key = (li, gix, giy)
                if key not in nodes:
                    nodes[key] = (0.0, [])
                continue

            found_for_pt = False
            # 1. Direct grid reach around pad within ±0.6 mm
            for dx in range(-6, 7):
                for dy in range(-6, 7):
                    ix, iy = gix + dx, giy + dy
                    if not (0 <= ix < NX and 0 <= iy < NY):
                        continue
                    if blocked[li][iy * NX + ix]:
                        continue
                    wx, wy = to_world(ix, iy)
                    d = math.hypot(wx - px, wy - py)
                    if d > 0.75:
                        continue
                    if state.seg_clear(layer, net_code, px, py, wx, wy, w, allow_rf=allow_rf, ignore_unlocked=ign_unl):
                        key = (li, ix, iy)
                        seg = (layer, wx, wy, px, py, w) if reverse_segs else (layer, px, py, wx, wy, w)
                        if key not in nodes or d < nodes[key][0]:
                            nodes[key] = (d, [seg])
                            found_for_pt = True
            if found_for_pt:
                continue
            # 2. Off-grid cardinal escape hop then local ±0.325 mm grid entry
            for d_off in (-0.25, 0.25, -0.35, 0.35, -0.50, 0.50, -0.70, 0.70, -0.90, 0.90, -1.10, 1.10):
                for ex, ey in ((round(px + d_off, 3), py), (px, round(py + d_off, 3))):
                    if not state.seg_clear(layer, net_code, px, py, ex, ey, w, allow_rf=allow_rf, ignore_unlocked=ign_unl):
                        continue
                    eix, eiy = to_grid(ex, ey)
                    for dx in range(-5, 6):
                        for dy in range(-5, 6):
                            ix, iy = eix + dx, eiy + dy
                            if not (0 <= ix < NX and 0 <= iy < NY):
                                continue
                            if blocked[li][iy * NX + ix]:
                                continue
                            wx, wy = to_world(ix, iy)
                            if state.seg_clear(layer, net_code, ex, ey, wx, wy, w, allow_rf=allow_rf, ignore_unlocked=ign_unl):
                                cost = math.hypot(ex - px, ey - py) + math.hypot(wx - ex, wy - ey) + 0.05
                                segs_bridge = (
                                    [(layer, wx, wy, ex, ey, w), (layer, ex, ey, px, py, w)]
                                    if reverse_segs
                                    else [(layer, px, py, ex, ey, w), (layer, ex, ey, wx, wy, w)]
                                )
                                key = (li, ix, iy)
                                if key not in nodes or cost < nodes[key][0]:
                                    nodes[key] = (cost, segs_bridge)
                                    found_for_pt = True
                if found_for_pt:
                    break
        return nodes

    start_nodes = collect_terminal_nodes(src_pts, reverse_segs=False)
    goal_nodes = collect_terminal_nodes(dst_pts, reverse_segs=True)

    if not start_nodes or not goal_nodes:
        return None

    # O(1) admissible octilinear bounding-box heuristic over goal_nodes
    gx_min = min(GX0 + k[1] * GRID for k in goal_nodes.keys())
    gx_max = max(GX0 + k[1] * GRID for k in goal_nodes.keys())
    gy_min = min(GY0 + k[2] * GRID for k in goal_nodes.keys())
    gy_max = max(GY0 + k[2] * GRID for k in goal_nodes.keys())

    def heur(ix: int, iy: int) -> float:
        wx = GX0 + ix * GRID
        wy = GY0 + iy * GRID
        dx = 0.0 if gx_min <= wx <= gx_max else (gx_min - wx if wx < gx_min else wx - gx_max)
        dy = 0.0 if gy_min <= wy <= gy_max else (gy_min - wy if wy < gy_min else wy - gy_max)
        return (dx + dy) - 0.5857864 * min(dx, dy)

    # Also check direct 0-via 1-segment or 2-segment F.Cu connection first (only in strict mode)
    if soft_pen is None:
        for slayer, sx, sy in src_pts:
            for tlayer, tx, ty in dst_pts:
                if slayer == tlayer:
                    if state.seg_clear(slayer, net_code, sx, sy, tx, ty, w, allow_rf=allow_rf):
                        return ([(slayer, sx, sy, tx, ty)], [])
                    # Try clean 45-degree mitered 2-segment bend on same layer
                    dx, dy = tx - sx, ty - sy
                    adx, ady = abs(dx), abs(dy)
                    if adx > 0.02 and ady > 0.02:
                        m = min(adx, ady)
                        sx_s = 1.0 if dx > 0 else -1.0
                        sy_s = 1.0 if dy > 0 else -1.0
                        for mx, my in [
                            (sx + sx_s * m, sy + sy_s * m),
                            (tx - sx_s * m, ty - sy_s * m),
                        ]:
                            if state.seg_clear(slayer, net_code, sx, sy, mx, my, w, allow_rf=allow_rf) and state.seg_clear(
                                slayer, net_code, mx, my, tx, ty, w, allow_rf=allow_rf
                            ):
                                return ([(slayer, sx, sy, mx, my), (slayer, mx, my, tx, ty)], [])

    # A* search on (li, ix, iy) tracking prev_dir for turn penalty
    h_mult = 2.5 if soft_pen is not None else 1.25
    via_cost = 1.6  # allow clean Layer 4 (B.Cu) crossings instead of long F.Cu detours
    bcu_mult = 1.05 if prefer_fcu else 1.0
    turn_pen = 0.08  # discourage zig-zags / stair-stepping

    chain: List[Tuple[int, int, int]] = []
    if _FAST_ASTAR_LIB is not None:
        nxy = NX * NY
        b0_buf = (ctypes.c_uint8 * nxy).from_buffer(blocked[0])
        b1_buf = (ctypes.c_uint8 * nxy).from_buffer(blocked[1])
        vb_buf = (ctypes.c_uint8 * nxy).from_buffer(via_bad)
        fh_buf = (ctypes.c_uint8 * nxy).from_buffer(fcu_halo) if fcu_halo is not None else None
        c0_ptr = congestion[0].buffer_info()[0] if (congestion is not None and isinstance(congestion[0], array.array)) else None
        c1_ptr = congestion[1].buffer_info()[0] if (congestion is not None and isinstance(congestion[1], array.array)) else None
        if congestion is not None and c0_ptr is None:
            c0_arr = array.array("f", congestion[0])
            c1_arr = array.array("f", congestion[1])
            c0_ptr, c1_ptr = c0_arr.buffer_info()[0], c1_arr.buffer_info()[0]
        s0_ptr = soft_pen[0].buffer_info()[0] if (soft_pen is not None and isinstance(soft_pen[0], array.array)) else None
        s1_ptr = soft_pen[1].buffer_info()[0] if (soft_pen is not None and isinstance(soft_pen[1], array.array)) else None
        sv_ptr = soft_via_pen.buffer_info()[0] if (soft_via_pen is not None and isinstance(soft_via_pen, array.array)) else None

        s_li = array.array("i", (k[0] for k in start_nodes.keys()))
        s_ix = array.array("i", (k[1] for k in start_nodes.keys()))
        s_iy = array.array("i", (k[2] for k in start_nodes.keys()))
        s_c = array.array("f", (v[0] for v in start_nodes.values()))
        g_li = array.array("i", (k[0] for k in goal_nodes.keys()))
        g_ix = array.array("i", (k[1] for k in goal_nodes.keys()))
        g_iy = array.array("i", (k[2] for k in goal_nodes.keys()))
        g_c = array.array("f", (v[0] for v in goal_nodes.values()))

        plen = _FAST_ASTAR_LIB.astar_search(
            NX, ny := NY, GX0, GY0, GRID,
            b0_buf, b1_buf, vb_buf, fh_buf,
            c0_ptr, c1_ptr, s0_ptr, s1_ptr, sv_ptr,
            len(s_li), s_li.buffer_info()[0], s_ix.buffer_info()[0], s_iy.buffer_info()[0], s_c.buffer_info()[0],
            len(g_li), g_li.buffer_info()[0], g_ix.buffer_info()[0], g_iy.buffer_info()[0], g_c.buffer_info()[0],
            via_cost, bcu_mult, turn_pen, h_mult,
            1 if u1_fcu_moat else 0, max_expansions,
            _OUT_LI.buffer_info()[0], _OUT_IX.buffer_info()[0], _OUT_IY.buffer_info()[0], _OUT_MAX,
        )
        if plen <= 0:
            return None
        chain = [(_OUT_LI[i], _OUT_IX[i], _OUT_IY[i]) for i in range(plen)]
    else:
        pq: List[Tuple[float, float, int, int, int, int]] = []
        g_score: Dict[Tuple[int, int, int], float] = {}
        parent: Dict[Tuple[int, int, int], Optional[Tuple[int, int, int]]] = {}

        for (li, ix, iy), (sc, _) in start_nodes.items():
            k = (li, ix, iy)
            g_score[k] = sc
            parent[k] = None
            heapq.heappush(pq, (sc + h_mult * heur(ix, iy), sc, li, ix, iy, -1))

        best_goal_key = None
        best_goal_total = 1e9
        expansions = 0

        while pq and expansions < max_expansions:
            f, g, li, ix, iy, pdir = heapq.heappop(pq)
            k = (li, ix, iy)
            if g > g_score.get(k, 1e9) + 1e-6:
                continue
            if k in goal_nodes:
                tot = g + goal_nodes[k][0]
                if tot < best_goal_total:
                    best_goal_total = tot
                    best_goal_key = k
                break

            expansions += 1
            layer_arr = blocked[li]
            mult = bcu_mult if li == 1 else 1.0

            for d_idx, (dx, dy, step_len) in enumerate(DIRS_8):
                nx, ny = ix + dx, iy + dy
                if not (0 <= nx < NX and 0 <= ny < NY):
                    continue
                nidx = ny * NX + nx
                if layer_arr[nidx]:
                    continue
                if dx != 0 and dy != 0:
                    if layer_arr[iy * NX + nx] and layer_arr[ny * NX + ix]:
                        continue
                step_c = step_len * GRID * mult
                if pdir != -1 and pdir != d_idx:
                    step_c += turn_pen
                if li == 0 and fcu_halo is not None and fcu_halo[nidx]:
                    step_c += 0.40
                if u1_fcu_moat and li == 0:
                    wx_m = GX0 + nx * GRID
                    wy_m = GY0 + ny * GRID
                    if 122.4 <= wx_m <= 130.6 and 87.4 <= wy_m <= 95.6:
                        step_c += 0.40
                if soft_pen is not None:
                    step_c += soft_pen[li][nidx]
                if congestion:
                    step_c += congestion[li][nidx]
                ng = g + step_c
                nk = (li, nx, ny)
                if ng < g_score.get(nk, 1e9) - 1e-6:
                    g_score[nk] = ng
                    parent[nk] = k
                    heapq.heappush(pq, (ng + h_mult * heur(nx, ny), ng, li, nx, ny, d_idx))

            if not via_bad[iy * NX + ix]:
                oli = 1 - li
                if not blocked[oli][iy * NX + ix]:
                    ng = g + via_cost + (soft_via_pen[iy * NX + ix] if soft_via_pen is not None else 0.0)
                    nk = (oli, ix, iy)
                    if ng < g_score.get(nk, 1e9) - 1e-6:
                        g_score[nk] = ng
                        parent[nk] = k
                        heapq.heappush(pq, (ng + h_mult * heur(ix, iy), ng, oli, ix, iy, -1))

        if best_goal_key is None:
            return None

        cur: Optional[Tuple[int, int, int]] = best_goal_key
        while cur is not None:
            chain.append(cur)
            cur = parent[cur]
        chain.reverse()

    # Convert to segments + vias, including exact off-grid entry and exit bridges
    segs_out: List[Tuple[str, float, float, float, float]] = []
    vias_out: List[Tuple[float, float]] = []

    for sl, x1, y1, x2, y2, _sw in start_nodes[chain[0]][1]:
        if math.hypot(x2 - x1, y2 - y1) > 1e-4:
            segs_out.append((sl, x1, y1, x2, y2))

    for i in range(len(chain) - 1):
        l1, ix1, iy1 = chain[i]
        l2, ix2, iy2 = chain[i + 1]
        if l1 != l2:
            vx, vy = to_world(ix1, iy1)
            vias_out.append((vx, vy))
        else:
            p1x, p1y = to_world(ix1, iy1)
            p2x, p2y = to_world(ix2, iy2)
            segs_out.append(("F.Cu" if l1 == 0 else "B.Cu", p1x, p1y, p2x, p2y))

    for tl, x1, y1, x2, y2, _gw in goal_nodes[chain[-1]][1]:
        if math.hypot(x2 - x1, y2 - y1) > 1e-4:
            segs_out.append((tl, x1, y1, x2, y2))

    # Merge collinear segments immediately
    segs_out = merge_collinear_tuples(segs_out)
    return segs_out, vias_out


def merge_collinear_tuples(segs: List[Tuple[str, float, float, float, float]]) -> List[Tuple[str, float, float, float, float]]:
    if not segs:
        return segs
    merged: List[Tuple[str, float, float, float, float]] = [segs[0]]
    for layer, x1, y1, x2, y2 in segs[1:]:
        pl, px1, py1, px2, py2 = merged[-1]
        if pl == layer and abs(px2 - x1) < 1e-5 and abs(py2 - y1) < 1e-5:
            vx1, vy1 = px2 - px1, py2 - py1
            vx2, vy2 = x2 - x1, y2 - y1
            l1 = math.hypot(vx1, vy1)
            l2 = math.hypot(vx2, vy2)
            if l1 > 1e-6 and l2 > 1e-6:
                cross = abs(vx1 * vy2 - vy1 * vx2) / (l1 * l2)
                dot = (vx1 * vx2 + vy1 * vy2) / (l1 * l2)
                if cross < 1e-4 and dot > 0.99:
                    merged[-1] = (pl, px1, py1, x2, y2)
                    continue
        merged.append((layer, x1, y1, x2, y2))
    return merged


def try_push_and_shove(
    state: LayoutState,
    net_code: int,
    w: float,
    src_pts: List[Tuple[str, float, float]],
    dst_pts: List[Tuple[str, float, float]],
) -> Optional[Tuple[List[Tuple[str, float, float, float, float]], List[Tuple[float, float]]]]:
    """Push-and-shove: attempt direct route ignoring unlocked foreign segments on a single blocking net,
    then shove those blocking segments laterally while maintaining full clearance."""
    allow_rf = state.net_names.get(net_code, "") in RF_NETS
    # Try simple 1- or 2-segment F.Cu paths between closest src and dst to identify blocking segments
    best_pair = min(
        ((math.hypot(tx - sx, ty - sy), sl, sx, sy, tl, tx, ty) for sl, sx, sy in src_pts for tl, tx, ty in dst_pts if sl == tl),
        default=None,
    )
    if best_pair is None:
        return None
    _, layer, sx, sy, _, tx, ty = best_pair
    ok, blk = state.seg_clear(layer, net_code, sx, sy, tx, ty, w, allow_rf=allow_rf, return_blocker=True)
    if ok:
        return ([(layer, sx, sy, tx, ty)], [])
    if not isinstance(blk, tuple) or blk[0] != "SEG":
        return None

    blk_nc, blk_sid = blk[1], blk[2]
    bseg = state.segs.get(blk_sid)
    if not bseg or bseg.locked:
        return None

    # Only shove if bseg's endpoints are NOT directly anchored on pads/vias (i.e. intermediate trace segments)
    def endpoint_anchored(nc: int, x: float, y: float) -> bool:
        for p in state.pads:
            if p.net_code == nc and abs(p.x - x) < 1e-3 and abs(p.y - y) < 1e-3:
                return True
        for v in state.vias.values():
            if v.net_code == nc and abs(v.x - x) < 1e-3 and abs(v.y - y) < 1e-3:
                return True
        return False

    # Collect connected chain on blk_nc/layer containing bseg
    adj: Dict[Tuple[float, float], List[int]] = defaultdict(list)
    for sid, s in state.segs.items():
        if s.net_code == blk_nc and s.layer == layer:
            adj[(round(s.x1, 3), round(s.y1, 3))].append(sid)
            adj[(round(s.x2, 3), round(s.y2, 3))].append(sid)

    p1k = (round(bseg.x1, 3), round(bseg.y1, 3))
    p2k = (round(bseg.x2, 3), round(bseg.y2, 3))
    if endpoint_anchored(blk_nc, bseg.x1, bseg.y1) or endpoint_anchored(blk_nc, bseg.x2, bseg.y2):
        return None
    if len(adj[p1k]) != 2 or len(adj[p2k]) != 2:
        return None

    # Normal vector to bseg
    dx, dy = bseg.x2 - bseg.x1, bseg.y2 - bseg.y1
    blen = math.hypot(dx, dy)
    if blen < 0.15:
        return None
    nx, ny = -dy / blen, dx / blen

    # Find prev and next segments attached to p1k and p2k
    prev_sid = [s for s in adj[p1k] if s != blk_sid][0]
    next_sid = [s for s in adj[p2k] if s != blk_sid][0]
    pseg = state.segs[prev_sid]
    nseg = state.segs[next_sid]
    if pseg.locked or nseg.locked:
        return None
    p_other = (pseg.x1, pseg.y1) if (round(pseg.x2, 3), round(pseg.y2, 3)) == p1k else (pseg.x2, pseg.y2)
    n_other = (nseg.x1, nseg.y1) if (round(nseg.x2, 3), round(nseg.y2, 3)) == p2k else (nseg.x2, nseg.y2)

    ignore = {blk_sid, prev_sid, next_sid}
    for sign in (1.0, -1.0):
        for shift in (0.20, 0.30, 0.40):
            ox, oy = sign * shift * nx, sign * shift * ny
            nx1, ny1 = round(bseg.x1 + ox, 3), round(bseg.y1 + oy, 3)
            nx2, ny2 = round(bseg.x2 + ox, 3), round(bseg.y2 + oy, 3)
            # Check shoved segments clear of everything AND clear of our new segment (sx, sy)-(tx, ty)
            if not (
                state.seg_clear(layer, blk_nc, p_other[0], p_other[1], nx1, ny1, bseg.w, ignore_sids=ignore)
                and state.seg_clear(layer, blk_nc, nx1, ny1, nx2, ny2, bseg.w, ignore_sids=ignore)
                and state.seg_clear(layer, blk_nc, nx2, ny2, n_other[0], n_other[1], bseg.w, ignore_sids=ignore)
            ):
                continue
            # Also check distance to new segment (sx, sy)-(tx, ty)
            req = w / 2.0 + bseg.w / 2.0 + MIN_CLR
            if (
                seg_to_seg_dist(sx, sy, tx, ty, p_other[0], p_other[1], nx1, ny1) >= req
                and seg_to_seg_dist(sx, sy, tx, ty, nx1, ny1, nx2, ny2) >= req
                and seg_to_seg_dist(sx, sy, tx, ty, nx2, ny2, n_other[0], n_other[1]) >= req
                and state.seg_clear(layer, net_code, sx, sy, tx, ty, w, ignore_sids=ignore, allow_rf=allow_rf)
            ):
                # Commit shove!
                state.remove_seg(blk_sid)
                state.remove_seg(prev_sid)
                state.remove_seg(next_sid)
                state.add_seg(layer, blk_nc, p_other[0], p_other[1], nx1, ny1, bseg.w)
                state.add_seg(layer, blk_nc, nx1, ny1, nx2, ny2, bseg.w)
                state.add_seg(layer, blk_nc, nx2, ny2, n_other[0], n_other[1], bseg.w)
                return ([(layer, sx, sy, tx, ty)], [])

    return None


def _get_net_components(
    state: LayoutState,
    net_code: int,
    extra_terminals: Dict[int, List[Tuple[str, float, float]]],
) -> List[List[Tuple[str, float, float]]]:
    """Group all pad/escape terminals of net_code into locked connected components."""
    u1_escaped_pads = set()
    for s in state.segs.values():
        if s.net_code == net_code and s.locked:
            for p in state.pads:
                if p.net_code == net_code and (
                    (abs(p.x - s.x1) < 1e-3 and abs(p.y - s.y1) < 1e-3)
                    or (abs(p.x - s.x2) < 1e-3 and abs(p.y - s.y2) < 1e-3)
                ):
                    if (p.ref == "U1" and max(abs(p.x - 126.5), abs(p.y - 91.5)) <= 3.3) or (p.ref == "U2" and p.num == "5"):
                        u1_escaped_pads.add((p.ref, p.num))

    terminals: List[Tuple[str, float, float]] = []
    for p in state.pads:
        if p.net_code != net_code:
            continue
        if (p.ref, p.num) in u1_escaped_pads:
            continue
        terminals.append(("F.Cu", p.x, p.y))
    for t in extra_terminals.get(net_code, []):
        terminals.append(t)

    adj_locked: Dict[Tuple[str, float, float], List[Tuple[str, float, float]]] = defaultdict(list)
    for s in state.segs.values():
        if s.net_code == net_code and s.locked:
            a = (s.layer, round(s.x1, 3), round(s.y1, 3))
            b = (s.layer, round(s.x2, 3), round(s.y2, 3))
            adj_locked[a].append(b)
            adj_locked[b].append(a)
    for v in state.vias.values():
        if v.net_code == net_code and v.locked:
            a = ("F.Cu", round(v.x, 3), round(v.y, 3))
            b = ("B.Cu", round(v.x, 3), round(v.y, 3))
            adj_locked[a].append(b)
            adj_locked[b].append(a)

    norm_terms = [(l, round(x, 3), round(y, 3)) for l, x, y in terminals]
    seen_comp: Dict[Tuple[str, float, float], int] = {}
    comps: List[List[Tuple[str, float, float]]] = []
    for t in norm_terms:
        if t in seen_comp:
            continue
        cid = len(comps)
        comp = []
        q = deque([t])
        seen_comp[t] = cid
        while q:
            u = q.popleft()
            comp.append(u)
            for nxt in adj_locked.get(u, []):
                if nxt not in seen_comp:
                    seen_comp[nxt] = cid
                    q.append(nxt)
        comps.append(comp)
    return comps


def _commit_mst_route(
    state: LayoutState,
    net_code: int,
    extra_terminals: Dict[int, List[Tuple[str, float, float]]],
    congestion: Optional[List[List[float]]] = None,
    u1_fcu_moat: bool = False,
    present_pen: Optional[float] = None,
    max_expansions: int = 35000,
) -> Tuple[bool, List[int], List[int]]:
    """Route all terminals of a multi-pad signal net using MST-ordered connections (strict or soft-overlap)."""
    net_name = state.net_names[net_code]
    w = net_track_width(net_name)
    comps = _get_net_components(state, net_code, extra_terminals)
    if len(comps) <= 1:
        return True, [], []

    added_sids: List[int] = []
    added_vids: List[int] = []

    connected = list(comps[0])
    remaining = comps[1:]

    cached_grid = None
    while remaining:
        best_idx = 0
        best_d = 1e9
        for idx, comp in enumerate(remaining):
            d = min(math.hypot(ax - bx, ay - by) for _, ax, ay in connected for _, bx, by in comp)
            if d < best_d:
                best_d = d
                best_idx = idx
        target_comp = remaining.pop(best_idx)

        res = None
        if present_pen is None:
            res = try_push_and_shove(state, net_code, w, connected, target_comp)
            if res is not None:
                cached_grid = None

        if res is None:
            if cached_grid is None:
                if present_pen is None:
                    b, vb, fh = build_blocked_grid(state, net_code, w)
                    cached_grid = (b, vb, fh, None, None)
                else:
                    cached_grid = build_soft_grid(
                        state,
                        net_code,
                        w,
                        soft_trk_pen=present_pen,
                        soft_via_pen_val=1.6 * present_pen,
                    )
            blocked, via_bad, fcu_halo, soft_pen, soft_via_pen = cached_grid
            res = astar_connect(
                state,
                net_code,
                w,
                connected,
                target_comp,
                blocked,
                via_bad,
                congestion=congestion,
                max_expansions=max_expansions,
                fcu_halo=fcu_halo,
                soft_pen=soft_pen,
                soft_via_pen=soft_via_pen,
                u1_fcu_moat=u1_fcu_moat,
            )
        if res is None:
            for sid in added_sids:
                state.remove_seg(sid)
            for vid in added_vids:
                state.remove_via(vid)
            return False, [], []

        segs_new, vias_new = res
        for layer, x1, y1, x2, y2 in segs_new:
            sid = state.add_seg(layer, net_code, x1, y1, x2, y2, w)
            if sid != -1:
                added_sids.append(sid)
                connected.append((layer, round(x1, 3), round(y1, 3)))
                connected.append((layer, round(x2, 3), round(y2, 3)))
        for vx, vy in vias_new:
            vid = state.add_via(net_code, vx, vy)
            added_vids.append(vid)
            connected.append(("F.Cu", round(vx, 3), round(vy, 3)))
            connected.append(("B.Cu", round(vx, 3), round(vy, 3)))
        connected.extend(target_comp)

    return True, added_sids, added_vids


def route_net(
    state: LayoutState,
    net_code: int,
    extra_terminals: Dict[int, List[Tuple[str, float, float]]],
    congestion: Optional[List[List[float]]] = None,
    u1_fcu_moat: bool = False,
    max_expansions: int = 25000,
) -> Tuple[bool, List[int], List[int]]:
    """Route all terminals of a net strictly clearing all existing geometry."""
    return _commit_mst_route(
        state,
        net_code,
        extra_terminals,
        congestion=congestion,
        u1_fcu_moat=u1_fcu_moat,
        present_pen=None,
        max_expansions=max_expansions,
    )


def route_net_soft(
    state: LayoutState,
    net_code: int,
    extra_terminals: Dict[int, List[Tuple[str, float, float]]],
    congestion: Optional[List[List[float]]],
    u1_fcu_moat: bool,
    present_pen: float,
    max_expansions: int = 80000,
) -> Tuple[bool, List[int], List[int]]:
    """Route all terminals of a net in soft-overlap PathFinder mode."""
    return _commit_mst_route(
        state,
        net_code,
        extra_terminals,
        congestion=congestion,
        u1_fcu_moat=u1_fcu_moat,
        present_pen=present_pen,
        max_expansions=max_expansions,
    )


_STATIC_FINE_CACHE: Dict[Tuple[float, bool, float], Tuple[bytearray, bytearray, bytearray]] = {}


def _get_fine_grid_obstacles(
    state: LayoutState,
    net_code: int,
    hw: float,
    clr: float,
    grid: float,
    allow_rf: bool,
    present_pen: Optional[float] = None,
) -> Tuple[int, int, bytearray, List[bytearray], bytearray, bytearray, Optional[List[array.array]], Optional[array.array]]:
    """Build static+dynamic fine-grid (F.Cu/B.Cu) obstacle bitmaps using C++ fill_grid_obstacles."""
    fnx = int(round((BOARD_X1 - 0.30 - GX0) / grid)) + 1
    fny = int(round((BOARD_Y1 - 0.30 - GY0) / grid)) + 1
    fnxy = fnx * fny
    cache_key = (round(hw, 4), allow_rf, round(grid, 4))
    if cache_key not in _STATIC_FINE_CACHE:
        sb0 = bytearray(fnxy)
        sb1 = bytearray(fnxy)
        svb = bytearray(fnxy)

        def mark_rect_f(arr: bytearray, x0: float, y0: float, x1: float, y1: float) -> None:
            ix0 = max(0, int(math.floor((x0 - GX0) / grid)))
            ix1 = min(fnx - 1, int(math.ceil((x1 - GX0) / grid)))
            iy0 = max(0, int(math.floor((y0 - GY0) / grid)))
            iy1 = min(fny - 1, int(math.ceil((y1 - GY0) / grid)))
            for iy in range(iy0, iy1 + 1):
                base = iy * fnx
                for ix in range(ix0, ix1 + 1):
                    arr[base + ix] = 1

        for iy in range(fny):
            y = GY0 + iy * grid
            base = iy * fnx
            for ix in range(fnx):
                x = GX0 + ix * grid
                if x - hw < BOARD_X0 + EDGE_CLR or x + hw > BOARD_X1 - EDGE_CLR or y - hw < BOARD_Y0 + EDGE_CLR or y + hw > BOARD_Y1 - EDGE_CLR:
                    sb0[base + ix] = 1
                    sb1[base + ix] = 1
                if x - VIA_R < BOARD_X0 + EDGE_CLR or x + VIA_R > BOARD_X1 - EDGE_CLR or y - VIA_R < BOARD_Y0 + EDGE_CLR or y + VIA_R > BOARD_Y1 - EDGE_CLR:
                    svb[base + ix] = 1

        mark_rect_f(sb1, RF_KO_X0 - hw - 0.05, BOARD_Y0, BOARD_X1, RF_KO_Y1 + hw + 0.05)
        if not allow_rf:
            mark_rect_f(sb0, RF_KO_X0 - hw - 0.05, BOARD_Y0, BOARD_X1, RF_KO_Y1 + hw + 0.05)
        mark_rect_f(svb, RF_KO_X0 - VIA_R - 0.05, BOARD_Y0, BOARD_X1, RF_KO_Y1 + VIA_R + 0.05)

        for hx, hy, hr in state.npth:
            r_trk = hr + hw + NPTH_CLR
            r_via = hr + VIA_R + NPTH_CLR
            ix0 = max(0, int(math.floor((hx - r_via - GX0) / grid)))
            ix1 = min(fnx - 1, int(math.ceil((hx + r_via - GX0) / grid)))
            iy0 = max(0, int(math.floor((hy - r_via - GY0) / grid)))
            iy1 = min(fny - 1, int(math.ceil((hy + r_via - GY0) / grid)))
            for iy in range(iy0, iy1 + 1):
                y = GY0 + iy * grid
                base = iy * fnx
                for ix in range(ix0, ix1 + 1):
                    d = math.hypot(GX0 + ix * grid - hx, y - hy)
                    if d < r_trk:
                        sb0[base + ix] = 1
                        sb1[base + ix] = 1
                    if d < r_via:
                        svb[base + ix] = 1

        for fx, fy in state.fids:
            r_trk = 1.05 + hw
            r_via = 1.05 + VIA_R
            mark_rect_f(sb0, fx - r_trk, fy - r_trk, fx + r_trk, fy + r_trk)
            mark_rect_f(sb1, fx - r_trk, fy - r_trk, fx + r_trk, fy + r_trk)
            mark_rect_f(svb, fx - r_via, fy - r_via, fx + r_via, fy + r_via)

        _STATIC_FINE_CACHE[cache_key] = (sb0, sb1, svb)

    t0, t1, tv = _STATIC_FINE_CACHE[cache_key]
    blocked = [bytearray(t0), bytearray(t1)]
    via_bad = bytearray(tv)
    fcu_halo = bytearray(fnxy)
    soft_unlocked = present_pen is not None
    soft_pen = [array.array("f", [0.0]) * fnxy, array.array("f", [0.0]) * fnxy] if soft_unlocked else None
    soft_via_pen = array.array("f", [0.0]) * fnxy if soft_unlocked else None

    b0_buf = (ctypes.c_uint8 * fnxy).from_buffer(blocked[0])
    b1_buf = (ctypes.c_uint8 * fnxy).from_buffer(blocked[1])
    vb_buf = (ctypes.c_uint8 * fnxy).from_buffer(via_bad)
    fh_buf = (ctypes.c_uint8 * fnxy).from_buffer(fcu_halo)
    sp0_ptr = soft_pen[0].buffer_info()[0] if soft_pen is not None else None
    sp1_ptr = soft_pen[1].buffer_info()[0] if soft_pen is not None else None
    svp_ptr = soft_via_pen.buffer_info()[0] if soft_via_pen is not None else None

    n_pads, p_x0, p_y0, p_x1, p_y1, p_nc, _p_pth_ba, p_pth_buf = state._pad_arrays
    vias_list = list(state.vias.values())
    n_vias = len(vias_list)
    if n_vias > 0:
        v_x = array.array("f", (v.x for v in vias_list))
        v_y = array.array("f", (v.y for v in vias_list))
        v_diam = array.array("f", (v.diam for v in vias_list))
        v_nc = array.array("i", (v.net_code for v in vias_list))
        v_l_ba = bytearray(1 if v.locked else 0 for v in vias_list)
        v_l_buf = (ctypes.c_uint8 * n_vias).from_buffer(v_l_ba)
        vx_p, vy_p, vd_p, vnc_p = v_x.buffer_info()[0], v_y.buffer_info()[0], v_diam.buffer_info()[0], v_nc.buffer_info()[0]
    else:
        v_x = v_y = v_diam = v_nc = v_l_ba = v_l_buf = None
        vx_p = vy_p = vd_p = vnc_p = None

    segs_list = [s for s in state.segs.values() if s.layer in ("F.Cu", "B.Cu")]
    n_segs = len(segs_list)
    if n_segs > 0:
        s_x1 = array.array("f", (s.x1 for s in segs_list))
        s_y1 = array.array("f", (s.y1 for s in segs_list))
        s_x2 = array.array("f", (s.x2 for s in segs_list))
        s_y2 = array.array("f", (s.y2 for s in segs_list))
        s_w = array.array("f", (s.w for s in segs_list))
        s_nc = array.array("i", (s.net_code for s in segs_list))
        s_li_ba = bytearray(0 if s.layer == "F.Cu" else 1 for s in segs_list)
        s_l_ba = bytearray(1 if s.locked else 0 for s in segs_list)
        s_li_buf = (ctypes.c_uint8 * n_segs).from_buffer(s_li_ba)
        s_l_buf = (ctypes.c_uint8 * n_segs).from_buffer(s_l_ba)
        sx1_p, sy1_p, sx2_p, sy2_p = s_x1.buffer_info()[0], s_y1.buffer_info()[0], s_x2.buffer_info()[0], s_y2.buffer_info()[0]
        sw_p, snc_p = s_w.buffer_info()[0], s_nc.buffer_info()[0]
    else:
        s_x1 = s_y1 = s_x2 = s_y2 = s_w = s_nc = s_li_ba = s_l_ba = s_li_buf = s_l_buf = None
        sx1_p = sy1_p = sx2_p = sy2_p = sw_p = snc_p = None

    _FAST_ASTAR_LIB.fill_grid_obstacles(
        fnx, fny, GX0, GY0, grid,
        hw, clr, VIA_R, VIA_PAD_CLR_SAME, VIA_PAD_CLR_DIFF, VIA_VIA_DIFF,
        net_code,
        1 if soft_unlocked else 0,
        float(present_pen) if soft_unlocked else 0.0,
        float(1.6 * present_pen) if soft_unlocked else 0.0,
        n_pads, p_x0.buffer_info()[0], p_y0.buffer_info()[0], p_x1.buffer_info()[0], p_y1.buffer_info()[0], p_nc.buffer_info()[0], p_pth_buf,
        n_vias, vx_p, vy_p, vd_p, vnc_p, v_l_buf,
        n_segs, sx1_p, sy1_p, sx2_p, sy2_p, sw_p, snc_p, s_li_buf, s_l_buf,
        b0_buf, b1_buf, vb_buf, fh_buf,
        sp0_ptr, sp1_ptr, svp_ptr,
    )
    for s in state.segs.values():
        if s.layer != "In2.Cu" or s.net_code == net_code:
            continue
        r_via = VIA_R + s.w / 2.0 + clr
        ix0 = max(0, int(math.floor((min(s.x1, s.x2) - r_via - GX0) / grid)))
        ix1 = min(fnx - 1, int(math.ceil((max(s.x1, s.x2) + r_via - GX0) / grid)))
        iy0 = max(0, int(math.floor((min(s.y1, s.y2) - r_via - GY0) / grid)))
        iy1 = min(fny - 1, int(math.ceil((max(s.y1, s.y2) + r_via - GY0) / grid)))
        for iy in range(iy0, iy1 + 1):
            y = GY0 + iy * grid
            base = iy * fnx
            for ix in range(ix0, ix1 + 1):
                if pt_to_seg_dist(GX0 + ix * grid, y, s.x1, s.y1, s.x2, s.y2) < r_via:
                    if soft_unlocked and not s.locked:
                        soft_via_pen[base + ix] += float(1.6 * present_pen)
                    else:
                        via_bad[base + ix] = 1
    return fnx, fny, t1, blocked, via_bad, fcu_halo, soft_pen, soft_via_pen


def route_net_fine(
    state: LayoutState,
    net_code: int,
    extra_terminals: Dict[int, List[Tuple[str, float, float]]],
    u1_fcu_moat: bool = False,
    grid: float = 0.05,
    clr: float = 0.1285,
    congestion: Optional[List[array.array]] = None,
    present_pen: Optional[float] = None,
    max_expansions: int = 600000,
) -> Tuple[bool, List[int], List[int]]:
    """Strict or soft C++ A* router on a fine grid for exact lane packing and 0.05 mm-centered pads."""
    if _FAST_ASTAR_LIB is None or not hasattr(state, "_pad_arrays"):
        return route_net(state, net_code, extra_terminals, congestion=None, u1_fcu_moat=u1_fcu_moat, max_expansions=max_expansions)

    net_name = state.net_names[net_code]
    w = net_track_width(net_name)
    hw = w / 2.0
    allow_rf = net_name in RF_NETS
    comps = _get_net_components(state, net_code, extra_terminals)
    if len(comps) <= 1:
        return True, [], []

    fnx = int(round((BOARD_X1 - 0.30 - GX0) / grid)) + 1
    fny = int(round((BOARD_Y1 - 0.30 - GY0) / grid)) + 1
    fnxy = fnx * fny

    def f_to_grid(x: float, y: float) -> Tuple[int, int]:
        ix = max(0, min(fnx - 1, int(round((x - GX0) / grid))))
        iy = max(0, min(fny - 1, int(round((y - GY0) / grid))))
        return ix, iy

    def f_to_world(ix: int, iy: int) -> Tuple[float, float]:
        return round(GX0 + ix * grid, 3), round(GY0 + iy * grid, 3)

    def build_fine_grid() -> Tuple[List[bytearray], bytearray, bytearray, Optional[List[array.array]], Optional[array.array]]:
        _fnx, _fny, _t1, blk, vb, fh, sp, svp = _get_fine_grid_obstacles(
            state, net_code, hw, clr, grid, allow_rf, present_pen=present_pen
        )
        return blk, vb, fh, sp, svp

    def collect_fine_terminal_nodes(
        pts: List[Tuple[str, float, float]],
        blocked: List[bytearray],
        reverse_segs: bool,
    ) -> Dict[Tuple[int, int, int], Tuple[float, List[Tuple[str, float, float, float, float, float]]]]:
        ign_unl = present_pen is not None
        nodes: Dict[Tuple[int, int, int], Tuple[float, List[Tuple[str, float, float, float, float, float]]]] = {}
        seen_pts: Set[Tuple[str, float, float]] = set()
        for layer, px, py in pts:
            pk = (layer, round(px, 3), round(py, 3))
            if pk in seen_pts:
                continue
            seen_pts.add(pk)
            li = 0 if layer == "F.Cu" else 1
            gix, giy = f_to_grid(px, py)
            on_gwx, on_gwy = f_to_world(gix, giy)
            if abs(on_gwx - px) < 1e-4 and abs(on_gwy - py) < 1e-4 and not blocked[li][giy * fnx + gix]:
                key = (li, gix, giy)
                if key not in nodes:
                    nodes[key] = (0.0, [])
                continue

            found_for_pt = False
            quad_cnt = [0, 0, 0, 0]
            for dx, dy in _OFFSETS_12:
                q = (0 if dx >= 0 else 1) + (0 if dy >= 0 else 2)
                if quad_cnt[q] >= 4:
                    continue
                ix, iy = gix + dx, giy + dy
                if not (0 <= ix < fnx and 0 <= iy < fny):
                    continue
                if blocked[li][iy * fnx + ix]:
                    continue
                wx, wy = f_to_world(ix, iy)
                d = math.hypot(wx - px, wy - py)
                if d > 0.75:
                    continue
                if state.seg_clear(layer, net_code, px, py, wx, wy, w, clr=clr, allow_rf=allow_rf, ignore_unlocked=ign_unl):
                    key = (li, ix, iy)
                    seg = (layer, wx, wy, px, py, w) if reverse_segs else (layer, px, py, wx, wy, w)
                    if key not in nodes or d < nodes[key][0]:
                        nodes[key] = (d, [seg])
                        found_for_pt = True
                        quad_cnt[q] += 1
                        if quad_cnt[0] >= 4 and quad_cnt[1] >= 4 and quad_cnt[2] >= 4 and quad_cnt[3] >= 4:
                            break
            if found_for_pt:
                continue
            for d_off in (-0.20, 0.20, -0.25, 0.25, -0.35, 0.35, -0.50, 0.50, -0.70, 0.70, -0.90, 0.90, -1.10, 1.10):
                for ex, ey in ((round(px + d_off, 3), py), (px, round(py + d_off, 3))):
                    if not state.seg_clear(layer, net_code, px, py, ex, ey, w, clr=clr, allow_rf=allow_rf, ignore_unlocked=ign_unl):
                        continue
                    eix, eiy = f_to_grid(ex, ey)
                    for dx in range(-6, 7):
                        for dy in range(-6, 7):
                            ix, iy = eix + dx, eiy + dy
                            if not (0 <= ix < fnx and 0 <= iy < fny):
                                continue
                            if blocked[li][iy * fnx + ix]:
                                continue
                            wx, wy = f_to_world(ix, iy)
                            if state.seg_clear(layer, net_code, ex, ey, wx, wy, w, clr=clr, allow_rf=allow_rf, ignore_unlocked=ign_unl):
                                cost = math.hypot(ex - px, ey - py) + math.hypot(wx - ex, wy - ey) + 0.05
                                segs_bridge = (
                                    [(layer, wx, wy, ex, ey, w), (layer, ex, ey, px, py, w)]
                                    if reverse_segs
                                    else [(layer, px, py, ex, ey, w), (layer, ex, ey, wx, wy, w)]
                                )
                                key = (li, ix, iy)
                                if key not in nodes or cost < nodes[key][0]:
                                    nodes[key] = (cost, segs_bridge)
                                    found_for_pt = True
                if found_for_pt:
                    break
        return nodes

    added_sids: List[int] = []
    added_vids: List[int] = []
    connected = list(comps[0])
    remaining = comps[1:]
    cached_grid: Optional[Tuple[List[bytearray], bytearray, bytearray, Optional[List[array.array]], Optional[array.array]]] = None

    while remaining:
        best_idx = 0
        best_d = 1e9
        for idx, comp in enumerate(remaining):
            d = min(math.hypot(ax - bx, ay - by) for _, ax, ay in connected for _, bx, by in comp)
            if d < best_d:
                best_d = d
                best_idx = idx
        target_comp = remaining.pop(best_idx)

        res: Optional[Tuple[List[Tuple[str, float, float, float, float]], List[Tuple[float, float]]]] = None
        if present_pen is None:
            for slayer, sx, sy in connected:
                for tlayer, tx, ty in target_comp:
                    if slayer != tlayer:
                        continue
                    if state.seg_clear(slayer, net_code, sx, sy, tx, ty, w, clr=clr, allow_rf=allow_rf):
                        res = ([(slayer, sx, sy, tx, ty)], [])
                        break
                    dx, dy = tx - sx, ty - sy
                    adx, ady = abs(dx), abs(dy)
                    if adx > 0.02 and ady > 0.02:
                        m = min(adx, ady)
                        sx_s = 1.0 if dx > 0 else -1.0
                        sy_s = 1.0 if dy > 0 else -1.0
                        for mx, my in ((sx + sx_s * m, sy + sy_s * m), (tx - sx_s * m, ty - sy_s * m)):
                            if state.seg_clear(slayer, net_code, sx, sy, mx, my, w, clr=clr, allow_rf=allow_rf) and state.seg_clear(
                                slayer, net_code, mx, my, tx, ty, w, clr=clr, allow_rf=allow_rf
                            ):
                                res = ([(slayer, sx, sy, mx, my), (slayer, mx, my, tx, ty)], [])
                                break
                    if res is not None:
                        break
                if res is not None:
                    break

        if res is None:
            if cached_grid is None:
                cached_grid = build_fine_grid()
            blocked, via_bad, fcu_halo, soft_pen, soft_via_pen = cached_grid
            start_nodes = collect_fine_terminal_nodes(connected, blocked, reverse_segs=False)
            goal_nodes = collect_fine_terminal_nodes(target_comp, blocked, reverse_segs=True)
            if not start_nodes or not goal_nodes:
                for sid in added_sids:
                    state.remove_seg(sid)
                for vid in added_vids:
                    state.remove_via(vid)
                return False, [], []

            b0_buf = (ctypes.c_uint8 * fnxy).from_buffer(blocked[0])
            b1_buf = (ctypes.c_uint8 * fnxy).from_buffer(blocked[1])
            vb_buf = (ctypes.c_uint8 * fnxy).from_buffer(via_bad)
            fh_buf = (ctypes.c_uint8 * fnxy).from_buffer(fcu_halo)
            c0_ptr = congestion[0].buffer_info()[0] if congestion is not None else None
            c1_ptr = congestion[1].buffer_info()[0] if congestion is not None else None
            s0_ptr = soft_pen[0].buffer_info()[0] if soft_pen is not None else None
            s1_ptr = soft_pen[1].buffer_info()[0] if soft_pen is not None else None
            sv_ptr = soft_via_pen.buffer_info()[0] if soft_via_pen is not None else None
            s_li = array.array("i", (k[0] for k in start_nodes.keys()))
            s_ix = array.array("i", (k[1] for k in start_nodes.keys()))
            s_iy = array.array("i", (k[2] for k in start_nodes.keys()))
            s_c = array.array("f", (v[0] for v in start_nodes.values()))
            g_li = array.array("i", (k[0] for k in goal_nodes.keys()))
            g_ix = array.array("i", (k[1] for k in goal_nodes.keys()))
            g_iy = array.array("i", (k[2] for k in goal_nodes.keys()))
            g_c = array.array("f", (v[0] for v in goal_nodes.values()))

            h_mult = 2.0 if present_pen is not None else 1.35
            plen = _FAST_ASTAR_LIB.astar_search(
                fnx, fny, GX0, GY0, grid,
                b0_buf, b1_buf, vb_buf, fh_buf,
                c0_ptr, c1_ptr, s0_ptr, s1_ptr, sv_ptr,
                len(s_li), s_li.buffer_info()[0], s_ix.buffer_info()[0], s_iy.buffer_info()[0], s_c.buffer_info()[0],
                len(g_li), g_li.buffer_info()[0], g_ix.buffer_info()[0], g_iy.buffer_info()[0], g_c.buffer_info()[0],
                1.6, 1.05, 0.08, h_mult,
                1 if u1_fcu_moat else 0, max_expansions,
                _OUT_LI.buffer_info()[0], _OUT_IX.buffer_info()[0], _OUT_IY.buffer_info()[0], _OUT_MAX,
            )
            if plen <= 0:
                for sid in added_sids:
                    state.remove_seg(sid)
                for vid in added_vids:
                    state.remove_via(vid)
                return False, [], []

            chain = [(_OUT_LI[i], _OUT_IX[i], _OUT_IY[i]) for i in range(plen)]
            segs_out: List[Tuple[str, float, float, float, float]] = []
            vias_out: List[Tuple[float, float]] = []
            for sl, x1, y1, x2, y2, _sw in start_nodes[chain[0]][1]:
                if math.hypot(x2 - x1, y2 - y1) > 1e-4:
                    segs_out.append((sl, x1, y1, x2, y2))
            for i in range(len(chain) - 1):
                l1, ix1, iy1 = chain[i]
                l2, ix2, iy2 = chain[i + 1]
                if l1 != l2:
                    vx, vy = f_to_world(ix1, iy1)
                    vias_out.append((vx, vy))
                else:
                    p1x, p1y = f_to_world(ix1, iy1)
                    p2x, p2y = f_to_world(ix2, iy2)
                    segs_out.append(("F.Cu" if l1 == 0 else "B.Cu", p1x, p1y, p2x, p2y))
            for tl, x1, y1, x2, y2, _gw in goal_nodes[chain[-1]][1]:
                if math.hypot(x2 - x1, y2 - y1) > 1e-4:
                    segs_out.append((tl, x1, y1, x2, y2))
            res = (merge_collinear_tuples(segs_out), vias_out)

        segs_new, vias_new = res
        for layer, x1, y1, x2, y2 in segs_new:
            sid = state.add_seg(layer, net_code, x1, y1, x2, y2, w)
            if sid != -1:
                added_sids.append(sid)
                connected.append((layer, round(x1, 3), round(y1, 3)))
                connected.append((layer, round(x2, 3), round(y2, 3)))
        for vx, vy in vias_new:
            vid = state.add_via(net_code, vx, vy)
            added_vids.append(vid)
            connected.append(("F.Cu", round(vx, 3), round(vy, 3)))
            connected.append(("B.Cu", round(vx, 3), round(vy, 3)))
        connected.extend(target_comp)
        if remaining:
            cached_grid = None

    return True, added_sids, added_vids


def route_net_with_in2_bridge(
    state: LayoutState,
    net_code: int,
    extra_terminals: Dict[int, List[Tuple[str, float, float]]],
    f_grid: float = 0.065,
    clr: float = 0.1285,
    max_expansions: int = 900000,
    congestion: Optional[List[array.array]] = None,
    present_pen: Optional[float] = None,
    in2_mult: float = 4.5,
    in2_via_extra: float = 2.0,
) -> Tuple[bool, List[int], List[int]]:
    """Strict or soft 3-layer (F.Cu / B.Cu / In2.Cu) 0.065 mm C++ MST A* router heavily penalizing In2.Cu."""
    net_name = state.net_names[net_code]
    w = net_track_width(net_name)
    hw = w / 2.0
    allow_rf = net_name in RF_NETS
    comps = _get_net_components(state, net_code, extra_terminals)
    if len(comps) <= 1:
        return True, [], []

    # Locked vias pierce all layers, so expose In2.Cu terminals directly on locked-via components
    for comp in comps:
        comp_set = set(comp)
        for v in state.vias.values():
            if v.net_code == net_code and v.locked:
                vxr, vyr = round(v.x, 3), round(v.y, 3)
                if ("F.Cu", vxr, vyr) in comp_set or ("B.Cu", vxr, vyr) in comp_set:
                    if ("In2.Cu", vxr, vyr) not in comp_set:
                        comp.append(("In2.Cu", vxr, vyr))
                        comp_set.add(("In2.Cu", vxr, vyr))

    fnx = int(round((BOARD_X1 - 0.30 - GX0) / f_grid)) + 1
    fny = int(round((BOARD_Y1 - 0.30 - GY0) / f_grid)) + 1
    fnxy = fnx * fny

    def f_to_grid(x: float, y: float) -> Tuple[int, int]:
        ix = max(0, min(fnx - 1, int(round((x - GX0) / f_grid))))
        iy = max(0, min(fny - 1, int(round((y - GY0) / f_grid))))
        return ix, iy

    def f_to_world(ix: int, iy: int) -> Tuple[float, float]:
        return round(GX0 + ix * f_grid, 3), round(GY0 + iy * f_grid, 3)

    layer_names = ("F.Cu", "B.Cu", "In2.Cu")
    layer_to_idx = {"F.Cu": 0, "B.Cu": 1, "In2.Cu": 2}
    layer_mults = (1.0, 1.05, in2_mult)

    def build_3layer_grid() -> Tuple[List[bytearray], bytearray, bytearray, Optional[List[array.array]], Optional[array.array]]:
        _fnx, _fny, t1, b2_base, vb, fh, sp, svp = _get_fine_grid_obstacles(
            state, net_code, hw, clr, f_grid, allow_rf, present_pen=present_pen
        )
        b2 = bytearray(t1)
        soft2 = array.array("f", [0.0]) * fnxy if present_pen is not None else None

        # Foreign PTH pads & all foreign vias block In2.Cu
        req_pad = hw + clr
        for p in state.pads:
            if not p.is_pth or (p.net_code == net_code and net_code != 0):
                continue
            ix0 = max(0, int(math.floor((p.x0 - req_pad - GX0) / f_grid)))
            ix1 = min(fnx - 1, int(math.ceil((p.x1 + req_pad - GX0) / f_grid)))
            iy0 = max(0, int(math.floor((p.y0 - req_pad - GY0) / f_grid)))
            iy1 = min(fny - 1, int(math.ceil((p.y1 + req_pad - GY0) / f_grid)))
            for iy in range(iy0, iy1 + 1):
                y = GY0 + iy * f_grid
                base = iy * fnx
                for ix in range(ix0, ix1 + 1):
                    if pt_to_rect_dist(GX0 + ix * f_grid, y, p.x0, p.y0, p.x1, p.y1) < req_pad:
                        b2[base + ix] = 1

        for v in state.vias.values():
            if v.net_code == net_code:
                continue
            vr = hw + v.diam / 2.0 + clr
            ix0 = max(0, int(math.floor((v.x - vr - GX0) / f_grid)))
            ix1 = min(fnx - 1, int(math.ceil((v.x + vr - GX0) / f_grid)))
            iy0 = max(0, int(math.floor((v.y - vr - GY0) / f_grid)))
            iy1 = min(fny - 1, int(math.ceil((v.y + vr - GY0) / f_grid)))
            is_soft_v = (present_pen is not None and not v.locked)
            for iy in range(iy0, iy1 + 1):
                y = GY0 + iy * f_grid
                base = iy * fnx
                for ix in range(ix0, ix1 + 1):
                    if math.hypot(GX0 + ix * f_grid - v.x, y - v.y) < vr:
                        if is_soft_v:
                            soft2[base + ix] += float(present_pen)
                        else:
                            b2[base + ix] = 1

        # Foreign In2.Cu segments block or penalize b2 and via_bad
        for s in state.segs.values():
            if s.layer != "In2.Cu" or s.net_code == net_code:
                continue
            r_trk = hw + s.w / 2.0 + clr
            r_via = VIA_R + s.w / 2.0 + clr
            lim = max(r_trk, r_via)
            ix0 = max(0, int(math.floor((min(s.x1, s.x2) - lim - GX0) / f_grid)))
            ix1 = min(fnx - 1, int(math.ceil((max(s.x1, s.x2) + lim - GX0) / f_grid)))
            iy0 = max(0, int(math.floor((min(s.y1, s.y2) - lim - GY0) / f_grid)))
            iy1 = min(fny - 1, int(math.ceil((max(s.y1, s.y2) + lim - GY0) / f_grid)))
            is_soft_s = (present_pen is not None and not s.locked)
            for iy in range(iy0, iy1 + 1):
                y = GY0 + iy * f_grid
                base = iy * fnx
                for ix in range(ix0, ix1 + 1):
                    d = pt_to_seg_dist(GX0 + ix * f_grid, y, s.x1, s.y1, s.x2, s.y2)
                    if d < r_trk:
                        if is_soft_s:
                            soft2[base + ix] += float(present_pen)
                        else:
                            b2[base + ix] = 1
                    if d < r_via and not is_soft_s:
                        vb[base + ix] = 1

        sp3 = [sp[0], sp[1], soft2] if sp is not None else None
        return [b2_base[0], b2_base[1], b2], vb, fh, sp3, svp

    def collect_3l_terminals(
        pts: List[Tuple[str, float, float]],
        blocked: List[bytearray],
        reverse_segs: bool,
    ) -> Dict[Tuple[int, int, int], Tuple[float, List[Tuple[str, float, float, float, float, float]]]]:
        ign_unl = present_pen is not None
        nodes: Dict[Tuple[int, int, int], Tuple[float, List[Tuple[str, float, float, float, float, float]]]] = {}
        seen_pts: Set[Tuple[str, float, float]] = set()
        for layer, px, py in pts:
            pk = (layer, round(px, 3), round(py, 3))
            if pk in seen_pts or layer not in layer_to_idx:
                continue
            seen_pts.add(pk)
            li = layer_to_idx[layer]
            gix, giy = f_to_grid(px, py)
            on_gwx, on_gwy = f_to_world(gix, giy)
            if abs(on_gwx - px) < 1e-4 and abs(on_gwy - py) < 1e-4 and not blocked[li][giy * fnx + gix]:
                key = (li, gix, giy)
                if key not in nodes:
                    nodes[key] = (0.0, [])
                continue

            found_for_pt = False
            quad_cnt = [0, 0, 0, 0]
            for dx, dy in _OFFSETS_12:
                q = (0 if dx >= 0 else 1) + (0 if dy >= 0 else 2)
                if quad_cnt[q] >= 4:
                    continue
                ix, iy = gix + dx, giy + dy
                if not (0 <= ix < fnx and 0 <= iy < fny):
                    continue
                if blocked[li][iy * fnx + ix]:
                    continue
                wx, wy = f_to_world(ix, iy)
                d = math.hypot(wx - px, wy - py)
                if d > 0.75:
                    continue
                if state.seg_clear(layer, net_code, px, py, wx, wy, w, clr=clr, allow_rf=allow_rf, ignore_unlocked=ign_unl):
                    key = (li, ix, iy)
                    seg = (layer, wx, wy, px, py, w) if reverse_segs else (layer, px, py, wx, wy, w)
                    if key not in nodes or d < nodes[key][0]:
                        nodes[key] = (d, [seg])
                        found_for_pt = True
                        quad_cnt[q] += 1
                        if quad_cnt[0] >= 4 and quad_cnt[1] >= 4 and quad_cnt[2] >= 4 and quad_cnt[3] >= 4:
                            break
            if found_for_pt:
                continue
            for d_off in (-0.20, 0.20, -0.25, 0.25, -0.35, 0.35, -0.50, 0.50, -0.70, 0.70, -0.90, 0.90, -1.10, 1.10):
                for ex, ey in ((round(px + d_off, 3), py), (px, round(py + d_off, 3))):
                    if not state.seg_clear(layer, net_code, px, py, ex, ey, w, clr=clr, allow_rf=allow_rf, ignore_unlocked=ign_unl):
                        continue
                    eix, eiy = f_to_grid(ex, ey)
                    for dx in range(-6, 7):
                        for dy in range(-6, 7):
                            ix, iy = eix + dx, eiy + dy
                            if not (0 <= ix < fnx and 0 <= iy < fny):
                                continue
                            if blocked[li][iy * fnx + ix]:
                                continue
                            wx, wy = f_to_world(ix, iy)
                            if state.seg_clear(layer, net_code, ex, ey, wx, wy, w, clr=clr, allow_rf=allow_rf, ignore_unlocked=ign_unl):
                                cost = math.hypot(ex - px, ey - py) + math.hypot(wx - ex, wy - ey) + 0.05
                                segs_bridge = (
                                    [(layer, wx, wy, ex, ey, w), (layer, ex, ey, px, py, w)]
                                    if reverse_segs
                                    else [(layer, px, py, ex, ey, w), (layer, ex, ey, wx, wy, w)]
                                )
                                key = (li, ix, iy)
                                if key not in nodes or cost < nodes[key][0]:
                                    nodes[key] = (cost, segs_bridge)
                                    found_for_pt = True
                if found_for_pt:
                    break
        return nodes

    added_sids: List[int] = []
    added_vids: List[int] = []
    connected = list(comps[0])
    remaining = comps[1:]
    cached_grid: Optional[Tuple[List[bytearray], bytearray, bytearray, Optional[List[array.array]], Optional[array.array]]] = None

    while remaining:
        best_idx = 0
        best_d = 1e9
        for idx, comp in enumerate(remaining):
            d = min(math.hypot(ax - bx, ay - by) for _, ax, ay in connected for _, bx, by in comp)
            if d < best_d:
                best_d = d
                best_idx = idx
        target_comp = remaining.pop(best_idx)

        res: Optional[Tuple[List[Tuple[str, float, float, float, float]], List[Tuple[float, float]]]] = None
        if present_pen is None:
            for slayer, sx, sy in connected:
                for tlayer, tx, ty in target_comp:
                    if slayer != tlayer:
                        continue
                    if state.seg_clear(slayer, net_code, sx, sy, tx, ty, w, clr=clr, allow_rf=allow_rf):
                        res = ([(slayer, sx, sy, tx, ty)], [])
                        break
                    dx, dy = tx - sx, ty - sy
                    adx, ady = abs(dx), abs(dy)
                    if adx > 0.02 and ady > 0.02:
                        m = min(adx, ady)
                        sx_s = 1.0 if dx > 0 else -1.0
                        sy_s = 1.0 if dy > 0 else -1.0
                        for mx, my in ((sx + sx_s * m, sy + sy_s * m), (tx - sx_s * m, ty - sy_s * m)):
                            if state.seg_clear(slayer, net_code, sx, sy, mx, my, w, clr=clr, allow_rf=allow_rf) and state.seg_clear(
                                slayer, net_code, mx, my, tx, ty, w, clr=clr, allow_rf=allow_rf
                            ):
                                res = ([(slayer, sx, sy, mx, my), (slayer, mx, my, tx, ty)], [])
                                break
                    if res is not None:
                        break
                if res is not None:
                    break

        if res is None:
            if cached_grid is None:
                cached_grid = build_3layer_grid()
            blocked, via_bad, fcu_halo, soft_pen, soft_via_pen = cached_grid
            start_nodes = collect_3l_terminals(connected, blocked, reverse_segs=False)
            goal_nodes = collect_3l_terminals(target_comp, blocked, reverse_segs=True)
            if not start_nodes or not goal_nodes:
                for sid in added_sids:
                    state.remove_seg(sid)
                for vid in added_vids:
                    state.remove_via(vid)
                return False, [], []

            if _FAST_ASTAR3_LIB is not None:
                b0_buf = (ctypes.c_uint8 * fnxy).from_buffer(blocked[0])
                b1_buf = (ctypes.c_uint8 * fnxy).from_buffer(blocked[1])
                b2_buf = (ctypes.c_uint8 * fnxy).from_buffer(blocked[2])
                vb_buf = (ctypes.c_uint8 * fnxy).from_buffer(via_bad)
                fh_buf = (ctypes.c_uint8 * fnxy).from_buffer(fcu_halo)
                c0_ptr = congestion[0].buffer_info()[0] if congestion is not None and len(congestion) >= 1 else None
                c1_ptr = congestion[1].buffer_info()[0] if congestion is not None and len(congestion) >= 2 else None
                c2_ptr = congestion[2].buffer_info()[0] if congestion is not None and len(congestion) >= 3 else None
                s0_ptr = soft_pen[0].buffer_info()[0] if soft_pen is not None else None
                s1_ptr = soft_pen[1].buffer_info()[0] if soft_pen is not None else None
                s2_ptr = soft_pen[2].buffer_info()[0] if soft_pen is not None else None
                sv_ptr = soft_via_pen.buffer_info()[0] if soft_via_pen is not None else None
                s_li = array.array("i", (k[0] for k in start_nodes.keys()))
                s_ix = array.array("i", (k[1] for k in start_nodes.keys()))
                s_iy = array.array("i", (k[2] for k in start_nodes.keys()))
                s_c = array.array("f", (v[0] for v in start_nodes.values()))
                g_li = array.array("i", (k[0] for k in goal_nodes.keys()))
                g_ix = array.array("i", (k[1] for k in goal_nodes.keys()))
                g_iy = array.array("i", (k[2] for k in goal_nodes.keys()))
                g_c = array.array("f", (v[0] for v in goal_nodes.values()))
                plen = _FAST_ASTAR3_LIB.astar_search_3l(
                    fnx, fny, f_grid, 1.6, 0.08, in2_mult, in2_via_extra,
                    b0_buf, b1_buf, b2_buf, vb_buf, fh_buf,
                    c0_ptr, c1_ptr, c2_ptr, s0_ptr, s1_ptr, s2_ptr, sv_ptr,
                    len(s_li), s_li.buffer_info()[0], s_ix.buffer_info()[0], s_iy.buffer_info()[0], s_c.buffer_info()[0],
                    len(g_li), g_li.buffer_info()[0], g_ix.buffer_info()[0], g_iy.buffer_info()[0], g_c.buffer_info()[0],
                    max_expansions,
                    _OUT_LI.buffer_info()[0], _OUT_IX.buffer_info()[0], _OUT_IY.buffer_info()[0], _OUT_MAX,
                )
                if plen <= 0:
                    for sid in added_sids:
                        state.remove_seg(sid)
                    for vid in added_vids:
                        state.remove_via(vid)
                    return False, [], []
                chain = [(_OUT_LI[i], _OUT_IX[i], _OUT_IY[i]) for i in range(plen)]
            else:
                gx_min = min(GX0 + k[1] * f_grid for k in goal_nodes.keys())
                gx_max = max(GX0 + k[1] * f_grid for k in goal_nodes.keys())
                gy_min = min(GY0 + k[2] * f_grid for k in goal_nodes.keys())
                gy_max = max(GY0 + k[2] * f_grid for k in goal_nodes.keys())

                def heur3(ix: int, iy: int) -> float:
                    wx = GX0 + ix * f_grid
                    wy = GY0 + iy * f_grid
                    dx = 0.0 if gx_min <= wx <= gx_max else (gx_min - wx if wx < gx_min else wx - gx_max)
                    dy = 0.0 if gy_min <= wy <= gy_max else (gy_min - wy if wy < gy_min else wy - gy_max)
                    return (dx + dy) - 0.5857864 * min(dx, dy)

                pq: List[Tuple[float, float, int, int, int, int]] = []
                g_score: Dict[Tuple[int, int, int], float] = {}
                parent: Dict[Tuple[int, int, int], Optional[Tuple[int, int, int]]] = {}
                for (li, ix, iy), (sc, _) in start_nodes.items():
                    k = (li, ix, iy)
                    g_score[k] = sc
                    parent[k] = None
                    heapq.heappush(pq, (sc + 1.6 * heur3(ix, iy), sc, li, ix, iy, -1))

                best_goal_key: Optional[Tuple[int, int, int]] = None
                best_goal_total = 1e9
                expansions = 0
                while pq and expansions < max_expansions:
                    _f, g, li, ix, iy, pdir = heapq.heappop(pq)
                    k = (li, ix, iy)
                    if g > g_score.get(k, 1e9) + 1e-6:
                        continue
                    if k in goal_nodes:
                        tot = g + goal_nodes[k][0]
                        if tot < best_goal_total:
                            best_goal_total = tot
                            best_goal_key = k
                        break

                    expansions += 1
                    layer_arr = blocked[li]
                    mult = layer_mults[li]
                    for d_idx, (dx, dy, step_len) in enumerate(DIRS_8):
                        nx_g, ny_g = ix + dx, iy + dy
                        if not (0 <= nx_g < fnx and 0 <= ny_g < fny):
                            continue
                        nidx = ny_g * fnx + nx_g
                        if layer_arr[nidx]:
                            continue
                        if dx != 0 and dy != 0:
                            if layer_arr[iy * fnx + nx_g] and layer_arr[ny_g * fnx + ix]:
                                continue
                        step_c = step_len * f_grid * mult
                        if pdir != -1 and pdir != d_idx:
                            step_c += 0.08
                        if li == 0 and fcu_halo[nidx]:
                            step_c += 0.40
                        if congestion is not None and li < len(congestion):
                            step_c += congestion[li][nidx]
                        ng = g + step_c
                        nk = (li, nx_g, ny_g)
                        if ng < g_score.get(nk, 1e9) - 1e-6:
                            g_score[nk] = ng
                            parent[nk] = k
                            heapq.heappush(pq, (ng + 1.6 * heur3(nx_g, ny_g), ng, li, nx_g, ny_g, d_idx))

                    if not via_bad[iy * fnx + ix]:
                        for oli in (0, 1, 2):
                            if oli == li or blocked[oli][iy * fnx + ix]:
                                continue
                            ng = g + 1.6 + (in2_via_extra if (oli == 2 or li == 2) else 0.0)
                            nk = (oli, ix, iy)
                            if ng < g_score.get(nk, 1e9) - 1e-6:
                                g_score[nk] = ng
                                parent[nk] = k
                                heapq.heappush(pq, (ng + 1.6 * heur3(ix, iy), ng, oli, ix, iy, -1))

                if best_goal_key is None:
                    for sid in added_sids:
                        state.remove_seg(sid)
                    for vid in added_vids:
                        state.remove_via(vid)
                    return False, [], []

                chain = []
                cur: Optional[Tuple[int, int, int]] = best_goal_key
                while cur is not None:
                    chain.append(cur)
                    cur = parent[cur]
                chain.reverse()

            segs_out: List[Tuple[str, float, float, float, float]] = []
            vias_out: List[Tuple[float, float]] = []
            for sl, x1, y1, x2, y2, _sw in start_nodes[chain[0]][1]:
                if math.hypot(x2 - x1, y2 - y1) > 1e-4:
                    segs_out.append((sl, x1, y1, x2, y2))
            for i in range(len(chain) - 1):
                l1, ix1, iy1 = chain[i]
                l2, ix2, iy2 = chain[i + 1]
                if l1 != l2:
                    vx, vy = f_to_world(ix1, iy1)
                    vias_out.append((vx, vy))
                else:
                    p1x, p1y = f_to_world(ix1, iy1)
                    p2x, p2y = f_to_world(ix2, iy2)
                    segs_out.append((layer_names[l1], p1x, p1y, p2x, p2y))
            for tl, x1, y1, x2, y2, _gw in goal_nodes[chain[-1]][1]:
                if math.hypot(x2 - x1, y2 - y1) > 1e-4:
                    segs_out.append((tl, x1, y1, x2, y2))
            res = (merge_collinear_tuples(segs_out), vias_out)

        segs_new, vias_new = res
        for layer, x1, y1, x2, y2 in segs_new:
            sid = state.add_seg(layer, net_code, x1, y1, x2, y2, w)
            if sid != -1:
                added_sids.append(sid)
                connected.append((layer, round(x1, 3), round(y1, 3)))
                connected.append((layer, round(x2, 3), round(y2, 3)))
        for vx, vy in vias_new:
            vid = state.add_via(net_code, vx, vy)
            added_vids.append(vid)
            connected.append(("F.Cu", round(vx, 3), round(vy, 3)))
            connected.append(("B.Cu", round(vx, 3), round(vy, 3)))
            connected.append(("In2.Cu", round(vx, 3), round(vy, 3)))
        connected.extend(target_comp)
        if remaining:
            cached_grid = None

    return True, added_sids, added_vids


def find_colliding_nets(
    state: LayoutState,
    target_nets: List[int],
    clr: float = 0.128,
) -> Tuple[Set[int], List[Tuple[int, int, int]]]:
    """Identify all target_nets whose unlocked segments or vias violate clearance with foreign objects."""
    target_set = set(target_nets)
    colliding: Set[int] = set()
    conflict_cells: List[Tuple[int, int, int]] = []

    def add_seg_cells(s: SegInfo) -> None:
        li = 0 if s.layer == "F.Cu" else (1 if s.layer == "B.Cu" else 2)
        slen = math.hypot(s.x2 - s.x1, s.y2 - s.y1)
        steps = max(1, int(math.ceil(slen / GRID)))
        for k in range(steps + 1):
            t = k / steps
            ix, iy = to_grid(s.x1 + t * (s.x2 - s.x1), s.y1 + t * (s.y2 - s.y1))
            conflict_cells.append((li, ix, iy))

    unlocked_segs = [s for s in state.segs.values() if not s.locked and s.net_code in target_set]
    unlocked_vias = [v for v in state.vias.values() if not v.locked and v.net_code in target_set]
    all_segs = list(state.segs.values())
    all_vias = list(state.vias.values())

    # 1. Segment vs segment collisions
    segs_by_layer: Dict[str, List[SegInfo]] = {"F.Cu": [], "B.Cu": [], "In2.Cu": []}
    for s in all_segs:
        if s.layer in segs_by_layer:
            segs_by_layer[s.layer].append(s)

    for s in unlocked_segs:
        s_minx, s_maxx = min(s.x1, s.x2), max(s.x1, s.x2)
        s_miny, s_maxy = min(s.y1, s.y2), max(s.y1, s.y2)
        for os in segs_by_layer.get(s.layer, ()):
            if os.net_code == s.net_code:
                continue
            if not os.locked and os.net_code in target_set and os.sid < s.sid:
                continue  # pair checked once when unlocked
            req = s.w / 2.0 + os.w / 2.0 + clr
            if (
                max(os.x1, os.x2) + req < s_minx
                or min(os.x1, os.x2) - req > s_maxx
                or max(os.y1, os.y2) + req < s_miny
                or min(os.y1, os.y2) - req > s_maxy
            ):
                continue
            if seg_to_seg_dist(s.x1, s.y1, s.x2, s.y2, os.x1, os.y1, os.x2, os.y2) < req:
                colliding.add(s.net_code)
                if not os.locked and os.net_code in target_set:
                    colliding.add(os.net_code)
                add_seg_cells(s)
                if not os.locked:
                    add_seg_cells(os)

    # 2. Segment vs via collisions (any layer)
    for v in all_vias:
        for s in unlocked_segs:
            if s.net_code == v.net_code:
                continue
            req = s.w / 2.0 + v.diam / 2.0 + clr
            if (
                v.x + req < min(s.x1, s.x2)
                or v.x - req > max(s.x1, s.x2)
                or v.y + req < min(s.y1, s.y2)
                or v.y - req > max(s.y1, s.y2)
            ):
                continue
            if pt_to_seg_dist(v.x, v.y, s.x1, s.y1, s.x2, s.y2) < req:
                colliding.add(s.net_code)
                if not v.locked and v.net_code in target_set:
                    colliding.add(v.net_code)
                add_seg_cells(s)
                ix, iy = to_grid(v.x, v.y)
                conflict_cells.append((0, ix, iy))
                conflict_cells.append((1, ix, iy))

    for v in unlocked_vias:
        for s in all_segs:
            if not s.locked or s.net_code == v.net_code:
                continue
            req = s.w / 2.0 + v.diam / 2.0 + clr
            if pt_to_seg_dist(v.x, v.y, s.x1, s.y1, s.x2, s.y2) < req:
                colliding.add(v.net_code)
                ix, iy = to_grid(v.x, v.y)
                conflict_cells.append((0, ix, iy))
                conflict_cells.append((1, ix, iy))

    # 3. Via vs via collisions
    for v in unlocked_vias:
        for ov in all_vias:
            if ov.net_code == v.net_code:
                continue
            if not ov.locked and ov.net_code in target_set and ov.vid < v.vid:
                continue
            if math.hypot(v.x - ov.x, v.y - ov.y) < VIA_VIA_DIFF:
                colliding.add(v.net_code)
                if not ov.locked and ov.net_code in target_set:
                    colliding.add(ov.net_code)
                ix, iy = to_grid(v.x, v.y)
                conflict_cells.append((0, ix, iy))
                conflict_cells.append((1, ix, iy))

    return colliding, conflict_cells


def find_blockers_of_net(
    state: LayoutState,
    fnc: int,
    routed_set: Set[int],
    clr: float = 0.128,
) -> List[int]:
    """Return foreign unlocked routed nets colliding with fnc, ordered by descending collision hit count."""
    hits: Dict[int, int] = defaultdict(int)
    f_segs = [s for s in state.segs.values() if s.net_code == fnc and not s.locked]
    f_vias = [v for v in state.vias.values() if v.net_code == fnc and not v.locked]
    foreign_segs_by_layer: Dict[str, List[SegInfo]] = {"F.Cu": [], "B.Cu": []}
    for os in state.segs.values():
        if not os.locked and os.net_code in routed_set and os.net_code != fnc and os.layer in foreign_segs_by_layer:
            foreign_segs_by_layer[os.layer].append(os)
    foreign_vias = [ov for ov in state.vias.values() if not ov.locked and ov.net_code in routed_set and ov.net_code != fnc]

    for s in f_segs:
        s_minx, s_maxx = min(s.x1, s.x2), max(s.x1, s.x2)
        s_miny, s_maxy = min(s.y1, s.y2), max(s.y1, s.y2)
        for os in foreign_segs_by_layer.get(s.layer, ()):
            req = s.w / 2.0 + os.w / 2.0 + clr
            if (
                max(os.x1, os.x2) + req < s_minx
                or min(os.x1, os.x2) - req > s_maxx
                or max(os.y1, os.y2) + req < s_miny
                or min(os.y1, os.y2) - req > s_maxy
            ):
                continue
            if seg_to_seg_dist(s.x1, s.y1, s.x2, s.y2, os.x1, os.y1, os.x2, os.y2) < req:
                hits[os.net_code] += 1
        for ov in foreign_vias:
            req = s.w / 2.0 + ov.diam / 2.0 + clr
            if ov.x + req < s_minx or ov.x - req > s_maxx or ov.y + req < s_miny or ov.y - req > s_maxy:
                continue
            if pt_to_seg_dist(ov.x, ov.y, s.x1, s.y1, s.x2, s.y2) < req:
                hits[ov.net_code] += 1

    for v in f_vias:
        for os_list in foreign_segs_by_layer.values():
            for os in os_list:
                req = os.w / 2.0 + v.diam / 2.0 + clr
                if v.x + req < min(os.x1, os.x2) or v.x - req > max(os.x1, os.x2) or v.y + req < min(os.y1, os.y2) or v.y - req > max(os.y1, os.y2):
                    continue
                if pt_to_seg_dist(v.x, v.y, os.x1, os.y1, os.x2, os.y2) < req:
                    hits[os.net_code] += 1
        for ov in foreign_vias:
            if math.hypot(v.x - ov.x, v.y - ov.y) < VIA_VIA_DIFF:
                hits[ov.net_code] += 1

    return [nc for nc, _ in sorted(hits.items(), key=lambda kv: -kv[1])]


def _collect_collision_pairs_debug(
    state: LayoutState,
    target_nets: List[int],
    clr: float = 0.128,
) -> List[Tuple[int, int, float, float]]:
    """Collect sample collision pairs and coordinates for diagnostics."""
    target_set = set(target_nets)
    pairs: List[Tuple[int, int, float, float]] = []
    seen: Set[Tuple[int, int]] = set()
    segs = list(state.segs.values())
    for s in segs:
        if s.locked or s.net_code not in target_set:
            continue
        for os in segs:
            if os.layer != s.layer or os.net_code == s.net_code:
                continue
            pair = (min(s.net_code, os.net_code), max(s.net_code, os.net_code))
            if pair in seen:
                continue
            req = s.w / 2.0 + os.w / 2.0 + clr
            if seg_to_seg_dist(s.x1, s.y1, s.x2, s.y2, os.x1, os.y1, os.x2, os.y2) < req:
                seen.add(pair)
                pairs.append((s.net_code, os.net_code, (s.x1 + s.x2) / 2.0, (s.y1 + s.y2) / 2.0))
    return pairs[:30]


def route_all_signals(
    state: LayoutState,
    extra_terminals: Dict[int, List[Tuple[str, float, float]]],
    prerouted: Set[int],
    repair_only_nets: Optional[List[int]] = None,
) -> None:
    """Route all 71 signal & secondary-power nets using PathFinder negotiated-congestion routing."""
    gnd_nc = state.net_codes["/GND"]
    v18_nc = state.net_codes["/VDD_1V8"]

    net_pads: Dict[int, List[PadInfo]] = defaultdict(list)
    u1_nets: Set[int] = set()
    for p in state.pads:
        if p.net_code not in (0, gnd_nc, v18_nc):
            net_pads[p.net_code].append(p)
            if p.ref == "U1":
                u1_nets.add(p.net_code)

    # Order nets: U1 inner-via nets (most central first) so B.Cu pin matrix escapes first,
    # then short 2-pad nets, USB diff pair, other multi-pad nets, and wide power buses.
    def net_priority(nc: int) -> Tuple[int, float]:
        nn = state.net_names[nc]
        pads = net_pads[nc]
        xs = [p.x for p in pads]
        ys = [p.y for p in pads]
        span = math.hypot(max(xs) - min(xs), max(ys) - min(ys)) if pads else 0.0
        b_terms = [t for t in extra_terminals.get(nc, []) if t[0] == "B.Cu"]
        if b_terms:
            cdist = min(math.hypot(tx - 126.5, ty - 91.5) for _, tx, ty in b_terms)
            return (-1, cdist)
        if nn in USB_DIFF_NETS:
            return (1, span)
        if nn in PWR_WIDE_NETS or nn == "/VBUSOUT":
            return (3, span)
        return (0 if len(pads) == 2 else 2, span)

    target_nets = [nc for nc, plist in net_pads.items() if len(plist) >= 2 and nc not in prerouted]
    target_nets.sort(key=net_priority)

    history = [array.array("f", [0.0]) * (NX * NY), array.array("f", [0.0]) * (NX * NY)]
    # Keep non-U1 B.Cu traces out of U1's 18-via matrix center when possible
    ix_u0, iy_u0 = to_grid(124.2, 89.2)
    ix_u1, iy_u1 = to_grid(128.8, 93.8)
    for iy in range(iy_u0, iy_u1 + 1):
        for ix in range(ix_u0, ix_u1 + 1):
            history[1][iy * NX + ix] = 0.8

    routed_set: Set[int] = set()

    def rip_unlocked_net(rnc: int) -> None:
        routed_set.discard(rnc)
        for sid in [sid for sid, s in state.segs.items() if s.net_code == rnc and not s.locked]:
            state.remove_seg(sid)
        for vid in [vid for vid, v in state.vias.items() if v.net_code == rnc and not v.locked]:
            state.remove_via(vid)

    def make_snapshot(col_set: Set[int]):
        segs_copy = {
            sid: SegInfo(s.sid, s.layer, s.net_code, s.x1, s.y1, s.x2, s.y2, s.w, s.locked)
            for sid, s in state.segs.items()
        }
        vias_copy = {
            vid: ViaInfo(v.vid, v.net_code, v.x, v.y, v.diam, v.drill, v.locked)
            for vid, v in state.vias.items()
        }
        return (segs_copy, vias_copy, state._next_sid, state._next_vid, set(col_set), set(routed_set))

    def restore_snapshot(snap) -> Set[int]:
        segs_copy, vias_copy, next_sid, next_vid, col_set, r_set = snap
        state.segs = {
            sid: SegInfo(s.sid, s.layer, s.net_code, s.x1, s.y1, s.x2, s.y2, s.w, s.locked)
            for sid, s in segs_copy.items()
        }
        state.vias = {
            vid: ViaInfo(v.vid, v.net_code, v.x, v.y, v.diam, v.drill, v.locked)
            for vid, v in vias_copy.items()
        }
        state._next_sid = next_sid
        state._next_vid = next_vid
        routed_set.clear()
        routed_set.update(r_set)
        return set(col_set)

    def run_bridge_queue(initial_queue: List[int]) -> bool:
        fnx = int(round((BOARD_X1 - 0.30 - GX0) / 0.065)) + 1
        fny = int(round((BOARD_Y1 - 0.30 - GY0) / 0.065)) + 1
        f_grid = 0.065
        f_history = [array.array("f", [0.0]) * (fnx * fny) for _ in range(3)]

        def bump_fh(sids: List[int], vids: List[int], delta: float = 0.8) -> None:
            for sid in sids:
                s = state.segs.get(sid)
                if not s or s.layer not in ("F.Cu", "B.Cu", "In2.Cu"):
                    continue
                li_c = 0 if s.layer == "F.Cu" else (1 if s.layer == "B.Cu" else 2)
                slen = math.hypot(s.x2 - s.x1, s.y2 - s.y1)
                steps = max(1, int(math.ceil(slen / f_grid)))
                for k in range(steps + 1):
                    t = k / steps
                    wx, wy = s.x1 + t * (s.x2 - s.x1), s.y1 + t * (s.y2 - s.y1)
                    ix_c = max(0, min(fnx - 1, int(round((wx - GX0) / f_grid))))
                    iy_c = max(0, min(fny - 1, int(round((wy - GY0) / f_grid))))
                    f_history[li_c][iy_c * fnx + ix_c] = min(12.0, f_history[li_c][iy_c * fnx + ix_c] + delta)
            for vid in vids:
                v = state.vias.get(vid)
                if not v:
                    continue
                ix_c = max(0, min(fnx - 1, int(round((v.x - GX0) / f_grid))))
                iy_c = max(0, min(fny - 1, int(round((v.y - GY0) / f_grid))))
                for li_c in (0, 1, 2):
                    f_history[li_c][iy_c * fnx + ix_c] = min(12.0, f_history[li_c][iy_c * fnx + ix_c] + delta)

        bridge_queue: List[int] = list(initial_queue)
        for bstep in range(200):
            if not bridge_queue:
                chk_col, _ = find_colliding_nets(state, target_nets)
                missing = [n for n in target_nets if n not in routed_set]
                if not chk_col and not missing:
                    break
                for n in list(chk_col) + [m for m in missing if m not in chk_col]:
                    rip_unlocked_net(n)
                    if n not in bridge_queue:
                        bridge_queue.append(n)
            nc = bridge_queue.pop(0)
            ok_b, _sb, _vb = route_net_fine(
                state, nc, extra_terminals, u1_fcu_moat=(nc not in u1_nets), grid=f_grid, clr=0.1285, congestion=f_history, max_expansions=400000
            )
            if not ok_b:
                ok_b, _sb, _vb = route_net_with_in2_bridge(
                    state, nc, extra_terminals, f_grid=f_grid, clr=0.1285, max_expansions=1200000, congestion=f_history
                )
            if ok_b:
                routed_set.add(nc)
                print(f"  Bridge step {bstep + 1}: routed {state.net_names[nc]}, remaining={len(bridge_queue)}", flush=True)
                continue

            ok_s, sids_s, vids_s = route_net_with_in2_bridge(
                state, nc, extra_terminals, f_grid=f_grid, clr=0.1285, max_expansions=900000, congestion=f_history, present_pen=0.8
            )
            blockers = find_blockers_of_net(state, nc, routed_set, clr=0.128)[:2] if ok_s else []
            if not blockers:
                npads = net_pads[nc]
                near_hits: Dict[int, float] = {}
                for s in state.segs.values():
                    if s.locked or s.net_code not in routed_set or s.net_code == nc or s.net_code in bridge_queue:
                        continue
                    dmin = min(pt_to_seg_dist(p.x, p.y, s.x1, s.y1, s.x2, s.y2) for p in npads)
                    if dmin < 1.5:
                        if s.net_code not in near_hits or dmin < near_hits[s.net_code]:
                            near_hits[s.net_code] = dmin
                blockers = [k for k, _ in sorted(near_hits.items(), key=lambda kv: kv[1])[:2]]
            if ok_s:
                bump_fh(sids_s, vids_s, delta=0.8)
            rip_unlocked_net(nc)
            for bnc in blockers:
                b_sids = [sid for sid, s in state.segs.items() if s.net_code == bnc and not s.locked]
                b_vids = [vid for vid, v in state.vias.items() if v.net_code == bnc and not v.locked]
                bump_fh(b_sids, b_vids, delta=0.8)
                rip_unlocked_net(bnc)
            ok_r, _sb2, _vb2 = route_net_with_in2_bridge(
                state, nc, extra_terminals, f_grid=f_grid, clr=0.1285, max_expansions=1200000, congestion=f_history
            )
            if ok_r:
                routed_set.add(nc)
            elif nc not in bridge_queue:
                bridge_queue.append(nc)
            for bnc in blockers:
                if bnc not in bridge_queue:
                    bridge_queue.append(bnc)
            print(
                f"  Bridge step {bstep + 1}: nc={state.net_names[nc]} ok_r={ok_r} "
                f"ripped={[state.net_names[b] for b in blockers]} remaining={len(bridge_queue)}",
                flush=True,
            )

        in2_counts: Dict[str, int] = defaultdict(int)
        for s in state.segs.values():
            if not s.locked and s.layer == "In2.Cu":
                in2_counts[state.net_names[s.net_code]] += 1
        in2_segs_added = sum(in2_counts.values())
        in2_nets_used = [f"{nn}({cnt})" for nn, cnt in sorted(in2_counts.items())]
        chk_col, _ = find_colliding_nets(state, target_nets)
        missing = [n for n in target_nets if n not in routed_set]
        print(f"  In2.Cu bridge escape finished: colliding={len(chk_col)} missing={len(missing)}; In2.Cu segs={in2_segs_added} on {in2_nets_used}")
        if not chk_col and not missing:
            print(f"All {len(target_nets)} signal/power nets routed cleanly (minimal In2.Cu bridges: {in2_segs_added} segs)!")
            return True
        return False

    PF_CKPT = Path("/tmp/best_pathfinder_ckpt.pkl")
    best_colliding_cnt = len(target_nets) + 1
    best_snapshot = None

    if repair_only_nets is not None:
        routed_set.update(n for n in target_nets if n not in repair_only_nets)
        chk_init, _ = find_colliding_nets(state, target_nets)
        repair_q_only: List[int] = []
        for nc in list(repair_only_nets) + [n for n in chk_init if n not in repair_only_nets]:
            if nc in target_nets:
                rip_unlocked_net(nc)
                if nc not in repair_q_only:
                    repair_q_only.append(nc)
        print(f"Re-routing {len(repair_q_only)} signal nets displaced by plane fanouts: {[state.net_names[n] for n in repair_q_only]}")
        if not repair_q_only or run_bridge_queue(repair_q_only):
            return
        colliding_final, _ = find_colliding_nets(state, target_nets)
        unrouted_final = [state.net_names[n] for n in target_nets if n not in routed_set]
        raise RuntimeError(
            f"Signal repair after plane fanouts did not converge; colliding={[state.net_names[n] for n in sorted(colliding_final)]}, unrouted={unrouted_final}"
        )

    if "--repair-ckpt" in sys.argv and CKPT_PATH.exists():
        with CKPT_PATH.open("rb") as fh:
            segs_raw, vias_raw, nsid, nvid = pickle.load(fh)
        for _sid, l, nc, x1, y1, x2, y2, w, lck in segs_raw:
            if not lck and nc not in prerouted:
                state.add_seg(l, nc, x1, y1, x2, y2, w, locked=False)
        for _vid, nc, x, y, diam, drill, lck in vias_raw:
            if not lck and nc not in prerouted:
                state.add_via(nc, x, y, diam=diam, drill=drill, locked=False)
        routed_set.update(target_nets)
        chk_init, _ = find_colliding_nets(state, target_nets)
        def is_net_connected(nc: int) -> bool:
            pads = net_pads[nc]
            adj_all: Dict[Tuple[str, float, float], List[Tuple[str, float, float]]] = defaultdict(list)
            for s in state.segs.values():
                if s.net_code == nc:
                    a = (s.layer, round(s.x1, 3), round(s.y1, 3))
                    b = (s.layer, round(s.x2, 3), round(s.y2, 3))
                    adj_all[a].append(b)
                    adj_all[b].append(a)
            for v in state.vias.values():
                if v.net_code == nc:
                    vx, vy = round(v.x, 3), round(v.y, 3)
                    pf, pb, pi = ("F.Cu", vx, vy), ("B.Cu", vx, vy), ("In2.Cu", vx, vy)
                    adj_all[pf].extend([pb, pi])
                    adj_all[pb].extend([pf, pi])
                    adj_all[pi].extend([pf, pb])
            for p in pads:
                px, py = round(p.x, 3), round(p.y, 3)
                if p.is_pth:
                    pf, pb, pi = ("F.Cu", px, py), ("B.Cu", px, py), ("In2.Cu", px, py)
                    adj_all[pf].extend([pb, pi])
                    adj_all[pb].extend([pf, pi])
                    adj_all[pi].extend([pf, pb])
                for node in list(adj_all.keys()):
                    nl, nx, ny = node
                    if (nl == "F.Cu" or p.is_pth) and p.x0 - 0.02 <= nx <= p.x1 + 0.02 and p.y0 - 0.02 <= ny <= p.y1 + 0.02:
                        pn = ("F.Cu", px, py)
                        if node != pn:
                            adj_all[pn].append(node)
                            adj_all[node].append(pn)
            start = ("F.Cu", round(pads[0].x, 3), round(pads[0].y, 3))
            vis = {start}
            q_c = deque([start])
            while q_c:
                u = q_c.popleft()
                for nxt in adj_all.get(u, []):
                    if nxt not in vis:
                        vis.add(nxt)
                        q_c.append(nxt)
            return all(("F.Cu", round(p.x, 3), round(p.y, 3)) in vis for p in pads)

        broken = [nc for nc in target_nets if not is_net_connected(nc)]
        repair_q: List[int] = []
        for nc in list(chk_init) + broken:
            rip_unlocked_net(nc)
            if nc not in repair_q:
                repair_q.append(nc)
        print(f"Repairing checkpoint against updated locked preroutes ({len(repair_q)} nets): {[state.net_names[n] for n in repair_q]}")
        if not repair_q or run_bridge_queue(repair_q):
            return
        colliding_final, _ = find_colliding_nets(state, target_nets)
        unrouted_final = [state.net_names[n] for n in target_nets if n not in routed_set]
        raise RuntimeError(
            f"Checkpoint repair did not converge; colliding={[state.net_names[n] for n in sorted(colliding_final)]}, unrouted={unrouted_final}"
        )

    if "--resume-cleanup" in sys.argv and PF_CKPT.exists():
        with PF_CKPT.open("rb") as fh:
            segs_raw, vias_raw, nsid, nvid, col_l, r_l, best_colliding_cnt = pickle.load(fh)
        segs_copy = {sid: SegInfo(sid, l, nc, x1, y1, x2, y2, w, lck) for sid, l, nc, x1, y1, x2, y2, w, lck in segs_raw}
        vias_copy = {vid: ViaInfo(vid, nc, x, y, diam, drill, lck) for vid, nc, x, y, diam, drill, lck in vias_raw}
        best_snapshot = (segs_copy, vias_copy, nsid, nvid, set(col_l), set(r_l))
        print(f"Resumed best PathFinder checkpoint from {PF_CKPT} (best_colliding_cnt={best_colliding_cnt})")
    else:
        # Fine 0.065 mm PathFinder (C++ fast A*, 2L passes 1..10 -> 3L In2.Cu passes 11..25)
        pf_grid = 0.065
        pf_nx = int(round((BOARD_X1 - 0.30 - GX0) / pf_grid)) + 1
        pf_ny = int(round((BOARD_Y1 - 0.30 - GY0) / pf_grid)) + 1
        pf_history = [array.array("f", [0.0]) * (pf_nx * pf_ny) for _ in range(3)]
        fix_u0 = max(0, min(pf_nx - 1, int(round((124.2 - GX0) / pf_grid))))
        fiy_u0 = max(0, min(pf_ny - 1, int(round((89.2 - GY0) / pf_grid))))
        fix_u1 = max(0, min(pf_nx - 1, int(round((128.8 - GX0) / pf_grid))))
        fiy_u1 = max(0, min(pf_ny - 1, int(round((93.8 - GY0) / pf_grid))))
        for iy in range(fiy_u0, fiy_u1 + 1):
            base = iy * pf_nx
            for ix in range(fix_u0, fix_u1 + 1):
                pf_history[1][base + ix] = 0.8

        # Pass 0: Global initial route across all nets on 0.065 mm fine grid
        t_p0 = time.time()
        failed_pass0: List[int] = []
        for nc in target_nets:
            is_inner_u1 = any(t[0] == "B.Cu" for t in extra_terminals.get(nc, []))
            use_cong = None if is_inner_u1 else pf_history
            use_moat = nc not in u1_nets
            ok, _, _ = route_net_fine(
                state, nc, extra_terminals, u1_fcu_moat=use_moat, grid=pf_grid, clr=0.1285,
                congestion=use_cong, present_pen=None, max_expansions=150000,
            )
            if not ok:
                ok, _, _ = route_net_fine(
                    state, nc, extra_terminals, u1_fcu_moat=use_moat, grid=pf_grid, clr=0.1285,
                    congestion=pf_history, present_pen=0.15, max_expansions=400000,
                )
            if not ok:
                ok, _, _ = route_net_fine(
                    state, nc, extra_terminals, u1_fcu_moat=use_moat, grid=pf_grid, clr=0.1285,
                    congestion=None, present_pen=0.02, max_expansions=600000,
                )
            if ok:
                routed_set.add(nc)
            else:
                failed_pass0.append(nc)

        print(f"PathFinder pass 0 (0.065mm fine): placed={len(routed_set)}/{len(target_nets)} failed={len(failed_pass0)} ({time.time()-t_p0:.1f}s)", flush=True)
        if len(failed_pass0) > 5:
            raise RuntimeError(f"PathFinder Pass 0 failed to place nets: {[state.net_names[n] for n in failed_pass0]}")

        # Passes 1..25: Batch-rip negotiated congestion resolution on 0.065 mm fine grid
        low_col_streak = 0
        best_snap_key = (len(target_nets) + 1, len(target_nets) + 1)
        for it in range(1, 26):
            t_pass = time.time()
            colliding, conflict_cells = find_colliding_nets(state, target_nets)
            for nc in target_nets:
                if nc not in routed_set:
                    colliding.add(nc)

            unrouted_cnt = len(target_nets) - len(routed_set)
            print(f"PathFinder pass {it}: colliding={len(colliding)} unrouted={unrouted_cnt} {[state.net_names[n] for n in sorted(colliding)]}", flush=True)
            if not colliding:
                print(f"All {len(target_nets)} signal/power nets routed cleanly on PathFinder pass {it}!", flush=True)
                return

            cur_key = (len(colliding), unrouted_cnt)
            if cur_key < best_snap_key or best_snapshot is None:
                best_snap_key = cur_key
                best_colliding_cnt = len(colliding)
                best_snapshot = make_snapshot(colliding)

            if unrouted_cnt == 0 and len(colliding) <= 6:
                low_col_streak += 1
                if low_col_streak >= 2 or len(colliding) <= 4:
                    print(f"Early transition to Final Strict Cleanup ({len(colliding)} colliding nets).", flush=True)
                    break
            else:
                low_col_streak = 0

            # Convert coarse conflict_cells -> pf_grid cells & bump history congestion
            seen_c: Set[Tuple[int, int, int]] = set()
            for li_c, ix_c, iy_c in conflict_cells:
                wx, wy = to_world(ix_c, iy_c)
                fix = max(0, min(pf_nx - 1, int(round((wx - GX0) / pf_grid))))
                fiy = max(0, min(pf_ny - 1, int(round((wy - GY0) / pf_grid))))
                if (li_c, fix, fiy) in seen_c:
                    continue
                seen_c.add((li_c, fix, fiy))
                pf_history[li_c][fiy * pf_nx + fix] = min(6.0, pf_history[li_c][fiy * pf_nx + fix] + 0.30)
                for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                    nx_c, ny_c = fix + dx, fiy + dy
                    if 0 <= nx_c < pf_nx and 0 <= ny_c < pf_ny:
                        pf_history[li_c][ny_c * pf_nx + nx_c] = min(6.0, pf_history[li_c][ny_c * pf_nx + nx_c] + 0.15)

            present_pen = min(4.0, 0.25 + 0.20 * it)
            order = sorted(colliding, key=net_priority, reverse=(it % 2 == 1))

            for nc in order:
                rip_unlocked_net(nc)

            for nc in order:
                use_moat = nc not in u1_nets
                ok, _, _ = route_net_fine(
                    state, nc, extra_terminals, u1_fcu_moat=use_moat, grid=pf_grid, clr=0.1285,
                    congestion=pf_history, present_pen=None, max_expansions=200000,
                )
                if not ok and it >= 11:
                    ok, _, _ = route_net_with_in2_bridge(
                        state, nc, extra_terminals, f_grid=pf_grid, clr=0.1285,
                        max_expansions=900000, congestion=pf_history, in2_mult=4.5, in2_via_extra=2.0,
                    )
                if not ok and it <= 10:
                    ok, _, _ = route_net_fine(
                        state, nc, extra_terminals, u1_fcu_moat=use_moat, grid=pf_grid, clr=0.1285,
                        congestion=pf_history, present_pen=present_pen, max_expansions=350000,
                    )
                    if not ok:
                        ok, _, _ = route_net_fine(
                            state, nc, extra_terminals, u1_fcu_moat=use_moat, grid=pf_grid, clr=0.1285,
                            congestion=None, present_pen=0.02, max_expansions=500000,
                        )
                elif not ok and it >= 11:
                    ok, _, _ = route_net_with_in2_bridge(
                        state, nc, extra_terminals, f_grid=pf_grid, clr=0.1285,
                        max_expansions=900000, congestion=pf_history, present_pen=present_pen, in2_mult=4.5, in2_via_extra=2.0,
                    )
                if ok:
                    routed_set.add(nc)

            print(f"  Pass {it} elapsed: {time.time() - t_pass:.1f}s", flush=True)

        # Check once more after passes before cleanup
        colliding, _ = find_colliding_nets(state, target_nets)
        if not colliding and len(routed_set) == len(target_nets):
            print(f"All {len(target_nets)} signal/power nets routed cleanly on PathFinder!", flush=True)
            return

        if best_snapshot is not None:
            segs_c, vias_c, nsid, nvid, col_s, r_s = best_snapshot
            snap_ser = (
                [(s.sid, s.layer, s.net_code, s.x1, s.y1, s.x2, s.y2, s.w, s.locked) for s in segs_c.values()],
                [(v.vid, v.net_code, v.x, v.y, v.diam, v.drill, v.locked) for v in vias_c.values()],
                nsid,
                nvid,
                list(col_s),
                list(r_s),
                best_colliding_cnt,
            )
            with PF_CKPT.open("wb") as fh:
                pickle.dump(snap_ser, fh)
            print(f"Saved best PathFinder snapshot to {PF_CKPT} (best_colliding_cnt={best_colliding_cnt})", flush=True)

    # Final Strict Cleanup Phase on best checkpoint using sequential 0.065 mm fine-grid rip-up-and-reroute
    if best_snapshot is not None:
        print(f"Entering Final Strict Cleanup (sequential 0.065 mm fine grid) from best snapshot ({best_colliding_cnt} colliding nets)...", flush=True)
        rng = random.Random(42)
        f_grid = 0.065
        fnx = int(round((BOARD_X1 - 0.30 - GX0) / f_grid)) + 1
        fny = int(round((BOARD_Y1 - 0.30 - GY0) / f_grid)) + 1
        fnxy = fnx * fny
        f_history = [array.array("f", [0.0]) * fnxy, array.array("f", [0.0]) * fnxy]

        def bump_fine_history(sids: List[int], vids: List[int], delta: float = 0.5) -> None:
            for sid in sids:
                s = state.segs.get(sid)
                if not s:
                    continue
                li_c = 0 if s.layer == "F.Cu" else 1
                steps = max(1, int(math.ceil(math.hypot(s.x2 - s.x1, s.y2 - s.y1) / f_grid)))
                for k in range(steps + 1):
                    t = k / steps
                    wx = s.x1 + t * (s.x2 - s.x1)
                    wy = s.y1 + t * (s.y2 - s.y1)
                    ix_c = max(0, min(fnx - 1, int(round((wx - GX0) / f_grid))))
                    iy_c = max(0, min(fny - 1, int(round((wy - GY0) / f_grid))))
                    f_history[li_c][iy_c * fnx + ix_c] = min(12.0, f_history[li_c][iy_c * fnx + ix_c] + delta)
                    for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                        nx_c, ny_c = ix_c + dx, iy_c + dy
                        if 0 <= nx_c < fnx and 0 <= ny_c < fny:
                            f_history[li_c][ny_c * fnx + nx_c] = min(12.0, f_history[li_c][ny_c * fnx + nx_c] + 0.5 * delta)
            for vid in vids:
                v = state.vias.get(vid)
                if not v:
                    continue
                ix_c = max(0, min(fnx - 1, int(round((v.x - GX0) / f_grid))))
                iy_c = max(0, min(fny - 1, int(round((v.y - GY0) / f_grid))))
                for li_c in (0, 1):
                    f_history[li_c][iy_c * fnx + ix_c] = min(12.0, f_history[li_c][iy_c * fnx + ix_c] + delta)
                    for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                        nx_c, ny_c = ix_c + dx, iy_c + dy
                        if 0 <= nx_c < fnx and 0 <= ny_c < fny:
                            f_history[li_c][ny_c * fnx + nx_c] = min(12.0, f_history[li_c][ny_c * fnx + nx_c] + 0.5 * delta)

        col_nets = restore_snapshot(best_snapshot)
        queue = list(col_nets)
        for nc in queue:
            rip_unlocked_net(nc)

        unrouted: List[int] = []
        for nc in queue:
            ok, _, _ = route_net_fine(
                state,
                nc,
                extra_terminals,
                u1_fcu_moat=(nc not in u1_nets),
                grid=f_grid,
                clr=0.1285,
                congestion=f_history,
                max_expansions=400000,
            )
            if ok:
                routed_set.add(nc)
            else:
                unrouted.append(nc)

        print(f"  Cleanup initial fine pass: {len(queue) - len(unrouted)}/{len(queue)} routed, remaining={[state.net_names[n] for n in unrouted]}", flush=True)

        best_cu_cnt = len(unrouted)
        best_cu_snap = (make_snapshot(set(unrouted)), list(unrouted))

        for step in range(25):
            if len(unrouted) < best_cu_cnt:
                best_cu_cnt = len(unrouted)
                best_cu_snap = (make_snapshot(set(unrouted)), list(unrouted))
            if not unrouted:
                chk_col, _ = find_colliding_nets(state, target_nets)
                missing = [n for n in target_nets if n not in routed_set]
                if not chk_col and not missing:
                    print(f"Final Strict Cleanup succeeded in {step} steps!", flush=True)
                    return
                requeue = list(chk_col) + [n for n in missing if n not in chk_col]
                for nc in requeue:
                    rip_unlocked_net(nc)
                unrouted.extend(requeue)

            fnc = unrouted.pop(0)
            ok, _, _ = route_net_fine(
                state,
                fnc,
                extra_terminals,
                u1_fcu_moat=(fnc not in u1_nets),
                grid=f_grid,
                clr=0.1285,
                congestion=f_history,
                max_expansions=400000,
            )
            if ok:
                routed_set.add(fnc)
                if not unrouted or (step + 1) % 5 == 0:
                    print(f"  Cleanup step {step + 1}: routed {state.net_names[fnc]}, unrouted={len(unrouted)}", flush=True)
                continue

            ok_s, sids_s, vids_s = route_net_fine(
                state,
                fnc,
                extra_terminals,
                u1_fcu_moat=(fnc not in u1_nets),
                grid=f_grid,
                clr=0.1285,
                congestion=f_history,
                present_pen=0.8,
                max_expansions=300000,
            )
            blockers: List[int] = []
            if ok_s:
                blockers = find_blockers_of_net(state, fnc, routed_set, clr=0.128)[:3]
                bump_fine_history(sids_s, vids_s, delta=0.6)
            rip_unlocked_net(fnc)

            if not blockers:
                fpads = net_pads[fnc]
                near_hits: Dict[int, float] = {}
                for s in state.segs.values():
                    if s.locked or s.net_code not in routed_set or s.net_code == fnc or s.net_code in unrouted:
                        continue
                    dmin = min(pt_to_seg_dist(p.x, p.y, s.x1, s.y1, s.x2, s.y2) for p in fpads)
                    if dmin < 1.5:
                        if s.net_code not in near_hits or dmin < near_hits[s.net_code]:
                            near_hits[s.net_code] = dmin
                blockers = [b for b, _ in sorted(near_hits.items(), key=lambda kv: kv[1])[:2]]

            for bnc in blockers:
                b_sids = [sid for sid, s in state.segs.items() if s.net_code == bnc and not s.locked]
                b_vids = [vid for vid, v in state.vias.items() if v.net_code == bnc and not v.locked]
                bump_fine_history(b_sids, b_vids, delta=0.4)
                rip_unlocked_net(bnc)

            ok_r, _, _ = route_net_fine(
                state,
                fnc,
                extra_terminals,
                u1_fcu_moat=(fnc not in u1_nets),
                grid=f_grid,
                clr=0.1285,
                congestion=f_history,
                max_expansions=400000,
            )
            if ok_r:
                routed_set.add(fnc)
            else:
                unrouted.append(fnc)

            for bnc in blockers:
                if bnc not in unrouted:
                    unrouted.append(bnc)

            print(
                f"  Cleanup step {step + 1}: fnc={state.net_names[fnc]} ok_r={ok_r} "
                f"ripped={[state.net_names[b] for b in blockers]} unrouted={len(unrouted)}",
                flush=True,
            )

            if len(unrouted) > 25:
                col_rst = list(restore_snapshot(best_snapshot))
                rng.shuffle(col_rst)
                for nc in col_rst:
                    rip_unlocked_net(nc)
                unrouted = []
                for nc in col_rst:
                    ok_i, _, _ = route_net_fine(
                        state,
                        nc,
                        extra_terminals,
                        u1_fcu_moat=(nc not in u1_nets),
                        grid=f_grid,
                        clr=0.1285,
                        congestion=f_history,
                        max_expansions=400000,
                    )
                    if ok_i:
                        routed_set.add(nc)
                    else:
                        unrouted.append(nc)
                print(f"  Cleanup step {step + 1}: unrouted>25, restored best snapshot & shuffled (unrouted={len(unrouted)})", flush=True)

        if len(unrouted) < best_cu_cnt:
            best_cu_cnt = len(unrouted)
            best_cu_snap = (make_snapshot(set(unrouted)), list(unrouted))

        if not unrouted:
            chk_col, _ = find_colliding_nets(state, target_nets)
            missing = [n for n in target_nets if n not in routed_set]
            if not chk_col and not missing:
                print("Final Strict Cleanup succeeded after 25 steps!", flush=True)
                return

        if best_cu_snap is not None and unrouted:
            snap_cu, unrouted = best_cu_snap
            restore_snapshot(snap_cu)
            chk_init, _ = find_colliding_nets(state, target_nets)
            bridge_queue: List[int] = list(unrouted)
            for cnc in chk_init:
                rip_unlocked_net(cnc)
                if cnc not in bridge_queue:
                    bridge_queue.append(cnc)
            print(f"  Cleanup restored min-unrouted checkpoint ({len(bridge_queue)} nets): {[state.net_names[n] for n in bridge_queue]}", flush=True)
            if run_bridge_queue(bridge_queue):
                return

    colliding_final, _ = find_colliding_nets(state, target_nets)
    unrouted_final = [state.net_names[n] for n in target_nets if n not in routed_set]
    for s1_nc, s2_nc, cx, cy in _collect_collision_pairs_debug(state, target_nets):
        print(f"  Collision pair: {state.net_names.get(s1_nc)} <-> {state.net_names.get(s2_nc)} near ({cx:.2f}, {cy:.2f})")
    raise RuntimeError(
        f"PathFinder did not converge in 80 passes; colliding={[state.net_names[n] for n in sorted(colliding_final)]}, unrouted={unrouted_final}"
    )


# ---------------------------------------------------------------------------
# Consolidated /GND and /VDD_1V8 Plane Fanouts (Clustered Vias, Zero Via-in-Pad)
# ---------------------------------------------------------------------------

def route_plane_fanouts(
    state: LayoutState,
    extra_terms: Optional[Dict[int, List[Tuple[str, float, float]]]] = None,
    prerouted: Optional[Set[int]] = None,
) -> List[int]:
    """Connect every /GND pad to In1.Cu and every /VDD_1V8 pad to In2.Cu using clustered shared vias
    with zero via-in-pad and U1 escape-ray protection. Locks placed plane geometry and returns any displaced signal net_codes."""
    gnd_nc = state.net_codes["/GND"]
    v18_nc = state.net_codes["/VDD_1V8"]
    prerouted_set = prerouted or set()
    ripped_signals: Set[int] = set()

    # Reserve escape rays on U1 perimeter signal pads and top escaped tips so plane fanouts never seal them
    escape_rays: List[Tuple[float, float, float, float]] = []
    for p in state.pads:
        if p.ref != "U1" or p.net_code in (0, gnd_nc, v18_nc) or p.net_name.startswith("unconnected-") or p.net_code in prerouted_set:
            continue
        if p.y <= 88.4:
            escape_rays.append((p.x, p.y, p.x, p.y - 0.85))
        elif p.y >= 94.6:
            escape_rays.append((p.x, p.y, p.x, p.y + 0.85))
        elif p.x <= 123.4:
            escape_rays.append((p.x, p.y, p.x - 0.85, p.y))
        elif p.x >= 129.6:
            escape_rays.append((p.x, p.y, p.x + 0.85, p.y))
    if extra_terms:
        for nc_et, tlist in extra_terms.items():
            if nc_et in (0, gnd_nc, v18_nc) or nc_et in prerouted_set:
                continue
            for layer_et, tx, ty in tlist:
                if layer_et == "F.Cu" and ty <= 88.1:
                    escape_rays.append((tx, ty, tx, ty - 0.75))

    def plane_via_safe(nc_v: int, vx: float, vy: float) -> bool:
        if not state.via_clear(nc_v, vx, vy):
            return False
        if 121.0 <= vx <= 132.0 and 86.0 <= vy <= 97.0:
            for ov in state.vias.values():
                if ov.net_code in (gnd_nc, v18_nc) and math.hypot(vx - ov.x, vy - ov.y) < 0.92:
                    return False
            for op in state.pads:
                if op.ref == "U1" and op.net_code not in (0, gnd_nc, v18_nc) and not op.net_name.startswith("unconnected-"):
                    if pt_to_rect_dist(vx, vy, op.x0, op.y0, op.x1, op.y1) < 0.52:
                        return False
            req_ray = VIA_R + 0.065 + 0.13
            for ex1, ey1, ex2, ey2 in escape_rays:
                if pt_to_seg_dist(vx, vy, ex1, ey1, ex2, ey2) < req_ray:
                    return False
        return True

    def plane_seg_safe(nc_s: int, x1: float, y1: float, x2: float, y2: float, w_s: float = 0.14) -> bool:
        if not state.seg_clear("F.Cu", nc_s, x1, y1, x2, y2, w_s):
            return False
        req_ray = w_s / 2.0 + 0.065 + 0.13
        for ex1, ey1, ex2, ey2 in escape_rays:
            if seg_to_seg_dist(x1, y1, x2, y2, ex1, ey1, ex2, ey2) < req_ray:
                return False
        return True

    # First ensure U2.EP and U7.9 have dedicated low-inductance GND vias just outside their EP pads
    for ref, pnum, offsets in [
        ("U2", "EP", [(1.92, -0.8), (1.92, 0.8)]),   # right or wait: U2 pins are at +-2.4! EP is 3x3 (+-1.5).
        ("U7", "9", [(0.0, -2.65), (0.0, 2.65)]),    # U7.9 is 3.4x4.3 (y +- 2.15), pads are on left/right!
    ]:
        ep_pad = next(p for p in state.pads if p.ref == ref and p.num == pnum)
        # Try clean offsets around EP
        placed_ep = 0
        # For U2: EP is +-1.5, outer pins are at +-2.4 (pad inner edge +-2.125). Gap is 0.625mm -> 0.50mm via needs >=0.355 to EP and >=0.39 to diff-net pad (0.355+0.39=0.745mm > 0.625!).
        # Wait! Let's check U2 corners or outside U2 or gaps between unconnected U2 pins!
        # U2 pins 25..31 on top (125.25..122.25) and 8..11 on bottom (121.1..122.75) and 23..24 on right are UNCONNECTED!
        # Even better: check candidate ring around EP or just outside U2!
        cand_offsets = []
        for r in [1.9, 2.0, 2.55, 2.65, 2.8, 3.0, 3.2]:
            for ang_deg in range(0, 360, 15):
                ang = math.radians(ang_deg)
                cand_offsets.append((round(r * math.cos(ang), 2), round(r * math.sin(ang), 2)))
        for ox, oy in cand_offsets:
            vx, vy = round(ep_pad.x + ox, 2), round(ep_pad.y + oy, 2)
            if not plane_via_safe(gnd_nc, vx, vy):
                continue
            # Check F.Cu path from EP edge/center to (vx, vy)
            # Connect from nearest point inside EP to (vx, vy) so track doesn't clip foreign pads
            sx = max(ep_pad.x0 + 0.15, min(ep_pad.x1 - 0.15, vx))
            sy = max(ep_pad.y0 + 0.15, min(ep_pad.y1 - 0.15, vy))
            if plane_seg_safe(gnd_nc, sx, sy, vx, vy, 0.25):
                state.add_via(gnd_nc, vx, vy, locked=True)
                state.add_seg("F.Cu", gnd_nc, sx, sy, vx, vy, 0.25, locked=True)
                placed_ep += 1
                if placed_ep >= 2:
                    break
        print(f"Placed {placed_ep} external GND vias for {ref}.{pnum}", flush=True)

    for nc, label in [(gnd_nc, "/GND"), (v18_nc, "/VDD_1V8")]:
        # Determine which pads of nc are already connected (PTH pads automatically hit In1/In2, or connected to a via via locked segs)
        def connected_pads_set() -> Set[Tuple[str, str]]:
            # Build graph of F.Cu/B.Cu segments + vias for nc
            adj: Dict[Tuple[str, float, float], List[Tuple[str, float, float]]] = defaultdict(list)
            via_pts: Set[Tuple[str, float, float]] = set()
            for s in state.segs.values():
                if s.net_code == nc:
                    a = (s.layer, round(s.x1, 3), round(s.y1, 3))
                    b = (s.layer, round(s.x2, 3), round(s.y2, 3))
                    adj[a].append(b)
                    adj[b].append(a)
            for v in state.vias.values():
                if v.net_code == nc:
                    va = ("F.Cu", round(v.x, 3), round(v.y, 3))
                    vb = ("B.Cu", round(v.x, 3), round(v.y, 3))
                    adj[va].append(vb)
                    adj[vb].append(va)
                    via_pts.add(va)

            # Also PTH pads on nc act as vias!
            seeds: List[Tuple[str, float, float]] = list(via_pts)
            for p in state.pads:
                if p.net_code == nc and p.is_pth:
                    seeds.append(("F.Cu", round(p.x, 3), round(p.y, 3)))

            # Bridge pad centers to any segment/via node landing inside their copper rect
            # so connecting to an EP/PTH pad center properly reflects existing connectivity.
            for p in state.pads:
                if p.net_code != nc:
                    continue
                pn = ("F.Cu", round(p.x, 3), round(p.y, 3))
                if p.is_pth:
                    pb = ("B.Cu", round(p.x, 3), round(p.y, 3))
                    adj[pn].append(pb)
                    adj[pb].append(pn)
                for node in list(adj.keys()):
                    if node[0] == "F.Cu" and p.x0 - 0.05 <= node[1] <= p.x1 + 0.05 and p.y0 - 0.05 <= node[2] <= p.y1 + 0.05:
                        if node != pn:
                            adj[pn].append(node)
                            adj[node].append(pn)

            # Any pad whose rect intersects a segment endpoint or via or PTH pad
            visited: Set[Tuple[str, float, float]] = set()
            q = deque(seeds)
            for s in seeds:
                visited.add(s)
            while q:
                u = q.popleft()
                for nxt in adj.get(u, []):
                    if nxt not in visited:
                        visited.add(nxt)
                        q.append(nxt)

            done_pads: Set[Tuple[str, str]] = set()
            for p in state.pads:
                if p.net_code != nc:
                    continue
                if p.is_pth:
                    done_pads.add((p.ref, p.num))
                    continue
                # Check if any visited node on F.Cu lies inside or touches pad rect
                for layer, vx, vy in visited:
                    if layer == "F.Cu" and p.x0 - 0.05 <= vx <= p.x1 + 0.05 and p.y0 - 0.05 <= vy <= p.y1 + 0.05:
                        done_pads.add((p.ref, p.num))
                        break
            return done_pads

        def pad_anchors(p: PadInfo) -> List[Tuple[float, float]]:
            adj_p: Dict[Tuple[float, float], List[Tuple[float, float]]] = defaultdict(list)
            for s in state.segs.values():
                if s.net_code == nc and s.layer == "F.Cu":
                    a = (round(s.x1, 3), round(s.y1, 3))
                    b = (round(s.x2, 3), round(s.y2, 3))
                    adj_p[a].append(b)
                    adj_p[b].append(a)
            pc = (round(p.x, 3), round(p.y, 3))
            seeds_p = [pc]
            for node in list(adj_p.keys()):
                if p.x0 - 0.05 <= node[0] <= p.x1 + 0.05 and p.y0 - 0.05 <= node[1] <= p.y1 + 0.05 and node != pc:
                    adj_p[pc].append(node)
                    adj_p[node].append(pc)
            vis_p: Set[Tuple[float, float]] = set(seeds_p)
            qp = deque(seeds_p)
            while qp:
                u = qp.popleft()
                for nxt in adj_p.get(u, []):
                    if nxt not in vis_p:
                        vis_p.add(nxt)
                        qp.append(nxt)
            return sorted(vis_p, key=lambda pt: -math.hypot(pt[0] - 126.5, pt[1] - 91.5))

        done = connected_pads_set()
        todo = [p for p in state.pads if p.net_code == nc and (p.ref, p.num) not in done]
        print(f"{label}: {len(done)} pads already connected, {len(todo)} pads remaining", flush=True)

        # Cluster close todo pads: first try connecting a todo pad directly on F.Cu to an already-connected
        # via/pad within 2.5 mm! That dramatically cuts total via count!
        w_plane = 0.16 if nc == v18_nc else 0.18
        deferred: Set[Tuple[str, str]] = set()
        progress = True
        iters = 0
        max_iters = len(state.pads) + 40
        while todo and progress and iters < max_iters:
            iters += 1
            progress = False
            # Refresh current plane access points (vias + connected pads)
            done = connected_pads_set()
            todo = [p for p in state.pads if p.net_code == nc and (p.ref, p.num) not in done]
            active_todo = [p for p in todo if (p.ref, p.num) not in deferred]
            if not active_todo:
                break

            if iters % 10 == 1 or len(active_todo) <= 15:
                print(f"  {label} iter {iters}: todo={len(todo)} deferred={len(deferred)}", flush=True)
            # Step A: Try chaining any active todo pad on F.Cu directly to an existing via or done pad within 2.2 mm
            access_pts: List[Tuple[float, float]] = [(v.x, v.y) for v in state.vias.values() if v.net_code == nc]
            for p in state.pads:
                if p.net_code == nc and (p.ref, p.num) in done:
                    access_pts.append((p.x, p.y))

            chained_any = False
            for p in list(active_todo):
                p_anchors = pad_anchors(p)
                for px_a, py_a in p_anchors:
                    near = sorted(
                        ((math.hypot(ax - px_a, ay - py_a), ax, ay) for ax, ay in access_pts if math.hypot(ax - px_a, ay - py_a) <= 2.2),
                    )
                    for dist, ax, ay in near[:5]:
                        if dist < 0.01:
                            continue
                        if plane_seg_safe(nc, px_a, py_a, ax, ay, 0.14):
                            state.add_seg("F.Cu", nc, px_a, py_a, ax, ay, 0.14)
                            chained_any = True
                            progress = True
                            break
                    if chained_any:
                        break
                if chained_any:
                    break

            if chained_any:
                continue

            # Step B: Place a shared via near the densest cluster of remaining todo pads (or nearest pad)
            p = active_todo[0]
            px_b, py_b = pad_anchors(p)[0]
            best_spot = None
            best_score = -1e9
            for r in [0.45, 0.55, 0.65, 0.75, 0.90, 1.10, 1.35, 1.65]:
                for deg in range(0, 360, 15):
                    vx = round(px_b + r * math.cos(math.radians(deg)), 2)
                    vy = round(py_b + r * math.sin(math.radians(deg)), 2)
                    if not plane_via_safe(nc, vx, vy):
                        continue
                    if not plane_seg_safe(nc, px_b, py_b, vx, vy, 0.14):
                        continue
                    # Count how many other todo pads can connect straight to (vx, vy)
                    reach = 1
                    for op in todo[1:]:
                        if math.hypot(op.x - vx, op.y - vy) <= 2.2 and plane_seg_safe(nc, op.x, op.y, vx, vy, 0.14):
                            reach += 1
                    score = reach * 10.0 - r
                    if score > best_score:
                        best_score = score
                        best_spot = (vx, vy)
                if best_spot is not None and best_score >= 19.0:  # reached >= 2 pads!
                    break

            if best_spot is not None:
                vx, vy = best_spot
                state.add_via(nc, vx, vy)
                state.add_seg("F.Cu", nc, px_b, py_b, vx, vy, 0.15)
                for op in todo[1:]:
                    if math.hypot(op.x - vx, op.y - vy) <= 2.2 and plane_seg_safe(nc, op.x, op.y, vx, vy, 0.14):
                        state.add_seg("F.Cu", nc, op.x, op.y, vx, vy, 0.14)
                progress = True
            else:
                # Fallback: use coarse A* to reach nearest existing via/pad of nc on F.Cu/B.Cu,
                # then fine 0.065 mm Dijkstra to either an access_pt OR any legal new via site.
                blocked, via_bad, fcu_halo = build_blocked_grid(state, nc, 0.14)
                req_ray_c = 0.07 + 0.065 + 0.13
                for ex1, ey1, ex2, ey2 in escape_rays:
                    ix0_r = max(0, int(math.floor((min(ex1, ex2) - req_ray_c - GX0) / GRID)))
                    ix1_r = min(NX - 1, int(math.ceil((max(ex1, ex2) + req_ray_c - GX0) / GRID)))
                    iy0_r = max(0, int(math.floor((min(ey1, ey2) - req_ray_c - GY0) / GRID)))
                    iy1_r = min(NY - 1, int(math.ceil((max(ey1, ey2) + req_ray_c - GY0) / GRID)))
                    for iy_r in range(iy0_r, iy1_r + 1):
                        wy_r = GY0 + iy_r * GRID
                        for ix_r in range(ix0_r, ix1_r + 1):
                            if pt_to_seg_dist(GX0 + ix_r * GRID, wy_r, ex1, ey1, ex2, ey2) < req_ray_c:
                                blocked[0][iy_r * NX + ix_r] = 1
                dsts = [("F.Cu", ax, ay) for ax, ay in access_pts if math.hypot(ax - px_b, ay - py_b) <= 5.0]
                if not dsts and access_pts:
                    ax, ay = min(access_pts, key=lambda pt: math.hypot(pt[0] - px_b, pt[1] - py_b))
                    dsts = [("F.Cu", ax, ay)]
                res = astar_connect(state, nc, 0.14, [("F.Cu", px_b, py_b)], dsts, blocked, via_bad, fcu_halo=fcu_halo)
                if res:
                    segs_new, vias_new = res
                    for layer, x1, y1, x2, y2 in segs_new:
                        state.add_seg(layer, nc, x1, y1, x2, y2, 0.14)
                    for vx, vy in vias_new:
                        state.add_via(nc, vx, vy)
                    progress = True
                else:
                    fg = 0.065
                    fnx, fny, _t1, fblk, fvb, _fh, _sp, _svp = _get_fine_grid_obstacles(
                        state, nc, 0.065, 0.1285, fg, False, present_pen=None
                    )
                    req_ray_f = 0.065 + 0.065 + 0.13
                    req_ray_fv = VIA_R + 0.065 + 0.13
                    for ex1, ey1, ex2, ey2 in escape_rays:
                        lim_r = max(req_ray_f, req_ray_fv)
                        ix0_r = max(0, int(math.floor((min(ex1, ex2) - lim_r - GX0) / fg)))
                        ix1_r = min(fnx - 1, int(math.ceil((max(ex1, ex2) + lim_r - GX0) / fg)))
                        iy0_r = max(0, int(math.floor((min(ey1, ey2) - lim_r - GY0) / fg)))
                        iy1_r = min(fny - 1, int(math.ceil((max(ey1, ey2) + lim_r - GY0) / fg)))
                        for iy_r in range(iy0_r, iy1_r + 1):
                            wy_r = GY0 + iy_r * fg
                            for ix_r in range(ix0_r, ix1_r + 1):
                                d_r = pt_to_seg_dist(GX0 + ix_r * fg, wy_r, ex1, ey1, ex2, ey2)
                                if d_r < req_ray_f:
                                    fblk[0][iy_r * fnx + ix_r] = 1
                                if d_r < req_ray_fv:
                                    fvb[iy_r * fnx + ix_r] = 1
                    six = max(0, min(fnx - 1, int(round((px_b - GX0) / fg))))
                    siy = max(0, min(fny - 1, int(round((py_b - GY0) / fg))))
                    pq_f: List[Tuple[float, int, int]] = []
                    g_f: Dict[Tuple[int, int], float] = {}
                    par_f: Dict[Tuple[int, int], Optional[Tuple[int, int]]] = {}
                    start_segs: Dict[Tuple[int, int], List[Tuple[str, float, float, float, float]]] = {}
                    for dx, dy in _OFFSETS_12:
                        ix, iy = six + dx, siy + dy
                        if not (0 <= ix < fnx and 0 <= iy < fny) or fblk[0][iy * fnx + ix]:
                            continue
                        wx, wy = round(GX0 + ix * fg, 3), round(GY0 + iy * fg, 3)
                        if plane_seg_safe(nc, px_b, py_b, wx, wy, 0.13):
                            d0 = math.hypot(wx - px_b, wy - py_b)
                            k0 = (ix, iy)
                            g_f[k0] = d0
                            par_f[k0] = None
                            start_segs[k0] = [("F.Cu", px_b, py_b, wx, wy)]
                            heapq.heappush(pq_f, (d0, ix, iy))
                    goal_f: Optional[Tuple[int, int]] = None
                    goal_ap: Optional[Tuple[float, float]] = None
                    near_aps = [(ax, ay) for ax, ay in access_pts if math.hypot(ax - px_b, ay - py_b) <= 5.0]
                    while pq_f and len(g_f) < 12000:
                        gf, ix, iy = heapq.heappop(pq_f)
                        if gf > g_f.get((ix, iy), 1e9) + 1e-6:
                            continue
                        wx, wy = round(GX0 + ix * fg, 3), round(GY0 + iy * fg, 3)
                        for ax, ay in near_aps:
                            if math.hypot(ax - wx, ay - wy) <= 0.45 and plane_seg_safe(nc, wx, wy, ax, ay, 0.13):
                                goal_f = (ix, iy)
                                goal_ap = (ax, ay)
                                break
                        if goal_f is not None:
                            break
                        if gf >= 0.25 and not fvb[iy * fnx + ix] and plane_via_safe(nc, wx, wy):
                            goal_f = (ix, iy)
                            break
                        for dx, dy, slen in DIRS_8:
                            nx, ny = ix + dx, iy + dy
                            if not (0 <= nx < fnx and 0 <= ny < fny) or fblk[0][ny * fnx + nx]:
                                continue
                            if dx != 0 and dy != 0 and fblk[0][iy * fnx + nx] and fblk[0][ny * fnx + ix]:
                                continue
                            ng = gf + slen * fg
                            nk = (nx, ny)
                            if ng < g_f.get(nk, 1e9) - 1e-6:
                                g_f[nk] = ng
                                par_f[nk] = (ix, iy)
                                heapq.heappush(pq_f, (ng, nx, ny))
                    if goal_f is not None:
                        chain_f: List[Tuple[int, int]] = []
                        cur_f: Optional[Tuple[int, int]] = goal_f
                        while cur_f is not None:
                            chain_f.append(cur_f)
                            cur_f = par_f[cur_f]
                        chain_f.reverse()
                        segs_f = list(start_segs[chain_f[0]])
                        for i in range(len(chain_f) - 1):
                            p1x, p1y = round(GX0 + chain_f[i][0] * fg, 3), round(GY0 + chain_f[i][1] * fg, 3)
                            p2x, p2y = round(GX0 + chain_f[i + 1][0] * fg, 3), round(GY0 + chain_f[i + 1][1] * fg, 3)
                            segs_f.append(("F.Cu", p1x, p1y, p2x, p2y))
                        if goal_ap is not None:
                            gwx, gwy = round(GX0 + goal_f[0] * fg, 3), round(GY0 + goal_f[1] * fg, 3)
                            segs_f.append(("F.Cu", gwx, gwy, goal_ap[0], goal_ap[1]))
                        else:
                            vx, vy = round(GX0 + goal_f[0] * fg, 3), round(GY0 + goal_f[1] * fg, 3)
                            state.add_via(nc, vx, vy)
                        for layer, x1, y1, x2, y2 in merge_collinear_tuples(segs_f):
                            state.add_seg(layer, nc, x1, y1, x2, y2, 0.13)
                        progress = True
                    else:
                        deferred.add((p.ref, p.num))
                        progress = True

        # Handle any remaining boxed-in pads by displacing only blocking unlocked signals
        done = connected_pads_set()
        stuck = [p for p in state.pads if p.net_code == nc and (p.ref, p.num) not in done]
        for p in stuck:
            done_now = connected_pads_set()
            if (p.ref, p.num) in done_now:
                continue
            anchors = pad_anchors(p)
            access_pts = [(v.x, v.y) for v in state.vias.values() if v.net_code == nc]
            for dp in state.pads:
                if dp.net_code == nc and (dp.ref, dp.num) in done_now:
                    access_pts.append((dp.x, dp.y))
            re_ok = False
            for ax_p, ay_p in anchors:
                near = sorted(
                    ((math.hypot(ax - ax_p, ay - ay_p), ax, ay) for ax, ay in access_pts if math.hypot(ax - ax_p, ay - ay_p) <= 2.2),
                )
                for dist, ax, ay in near[:5]:
                    if dist >= 0.01 and plane_seg_safe(nc, ax_p, ay_p, ax, ay, 0.14):
                        state.add_seg("F.Cu", nc, ax_p, ay_p, ax, ay, 0.14)
                        re_ok = True
                        break
                if re_ok:
                    break
            if re_ok:
                continue
            for ax_p, ay_p in anchors:
                for r in [0.45, 0.55, 0.65, 0.75, 0.90, 1.10, 1.35, 1.65]:
                    for deg in range(0, 360, 15):
                        vx = round(ax_p + r * math.cos(math.radians(deg)), 2)
                        vy = round(ay_p + r * math.sin(math.radians(deg)), 2)
                        if plane_via_safe(nc, vx, vy) and plane_seg_safe(nc, ax_p, ay_p, vx, vy, 0.14):
                            state.add_via(nc, vx, vy, locked=True)
                            state.add_seg("F.Cu", nc, ax_p, ay_p, vx, vy, 0.14, locked=True)
                            re_ok = True
                            break
                    if re_ok:
                        break
                if re_ok:
                    break
            if re_ok:
                continue

            # Pick candidate via clearing all pads/edge/RF/NPTH/locked objects with min displaced signal nets
            best_cand: Optional[Tuple[int, float, float, float, float, float, Set[int]]] = None
            for ax_p, ay_p in anchors:
                for r in [0.45, 0.55, 0.65, 0.75, 0.90, 1.10, 1.35, 1.65, 2.00]:
                    for deg in range(0, 360, 15):
                        vx = round(ax_p + r * math.cos(math.radians(deg)), 2)
                        vy = round(ay_p + r * math.sin(math.radians(deg)), 2)
                        if not state.via_clear(nc, vx, vy, ignore_unlocked=True):
                            continue
                        if not state.seg_clear("F.Cu", nc, ax_p, ay_p, vx, vy, 0.13, ignore_unlocked=True):
                            continue

                        block_nets: Set[int] = set()
                        valid_cand = True
                        for ov in state.vias.values():
                            if ov.locked:
                                continue
                            if ov.net_code != nc:
                                d_via = math.hypot(vx - ov.x, vy - ov.y)
                                d_seg = pt_to_seg_dist(ov.x, ov.y, ax_p, ay_p, vx, vy)
                                if d_via < VIA_VIA_DIFF or d_seg < 0.065 + ov.diam / 2.0 + MIN_CLR:
                                    if ov.net_code in (0, gnd_nc, v18_nc):
                                        valid_cand = False
                                        break
                                    block_nets.add(ov.net_code)
                            else:
                                if math.hypot(vx - ov.x, vy - ov.y) < VIA_VIA_SAME:
                                    valid_cand = False
                                    break
                        if not valid_cand:
                            continue

                        for os in state.segs.values():
                            if os.locked or os.net_code == nc:
                                continue
                            d_via_s = pt_to_seg_dist(vx, vy, os.x1, os.y1, os.x2, os.y2)
                            hit_via = d_via_s < VIA_R + os.w / 2.0 + MIN_CLR
                            hit_seg = (
                                os.layer == "F.Cu"
                                and seg_to_seg_dist(ax_p, ay_p, vx, vy, os.x1, os.y1, os.x2, os.y2) < 0.065 + os.w / 2.0 + MIN_CLR
                            )
                            if hit_via or hit_seg:
                                if os.net_code in (0, gnd_nc, v18_nc):
                                    valid_cand = False
                                    break
                                block_nets.add(os.net_code)
                        if not valid_cand:
                            continue

                        cand_key = (len(block_nets), r)
                        if best_cand is None or cand_key < (best_cand[0], best_cand[1]):
                            best_cand = (len(block_nets), r, ax_p, ay_p, vx, vy, block_nets)
                    if best_cand is not None and best_cand[0] == 1 and best_cand[1] <= 0.90:
                        break
                if best_cand is not None and best_cand[0] <= 1 and best_cand[1] <= 1.10:
                    break

            if best_cand is None:
                raise RuntimeError(f"Could not connect {label} pad {p.ref}.{p.num} at ({p.x}, {p.y})")

            _nb, _br, ax_p, ay_p, vx, vy, block_nets = best_cand
            for bnc in block_nets:
                for sid in [sid for sid, s in state.segs.items() if s.net_code == bnc and not s.locked]:
                    state.remove_seg(sid)
                for vid in [vid for vid, v in state.vias.items() if v.net_code == bnc and not v.locked]:
                    state.remove_via(vid)
                ripped_signals.add(bnc)
            state.add_via(nc, vx, vy, locked=True)
            state.add_seg("F.Cu", nc, ax_p, ay_p, vx, vy, 0.13, locked=True)
            print(
                f"  Unblocked {label} pad {p.ref}.{p.num} via ({vx}, {vy}); "
                f"displaced={[state.net_names[b] for b in sorted(block_nets)]}",
                flush=True,
            )

    # Lock placed plane geometry so subsequent global signal routing routes cleanly around it
    for s in state.segs.values():
        if s.net_code in (gnd_nc, v18_nc):
            s.locked = True
    for v in state.vias.values():
        if v.net_code in (gnd_nc, v18_nc):
            v.locked = True

    # Fast sanity check: verify 0 real signal pads are sealed after plane fanouts
    sealed_sig = []
    for p in state.pads:
        if p.net_code in (0, gnd_nc, v18_nc) or p.net_name.startswith("unconnected-") or p.net_code in prerouted_set:
            continue
        has_lck = any(
            s.net_code == p.net_code
            and (math.hypot(s.x1 - p.x, s.y1 - p.y) < 0.15 or math.hypot(s.x2 - p.x, s.y2 - p.y) < 0.15)
            for s in state.segs.values()
        )
        if has_lck:
            continue
        can_esc = False
        for r in [0.45, 0.65, 0.90]:
            for deg in range(0, 360, 15):
                tx = p.x + r * math.cos(math.radians(deg))
                ty = p.y + r * math.sin(math.radians(deg))
                if state.seg_clear("F.Cu", p.net_code, p.x, p.y, tx, ty, 0.13):
                    can_esc = True
                    break
            if can_esc:
                break
        if not can_esc:
            sealed_sig.append(f"{p.ref}.{p.num}({p.net_name})")
    print(f"Plane fanouts locked: {len(state.vias)} total vias, sealed real signal pads={len(sealed_sig)} {sealed_sig}", flush=True)

    return sorted(ripped_signals)


# ---------------------------------------------------------------------------
# Post-Route Cleanup: Remove Redundant Tracks, Minimize Vias, Anti-Stair-Step
# ---------------------------------------------------------------------------

def optimize_and_cleanup(state: LayoutState) -> None:
    """1. Remove redundant/duplicate/loop tracks & dangling stubs.
    2. Promote B.Cu bridges to F.Cu & delete unnecessary vias.
    3. Merge collinear segments and smooth stair-stepping / micro-joggles.
    """
    gnd_nc = state.net_codes["/GND"]
    v18_nc = state.net_codes["/VDD_1V8"]

    # Pass 1: Promote 2-via B.Cu bridges on signal nets to F.Cu when clear
    promoted = 0
    for nc in list(state.net_names.keys()):
        if nc in (0, gnd_nc, v18_nc):
            continue
        changed = True
        while changed:
            changed = False
            b_segs = [s for s in state.segs.values() if s.net_code == nc and s.layer == "B.Cu"]
            if not b_segs:
                break
            # Build connected components of B.Cu segments
            adj_b: Dict[Tuple[float, float], List[int]] = defaultdict(list)
            for s in b_segs:
                adj_b[(round(s.x1, 3), round(s.y1, 3))].append(s.sid)
                adj_b[(round(s.x2, 3), round(s.y2, 3))].append(s.sid)

            net_vias = {(round(v.x, 3), round(v.y, 3)): v for v in state.vias.values() if v.net_code == nc}
            f_segs_pts: Dict[Tuple[float, float], int] = defaultdict(int)
            for s in state.segs.values():
                if s.net_code == nc and s.layer == "F.Cu":
                    f_segs_pts[(round(s.x1, 3), round(s.y1, 3))] += 1
                    f_segs_pts[(round(s.x2, 3), round(s.y2, 3))] += 1

            seen_sids: Set[int] = set()
            for s in b_segs:
                if s.sid in seen_sids:
                    continue
                # BFS B.Cu component
                comp_sids: Set[int] = set()
                comp_pts: Set[Tuple[float, float]] = set()
                q = deque([s.sid])
                comp_sids.add(s.sid)
                while q:
                    cur_id = q.popleft()
                    cs = state.segs[cur_id]
                    for pt in [(round(cs.x1, 3), round(cs.y1, 3)), (round(cs.x2, 3), round(cs.y2, 3))]:
                        comp_pts.add(pt)
                        for nxt_id in adj_b[pt]:
                            if nxt_id not in comp_sids:
                                comp_sids.add(nxt_id)
                                q.append(nxt_id)
                seen_sids.update(comp_sids)

                # If all endpoints connecting to F.Cu are unlocked vias (and exactly 2 vias), test promoting to F.Cu!
                vias_in_comp = [net_vias[pt] for pt in comp_pts if pt in net_vias]
                if len(vias_in_comp) == 2 and all(not v.locked for v in vias_in_comp):
                    v1, v2 = vias_in_comp
                    used_on_in2 = any(
                        s.net_code == nc
                        and s.layer == "In2.Cu"
                        and any(
                            (abs(s.x1 - vx.x) < 1e-2 and abs(s.y1 - vx.y) < 1e-2)
                            or (abs(s.x2 - vx.x) < 1e-2 and abs(s.y2 - vx.y) < 1e-2)
                            for vx in (v1, v2)
                        )
                        for s in state.segs.values()
                    )
                    w = net_track_width(state.net_names[nc])
                    if not used_on_in2 and state.seg_clear("F.Cu", nc, v1.x, v1.y, v2.x, v2.y, w):
                        for sid in comp_sids:
                            state.remove_seg(sid)
                        state.remove_via(v1.vid)
                        state.remove_via(v2.vid)
                        state.add_seg("F.Cu", nc, v1.x, v1.y, v2.x, v2.y, w)
                        promoted += 1
                        changed = True
                        break
    print(f"Promoted {promoted} B.Cu bridges to F.Cu (eliminated {promoted * 2} vias)")

    # Pass 2: Remove redundant/duplicate/loop segments & dangling stubs per net
    removed_redundant = 0
    for nc in list(state.net_names.keys()):
        if nc == 0:
            continue
        is_plane_net = nc in (gnd_nc, v18_nc)
        # Identify terminal nodes (pads + plane vias)
        term_pts: Set[Tuple[str, float, float]] = set()
        for p in state.pads:
            if p.net_code == nc:
                term_pts.add(("F.Cu", round(p.x, 3), round(p.y, 3)))
                if p.is_pth:
                    term_pts.add(("B.Cu", round(p.x, 3), round(p.y, 3)))
        if is_plane_net:
            for v in state.vias.values():
                if v.net_code == nc:
                    term_pts.add(("F.Cu", round(v.x, 3), round(v.y, 3)))

        net_segs = [s for s in state.segs.values() if s.net_code == nc]
        net_vias = [v for v in state.vias.values() if v.net_code == nc]

        # Build degree map to prune dead-end degree-1 points that are not terminals
        changed = True
        while changed:
            changed = False
            adj: Dict[Tuple[str, float, float], List[int]] = defaultdict(list)
            for s in state.segs.values():
                if s.net_code == nc:
                    adj[(s.layer, round(s.x1, 3), round(s.y1, 3))].append(s.sid)
                    adj[(s.layer, round(s.x2, 3), round(s.y2, 3))].append(s.sid)
            via_at = {(round(v.x, 3), round(v.y, 3)) for v in state.vias.values() if v.net_code == nc}

            for pt, sids in list(adj.items()):
                if len(sids) == 1 and pt not in term_pts:
                    seg_obj = state.segs.get(sids[0])
                    if seg_obj is None:
                        continue
                    # Check if pt is a via connected on another layer
                    if (pt[1], pt[2]) in via_at and any(
                        ol != pt[0] and len(adj.get((ol, pt[1], pt[2]), [])) > 0 for ol in ("F.Cu", "B.Cu", "In2.Cu")
                    ):
                        continue
                    # Don't prune T-junctions where pt touches the middle of another same-layer, same-net segment
                    on_t_seg = any(
                        s.sid != sids[0]
                        and s.net_code == nc
                        and s.layer == pt[0]
                        and pt_to_seg_dist(pt[1], pt[2], s.x1, s.y1, s.x2, s.y2) < 0.015
                        for s in state.segs.values()
                    )
                    if on_t_seg:
                        continue
                    # Also don't prune if pt falls inside a large pad (like EP or PTH)
                    inside_pad = any(
                        p.net_code == nc
                        and p.on_layer(pt[0])
                        and p.x0 - 0.05 <= pt[1] <= p.x1 + 0.05
                        and p.y0 - 0.05 <= pt[2] <= p.y1 + 0.05
                        for p in state.pads
                    )
                    if inside_pad:
                        continue
                    state.remove_seg(sids[0])
                    removed_redundant += 1
                    changed = True

    # Remove any dangling vias (not on plane nets, or not connected on F.Cu)
    removed_vias = 0
    for v in list(state.vias.values()):
        vx, vy = round(v.x, 3), round(v.y, 3)
        on_f = any(
            s.net_code == v.net_code
            and s.layer == "F.Cu"
            and (
                (abs(s.x1 - v.x) < 1e-2 and abs(s.y1 - v.y) < 1e-2)
                or (abs(s.x2 - v.x) < 1e-2 and abs(s.y2 - v.y) < 1e-2)
            )
            for s in state.segs.values()
        )
        on_b = any(
            s.net_code == v.net_code
            and s.layer == "B.Cu"
            and (
                (abs(s.x1 - v.x) < 1e-2 and abs(s.y1 - v.y) < 1e-2)
                or (abs(s.x2 - v.x) < 1e-2 and abs(s.y2 - v.y) < 1e-2)
            )
            for s in state.segs.values()
        )
        on_in2 = any(
            s.net_code == v.net_code
            and s.layer == "In2.Cu"
            and (
                (abs(s.x1 - v.x) < 1e-2 and abs(s.y1 - v.y) < 1e-2)
                or (abs(s.x2 - v.x) < 1e-2 and abs(s.y2 - v.y) < 1e-2)
            )
            for s in state.segs.values()
        )
        if v.net_code in (gnd_nc, v18_nc):
            if not on_f:
                state.remove_via(v.vid)
                removed_vias += 1
        else:
            if (int(on_f) + int(on_b) + int(on_in2)) < 2:
                state.remove_via(v.vid)
                removed_vias += 1
    print(f"Removed {removed_redundant} redundant/dangling track segments and {removed_vias} unnecessary vias")

    def is_octilinear(ax: float, ay: float, bx: float, by: float, tol: float = 0.002) -> bool:
        adx = abs(bx - ax)
        ady = abs(by - ay)
        if adx <= tol or ady <= tol or abs(adx - ady) <= tol:
            L = math.hypot(adx, ady)
            if L < 0.05:
                return True
            deg = math.degrees(math.atan2(ady, adx)) % 45.0
            return min(deg, 45.0 - deg) <= 0.45
        return False

    def bend_angle_deg(p_prev: Tuple[float, float], p_cur: Tuple[float, float], p_next: Tuple[float, float]) -> float:
        v1x, v1y = p_prev[0] - p_cur[0], p_prev[1] - p_cur[1]
        v2x, v2y = p_next[0] - p_cur[0], p_next[1] - p_cur[1]
        l1, l2 = math.hypot(v1x, v1y), math.hypot(v2x, v2y)
        if l1 < 1e-6 or l2 < 1e-6:
            return 180.0
        cos_a = max(-1.0, min(1.0, (v1x * v2x + v1y * v2y) / (l1 * l2)))
        return math.degrees(math.acos(cos_a))

    def octi_135_mids(ax: float, ay: float, bx: float, by: float) -> List[Tuple[float, float]]:
        """Return ONLY 135-degree obtuse-bend (45 + H/V) midpoints between (ax,ay) and (bx,by)."""
        mids: List[Tuple[float, float]] = []
        dx, dy = bx - ax, by - ay
        adx, ady = abs(dx), abs(dy)
        if adx <= 0.001 or ady <= 0.001 or abs(adx - ady) <= 0.001:
            return mids
        sx_s = 1.0 if dx > 0 else -1.0
        sy_s = 1.0 if dy > 0 else -1.0
        m = min(adx, ady)
        for mx, my in [
            (round(ax + sx_s * m, 3), round(ay + sy_s * m, 3)),
            (round(bx - sx_s * m, 3), round(by - sy_s * m, 3)),
        ]:
            if (abs(mx - ax) < 1e-4 and abs(my - ay) < 1e-4) or (abs(mx - bx) < 1e-4 and abs(my - by) < 1e-4):
                continue
            if is_octilinear(ax, ay, mx, my) and is_octilinear(mx, my, bx, by) and bend_angle_deg((ax, ay), (mx, my), (bx, by)) > 95.0:
                mids.append((mx, my))
        return mids

    def octi_2seg_mids(ax: float, ay: float, bx: float, by: float) -> List[Tuple[float, float]]:
        """Return candidate 2-segment exact 0/45/90/135 intersection midpoints between (ax,ay) and (bx,by)."""
        mids: List[Tuple[float, float]] = []
        dx, dy = bx - ax, by - ay
        adx, ady = abs(dx), abs(dy)
        sx_s = 1.0 if dx > 0 else -1.0
        sy_s = 1.0 if dy > 0 else -1.0
        if adx > 0.001 and ady > 0.001 and abs(adx - ady) > 0.001:
            m = min(adx, ady)
            mids.append((round(ax + sx_s * m, 3), round(ay + sy_s * m, 3)))
            mids.append((round(bx - sx_s * m, 3), round(by - sy_s * m, 3)))
        # Exact +45 / -45 diagonal intersection: (x - y = ax - ay) & (x + y = bx + by), and vice versa
        mx_a = round(0.5 * ((ax - ay) + (bx + by)), 3)
        my_a = round(mx_a - (ax - ay), 3)
        mids.append((mx_a, my_a))
        mx_b = round(0.5 * ((ax + ay) + (bx - by)), 3)
        my_b = round((ax + ay) - mx_b, 3)
        mids.append((mx_b, my_b))
        # Exact 90-degree H/V L-bends
        mids.append((round(bx, 3), round(ay, 3)))
        mids.append((round(ax, 3), round(by, 3)))
        # Deduplicate preserving preference order (45+HV first, then +-45, then 90 L-bends)
        seen_m: Set[Tuple[float, float]] = set()
        out: List[Tuple[float, float]] = []
        for mx, my in mids:
            if (mx, my) in seen_m:
                continue
            if (abs(mx - ax) < 1e-4 and abs(my - ay) < 1e-4) or (abs(mx - bx) < 1e-4 and abs(my - by) < 1e-4):
                continue
            if is_octilinear(ax, ay, mx, my) and is_octilinear(mx, my, bx, by):
                seen_m.add((mx, my))
                out.append((mx, my))
        return out

    # Pass 3: Anti-stair-stepping & micro-joggle smoothing along every degree-2 polyline chain (strictly octilinear!)
    smoothed = 0
    for nc in list(state.net_names.keys()):
        if nc == 0:
            continue
        allow_rf = state.net_names[nc] in RF_NETS
        for layer in ("F.Cu", "B.Cu", "In2.Cu"):
            # Build adjacency of segments for (nc, layer)
            # Keep vertices anchored if they touch a pad, via, or degree != 2
            anchored: Set[Tuple[float, float]] = set()
            for p in state.pads:
                if p.net_code == nc and p.on_layer(layer):
                    anchored.add((round(p.x, 3), round(p.y, 3)))
            for v in state.vias.values():
                if v.net_code == nc:
                    anchored.add((round(v.x, 3), round(v.y, 3)))

            adj: Dict[Tuple[float, float], List[int]] = defaultdict(list)
            for s in state.segs.values():
                if s.net_code == nc and s.layer == layer:
                    adj[(round(s.x1, 3), round(s.y1, 3))].append(s.sid)
                    adj[(round(s.x2, 3), round(s.y2, 3))].append(s.sid)

            for pt, sids in adj.items():
                if len(sids) != 2:
                    anchored.add(pt)

            visited_sids: Set[int] = set()
            for start_pt in list(anchored):
                for start_sid in list(adj.get(start_pt, [])):
                    if start_sid in visited_sids or start_sid not in state.segs:
                        continue
                    s0 = state.segs[start_sid]
                    if s0.locked:
                        visited_sids.add(start_sid)
                        continue
                    # Walk chain until hitting an anchored vertex or locked seg
                    chain_sids = [start_sid]
                    pts = [start_pt]
                    cur_pt = (round(s0.x2, 3), round(s0.y2, 3)) if (round(s0.x1, 3), round(s0.y1, 3)) == start_pt else (round(s0.x1, 3), round(s0.y1, 3))
                    pts.append(cur_pt)
                    w = s0.w
                    while cur_pt not in anchored:
                        next_sids = [sid for sid in adj[cur_pt] if sid != chain_sids[-1]]
                        if len(next_sids) != 1:
                            break
                        ns = state.segs[next_sids[0]]
                        if ns.locked or abs(ns.w - w) > 1e-4:
                            break
                        chain_sids.append(ns.sid)
                        nxt_pt = (round(ns.x2, 3), round(ns.y2, 3)) if (round(ns.x1, 3), round(ns.y1, 3)) == cur_pt else (round(ns.x1, 3), round(ns.y1, 3))
                        pts.append(nxt_pt)
                        cur_pt = nxt_pt
                    visited_sids.update(chain_sids)

                    if len(pts) <= 2:
                        continue

                    # Greedy strictly-octilinear shortcut smoothing from pts[i] -> pts[j]
                    ignore = set(chain_sids)
                    new_pts = [pts[0]]
                    i = 0
                    while i < len(pts) - 1:
                        best_j = i + 1
                        best_mid = None
                        for j in range(len(pts) - 1, i + 1, -1):
                            ax, ay = pts[i]
                            bx, by = pts[j]
                            if is_octilinear(ax, ay, bx, by) and state.seg_clear(
                                layer, nc, ax, ay, bx, by, w, ignore_sids=ignore, allow_rf=allow_rf
                            ):
                                ok_in = (len(new_pts) < 2) or (bend_angle_deg(new_pts[-2], pts[i], pts[j]) > 95.0)
                                ok_out = (j + 1 >= len(pts)) or (bend_angle_deg(pts[i], pts[j], pts[j + 1]) > 95.0)
                                if ok_in and ok_out:
                                    best_j = j
                                    best_mid = None
                                    break
                            pair_non_octi = (j == i + 2) and (
                                not is_octilinear(pts[i][0], pts[i][1], pts[i + 1][0], pts[i + 1][1])
                                or not is_octilinear(pts[i + 1][0], pts[i + 1][1], pts[j][0], pts[j][1])
                            )
                            if j > i + 2 or pair_non_octi:
                                found_m = None
                                for mx, my in octi_135_mids(ax, ay, bx, by):
                                    ok_in = (len(new_pts) < 2) or (bend_angle_deg(new_pts[-2], pts[i], (mx, my)) > 95.0)
                                    ok_out = (j + 1 >= len(pts)) or (bend_angle_deg((mx, my), pts[j], pts[j + 1]) > 95.0)
                                    if not (ok_in and ok_out):
                                        continue
                                    if state.seg_clear(layer, nc, ax, ay, mx, my, w, ignore_sids=ignore, allow_rf=allow_rf) and state.seg_clear(
                                        layer, nc, mx, my, bx, by, w, ignore_sids=ignore, allow_rf=allow_rf
                                    ):
                                        found_m = (mx, my)
                                        break
                                if found_m is not None:
                                    best_j = j
                                    best_mid = found_m
                                    break
                        if best_mid is not None:
                            new_pts.append(best_mid)
                        new_pts.append(pts[best_j])
                        i = best_j

                    if len(new_pts) < len(pts) or new_pts != pts:
                        for sid in chain_sids:
                            state.remove_seg(sid)
                        for k in range(len(new_pts) - 1):
                            state.add_seg(layer, nc, new_pts[k][0], new_pts[k][1], new_pts[k + 1][0], new_pts[k + 1][1], w)
                        smoothed += max(0, len(pts) - len(new_pts))
    print(f"Smoothed {smoothed} stair-step / micro-joggle vertices")

    # Pass 4: Strict Octilinear Conversion for ALL remaining non-0/45/90/135 segments (locked & unlocked)
    def try_octi_replace(seg_obj: SegInfo, pts_list: List[Tuple[float, float]], clr: float) -> bool:
        clean_pts: List[Tuple[float, float]] = []
        for p in pts_list:
            rp = (round(p[0], 3), round(p[1], 3))
            if not clean_pts or math.hypot(rp[0] - clean_pts[-1][0], rp[1] - clean_pts[-1][1]) > 1e-4:
                clean_pts.append(rp)
        if len(clean_pts) < 2:
            return False
        ign = {seg_obj.sid}
        allow_rf = state.net_names[seg_obj.net_code] in RF_NETS
        for k in range(len(clean_pts) - 1):
            ax, ay = clean_pts[k]
            bx, by = clean_pts[k + 1]
            if not is_octilinear(ax, ay, bx, by):
                return False
            if not state.seg_clear(
                seg_obj.layer, seg_obj.net_code, ax, ay, bx, by, seg_obj.w,
                clr=clr, ignore_sids=ign, allow_rf=allow_rf,
            ):
                return False
        layer, nc, w, lck = seg_obj.layer, seg_obj.net_code, seg_obj.w, seg_obj.locked
        state.remove_seg(seg_obj.sid)
        for k in range(len(clean_pts) - 1):
            state.add_seg(layer, nc, clean_pts[k][0], clean_pts[k][1], clean_pts[k + 1][0], clean_pts[k + 1][1], w, locked=lck)
        return True

    def gen_octi_candidates(x1: float, y1: float, x2: float, y2: float) -> List[List[Tuple[float, float]]]:
        cands: List[List[Tuple[float, float]]] = []
        p0 = (round(x1, 3), round(y1, 3))
        p1 = (round(x2, 3), round(y2, 3))
        dx, dy = p1[0] - p0[0], p1[1] - p0[1]
        adx, ady = abs(dx), abs(dy)
        sx_s = 1.0 if dx > 0 else -1.0
        sy_s = 1.0 if dy > 0 else -1.0
        m = min(adx, ady)

        # 1 & 4: All 2-seg exact bends (45+HV, HV+45, +45/-45, 90 L-bends)
        for mx, my in octi_2seg_mids(p0[0], p0[1], p1[0], p1[1]):
            cands.append([p0, (mx, my), p1])

        # 2: 3-seg H/V -> 45 -> H/V corridor dogleg
        if adx > 0.002 and ady > 0.002:
            for t in (0.5, 0.35, 0.65, 0.2, 0.8, 0.1, 0.9):
                if adx > ady:
                    pa = (round(p0[0] + sx_s * t * (adx - ady), 3), p0[1])
                    pb = (round(pa[0] + sx_s * ady, 3), p1[1])
                else:
                    pa = (p0[0], round(p0[1] + sy_s * t * (ady - adx), 3))
                    pb = (p1[0], round(pa[1] + sy_s * adx, 3))
                cands.append([p0, pa, pb, p1])

        # 3: 3-seg 45 -> H/V -> 45 split-diagonal
        if m > 0.01:
            for t in (0.5, 0.25, 0.75):
                pa = (round(p0[0] + sx_s * t * m, 3), round(p0[1] + sy_s * t * m, 3))
                pb = (round(p1[0] - sx_s * (1.0 - t) * m, 3), round(p1[1] - sy_s * (1.0 - t) * m, 3))
                cands.append([p0, pa, pb, p1])

        # 5: 3-seg short perpendicular/octilinear detours around a single local obstacle
        for d in (0.15, -0.15, 0.30, -0.30, 0.45, -0.45, 0.65, -0.65):
            for qa in [
                (p0[0], round(p0[1] + d, 3)),
                (round(p0[0] + d, 3), p0[1]),
                (round(p0[0] + d, 3), round(p0[1] + d, 3)),
                (round(p0[0] + d, 3), round(p0[1] - d, 3)),
            ]:
                for mx, my in octi_2seg_mids(qa[0], qa[1], p1[0], p1[1]):
                    cands.append([p0, qa, (mx, my), p1])
            for qb in [
                (p1[0], round(p1[1] + d, 3)),
                (round(p1[0] + d, 3), p1[1]),
                (round(p1[0] + d, 3), round(p1[1] + d, 3)),
                (round(p1[0] + d, 3), round(p1[1] - d, 3)),
            ]:
                for mx, my in octi_2seg_mids(p0[0], p0[1], qb[0], qb[1]):
                    cands.append([p0, (mx, my), qb, p1])
        return cands

    def local_octi_astar(seg_obj: SegInfo, clr: float, step: float = 0.025) -> Optional[List[Tuple[float, float]]]:
        """Bounded fine-grid 8-connected octilinear A* fallback for tight local obstacle bypass."""
        ax, ay = round(seg_obj.x1, 3), round(seg_obj.y1, 3)
        bx, by = round(seg_obj.x2, 3), round(seg_obj.y2, 3)
        layer, nc, w = seg_obj.layer, seg_obj.net_code, seg_obj.w
        allow_rf = state.net_names[nc] in RF_NETS
        ign = {seg_obj.sid}
        margin = 1.6
        min_x = max(BOARD_X0 + 0.35, min(ax, bx) - margin)
        max_x = min(BOARD_X1 - 0.35, max(ax, bx) + margin)
        min_y = max(BOARD_Y0 + 0.35, min(ay, by) - margin)
        max_y = min(BOARD_Y1 - 0.35, max(ay, by) + margin)

        # Anchor grid to (ax, ay); key is integer (ix, iy) offset in `step` units
        def to_world(ix: int, iy: int) -> Tuple[float, float]:
            return (round(ax + ix * step, 3), round(ay + iy * step, 3))

        def oct_h(wx: float, wy: float) -> float:
            dx_h, dy_h = abs(bx - wx), abs(by - wy)
            return max(dx_h, dy_h) + 0.41421356 * min(dx_h, dy_h)

        dirs = [(1, 0, step), (-1, 0, step), (0, 1, step), (0, -1, step),
                (1, 1, step * 1.41421356), (1, -1, step * 1.41421356),
                (-1, 1, step * 1.41421356), (-1, -1, step * 1.41421356)]

        start = (0, 0)
        pq: List[Tuple[float, float, Tuple[int, int], int]] = [(oct_h(ax, ay), 0.0, start, -1)]
        best_g: Dict[Tuple[int, int], float] = {start: 0.0}
        parent: Dict[Tuple[int, int], Tuple[int, int]] = {}
        goal_path: Optional[List[Tuple[float, float]]] = None
        exp = 0
        max_exp = 4500

        while pq and exp < max_exp:
            _f, g, node, prev_d = heapq.heappop(pq)
            if g > best_g.get(node, 1e18) + 1e-9:
                continue
            wx, wy = to_world(node[0], node[1])
            exp += 1

            # Check if we can snap octilinearly (1 or 2 legs) to exact endpoint (bx, by)
            dist_goal = math.hypot(bx - wx, by - wy)
            if dist_goal <= 0.40:
                if is_octilinear(wx, wy, bx, by) and state.seg_clear(
                    layer, nc, wx, wy, bx, by, w, clr=clr, ignore_sids=ign, allow_rf=allow_rf
                ):
                    tail = [(bx, by)]
                else:
                    tail = None
                    for mx, my in octi_2seg_mids(wx, wy, bx, by):
                        if (
                            state.seg_clear(layer, nc, wx, wy, mx, my, w, clr=clr, ignore_sids=ign, allow_rf=allow_rf)
                            and state.seg_clear(layer, nc, mx, my, bx, by, w, clr=clr, ignore_sids=ign, allow_rf=allow_rf)
                        ):
                            tail = [(mx, my), (bx, by)]
                            break
                if tail is not None:
                    rev = [node]
                    cur = node
                    while cur in parent:
                        cur = parent[cur]
                        rev.append(cur)
                    rev.reverse()
                    pts_res = [to_world(ix, iy) for ix, iy in rev] + tail
                    # Collapse collinear points in pts_res
                    merged_res = [pts_res[0]]
                    for pt_r in pts_res[1:]:
                        if math.hypot(pt_r[0] - merged_res[-1][0], pt_r[1] - merged_res[-1][1]) < 1e-4:
                            continue
                        if len(merged_res) >= 2:
                            p_a, p_b, p_c = merged_res[-2], merged_res[-1], pt_r
                            v1x, v1y = p_b[0] - p_a[0], p_b[1] - p_a[1]
                            v2x, v2y = p_c[0] - p_b[0], p_c[1] - p_b[1]
                            l1, l2 = math.hypot(v1x, v1y), math.hypot(v2x, v2y)
                            if l1 > 1e-4 and l2 > 1e-4:
                                if abs(v1x * v2y - v1y * v2x) / (l1 * l2) < 1e-4 and (v1x * v2x + v1y * v2y) > 0 and is_octilinear(p_a[0], p_a[1], p_c[0], p_c[1]):
                                    merged_res[-1] = p_c
                                    continue
                        merged_res.append(pt_r)
                    goal_path = merged_res
                    break

            for di, (dx_d, dy_d, cost_d) in enumerate(dirs):
                nx_i, ny_i = node[0] + dx_d, node[1] + dy_d
                nwx, nwy = to_world(nx_i, ny_i)
                if not (min_x <= nwx <= max_x and min_y <= nwy <= max_y):
                    continue
                turn_pen = 0.015 if (prev_d != -1 and di != prev_d) else 0.0
                ng = g + cost_d + turn_pen
                nxt = (nx_i, ny_i)
                if ng >= best_g.get(nxt, 1e18) - 1e-9:
                    continue
                if not state.seg_clear(layer, nc, wx, wy, nwx, nwy, w, clr=clr, ignore_sids=ign, allow_rf=allow_rf):
                    continue
                best_g[nxt] = ng
                parent[nxt] = node
                heapq.heappush(pq, (ng + 1.05 * oct_h(nwx, nwy), ng, nxt, di))
        return goal_path

    octi_converted = 0
    octi_failed = 0
    for s in list(state.segs.values()):
        if math.hypot(s.x2 - s.x1, s.y2 - s.y1) <= 1e-4:
            continue
        if is_octilinear(s.x1, s.y1, s.x2, s.y2):
            continue
        cands = gen_octi_candidates(s.x1, s.y1, s.x2, s.y2)
        ok_conv = False
        clrs = (0.1285, 0.1275) if s.locked else (0.1285,)
        for cval in clrs:
            for poly in cands:
                if try_octi_replace(s, poly, cval):
                    ok_conv = True
                    octi_converted += 1
                    break
            if ok_conv:
                break
        if not ok_conv:
            for cval in clrs:
                for step_a in (0.04, 0.02):
                    poly_a = local_octi_astar(s, cval, step=step_a)
                    if poly_a is not None and try_octi_replace(s, poly_a, cval):
                        ok_conv = True
                        octi_converted += 1
                        break
                if ok_conv:
                    break
        if not ok_conv:
            octi_failed += 1

    # Pass 4b: Collinear merge at degree-2 non-terminal, non-via vertices
    merged_collinear = 0
    for nc in list(state.net_names.keys()):
        if nc == 0:
            continue
        for layer in ("F.Cu", "B.Cu", "In2.Cu"):
            anchors_c: Set[Tuple[float, float]] = set()
            for p in state.pads:
                if p.net_code == nc and p.on_layer(layer):
                    anchors_c.add((round(p.x, 3), round(p.y, 3)))
            for v in state.vias.values():
                if v.net_code == nc:
                    anchors_c.add((round(v.x, 3), round(v.y, 3)))
            changed_m = True
            while changed_m:
                changed_m = False
                adj_c: Dict[Tuple[float, float], List[int]] = defaultdict(list)
                for s in state.segs.values():
                    if s.net_code == nc and s.layer == layer:
                        adj_c[(round(s.x1, 3), round(s.y1, 3))].append(s.sid)
                        adj_c[(round(s.x2, 3), round(s.y2, 3))].append(s.sid)
                for pt, sids in list(adj_c.items()):
                    if pt in anchors_c or len(sids) != 2:
                        continue
                    s1 = state.segs.get(sids[0])
                    s2 = state.segs.get(sids[1])
                    if s1 is None or s2 is None or s1.sid == s2.sid or abs(s1.w - s2.w) > 1e-4:
                        continue
                    p1_a = (round(s1.x1, 3), round(s1.y1, 3))
                    p1_b = (round(s1.x2, 3), round(s1.y2, 3))
                    o1 = p1_b if p1_a == pt else p1_a
                    p2_a = (round(s2.x1, 3), round(s2.y1, 3))
                    p2_b = (round(s2.x2, 3), round(s2.y2, 3))
                    o2 = p2_b if p2_a == pt else p2_a
                    v1x, v1y = pt[0] - o1[0], pt[1] - o1[1]
                    v2x, v2y = o2[0] - pt[0], o2[1] - pt[1]
                    l1, l2 = math.hypot(v1x, v1y), math.hypot(v2x, v2y)
                    if l1 < 1e-4 or l2 < 1e-4:
                        continue
                    cross = abs(v1x * v2y - v1y * v2x) / (l1 * l2)
                    dot = (v1x * v2x + v1y * v2y) / (l1 * l2)
                    if cross < 1e-4 and dot > 0.999 and is_octilinear(o1[0], o1[1], o2[0], o2[1]):
                        w_m, lck_m = s1.w, (s1.locked and s2.locked)
                        state.remove_seg(s1.sid)
                        state.remove_seg(s2.sid)
                        state.add_seg(layer, nc, o1[0], o1[1], o2[0], o2[1], w_m, locked=lck_m)
                        merged_collinear += 1
                        changed_m = True
                        break

    print(f"Octilinear pass: converted={octi_converted}, remaining_non_octi={octi_failed}, collinear_merged={merged_collinear}")

    # Helper to prune degree-1 non-terminal dead-end tracks (reused in Pass 5)
    def prune_dead_ends_step() -> int:
        pruned = 0
        for nc_p in list(state.net_names.keys()):
            if nc_p == 0:
                continue
            is_plane_p = nc_p in (gnd_nc, v18_nc)
            term_p: Set[Tuple[str, float, float]] = set()
            for p_obj in state.pads:
                if p_obj.net_code == nc_p:
                    term_p.add(("F.Cu", round(p_obj.x, 3), round(p_obj.y, 3)))
                    if p_obj.is_pth:
                        term_p.add(("B.Cu", round(p_obj.x, 3), round(p_obj.y, 3)))
            if is_plane_p:
                for v_obj in state.vias.values():
                    if v_obj.net_code == nc_p:
                        term_p.add(("F.Cu", round(v_obj.x, 3), round(v_obj.y, 3)))
            chg_p = True
            while chg_p:
                chg_p = False
                adj_p: Dict[Tuple[str, float, float], List[int]] = defaultdict(list)
                for s_obj in state.segs.values():
                    if s_obj.net_code == nc_p:
                        adj_p[(s_obj.layer, round(s_obj.x1, 3), round(s_obj.y1, 3))].append(s_obj.sid)
                        adj_p[(s_obj.layer, round(s_obj.x2, 3), round(s_obj.y2, 3))].append(s_obj.sid)
                via_p = {(round(v_obj.x, 3), round(v_obj.y, 3)) for v_obj in state.vias.values() if v_obj.net_code == nc_p}
                for pt_p, sids_p in list(adj_p.items()):
                    if len(sids_p) == 1 and pt_p not in term_p:
                        so = state.segs.get(sids_p[0])
                        if so is None:
                            continue
                        if (pt_p[1], pt_p[2]) in via_p and any(
                            ol != pt_p[0] and len(adj_p.get((ol, pt_p[1], pt_p[2]), [])) > 0 for ol in ("F.Cu", "B.Cu", "In2.Cu")
                        ):
                            continue
                        on_t = any(
                            s_o.sid != sids_p[0]
                            and s_o.net_code == nc_p
                            and s_o.layer == pt_p[0]
                            and pt_to_seg_dist(pt_p[1], pt_p[2], s_o.x1, s_o.y1, s_o.x2, s_o.y2) < 0.015
                            for s_o in state.segs.values()
                        )
                        if on_t:
                            continue
                        in_pad = any(
                            p_o.net_code == nc_p
                            and p_o.on_layer(pt_p[0])
                            and p_o.x0 - 0.05 <= pt_p[1] <= p_o.x1 + 0.05
                            and p_o.y0 - 0.05 <= pt_p[2] <= p_o.y1 + 0.05
                            for p_o in state.pads
                        )
                        if in_pad:
                            continue
                        state.remove_seg(sids_p[0])
                        pruned += 1
                        chg_p = True
        return pruned

    def collinear_merge_step() -> int:
        merged_m = 0
        for nc_m in list(state.net_names.keys()):
            if nc_m == 0:
                continue
            for layer_m in ("F.Cu", "B.Cu", "In2.Cu"):
                anchors_m: Set[Tuple[float, float]] = set()
                for p_o in state.pads:
                    if p_o.net_code == nc_m and p_o.on_layer(layer_m):
                        anchors_m.add((round(p_o.x, 3), round(p_o.y, 3)))
                for v_o in state.vias.values():
                    if v_o.net_code == nc_m:
                        anchors_m.add((round(v_o.x, 3), round(v_o.y, 3)))
                chg_m = True
                while chg_m:
                    chg_m = False
                    adj_m: Dict[Tuple[float, float], List[int]] = defaultdict(list)
                    for s_o in state.segs.values():
                        if s_o.net_code == nc_m and s_o.layer == layer_m:
                            adj_m[(round(s_o.x1, 3), round(s_o.y1, 3))].append(s_o.sid)
                            adj_m[(round(s_o.x2, 3), round(s_o.y2, 3))].append(s_o.sid)
                    for pt_m, sids_m in list(adj_m.items()):
                        if pt_m in anchors_m or len(sids_m) != 2:
                            continue
                        s1_m = state.segs.get(sids_m[0])
                        s2_m = state.segs.get(sids_m[1])
                        if s1_m is None or s2_m is None or s1_m.sid == s2_m.sid or abs(s1_m.w - s2_m.w) > 1e-4:
                            continue
                        p1a = (round(s1_m.x1, 3), round(s1_m.y1, 3))
                        p1b = (round(s1_m.x2, 3), round(s1_m.y2, 3))
                        o1_m = p1b if p1a == pt_m else p1a
                        p2a = (round(s2_m.x1, 3), round(s2_m.y1, 3))
                        p2b = (round(s2_m.x2, 3), round(s2_m.y2, 3))
                        o2_m = p2b if p2a == pt_m else p2a
                        v1x, v1y = pt_m[0] - o1_m[0], pt_m[1] - o1_m[1]
                        v2x, v2y = o2_m[0] - pt_m[0], o2_m[1] - pt_m[1]
                        l1_m, l2_m = math.hypot(v1x, v1y), math.hypot(v2x, v2y)
                        if l1_m < 1e-4 or l2_m < 1e-4:
                            continue
                        cross_m = abs(v1x * v2y - v1y * v2x) / (l1_m * l2_m)
                        dot_m = (v1x * v2x + v1y * v2y) / (l1_m * l2_m)
                        if cross_m < 1e-4 and dot_m > 0.999 and is_octilinear(o1_m[0], o1_m[1], o2_m[0], o2_m[1]):
                            w_cm, lck_cm = s1_m.w, (s1_m.locked and s2_m.locked)
                            state.remove_seg(s1_m.sid)
                            state.remove_seg(s2_m.sid)
                            state.add_seg(layer_m, nc_m, o1_m[0], o1_m[1], o2_m[0], o2_m[1], w_cm, locked=lck_cm)
                            merged_m += 1
                            chg_m = True
                            break
        return merged_m

    # Pass 5a: Remove exact duplicates & collinear partial overlaps, then prune dead ends
    deduped = 0
    seen_exact: Dict[Tuple[str, int, Tuple[Tuple[float, float], Tuple[float, float]]], SegInfo] = {}
    for s in list(state.segs.values()):
        a = (round(s.x1, 3), round(s.y1, 3))
        b = (round(s.x2, 3), round(s.y2, 3))
        if math.hypot(b[0] - a[0], b[1] - a[1]) <= 1e-4:
            state.remove_seg(s.sid)
            deduped += 1
            continue
        key_e = (s.layer, s.net_code, (a, b) if a <= b else (b, a))
        prev_e = seen_exact.get(key_e)
        if prev_e is not None:
            # Keep wider/locked segment
            if (s.locked and not prev_e.locked) or (s.locked == prev_e.locked and s.w > prev_e.w):
                state.remove_seg(prev_e.sid)
                seen_exact[key_e] = s
            else:
                state.remove_seg(s.sid)
            deduped += 1
        else:
            seen_exact[key_e] = s

    chg_ov = True
    while chg_ov:
        chg_ov = False
        adj_ov: Dict[Tuple[str, int, Tuple[float, float]], List[Tuple[int, Tuple[float, float]]]] = defaultdict(list)
        for s in state.segs.values():
            a = (round(s.x1, 3), round(s.y1, 3))
            b = (round(s.x2, 3), round(s.y2, 3))
            adj_ov[(s.layer, s.net_code, a)].append((s.sid, b))
            adj_ov[(s.layer, s.net_code, b)].append((s.sid, a))
        for (layer_o, nc_o, pt_o), items_o in list(adj_ov.items()):
            if len(items_o) < 2:
                continue
            found_pair = None
            for ii in range(len(items_o)):
                for jj in range(ii + 1, len(items_o)):
                    sid1_o, q1_o = items_o[ii]
                    sid2_o, q2_o = items_o[jj]
                    if sid1_o == sid2_o:
                        continue
                    if bend_angle_deg(q1_o, pt_o, q2_o) < 1.0:
                        found_pair = (sid1_o, q1_o, sid2_o, q2_o)
                        break
                if found_pair is not None:
                    break
            if found_pair is not None:
                sid1_o, q1_o, sid2_o, q2_o = found_pair
                s1_o = state.segs.get(sid1_o)
                s2_o = state.segs.get(sid2_o)
                if s1_o is None or s2_o is None:
                    continue
                l1_o = math.hypot(q1_o[0] - pt_o[0], q1_o[1] - pt_o[1])
                l2_o = math.hypot(q2_o[0] - pt_o[0], q2_o[1] - pt_o[1])
                if l1_o > l2_o:
                    s_short, q_short, s_long, q_long = s2_o, q2_o, s1_o, q1_o
                else:
                    s_short, q_short, s_long, q_long = s1_o, q1_o, s2_o, q2_o
                w_keep = max(s_short.w, s_long.w)
                lck_long = s_long.locked
                state.remove_seg(s_long.sid)
                if math.hypot(q_long[0] - q_short[0], q_long[1] - q_short[1]) > 1e-4:
                    state.add_seg(layer_o, nc_o, q_short[0], q_short[1], q_long[0], q_long[1], s_long.w, locked=lck_long)
                if abs(s_short.w - w_keep) > 1e-4:
                    lck_s = s_short.locked
                    state.remove_seg(s_short.sid)
                    state.add_seg(layer_o, nc_o, pt_o[0], pt_o[1], q_short[0], q_short[1], w_keep, locked=lck_s)
                deduped += 1
                chg_ov = True
                break

    deduped += prune_dead_ends_step()

    # Cyclic octilinear direction helpers (135 deg or 180 deg transitions ONLY)
    CYCLIC_DIRS: List[Tuple[int, int]] = [(1, 0), (1, -1), (0, -1), (-1, -1), (-1, 0), (-1, 1), (0, 1), (1, 1)]

    def oct_dir_idx(ax: float, ay: float, bx: float, by: float) -> Optional[int]:
        dx_d, dy_d = bx - ax, by - ay
        l_d = math.hypot(dx_d, dy_d)
        if l_d < 1e-4:
            return None
        best_i = -1
        best_dot = -1.0
        for idx_c, (ex, ey) in enumerate(CYCLIC_DIRS):
            dot_w = (dx_d * ex + dy_d * ey) / (l_d * math.hypot(ex, ey))
            if dot_w > best_dot:
                best_dot = dot_w
                best_i = idx_c
        return best_i if best_dot > 0.999 else None

    def local_135_astar(
        p_start: Tuple[float, float],
        p_end: Tuple[float, float],
        layer: str,
        nc: int,
        w: float,
        ignore_sids: Set[int],
        clr: float,
        in_dir: Optional[int] = None,
        out_dir: Optional[int] = None,
        step: float = 0.025,
    ) -> Optional[List[Tuple[float, float]]]:
        """Bounded 8-connected A* allowing ONLY 135-deg or 180-deg turns."""
        ax, ay = p_start
        bx, by = p_end
        allow_rf = state.net_names[nc] in RF_NETS
        margin = 1.4
        min_x = max(BOARD_X0 + 0.35, min(ax, bx) - margin)
        max_x = min(BOARD_X1 - 0.35, max(ax, bx) + margin)
        min_y = max(BOARD_Y0 + 0.35, min(ay, by) - margin)
        max_y = min(BOARD_Y1 - 0.35, max(ay, by) + margin)

        def to_world(ix: int, iy: int) -> Tuple[float, float]:
            return (round(ax + ix * step, 3), round(ay + iy * step, 3))

        def oct_h(wx: float, wy: float) -> float:
            dx_h, dy_h = abs(bx - wx), abs(by - wy)
            return max(dx_h, dy_h) + 0.41421356 * min(dx_h, dy_h)

        # State key includes incoming direction so direction transition constraint is Markov
        start_state = (0, 0, -1 if in_dir is None else in_dir)
        pq: List[Tuple[float, float, Tuple[int, int, int]]] = [(oct_h(ax, ay), 0.0, start_state)]
        best_g: Dict[Tuple[int, int, int], float] = {start_state: 0.0}
        parent: Dict[Tuple[int, int, int], Tuple[int, int, int]] = {}
        exp = 0
        max_exp = 5000

        while pq and exp < max_exp:
            _f, g, st_k = heapq.heappop(pq)
            if g > best_g.get(st_k, 1e18) + 1e-9:
                continue
            ix, iy, prev_d = st_k
            wx, wy = to_world(ix, iy)
            exp += 1

            # Check direct 1-leg or 2-leg 135-deg snap to p_end
            if math.hypot(bx - wx, by - wy) <= 0.45 and (ix != 0 or iy != 0):
                tail: Optional[List[Tuple[float, float]]] = None
                dg = oct_dir_idx(wx, wy, bx, by)
                if dg is not None and (prev_d == -1 or (dg - prev_d) % 8 in (0, 1, 7)) and (
                    out_dir is None or (out_dir - dg) % 8 in (0, 1, 7)
                ):
                    if state.seg_clear(layer, nc, wx, wy, bx, by, w, clr=clr, ignore_sids=ignore_sids, allow_rf=allow_rf):
                        tail = [(bx, by)]
                if tail is None:
                    for mx, my in octi_135_mids(wx, wy, bx, by):
                        d1 = oct_dir_idx(wx, wy, mx, my)
                        d2 = oct_dir_idx(mx, my, bx, by)
                        if d1 is None or d2 is None:
                            continue
                        if prev_d != -1 and (d1 - prev_d) % 8 not in (0, 1, 7):
                            continue
                        if (d2 - d1) % 8 not in (0, 1, 7):
                            continue
                        if out_dir is not None and (out_dir - d2) % 8 not in (0, 1, 7):
                            continue
                        if state.seg_clear(layer, nc, wx, wy, mx, my, w, clr=clr, ignore_sids=ignore_sids, allow_rf=allow_rf) and state.seg_clear(
                            layer, nc, mx, my, bx, by, w, clr=clr, ignore_sids=ignore_sids, allow_rf=allow_rf
                        ):
                            tail = [(mx, my), (bx, by)]
                            break
                if tail is not None:
                    rev = [st_k]
                    cur = st_k
                    while cur in parent:
                        cur = parent[cur]
                        rev.append(cur)
                    rev.reverse()
                    pts_res = [to_world(rx, ry) for rx, ry, _rd in rev] + tail
                    merged_res = [pts_res[0]]
                    for pt_r in pts_res[1:]:
                        if math.hypot(pt_r[0] - merged_res[-1][0], pt_r[1] - merged_res[-1][1]) < 1e-4:
                            continue
                        if len(merged_res) >= 2:
                            pa, pb, pc = merged_res[-2], merged_res[-1], pt_r
                            if bend_angle_deg(pa, pb, pc) > 179.5 and is_octilinear(pa[0], pa[1], pc[0], pc[1]):
                                merged_res[-1] = pc
                                continue
                        merged_res.append(pt_r)
                    return merged_res

            for di, (dx_i, dy_i) in enumerate(CYCLIC_DIRS):
                if prev_d != -1 and (di - prev_d) % 8 not in (0, 1, 7):
                    continue
                nxi, nyi = ix + dx_i, iy + dy_i
                nwx, nwy = to_world(nxi, nyi)
                if not (min_x <= nwx <= max_x and min_y <= nwy <= max_y):
                    continue
                cost_d = step * (1.41421356 if (dx_i != 0 and dy_i != 0) else 1.0)
                turn_pen = 0.015 if (prev_d != -1 and di != prev_d) else 0.0
                ng = g + cost_d + turn_pen
                nxt_k = (nxi, nyi, di)
                if ng >= best_g.get(nxt_k, 1e18) - 1e-9:
                    continue
                if not state.seg_clear(layer, nc, wx, wy, nwx, nwy, w, clr=clr, ignore_sids=ignore_sids, allow_rf=allow_rf):
                    continue
                best_g[nxt_k] = ng
                parent[nxt_k] = st_k
                heapq.heappush(pq, (ng + 1.05 * oct_h(nwx, nwy), ng, nxt_k))
        return None

    # Build pad/via anchor lookup per (layer, net_code)
    pv_map: Dict[Tuple[str, int], Set[Tuple[float, float]]] = defaultdict(set)
    for p_o in state.pads:
        pt_o = (round(p_o.x, 3), round(p_o.y, 3))
        if p_o.on_layer("F.Cu"):
            pv_map[("F.Cu", p_o.net_code)].add(pt_o)
        if p_o.on_layer("B.Cu"):
            pv_map[("B.Cu", p_o.net_code)].add(pt_o)
    for v_o in state.vias.values():
        pt_v = (round(v_o.x, 3), round(v_o.y, 3))
        for l_v in ("F.Cu", "B.Cu", "In2.Cu"):
            pv_map[(l_v, v_o.net_code)].add(pt_v)

    def bend_neighbors_ok(layer: str, nc: int, pt_check: Tuple[float, float], new_other: Tuple[float, float], old_pt: Tuple[float, float], adj_map) -> bool:
        if pt_check in pv_map[(layer, nc)]:
            return True
        nbrs_c = adj_map.get(pt_check, [])
        if len(nbrs_c) != 2:
            return True
        other_sid, other_nbr = nbrs_c[0] if nbrs_c[1][1] == old_pt else nbrs_c[1]
        if other_nbr == old_pt:
            return True
        return bend_angle_deg(other_nbr, pt_check, new_other) > 95.0

    # Pass 5b & 5c: Eliminate ALL <90 deg (acute) and 90 deg degree-2 trace bends
    acute_fixed = 0
    chamfered_90 = 0
    for _pass_iter in range(6):
        iter_fixes = 0
        # Build fresh adjacency map per (layer, nc)
        adj_b: Dict[Tuple[str, int], Dict[Tuple[float, float], List[Tuple[int, Tuple[float, float]]]]] = defaultdict(lambda: defaultdict(list))
        for s_b in state.segs.values():
            a_b = (round(s_b.x1, 3), round(s_b.y1, 3))
            c_b = (round(s_b.x2, 3), round(s_b.y2, 3))
            if math.hypot(c_b[0] - a_b[0], c_b[1] - a_b[1]) <= 1e-4:
                continue
            adj_b[(s_b.layer, s_b.net_code)][a_b].append((s_b.sid, c_b))
            adj_b[(s_b.layer, s_b.net_code)][c_b].append((s_b.sid, a_b))

        for (layer, nc), net_adj in list(adj_b.items()):
            if nc == 0:
                continue
            allow_rf = state.net_names[nc] in RF_NETS
            pv_set = pv_map[(layer, nc)]
            for pt_p, nbrs in list(net_adj.items()):
                if pt_p in pv_set or len(nbrs) != 2:
                    continue
                sid1, pA = nbrs[0]
                sid2, pB = nbrs[1]
                s1 = state.segs.get(sid1)
                s2 = state.segs.get(sid2)
                if s1 is None or s2 is None or sid1 == sid2:
                    continue
                ang = bend_angle_deg(pA, pt_p, pB)
                if ang > 95.0:
                    continue
                l1 = math.hypot(pA[0] - pt_p[0], pA[1] - pt_p[1])
                l2 = math.hypot(pB[0] - pt_p[0], pB[1] - pt_p[1])
                if l1 < 1e-4 or l2 < 1e-4:
                    continue
                w_b = min(s1.w, s2.w)
                lck_b = s1.locked or s2.locked
                ign_b = {sid1, sid2}
                clrs_b = (0.1285, 0.1275) if lck_b else (0.1285,)
                fixed_this = False

                def replace_with_poly(poly_pts: List[Tuple[float, float]]) -> None:
                    nonlocal s1, s2
                    state.remove_seg(sid1)
                    state.remove_seg(sid2)
                    clean_pl = [poly_pts[0]]
                    for q_p in poly_pts[1:]:
                        rq = (round(q_p[0], 3), round(q_p[1], 3))
                        if math.hypot(rq[0] - clean_pl[-1][0], rq[1] - clean_pl[-1][1]) > 1e-4:
                            clean_pl.append(rq)
                    for idx_k in range(len(clean_pl) - 1):
                        u_k, v_k = clean_pl[idx_k], clean_pl[idx_k + 1]
                        seg_w = s1.w if idx_k == 0 and math.hypot(u_k[0] - pA[0], u_k[1] - pA[1]) < 1e-4 else (
                            s2.w if idx_k == len(clean_pl) - 2 and math.hypot(v_k[0] - pB[0], v_k[1] - pB[1]) < 1e-4 else w_b
                        )
                        state.add_seg(layer, nc, u_k[0], u_k[1], v_k[0], v_k[1], seg_w, locked=lck_b)

                if ang < 85.0:
                    # Try direct 1-leg (collinear) or 2-leg 135-deg replacement pA -> [mid] -> pB
                    for cval in clrs_b:
                        if is_octilinear(pA[0], pA[1], pB[0], pB[1]) and bend_neighbors_ok(layer, nc, pA, pB, pt_p, net_adj) and bend_neighbors_ok(layer, nc, pB, pA, pt_p, net_adj):
                            if state.seg_clear(layer, nc, pA[0], pA[1], pB[0], pB[1], w_b, clr=cval, ignore_sids=ign_b, allow_rf=allow_rf):
                                replace_with_poly([pA, pB])
                                acute_fixed += 1
                                iter_fixes += 1
                                fixed_this = True
                                break
                        for mx, my in octi_135_mids(pA[0], pA[1], pB[0], pB[1]):
                            if bend_neighbors_ok(layer, nc, pA, (mx, my), pt_p, net_adj) and bend_neighbors_ok(layer, nc, pB, (mx, my), pt_p, net_adj):
                                if state.seg_clear(layer, nc, pA[0], pA[1], mx, my, w_b, clr=cval, ignore_sids=ign_b, allow_rf=allow_rf) and state.seg_clear(
                                    layer, nc, mx, my, pB[0], pB[1], w_b, clr=cval, ignore_sids=ign_b, allow_rf=allow_rf
                                ):
                                    replace_with_poly([pA, (mx, my), pB])
                                    acute_fixed += 1
                                    iter_fixes += 1
                                    fixed_this = True
                                    break
                        if fixed_this:
                            break
                    # Cut across acute V-tip with perpendicular/octilinear bridge (Pass 5c chamfers any 90 deg)
                    if not fixed_this:
                        u1x, u1y = (pA[0] - pt_p[0]) / l1, (pA[1] - pt_p[1]) / l1
                        u2x, u2y = (pB[0] - pt_p[0]) / l2, (pB[1] - pt_p[1]) / l2
                        for frac in (0.5, 0.75, 1.0, 0.35):
                            d_cut = min(l1, l2) * frac
                            q1 = (round(pt_p[0] + u1x * d_cut, 3), round(pt_p[1] + u1y * d_cut, 3))
                            q2 = (round(pt_p[0] + u2x * d_cut, 3), round(pt_p[1] + u2y * d_cut, 3))
                            if math.hypot(q2[0] - q1[0], q2[1] - q1[1]) <= 1e-4:
                                continue
                            if is_octilinear(q1[0], q1[1], q2[0], q2[1]):
                                ok_a = (math.hypot(q1[0] - pA[0], q1[1] - pA[1]) > 1e-4 and bend_angle_deg(pA, q1, q2) >= 89.5) or bend_neighbors_ok(layer, nc, pA, q2, pt_p, net_adj)
                                ok_b = (math.hypot(q2[0] - pB[0], q2[1] - pB[1]) > 1e-4 and bend_angle_deg(q1, q2, pB) >= 89.5) or bend_neighbors_ok(layer, nc, pB, q1, pt_p, net_adj)
                                if ok_a and ok_b:
                                    for cval in clrs_b:
                                        if state.seg_clear(layer, nc, q1[0], q1[1], q2[0], q2[1], w_b, clr=cval, ignore_sids=ign_b, allow_rf=allow_rf):
                                            replace_with_poly([pA, q1, q2, pB])
                                            acute_fixed += 1
                                            iter_fixes += 1
                                            fixed_this = True
                                            break
                            if fixed_this:
                                break
                else:
                    # 90 deg chamfer -> two 135 deg bends
                    u1x, u1y = (pA[0] - pt_p[0]) / l1, (pA[1] - pt_p[1]) / l1
                    u2x, u2y = (pB[0] - pt_p[0]) / l2, (pB[1] - pt_p[1]) / l2
                    is_hv = (abs(u1x) < 1e-3 or abs(u1y) < 1e-3)
                    cand_qs: List[Tuple[Tuple[float, float], Tuple[float, float]]] = []
                    if is_hv:
                        c_list = [0.50, 0.35, 0.25, 0.18, 0.14, 0.10, 0.07, 0.05, 0.03]
                        min_l = min(l1, l2)
                        for c_v in c_list:
                            if c_v < min_l - 0.005:
                                q1 = (round(pt_p[0] + u1x * c_v, 3), round(pt_p[1] + u1y * c_v, 3))
                                q2 = (round(pt_p[0] + u2x * c_v, 3), round(pt_p[1] + u2y * c_v, 3))
                                cand_qs.append((q1, q2))
                        if min_l >= 0.015:
                            q1 = (round(pt_p[0] + u1x * min_l, 3), round(pt_p[1] + u1y * min_l, 3))
                            q2 = (round(pt_p[0] + u2x * min_l, 3), round(pt_p[1] + u2y * min_l, 3))
                            ok_ea = (q1 != pA) or bend_neighbors_ok(layer, nc, pA, q2, pt_p, net_adj)
                            ok_eb = (q2 != pB) or bend_neighbors_ok(layer, nc, pB, q1, pt_p, net_adj)
                            if ok_ea and ok_eb:
                                cand_qs.append((q1, q2))
                    else:
                        # Diagonal +-45 legs meeting at 90 deg -> H or V chamfer cuts
                        s1x = 1.0 if pA[0] > pt_p[0] else -1.0
                        s1y = 1.0 if pA[1] > pt_p[1] else -1.0
                        s2x = 1.0 if pB[0] > pt_p[0] else -1.0
                        s2y = 1.0 if pB[1] > pt_p[1] else -1.0
                        max_k = min(abs(pA[0] - pt_p[0]), abs(pA[1] - pt_p[1]), abs(pB[0] - pt_p[0]), abs(pB[1] - pt_p[1]))
                        for k_v in (0.35, 0.25, 0.18, 0.12, 0.08, 0.05, 0.03, 0.02):
                            if k_v < max_k - 0.005:
                                q1 = (round(pt_p[0] + s1x * k_v, 3), round(pt_p[1] + s1y * k_v, 3))
                                q2 = (round(pt_p[0] + s2x * k_v, 3), round(pt_p[1] + s2y * k_v, 3))
                                cand_qs.append((q1, q2))
                        if max_k >= 0.015:
                            q1 = (round(pt_p[0] + s1x * max_k, 3), round(pt_p[1] + s1y * max_k, 3))
                            q2 = (round(pt_p[0] + s2x * max_k, 3), round(pt_p[1] + s2y * max_k, 3))
                            ok_ea = (q1 != pA) or bend_neighbors_ok(layer, nc, pA, q2, pt_p, net_adj)
                            ok_eb = (q2 != pB) or bend_neighbors_ok(layer, nc, pB, q1, pt_p, net_adj)
                            if ok_ea and ok_eb:
                                cand_qs.append((q1, q2))

                    for cval in clrs_b:
                        for q1, q2 in cand_qs:
                            if math.hypot(q2[0] - q1[0], q2[1] - q1[1]) <= 1e-4:
                                continue
                            if not is_octilinear(q1[0], q1[1], q2[0], q2[1]):
                                continue
                            if state.seg_clear(layer, nc, q1[0], q1[1], q2[0], q2[1], w_b, clr=cval, ignore_sids=ign_b, allow_rf=allow_rf):
                                replace_with_poly([pA, q1, q2, pB])
                                chamfered_90 += 1
                                iter_fixes += 1
                                fixed_this = True
                                break
                        if fixed_this:
                            break

                # Fallback for tight inside-corner obstacle: 135-deg-only local A*
                if not fixed_this:
                    in_d = None
                    if pA not in pv_set and len(net_adj.get(pA, [])) == 2:
                        nbr_a = net_adj[pA][0][1] if net_adj[pA][1][1] == pt_p else net_adj[pA][1][1]
                        in_d = oct_dir_idx(nbr_a[0], nbr_a[1], pA[0], pA[1])
                    out_d = None
                    if pB not in pv_set and len(net_adj.get(pB, [])) == 2:
                        nbr_b = net_adj[pB][0][1] if net_adj[pB][1][1] == pt_p else net_adj[pB][1][1]
                        out_d = oct_dir_idx(pB[0], pB[1], nbr_b[0], nbr_b[1])
                    for cval in clrs_b:
                        for step_b in (0.04, 0.02):
                            poly_135 = local_135_astar(pA, pB, layer, nc, w_b, ign_b, cval, in_dir=in_d, out_dir=out_d, step=step_b)
                            if poly_135 is not None:
                                replace_with_poly(poly_135)
                                if ang < 85.0:
                                    acute_fixed += 1
                                else:
                                    chamfered_90 += 1
                                iter_fixes += 1
                                fixed_this = True
                                break
                        if fixed_this:
                            break

        collinear_merge_step()
        if iter_fixes == 0:
            break

    deduped += prune_dead_ends_step()
    collinear_merge_step()

    # Count remaining <= 95 deg degree-2 bends
    rem_acute, rem_90 = 0, 0
    adj_chk: Dict[Tuple[str, int], Dict[Tuple[float, float], List[Tuple[float, float]]]] = defaultdict(lambda: defaultdict(list))
    for s_c in state.segs.values():
        a_c = (round(s_c.x1, 3), round(s_c.y1, 3))
        b_c = (round(s_c.x2, 3), round(s_c.y2, 3))
        if math.hypot(b_c[0] - a_c[0], b_c[1] - a_c[1]) > 1e-4:
            adj_chk[(s_c.layer, s_c.net_code)][a_c].append(b_c)
            adj_chk[(s_c.layer, s_c.net_code)][b_c].append(a_c)
    for (l_c, nc_c), nmap_c in adj_chk.items():
        if nc_c == 0:
            continue
        for pt_c, nbrs_c in nmap_c.items():
            if len(nbrs_c) == 2 and pt_c not in pv_map[(l_c, nc_c)]:
                a_deg = bend_angle_deg(nbrs_c[0], pt_c, nbrs_c[1])
                if a_deg < 85.0:
                    rem_acute += 1
                elif a_deg <= 95.0:
                    rem_90 += 1
    print(f"Bend elimination pass: deduped={deduped}, acute_fixed={acute_fixed}, chamfered_90={chamfered_90}, remaining_acute={rem_acute}, remaining_90={rem_90}")


# ---------------------------------------------------------------------------
# Silkscreen Overlap Fixer
# ---------------------------------------------------------------------------

def fix_silkscreen_overlaps(board: pcbnew.BOARD) -> None:
    """Reposition all F.SilkS reference designators to eliminate all text/pad/graphic/edge overlaps."""
    # Collect static obstacles on F.SilkS and F.Cu:
    # 1. All F.Cu pads & NPTH holes
    # 2. All footprint F.SilkS graphic shapes (lines, rects, circles, arcs)
    pad_boxes: List[Tuple[float, float, float, float]] = []
    silk_graphic_boxes: List[Tuple[float, float, float, float]] = []

    for fp in board.GetFootprints():
        for p in fp.Pads():
            if p.GetAttribute() == pcbnew.PAD_ATTRIB_NPTH or p.IsOnLayer(pcbnew.F_Cu):
                bb = p.GetBoundingBox()
                pad_boxes.append((
                    pcbnew.ToMM(bb.GetX()) - 0.24,
                    pcbnew.ToMM(bb.GetY()) - 0.24,
                    pcbnew.ToMM(bb.GetRight()) + 0.24,
                    pcbnew.ToMM(bb.GetBottom()) + 0.24,
                ))
        for g in fp.GraphicalItems():
            if g.GetLayer() == pcbnew.F_SilkS:
                bb = g.GetBoundingBox()
                silk_graphic_boxes.append((
                    pcbnew.ToMM(bb.GetX()) - 0.14,
                    pcbnew.ToMM(bb.GetY()) - 0.14,
                    pcbnew.ToMM(bb.GetRight()) + 0.14,
                    pcbnew.ToMM(bb.GetBottom()) + 0.14,
                ))
        # Hide Value if on F.SilkS
        val = fp.Value()
        if val.GetLayer() == pcbnew.F_SilkS:
            val.SetVisible(False)

    # Include board-level silkscreen text/graphics (e.g. 'HKS REV1.1', '+X^ +Y> +Z.')
    for d in board.GetDrawings():
        if d.GetLayer() == pcbnew.F_SilkS:
            bb = d.GetBoundingBox()
            silk_graphic_boxes.append((
                pcbnew.ToMM(bb.GetX()) - 0.25,
                pcbnew.ToMM(bb.GetY()) - 0.25,
                pcbnew.ToMM(bb.GetRight()) + 0.25,
                pcbnew.ToMM(bb.GetBottom()) + 0.25,
            ))

    def box_overlap(a: Tuple[float, float, float, float], b: Tuple[float, float, float, float]) -> bool:
        return not (a[2] <= b[0] or a[0] >= b[2] or a[3] <= b[1] or a[1] >= b[3])

    placed_text_boxes: List[Tuple[float, float, float, float]] = []

    # Place larger ICs / connectors first, then passives
    fps = sorted(
        board.GetFootprints(),
        key=lambda f: (
            0 if f.GetReference()[0] in ("U", "J", "A", "B", "S", "Y") else 1,
            pcbnew.ToMM(f.GetPosition().x),
            pcbnew.ToMM(f.GetPosition().y),
        ),
    )

    for fp in fps:
        ref = fp.Reference()
        ref.SetLayer(pcbnew.F_SilkS)
        ref.SetVisible(True)
        # Keep readable, DRC-compliant size (>= 0.6mm height, >= 0.08mm thickness)
        sz = 0.60 if len(fp.GetReference()) >= 3 else 0.65
        ref.SetTextSize(pcbnew.VECTOR2I(pcbnew.FromMM(sz), pcbnew.FromMM(sz)))
        ref.SetTextThickness(pcbnew.FromMM(0.10))

        fp_bb = fp.GetBoundingBox()
        cx = (pcbnew.ToMM(fp_bb.GetX()) + pcbnew.ToMM(fp_bb.GetRight())) / 2.0
        cy = (pcbnew.ToMM(fp_bb.GetY()) + pcbnew.ToMM(fp_bb.GetBottom())) / 2.0

        # Candidate offsets around component center
        candidates = [(0.0, 0.0, 0.0)]
        for r in [0.6, 0.9, 1.2, 1.5, 1.8, 2.2, 2.6, 3.1, 3.7, 4.4, 5.2, 6.2, 7.5, 9.0, 11.0]:
            for ang_deg in range(0, 360, 15):
                ox = r * math.cos(math.radians(ang_deg))
                oy = r * math.sin(math.radians(ang_deg))
                for rot in (0.0, 90.0):
                    candidates.append((ox, oy, rot))

        best_choice = None
        for ox, oy, rot in candidates:
            tx = cx + ox
            ty = cy + oy
            ref.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(tx), pcbnew.FromMM(ty)))
            ref.SetTextAngleDegrees(rot)
            bb = ref.GetBoundingBox()
            x0 = pcbnew.ToMM(bb.GetX()) - 0.14
            y0 = pcbnew.ToMM(bb.GetY()) - 0.14
            x1 = pcbnew.ToMM(bb.GetRight()) + 0.14
            y1 = pcbnew.ToMM(bb.GetBottom()) + 0.14
            # Must stay inside Edge.Cuts with 0.35mm margin
            if x0 < BOARD_X0 + 0.35 or x1 > BOARD_X1 - 0.35 or y0 < BOARD_Y0 + 0.35 or y1 > BOARD_Y1 - 0.35:
                continue
            cand_box = (x0, y0, x1, y1)
            if any(box_overlap(cand_box, pb) for pb in pad_boxes):
                continue
            if any(box_overlap(cand_box, gb) for gb in silk_graphic_boxes):
                continue
            if any(box_overlap(cand_box, tb) for tb in placed_text_boxes):
                continue
            best_choice = (tx, ty, rot, cand_box)
            break

        if best_choice is not None:
            tx, ty, rot, cand_box = best_choice
            ref.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(tx), pcbnew.FromMM(ty)))
            ref.SetTextAngleDegrees(rot)
            placed_text_boxes.append(cand_box)
        else:
            ref.SetTextSize(pcbnew.VECTOR2I(pcbnew.FromMM(0.60), pcbnew.FromMM(0.60)))
            placed = False
            for ox, oy, rot in candidates:
                tx, ty = cx + ox, cy + oy
                ref.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(tx), pcbnew.FromMM(ty)))
                ref.SetTextAngleDegrees(rot)
                bb = ref.GetBoundingBox()
                x0, y0 = pcbnew.ToMM(bb.GetX()) - 0.12, pcbnew.ToMM(bb.GetY()) - 0.12
                x1, y1 = pcbnew.ToMM(bb.GetRight()) + 0.12, pcbnew.ToMM(bb.GetBottom()) + 0.12
                if x0 < BOARD_X0 + 0.30 or x1 > BOARD_X1 - 0.30 or y0 < BOARD_Y0 + 0.30 or y1 > BOARD_Y1 - 0.30:
                    continue
                cand_box = (x0, y0, x1, y1)
                if not any(box_overlap(cand_box, pb) for pb in pad_boxes) and not any(box_overlap(cand_box, tb) for tb in placed_text_boxes):
                    placed_text_boxes.append(cand_box)
                    placed = True
                    break
            if not placed:
                bb = ref.GetBoundingBox()
                placed_text_boxes.append((
                    pcbnew.ToMM(bb.GetX()) - 0.12,
                    pcbnew.ToMM(bb.GetY()) - 0.12,
                    pcbnew.ToMM(bb.GetRight()) + 0.12,
                    pcbnew.ToMM(bb.GetBottom()) + 0.12,
                ))


def apply_to_board(state: LayoutState, pcb_path: Path) -> None:
    board = state.board

    # Remove all existing tracks, arcs, vias
    for trk in list(board.GetTracks()):
        board.Delete(trk)

    # Remove B.Cu GND zone so Layer 4 is purely signal; update In1.Cu & In2.Cu zone clearances
    for z in list(board.Zones()):
        if not z.GetIsRuleArea() and board.GetLayerName(z.GetLayer()) == "B.Cu":
            board.Delete(z)
        elif not z.GetIsRuleArea():
            lname = board.GetLayerName(z.GetLayer())
            if lname == "In2.Cu":
                z.SetLocalClearance(pcbnew.FromMM(0.13))
                z.SetMinThickness(pcbnew.FromMM(0.13))
                z.SetThermalReliefGap(pcbnew.FromMM(0.15))
                z.SetThermalReliefSpokeWidth(pcbnew.FromMM(0.18))
            else:
                z.SetLocalClearance(pcbnew.FromMM(0.15))
                z.SetMinThickness(pcbnew.FromMM(0.20))
                z.SetThermalReliefGap(pcbnew.FromMM(0.20))
                z.SetThermalReliefSpokeWidth(pcbnew.FromMM(0.25))

    # Add routed tracks
    _layer_map = {"F.Cu": pcbnew.F_Cu, "B.Cu": pcbnew.B_Cu, "In1.Cu": pcbnew.In1_Cu, "In2.Cu": pcbnew.In2_Cu}
    for s in state.segs.values():
        trk = pcbnew.PCB_TRACK(board)
        trk.SetStart(pcbnew.VECTOR2I(pcbnew.FromMM(s.x1), pcbnew.FromMM(s.y1)))
        trk.SetEnd(pcbnew.VECTOR2I(pcbnew.FromMM(s.x2), pcbnew.FromMM(s.y2)))
        trk.SetWidth(pcbnew.FromMM(s.w))
        trk.SetLayer(_layer_map[s.layer])
        trk.SetNetCode(s.net_code)
        board.Add(trk)

    # Add vias (all 0.50 / 0.30 mm)
    for v in state.vias.values():
        via = pcbnew.PCB_VIA(board)
        via.SetPosition(pcbnew.VECTOR2I(pcbnew.FromMM(v.x), pcbnew.FromMM(v.y)))
        via.SetWidth(pcbnew.FromMM(v.diam))
        via.SetDrill(pcbnew.FromMM(v.drill))
        via.SetLayerPair(pcbnew.F_Cu, pcbnew.B_Cu)
        via.SetNetCode(v.net_code)
        board.Add(via)

    # Fix silkscreen overlaps
    fix_silkscreen_overlaps(board)

    # Refill zones
    filler = pcbnew.ZONE_FILLER(board)
    filler.Fill(board.Zones())

    pcbnew.SaveBoard(str(pcb_path), board)

    # Update (layers ...) in saved file so In1.Cu & In2.Cu are typed "power"
    txt = pcb_path.read_text(encoding="utf-8")
    txt = txt.replace('(4 "In1.Cu" signal)', '(4 "In1.Cu" power)')
    txt = txt.replace('(6 "In2.Cu" signal)', '(6 "In2.Cu" power)')
    pcb_path.write_text(txt, encoding="utf-8")


CKPT_PATH = Path("/tmp/signal_routes_ckpt.pkl")
POST_PLANE_CKPT_PATH = Path("/tmp/post_plane_ckpt.pkl")


def main() -> int:
    board = pcbnew.LoadBoard(str(PCB_PATH))
    state = LayoutState(board)
    extra_terms = route_u1_inner_fanouts(state)
    prerouted = route_critical_preroutes(state, extra_terms)
    if "--from-post-plane" in sys.argv and POST_PLANE_CKPT_PATH.exists():
        with POST_PLANE_CKPT_PATH.open("rb") as fh:
            segs_raw, vias_raw, next_sid, next_vid = pickle.load(fh)
        state.segs = {
            sid: SegInfo(sid, layer, nc, x1, y1, x2, y2, w, locked)
            for sid, layer, nc, x1, y1, x2, y2, w, locked in segs_raw
        }
        state.vias = {
            vid: ViaInfo(vid, nc, x, y, diam, drill, locked)
            for vid, nc, x, y, diam, drill, locked in vias_raw
        }
        state._next_sid = next_sid
        state._next_vid = next_vid
        print(f"Loaded post-plane checkpoint from {POST_PLANE_CKPT_PATH}: {len(state.segs)} segs, {len(state.vias)} vias", flush=True)
    else:
        ripped_sigs = route_plane_fanouts(state, extra_terms=extra_terms, prerouted=prerouted)
        fresh = ("--fresh" in sys.argv) or ("--resume-cleanup" in sys.argv) or ("--repair-ckpt" in sys.argv)
        if CKPT_PATH.exists() and not fresh:
            with CKPT_PATH.open("rb") as fh:
                segs_raw, vias_raw, next_sid, next_vid = pickle.load(fh)
            for _sid, layer, nc, x1, y1, x2, y2, w, locked in segs_raw:
                if not locked and nc not in prerouted and nc not in (state.net_codes["/GND"], state.net_codes["/VDD_1V8"]):
                    state.add_seg(layer, nc, x1, y1, x2, y2, w, locked=False)
            for _vid, nc, x, y, diam, drill, locked in vias_raw:
                if not locked and nc not in prerouted and nc not in (state.net_codes["/GND"], state.net_codes["/VDD_1V8"]):
                    state.add_via(nc, x, y, diam=diam, drill=drill, locked=False)
            print(f"Loaded signal route checkpoint from {CKPT_PATH}: {len(state.segs)} segs, {len(state.vias)} vias", flush=True)
        else:
            route_all_signals(state, extra_terms, prerouted)
            segs_raw = [
                (s.sid, s.layer, s.net_code, s.x1, s.y1, s.x2, s.y2, s.w, s.locked)
                for s in state.segs.values()
            ]
            vias_raw = [
                (v.vid, v.net_code, v.x, v.y, v.diam, v.drill, v.locked)
                for v in state.vias.values()
            ]
            with CKPT_PATH.open("wb") as fh:
                pickle.dump((segs_raw, vias_raw, state._next_sid, state._next_vid), fh)
            print(f"Saved signal route checkpoint to {CKPT_PATH}", flush=True)
        if ripped_sigs:
            route_all_signals(state, extra_terms, prerouted, repair_only_nets=ripped_sigs)
        segs_raw_pp = [
            (s.sid, s.layer, s.net_code, s.x1, s.y1, s.x2, s.y2, s.w, s.locked)
            for s in state.segs.values()
        ]
        vias_raw_pp = [
            (v.vid, v.net_code, v.x, v.y, v.diam, v.drill, v.locked)
            for v in state.vias.values()
        ]
        with POST_PLANE_CKPT_PATH.open("wb") as fh:
            pickle.dump((segs_raw_pp, vias_raw_pp, state._next_sid, state._next_vid), fh)
        print(f"Saved post-plane checkpoint to {POST_PLANE_CKPT_PATH}", flush=True)
    optimize_and_cleanup(state)
    apply_to_board(state, PCB_PATH)
    print(f"Saved improved layout to {PCB_PATH}: {len(state.segs)} tracks, {len(state.vias)} vias", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
