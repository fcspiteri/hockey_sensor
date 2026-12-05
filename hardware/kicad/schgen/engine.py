"""Placement + auto-connection engine that emits hierarchical KiCad schematics.

Connectivity always comes from ``design_data.json`` (the golden pin->net map). Layout code
only decides *where* things go; ``Sheet.autoconnect()`` then terminates every pin with the
right object for its net:

* rail nets (``POWER_NETS``) -> a power symbol pointing away from the pin
* nets that live on one sheet -> a local label
* nets shared between sheets  -> a global label
* unconnected pins            -> a no-connect flag

Pins that layout code wires by hand are marked ``done`` and skipped.
"""

from __future__ import annotations

import math
import uuid
from dataclasses import dataclass, field

from .sexpr import Q, dumps
from .symbols import G, Symbol, power_symbol

PROJECT = "hockey_sensor"
ROOT_UUID = "fd290db6-0518-5217-864c-9fdcdeaec121"  # keep the original root sheet id (.kicad_pro refers to it)
LIB = "HKS"

# net -> power symbol style
POWER_NETS = {
    "GND": "GND",
    "VDD_1V8": "VDD",
    "VDD_3V0": "VDD",
    "VBAT": "VDD",
    "VSYS": "VDD",
    "VBUS_5V": "VDD",
}

# shown fields on placed parts (others hidden)
SHOWN_FIELDS = ("Reference", "Value")


def det_uuid(seed: str) -> str:
    return str(uuid.uuid5(uuid.NAMESPACE_OID, f"hockey_sensor_schgen_v2:{seed}"))


def snap(v: float, g: float = 1.27) -> float:
    return round(round(v / g) * g, 4)


def _fx(size=1.27, justify=None, hide=False, bold=False, italic=False, color=None):
    f = ["font", ["size", size, size]]
    if color:
        f.append(["color", *color])
    if bold:
        f.append(["bold", "yes"])
    if italic:
        f.append(["italic", "yes"])
    e = ["effects", f]
    if justify:
        e.append(["justify", *justify.split()])
    if hide:
        e.append(["hide", "yes"])
    return e


@dataclass
class Placed:
    ref: str
    sym: Symbol
    x: float
    y: float
    rot: int = 0
    unit: int = 1
    label_stub: float | None = None
    hlabel: bool = False
    fields: dict = field(default_factory=dict)  # name -> (dx, dy, angle, justify) overrides

    def pin_geom(self, number: str):
        """Return (x, y, (dx, dy)) of the pin's connection point and outward unit vector."""
        p = self.sym.pin(number, self.unit)
        r = math.radians(self.rot)
        X = p.x * math.cos(r) - p.y * math.sin(r)
        Y = p.x * math.sin(r) + p.y * math.cos(r)
        th = math.radians(p.angle + 180 + self.rot)
        dx, dy = round(math.cos(th)), -round(math.sin(th))
        return snap(self.x + X, 0.01), snap(self.y - Y, 0.01), (dx, dy)

    def visible_pins(self):
        return [p for p in self.sym.pins if not p.hidden and p.unit in (0, self.unit)]

    def unit_pins(self):
        return [p for p in self.sym.pins if p.unit in (0, self.unit)]


class Design:
    """Golden component data (values, footprints, pin->net)."""

    def __init__(self, data: dict):
        self.comps = data
        self.sheet_of: dict[str, str] = {}

    def net(self, ref: str, pin: str):
        return self.comps[ref]["pins"].get(pin)


class Sheet:
    def __init__(self, project: "Project", name: str, filename: str, title: str, page: str,
                 paper: str = "A3"):
        self.project, self.name, self.filename, self.title, self.page = project, name, filename, title, page
        self.paper = paper
        self.uuid = det_uuid(f"sheet:{name}")
        self.placed: list[Placed] = []
        self.items: list[list] = []
        self.done: set[tuple[str, str]] = set()
        self.comments: list[str] = []
        self._n = 0
        self.children: list = []  # (Sheet, x, y, w, h) for the root sheet
        self.pending: list = []

    # ---------------------------------------------------------------- helpers
    def _uid(self, kind: str) -> list:
        self._n += 1
        return ["uuid", Q(det_uuid(f"{self.name}:{kind}:{self._n}"))]

    @property
    def path(self) -> str:
        root = self.project.root
        return f"/{root.uuid}" if self is root else f"/{root.uuid}/{self.uuid}"

    def place(self, ref: str, sym: Symbol, x: float, y: float, rot: int = 0, unit: int = 1,
              label_stub: float | None = None, hlabel: bool = False, **fields) -> Placed:
        if self.project.lib.get(sym.name) is None:
            self.project.lib[sym.name] = sym
        pl = Placed(ref, sym, snap(x), snap(y), rot, unit, label_stub, hlabel, fields)
        self.placed.append(pl)
        if not ref.startswith("#"):
            prev = self.project.design.sheet_of.get(ref)
            if prev and prev != self.name:
                raise ValueError(f"{ref} placed on two sheets")
            self.project.design.sheet_of[ref] = self.name
        return pl

    def find(self, ref: str, pin: str | None = None) -> Placed:
        for pl in self.placed:
            if pl.ref == ref and (pin is None or any(p.number == pin for p in pl.unit_pins())):
                return pl
        raise KeyError(f"{ref}.{pin} not on sheet {self.name}")

    def pin_xy(self, ref: str, pin: str):
        x, y, _ = self.find(ref, pin).pin_geom(pin)
        return x, y

    def mark(self, ref: str, *pins: str):
        for p in pins:
            self.done.add((ref, p))

    # ------------------------------------------------------------- primitives
    def wire(self, *pts):
        pts = [(snap(x), snap(y)) for x, y in pts]
        for a, b in zip(pts, pts[1:]):
            if a == b:
                continue
            self.items.append(["wire", ["pts", ["xy", *a], ["xy", *b]],
                               ["stroke", ["width", 0], ["type", "default"]], self._uid("w")])

    def junction(self, x, y):
        x, y = snap(x), snap(y)
        self.items.append(["junction", ["at", x, y], ["diameter", 0], ["color", 0, 0, 0, 0], self._uid("j")])

    def no_connect(self, x, y):
        self.items.append(["no_connect", ["at", x, y], self._uid("nc")])

    def net_label(self, net: str, x, y, direction=(1, 0), shape: str = "passive"):
        """Label on a wire point; local/global decided once every sheet is placed."""
        self.pending.append((net, snap(x), snap(y), direction, shape))

    def label(self, net: str, x, y, direction=(1, 0), glob: bool = False, shape: str = "passive"):
        x, y = snap(x), snap(y)
        ang = {(1, 0): 0, (-1, 0): 180, (0, -1): 90, (0, 1): 270}[direction]
        just = "left" if ang in (0, 90) else "right"
        if glob:
            self.items.append(["global_label", Q(net), ["shape", shape], ["at", x, y, ang],
                               ["fields_autoplaced", "yes"], _fx(1.27, just), self._uid("gl"),
                               ["property", Q("Intersheetrefs"), Q("${INTERSHEET_REFS}"), ["at", x, y, 0],
                                _fx(1.27, just, hide=True)]])
        else:
            self.items.append(["label", Q(net), ["at", x, y, ang], ["fields_autoplaced", "yes"],
                               _fx(1.27, just + " bottom"), self._uid("l")])

    def power(self, net: str, x, y, direction=(0, -1)):
        style = POWER_NETS[net]
        sym = self.project.power_sym(net, style)
        if style == "GND":
            rot = {(0, 1): 0, (0, -1): 180, (1, 0): 90, (-1, 0): 270}[direction]
        else:
            rot = {(0, -1): 0, (0, 1): 180, (-1, 0): 90, (1, 0): 270}[direction]
        ref = self.project.next_ref("#PWR")
        self.place(ref, sym, x, y, rot)

    def pwr_flag(self, x, y, rot=0):
        sym = self.project.power_sym("PWR_FLAG", "FLAG")
        self.place(self.project.next_ref("#FLG"), sym, x, y, rot)

    def text(self, s: str, x, y, size=1.27, bold=False, italic=False, justify="left bottom", angle=0, color=None):
        self.items.append(["text", Q(s), ["exclude_from_sim", "no"], ["at", x, y, angle],
                           _fx(size, justify, bold=bold, italic=italic, color=color), self._uid("t")])

    def rect(self, x1, y1, x2, y2, width=0.254, style="dash", fill=None):
        f = ["fill", ["type", "none"]] if fill is None else ["fill", ["type", "color"], ["color", *fill]]
        self.items.append(["rectangle", ["start", x1, y1], ["end", x2, y2],
                           ["stroke", ["width", width], ["type", style]], f, self._uid("r")])

    def box(self, x1, y1, x2, y2, title: str, note: str = ""):
        """Dashed functional block with a bold title in its top-left corner."""
        self.rect(x1, y1, x2, y2)
        self.text(title, x1 + 1.27, y1 + 3.81, size=2.0, bold=True)
        if note:
            self.text(note, x1 + 1.27, y1 + 7.0, size=1.27, italic=True, justify="left top")

    def line(self, pts, width=0.3, style="solid", fill=None):
        f = ["fill", ["type", "none"]] if fill is None else ["fill", ["type", "color"], ["color", *fill]]
        self.items.append(["polyline", ["pts", *[["xy", x, y] for x, y in pts]],
                           ["stroke", ["width", width], ["type", style]], f, self._uid("p")])

    def arrow(self, x1, y1, x2, y2, width=0.4, both=False, head=2.0):
        self.line([(x1, y1), (x2, y2)], width)

        def headat(xa, ya, xb, yb):
            L = math.hypot(xb - xa, yb - ya)
            ux, uy = (xb - xa) / L, (yb - ya) / L
            px, py = -uy, ux
            bx, by = xb - ux * head, yb - uy * head
            self.line([(xb, yb), (bx + px * head * 0.45, by + py * head * 0.45),
                       (bx - px * head * 0.45, by - py * head * 0.45), (xb, yb)], 0.15, fill=(0, 0, 0, 1))
        headat(x1, y1, x2, y2)
        if both:
            headat(x2, y2, x1, y1)

    def child(self, sheet: "Sheet", x, y, w, h):
        self.children.append((sheet, x, y, w, h))

    # ---------------------------------------------------------- autoconnect
    def autoconnect(self):
        d = self.project.design
        for net, x, y, direction, shape in self.pending:
            self.label(net, x, y, direction, net in self.project.multi_sheet_nets, shape)
        for pl in list(self.placed):
            if pl.sym.power or pl.ref.startswith("#"):
                continue
            comp = d.comps[pl.ref]
            # stacked hidden pins must sit on the same net as the visible pin they hide under
            for hp in [p for p in pl.unit_pins() if p.hidden]:
                vis = [p for p in pl.visible_pins() if (p.x, p.y) == (hp.x, hp.y)]
                assert vis, f"{pl.ref}.{hp.number} hidden without a visible partner"
                assert comp["pins"].get(hp.number) == comp["pins"].get(vis[0].number), (
                    f"{pl.ref}: stacked pins {vis[0].number}/{hp.number} are on different nets "
                    f"({comp['pins'].get(vis[0].number)} vs {comp['pins'].get(hp.number)})")
            self._merge_rails(pl, comp)
            for p in pl.visible_pins():
                if (pl.ref, p.number) in self.done:
                    continue
                net = comp["pins"].get(p.number)
                x, y, (dx, dy) = pl.pin_geom(p.number)
                if net is None:
                    self.no_connect(x, y)
                elif net in POWER_NETS:
                    self.power(net, x, y, (dx, dy))
                else:
                    s = pl.label_stub if pl.label_stub is not None else (5.08 if len(pl.sym.pins) > 4 else 2.54)
                    ex, ey = snap(x + dx * s, 0.01), snap(y + dy * s, 0.01)
                    if s:
                        self.wire((x, y), (ex, ey))
                    glob = net in self.project.multi_sheet_nets
                    shape = {"output": "output", "input": "input", "bidirectional": "bidirectional",
                             "tri_state": "tri_state"}.get(p.etype, "passive")
                    ldir = (1, 0) if (pl.hlabel and dx == 0) else (dx, dy)
                    self.label(net, ex, ey, ldir, glob, shape)
                self.done.add((pl.ref, p.number))

    def _merge_rails(self, pl: Placed, comp: dict):
        """Tie same-rail pins on the top/bottom edge of an IC to one bar + one power symbol."""
        groups: dict[tuple, list] = {}
        for p in pl.visible_pins():
            if (pl.ref, p.number) in self.done:
                continue
            net = comp["pins"].get(p.number)
            x, y, (dx, dy) = pl.pin_geom(p.number)
            if net in POWER_NETS and dx == 0:
                groups.setdefault((net, dy, y), []).append((x, p.number))
        for (net, dy, y), pins in groups.items():
            if len(pins) < 2:
                continue
            pins.sort()
            ey = snap(y + dy * 2.54, 0.01)
            for x, num in pins:
                self.wire((x, y), (x, ey))
                self.done.add((pl.ref, num))
            self.wire((pins[0][0], ey), (pins[-1][0], ey))
            mx = pins[(len(pins) - 1) // 2][0]
            for x, _ in pins[1:-1]:
                self.junction(x, ey)
            self.power(net, mx, ey, (0, dy))

    # --------------------------------------------------------------- emit
    def _instance_node(self, pl: Placed) -> list:
        lib_id = f"{LIB}:{pl.sym.name}"
        if pl.sym.power:
            comp = {"value": pl.sym.name, "footprint": "", "mpn": "", "manufacturer": "", "dnp": False,
                    "in_bom": False}
        else:
            comp = self.project.design.comps[pl.ref]
        dnp = bool(comp.get("dnp"))
        node = ["symbol", ["lib_id", Q(lib_id)], ["at", pl.x, pl.y, pl.rot], ["unit", pl.unit],
                ["exclude_from_sim", "no"], ["in_bom", "no" if not comp.get("in_bom", True) else "yes"],
                ["on_board", "no" if pl.sym.power else "yes"], ["dnp", "yes" if dnp else "no"],
                ["fields_autoplaced", "yes"], ["uuid", Q(det_uuid(f"inst:{self.name}:{pl.ref}:{pl.unit}"))]]
        for name, value, pos in self._field_positions(pl, comp):
            x, y, ang, just, hide = pos
            if pl.rot % 180 == 90:  # KiCad swaps H/V field orientation on 90/270-rotated symbols
                ang = 90 if ang == 0 else 0
            node.append(["property", Q(name), Q(value), ["at", x, y, ang], _fx(1.27, just, hide)])
        for p in pl.unit_pins():
            node.append(["pin", Q(p.number), ["uuid", Q(det_uuid(f"pin:{self.name}:{pl.ref}:{p.number}"))]])
        node.append(["instances", ["project", Q(PROJECT),
                                   ["path", Q(self.path), ["reference", Q(pl.ref)], ["unit", pl.unit]]]])
        return node

    def _field_positions(self, pl: Placed, comp: dict):
        """Place Reference/Value next to the body so they never sit on a pin."""
        sym = pl.sym
        fields = [("Reference", pl.ref), ("Value", comp["value"]), ("Footprint", comp["footprint"]),
                  ("Datasheet", ""), ("Description", "")]
        if not sym.power:
            fields += [("MPN", comp.get("mpn", "")), ("Manufacturer", comp.get("manufacturer", ""))]
        out = []
        # symbol-space bounding box of the body
        xs = [p.x for p in sym.pins] or [0]
        ys = [p.y for p in sym.pins] or [0]
        two_pin = len([p for p in sym.pins if not p.hidden]) == 2 and not sym.power
        for name, value in fields:
            hide = name not in SHOWN_FIELDS or (sym.power and name == "Reference")
            if name in pl.fields:
                dx, dy, ang, just = pl.fields[name]
                out.append((name, value, (pl.x + dx, pl.y + dy, ang, just, hide)))
                continue
            if sym.power:
                # value text just beyond the symbol body, along its outward direction
                r = pl.rot % 360
                d = 3.81 if sym.name != "PWR_FLAG" else 3.81
                if POWER_NETS.get(sym.name) == "GND" or sym.name == "GND":
                    vec = {0: (0, 1), 180: (0, -1), 90: (1, 0), 270: (-1, 0)}[r]
                else:
                    vec = {0: (0, -1), 180: (0, 1), 90: (-1, 0), 270: (1, 0)}[r]
                if sym.name == "PWR_FLAG":
                    vec = {0: (0, -1), 180: (0, 1), 90: (-1, 0), 270: (1, 0)}[r]
                    d = 4.0
                if vec[0] != 0:
                    d = 3.3 + len(value) * 0.5
                tx, ty = pl.x + vec[0] * d, pl.y + vec[1] * d
                just = None
                out.append((name, value, (tx, ty, 0, just, hide if name != "Value" else False)))
                continue
            if two_pin:
                vp = [p for p in sym.pins if not p.hidden and p.unit in (0, pl.unit)]
                vertical = abs(pl.pin_geom(vp[0].number)[0] - pl.pin_geom(vp[1].number)[0]) < 0.01
                if vertical:
                    ty = pl.y + (-1.27 if name == "Reference" else 1.27)
                    if pl.rot % 180 == 90:  # justification is mirrored on rotated symbols: centre instead
                        out.append((name, value, (pl.x + 2.54 + len(value) * 0.55, ty, 0, None, hide)))
                    else:
                        out.append((name, value, (pl.x + 2.54, ty, 0, "left", hide)))
                else:
                    ty = pl.y + (-2.54 if name == "Reference" else 2.54) - (0.0 if name == "Reference" else -0.0)
                    if name not in SHOWN_FIELDS:
                        ty = pl.y
                    out.append((name, value, (pl.x, ty - (0.6 if name == "Reference" else -0.6), 0, None, hide)))
                continue
            # ICs / multi-pin: reference above top-left, value above top-right
            top = max(ys)
            body_top = top - 2.54 if any(p.angle == 270 for p in sym.pins if p.y == top) else top + 2.54
            # use the rectangle extents stored in the symbol node when present
            rect = _find_rect(sym.node)
            if rect:
                (x1, y1), (x2, y2) = rect
                left_x, right_x, top_y = min(x1, x2), max(x1, x2), max(y1, y2)
                top_pins = any(p.angle == 270 for p in sym.pins)
                lift = 2.54 + (2.54 if top_pins else 0.0)
            else:
                left_x, right_x, top_y, lift = min(xs), max(xs), body_top, 2.54
            top_pins = any(p.angle == 270 for p in sym.pins)
            if top_pins:  # keep clear of the supply symbols on the top edge
                fx, fj = pl.x + right_x + 1.27, "left"
                fy = pl.y - top_y + (-2.54 if name == "Reference" else -0.6)
                if name in ("Reference", "Value"):
                    out.append((name, value, (fx, fy, 0, fj, hide)))
                else:
                    out.append((name, value, (pl.x, pl.y, 0, None, True)))
            elif name == "Reference":
                out.append((name, value, (pl.x + left_x, pl.y - top_y - lift - 1.27, 0, "left", hide)))
            elif name == "Value":
                out.append((name, value, (pl.x + left_x, pl.y - top_y - lift + 1.0, 0, "left", hide)))
            else:
                out.append((name, value, (pl.x, pl.y, 0, None, True)))
        return out

    def emit(self) -> str:
        proj = self.project
        used = []
        for pl in self.placed:
            if pl.sym.name not in used:
                used.append(pl.sym.name)
        lib_symbols = ["lib_symbols"]
        for n in used:
            node = list(proj.lib[n].node)
            node[1] = Q(f"{LIB}:{n}")
            lib_symbols.append(node)
        tb = ["title_block", ["title", Q(self.title)], ["date", Q(proj.date)], ["rev", Q(proj.rev)],
              ["company", Q(proj.company)]]
        for i, c in enumerate(self.comments[:9], 1):
            tb.append(["comment", i, Q(c)])
        root = ["kicad_sch", ["version", 20231120], ["generator", Q("eeschema")], ["generator_version", Q("8.0")],
                ["uuid", Q(self.uuid)], ["paper", Q(self.paper)], tb, lib_symbols]
        root += self.items
        for sheet, x, y, w, h in self.children:
            root.append(self._sheet_node(sheet, x, y, w, h))
        for pl in self.placed:
            root.append(self._instance_node(pl))
        if self is proj.root:
            root.append(["sheet_instances", ["path", Q("/"), ["page", Q(self.page)]]])
        return dumps(root) + "\n"

    def _sheet_node(self, sheet: "Sheet", x, y, w, h) -> list:
        return ["sheet", ["at", x, y], ["size", w, h], ["exclude_from_sim", "no"], ["in_bom", "yes"],
                ["on_board", "yes"], ["dnp", "no"], ["fields_autoplaced", "yes"],
                ["stroke", ["width", 0.3], ["type", "solid"]], ["fill", ["color", 255, 255, 225, 1.0]],
                ["uuid", Q(sheet.uuid)],
                ["property", Q("Sheetname"), Q(sheet.name), ["at", x, y - 0.7, 0], _fx(1.8, "left bottom", bold=True)],
                ["property", Q("Sheetfile"), Q(sheet.filename), ["at", x, y + h + 0.6, 0], _fx(1.27, "left top")],
                ["instances", ["project", Q(PROJECT), ["path", Q(f"/{self.uuid}"), ["page", Q(sheet.page)]]]]]


def _find_rect(node):
    for c in node:
        if isinstance(c, list) and c and c[0] == "symbol":
            r = _find_rect(c)
            if r:
                return r
        elif isinstance(c, list) and c and c[0] == "rectangle":
            s = [x for x in c if isinstance(x, list) and x[0] == "start"][0]
            e = [x for x in c if isinstance(x, list) and x[0] == "end"][0]
            return (float(s[1]), float(s[2])), (float(e[1]), float(e[2]))
    return None


class Project:
    def __init__(self, design: Design, *, date: str, rev: str, company: str):
        self.design, self.date, self.rev, self.company = design, date, rev, company
        self.lib: dict[str, Symbol] = {}
        self.sheets: list[Sheet] = []
        self.root: Sheet | None = None
        self._refs: dict[str, int] = {}
        self.multi_sheet_nets: set[str] = set()

    def sheet(self, name, filename, title, page, paper="A3") -> Sheet:
        sh = Sheet(self, name, filename, title, page, paper)
        if self.root is None:
            self.root = sh
            sh.uuid = ROOT_UUID
        self.sheets.append(sh)
        return sh

    def power_sym(self, net: str, style: str) -> Symbol:
        if net not in self.lib:
            self.lib[net] = power_symbol(net, style)
        return self.lib[net]

    def next_ref(self, prefix: str) -> str:
        self._refs[prefix] = self._refs.get(prefix, 0) + 1
        return f"{prefix}{self._refs[prefix]:03d}"

    def compute_multi_sheet_nets(self):
        where: dict[str, set[str]] = {}
        for ref, c in self.design.comps.items():
            sh = self.design.sheet_of.get(ref)
            if sh is None:
                raise ValueError(f"{ref} was never placed")
            for net in c["pins"].values():
                if net:
                    where.setdefault(net, set()).add(sh)
        self.multi_sheet_nets = {n for n, s in where.items() if len(s) > 1}
