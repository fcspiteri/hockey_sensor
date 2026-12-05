"""Symbol definitions for the hockey_sensor schematic.

Two kinds of symbol live here:

* ``ic(...)`` builds a rectangular IC symbol from functional pin groups (supplies on top,
  grounds on the bottom, signals grouped left/right).  Pin names follow each part's
  datasheet; pin numbers follow the HKS footprints (which match the datasheets).
* ``from_kicad(...)`` copies a stock KiCad symbol (R, C, L, LED, crystal, ...) so the
  passives look exactly like every other KiCad schematic.
"""

from __future__ import annotations

import math
import os
from dataclasses import dataclass, field

from .sexpr import Q, find, get, parse, val

KICAD_SYMBOL_DIR = os.environ.get(
    "KICAD_SYMBOL_DIR", "/Applications/KiCad/KiCad.app/Contents/SharedSupport/symbols"
)
G = 2.54  # 100 mil grid

# Tokens newer than the KiCad 8 file format; stripped from copied stock symbols so the
# emitted files stay readable by KiCad 8+ (kicad-cli 'upgrade' re-adds the defaults).
_V10_ONLY = {"in_pos_files", "duplicate_pin_numbers_are_jumpers", "show_name", "do_not_autoplace", "embedded_fonts"}


@dataclass
class Pin:
    number: str
    name: str
    etype: str
    x: float
    y: float
    angle: int  # direction from the connection point toward the body (KiCad convention)
    length: float
    hidden: bool
    unit: int


@dataclass
class Symbol:
    name: str
    node: list  # full lib_symbol node, top-level name WITHOUT library prefix
    ref_prefix: str
    pins: list[Pin] = field(default_factory=list)
    units: int = 1
    power: bool = False

    def pin(self, number: str, unit: int | None = None) -> Pin:
        for p in self.pins:
            if p.number == number and (unit is None or p.unit in (0, unit)):
                return p
        raise KeyError(f"{self.name}: no pin {number}")

    def unit_of(self, number: str) -> int:
        return self.pin(number).unit or 1


def _font(size: float = 1.27, bold: bool = False) -> list:
    f = ["font", ["size", size, size]]
    if bold:
        f.append(["bold", "yes"])
    return f


def _effects(size: float = 1.27, hide: bool = False, justify: str | None = None, bold: bool = False) -> list:
    e = ["effects", _font(size, bold)]
    if justify:
        e.append(["justify", *justify.split()])
    if hide:
        e.append(["hide", "yes"])
    return e


def _prop(name: str, value: str, x: float, y: float, rot: float = 0, hide: bool = False,
          justify: str | None = None, size: float = 1.27, bold: bool = False) -> list:
    return ["property", Q(name), Q(value), ["at", x, y, rot], _effects(size, hide, justify, bold)]


def _walk_pins(node: list, unit_hint: int = 0) -> list[Pin]:
    pins: list[Pin] = []
    for c in node:
        if not isinstance(c, list) or not c:
            continue
        if c[0] == "symbol":
            # sub-unit name like FOO_2_1 -> unit 2
            try:
                u = int(str(c[1]).rsplit("_", 2)[-2])
            except (ValueError, IndexError):
                u = unit_hint
            pins += _walk_pins(c, u)
        elif c[0] == "pin":
            at = get(c, "at")
            hidden = "hide" in c[1:3] or any(isinstance(z, list) and z[:2] == ["hide", "yes"] for z in c)
            pins.append(Pin(str(val(c, "number")), str(val(c, "name")), c[1], float(at[1]), float(at[2]),
                            int(float(at[3])), float(val(c, "length", 2.54)), hidden, unit_hint))
    return pins


def finalize(name: str, node: list, ref_prefix: str, power: bool = False) -> Symbol:
    pins = _walk_pins(node)
    units = max([p.unit for p in pins] + [1])
    return Symbol(name, node, ref_prefix, pins, units, power)


# --------------------------------------------------------------------------------------
# Rectangular IC builder
# --------------------------------------------------------------------------------------
PinSpec = tuple  # (number | [numbers], name, etype) or None for a one-pitch gap

_CHAR_W = 1.0  # approximate KiCad stroke-font advance at 1.27 mm text (mm per character)


def _text_len(s: str) -> float:
    s = s.replace("~{", "").replace("}", "")
    return len(s) * _CHAR_W


def _pin_node(number: str, name: str, etype: str, x: float, y: float, angle: int,
              length: float = G, hidden: bool = False) -> list:
    x, y = round(x, 4), round(y, 4)
    p = ["pin", etype, "line", ["at", x, y, angle], ["length", length]]
    if hidden:
        p.append(["hide", "yes"])
    p += [["name", Q(name), _effects()], ["number", Q(number), _effects()]]
    return p


def _ceil_grid(x: float, g: float = G) -> float:
    return math.ceil(round(x / g, 6)) * g


def ic(name: str, ref: str, *, left=(), right=(), top=(), bottom=(), min_width: float = 0.0,
       description: str = "", body_label: str = "") -> Symbol:
    """Build an IC symbol. Each side is a list of pin specs (top->bottom / left->right)."""

    def norm(side):
        out = []
        for s in side:
            if s is None:
                out.append(None)
            else:
                nums, pname, etype = s
                nums = [nums] if isinstance(nums, str) else list(nums)
                out.append((nums, pname, etype))
        return out

    L, R, T, B = norm(left), norm(right), norm(top), norm(bottom)
    max_l = max([_text_len(s[1]) for s in L if s] + [0])
    max_r = max([_text_len(s[1]) for s in R if s] + [0])
    max_t = max([_text_len(s[1]) for s in T if s] + [0])
    max_b = max([_text_len(s[1]) for s in B if s] + [0])

    width = max(min_width, max_l + max_r + 2 * 1.016 + 3 * G + (_text_len(body_label) + G if body_label else 0),
                (max(len(T), len(B)) + 1) * G)
    width = _ceil_grid(width, 2 * G)
    half_w = width / 2

    rows = max(len(L), len(R), 1)
    top_margin = _ceil_grid(max(G, (max_t + 1.27) if T else G))
    bot_margin = _ceil_grid(max(G, (max_b + 1.27) if B else G))
    first_y = _ceil_grid((rows - 1) * G / 2)  # y of first side pin row
    body_top = first_y + top_margin
    body_bot = first_y - (rows - 1) * G - bot_margin

    nodes_pins: list[list] = []

    def emit_stack(nums, pname, etype, x, y, angle):
        nodes_pins.append(_pin_node(nums[0], pname, etype, x, y, angle))
        for n in nums[1:]:
            nodes_pins.append(_pin_node(n, pname, "passive", x, y, angle, hidden=True))

    for i, s in enumerate(L):
        if s:
            emit_stack(*s, -half_w - G, first_y - i * G, 0)
    for i, s in enumerate(R):
        if s:
            emit_stack(*s, half_w + G, first_y - i * G, 180)
    for side, ypin, ang in ((T, body_top + G, 270), (B, body_bot - G, 90)):
        n = len(side)
        x0 = -_ceil_grid((n - 1) * G / 2) if n else 0
        for i, s in enumerate(side):
            if s:
                emit_stack(*s, x0 + i * G, ypin, ang)

    body_top, body_bot = round(body_top, 4), round(body_bot, 4)
    graphics = [["rectangle", ["start", -half_w, body_top], ["end", half_w, body_bot],
                 ["stroke", ["width", 0.254], ["type", "default"]], ["fill", ["type", "background"]]]]
    if body_label:
        cx = (max_l - max_r) / 2 if (L and R) else (max_l / 2 + 1.0 if L else -max_r / 2 - 1.0)
        graphics.append(["text", Q(body_label), ["at", round(cx, 2), round((body_top + body_bot) / 2, 2), 0],
                         _effects(1.27, bold=True)])

    node = [
        "symbol", Q(name),
        ["pin_names", ["offset", 1.016]],
        ["exclude_from_sim", "no"], ["in_bom", "yes"], ["on_board", "yes"],
        _prop("Reference", ref, -half_w, body_top + 1.27, justify="left bottom"),
        _prop("Value", name, half_w, body_top + 1.27, justify="right bottom"),
        _prop("Footprint", "", 0, body_bot - 5.08, hide=True),
        _prop("Datasheet", "", 0, body_bot - 7.62, hide=True),
        _prop("Description", description, 0, body_bot - 10.16, hide=True),
        ["symbol", Q(f"{name}_0_1"), *graphics],
        ["symbol", Q(f"{name}_1_1"), *nodes_pins],
    ]
    return finalize(name, node, ref)


# --------------------------------------------------------------------------------------
# Stock KiCad symbols
# --------------------------------------------------------------------------------------
_lib_cache: dict[str, list] = {}


def _strip(node):
    if not isinstance(node, list):
        return node
    return [_strip(c) for c in node if not (isinstance(c, list) and c and c[0] in _V10_ONLY)]


def _rename(node: list, old: str, new: str) -> list:
    out = []
    for c in node:
        if isinstance(c, list) and c and c[0] == "symbol" and isinstance(c[1], str) and c[1].startswith(old + "_"):
            c = ["symbol", Q(new + c[1][len(old):])] + _rename(c[2:], old, new)
        elif isinstance(c, list):
            c = _rename(c, old, new)
        out.append(c)
    return out


def from_kicad(lib: str, name: str, new_name: str | None = None, ref: str | None = None,
               description: str | None = None) -> list:
    """Return a stripped, renamed copy of a stock KiCad library symbol node."""
    if lib not in _lib_cache:
        with open(os.path.join(KICAD_SYMBOL_DIR, lib + ".kicad_sym"), encoding="utf-8") as fh:
            _lib_cache[lib] = parse(fh.read())
    syms = {str(s[1]): s for s in find(_lib_cache[lib], "symbol")}
    src = syms[name]
    if get(src, "extends") is not None:
        raise ValueError(f"{lib}:{name} is a derived symbol; copy its parent instead")
    new_name = new_name or name
    node = _strip(src)
    node = ["symbol", Q(new_name)] + _rename(node[2:], name, new_name)
    for p in find(node, "property"):
        if ref and p[1] == "Reference":
            p[2] = Q(ref)
        if p[1] == "Value":
            p[2] = Q(new_name)
        if description is not None and p[1] == "Description":
            p[2] = Q(description)
        if p[1] in ("ki_keywords", "ki_fp_filters"):
            p[2] = Q("")
    return node


def set_pin_numbers(node: list, mapping: dict[str, str]) -> None:
    """Renumber pins in-place (old -> new)."""
    for c in node:
        if isinstance(c, list) and c and c[0] == "symbol":
            set_pin_numbers(c, mapping)
        elif isinstance(c, list) and c and c[0] == "pin":
            numnode = get(c, "number")
            if str(numnode[1]) in mapping:
                numnode[1] = Q(mapping[str(numnode[1])])


def add_hidden_stacked_pins(node: list, base_number: str, extra_numbers: list[str]) -> None:
    """Add hidden passive pins stacked on top of an existing visible pin."""
    for c in node:
        if isinstance(c, list) and c and c[0] == "symbol":
            pins = [p for p in find(c, "pin") if str(val(p, "number")) == base_number]
            for base in pins:
                at = get(base, "at")
                for n in extra_numbers:
                    c.append(_pin_node(n, str(val(base, "name")), "passive", float(at[1]), float(at[2]),
                                       int(float(at[3])), float(val(base, "length", G)), hidden=True))
            add_hidden_stacked_pins(c, base_number, extra_numbers) if not pins else None


def power_symbol(net: str, style: str = "VDD") -> Symbol:
    """Rail symbol named after its net. style: VDD (bar), GND (ground), or FLAG (PWR_FLAG)."""
    src = {"VDD": "VDD", "GND": "GND", "FLAG": "PWR_FLAG"}[style]
    node = from_kicad("power", src, new_name=net if style != "FLAG" else "PWR_FLAG")
    for c in node:
        if isinstance(c, list) and c and c[0] == "symbol":
            for p in find(c, "pin"):
                get(p, "name")[1] = Q(net if style != "FLAG" else "pwr")
    return finalize(net, node, "#FLG" if style == "FLAG" else "#PWR", power=True)
