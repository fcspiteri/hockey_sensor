"""Build the hierarchical hockey_sensor schematic and verify it against the golden netlist.

    python3 -m schgen.build [--out DIR] [--no-verify]

Run from hardware/kicad. Writes hockey_sensor.kicad_sch (overview / block diagram) plus one
sub-sheet per function, and HKS.kicad_sym. With kicad-cli available it then
  1. upgrades the files to the installed KiCad's native format,
  2. exports a netlist and checks every pin lands on the same net as design_data.json,
  3. runs ERC and prints a summary.
"""

from __future__ import annotations

import argparse
import collections
import json
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

from .engine import Design, Project
from .parts import build_parts, catalog_parts
from .sexpr import Q, dumps, find, get, parse, val
from .sheets import sheet_mcu, sheet_power, sheet_sensors, sheet_storage_ui

HERE = Path(__file__).resolve().parent
KICAD_DIR = HERE.parent
KICAD_CLI = os.environ.get("KICAD_CLI", shutil.which("kicad-cli")
                           or "/Applications/KiCad/KiCad.app/Contents/MacOS/kicad-cli")

SUBSHEETS = [
    # name, file, title, builder, block-diagram blurb
    ("Power", "power.kicad_sch", "Power: USB-C input, nPM1300 PMIC, battery, button", sheet_power,
     ["USB-C + ESD", "nPM1300 charger / fuel gauge", "BUCK1 1.8 V  BUCK2 3.0 V", "LiPo 450 mAh, SW1 ship-mode"]),
    ("MCU", "mcu.kicad_sch", "MCU: nRF5340 SoC, clocks, RF match, SWD", sheet_mcu,
     ["nRF5340 (app + net core)", "BLE 5.3, USB FS device", "32 MHz + 32.768 kHz XTAL", "RF Tee match + chip antenna"]),
    ("Sensors", "sensors.kicad_sch", "Sensors: IMU, high-g accel, barometer, magnetometer", sheet_sensors,
     ["LSM6DSOX 6-DoF IMU", "ADXL372 200 g (DNP)", "LPS22DF barometer", "MMC5983MA magnetometer @ 3.0 V"]),
    ("Storage_UI", "storage_ui.kicad_sch", "Storage + UI: SPI NAND, status LEDs, mechanical", sheet_storage_ui,
     ["MX35UF 1 Gbit SPI NAND", "Green / red status LEDs", "Fiducials, M1.4 holes"]),
]


def build(out_dir: Path) -> Project:
    data = json.loads((HERE / "design_data.json").read_text())
    design = Design(data)
    proj = Project(design, date="2026-12-05", rev="1.1.0", company="hockey_sensor")
    P = build_parts()

    root = proj.sheet("Root", "hockey_sensor.kicad_sch",
                      "hockey_sensor - Chest-worn player tracker: overview & block diagram", "1")
    subs = []
    for i, (name, fn, title, fn_build, blurb) in enumerate(SUBSHEETS, start=2):
        sh = proj.sheet(name, fn, title, str(i), "A4" if name == "Storage_UI" else "A3")
        subs.append((sh, fn_build, blurb))

    # pass 1: place everything so we know which nets cross sheets
    for sh, fn_build, _ in subs:
        fn_build(sh, P)
    proj.compute_multi_sheet_nets()
    for sh, _, _ in subs:
        sh.autoconnect()

    draw_overview(root, [(s, b) for s, _, b in subs])

    out_dir.mkdir(parents=True, exist_ok=True)
    for sh in proj.sheets:
        (out_dir / sh.filename).write_text(sh.emit(), encoding="utf-8")
    write_library(proj, out_dir / "HKS.kicad_sym")
    return proj


# ----------------------------------------------------------------------------- overview
def draw_overview(root, subs):
    root.comments = ["Double-click a block to open its sheet.",
                     "VBUS 5 V -> nPM1300 -> VDD_1V8 (BUCK1), VDD_3V0 (BUCK2)",
                     "Net names end in the nRF5340 GPIO, e.g. SPI4_SCK_P0.08"]
    by = {s.name: (s, b) for s, b in subs}
    W, H = 80, 50
    pos = {"Power": (40, 110), "MCU": (170, 105), "Sensors": (310, 45), "Storage_UI": (310, 165)}
    for name, (x, y) in pos.items():
        sh, blurb = by[name]
        h = H + (15 if name == "MCU" else 0)
        root.child(sh, x, y, W, h)
        for i, ln in enumerate(blurb):
            root.text(ln, x + 3, y + 10 + i * 4.5, size=1.5)

    root.text("hockey_sensor - system block diagram", 20, 22, size=4, bold=True)
    root.text("Chest-worn indoor hockey player tracker. No GPS, no external anchors: IMU + baro + mag dead-reckoning, "
              "logged to NAND, offloaded over BLE / USB.", 20, 30, size=1.8)

    # external things
    def ext(x, y, w, h, title, sub=""):
        root.rect(x, y, x + w, y + h, width=0.3, style="dash")
        root.text(title, x + 2, y + 5, size=1.6, bold=True)
        if sub:
            root.text(sub, x + 2, y + 9.5, size=1.27, italic=True)

    ext(40, 60, 50, 14, "USB-C host / charger", "5 V, USB 2.0 FS")
    ext(40, 185, 50, 14, "LiPo 502535", "3.7 V 450 mAh + NTC")
    ext(185, 50, 50, 14, "2.4 GHz chip antenna", "BLE 5.3 to phone / hub")
    ext(185, 195, 50, 14, "SWD debug (TC2050)", "factory programming")

    # arrows
    A = root.arrow
    A(65, 74, 65, 109, both=True); root.text("VBUS, D+/D-, CC", 67, 92, size=1.4)
    A(65, 185, 65, 161, both=True); root.text("VBAT, NTC", 67, 175, size=1.4)
    A(210, 64, 210, 104, both=True); root.text("RF_ANT_FEED (50 ohm)", 212, 85, size=1.4)
    A(210, 195, 210, 171); root.text("SWDIO, SWDCLK, nRESET", 212, 186, size=1.4)
    A(120, 120, 169, 120); root.text("VDD_1V8, VBUSOUT", 123, 118, size=1.4)
    A(169, 132, 120, 132, both=True); root.text("PMIC I2C (TWIM2) 0x6B", 123, 130, size=1.4)
    A(120, 144, 169, 144); root.text("USB D+/D-, PMIC_INT, BTN", 123, 142, size=1.4)
    A(250, 115, 309, 70, both=True)
    for i, t in enumerate(["SPIM4: IMU, 10 MHz", "SPIM1: high-g, 8 MHz", "TWIM0: baro + mag, 400 kHz",
                           "6 sensor interrupts"]):
        root.text(t, 262, 82 + i * 4, size=1.4)
    A(250, 160, 309, 190, both=True)
    root.text("SPIM3 on QSPI pins: NAND", 262, 168, size=1.4)
    root.text("LED gates P1.07 / P1.08", 262, 172, size=1.4)
    # power distribution bus: Power feeds the bus, the bus feeds everyone else
    root.line([(80, 161), (80, 232), (395, 232)], width=0.6)
    for x, ytop in ((245, 171), (350, 216), (395, 96)):
        A(x, 232, x, ytop, width=0.6)
    root.text("VDD_1V8 (BUCK1)  +  VDD_3V0 (BUCK2)  power distribution", 160, 230, size=1.5, bold=True)

    # bus / address table, one text item per column so it lines up
    cols = [20, 40, 58, 100, 160]
    rows = [
        ("Bus", "Silicon", "nRF5340 pins", "Device(s)", "Speed / address"),
        ("SPIM4", "ID 10", "P0.08-P0.11", "U3 LSM6DSOX IMU", "10 MHz"),
        ("SPIM1", "ID 9", "P0.19-P0.22", "U4 ADXL372 (DNP)", "8 MHz"),
        ("TWIM0", "ID 8", "P1.02 / P1.03", "U6 LPS22DF, U5 MMC5983MA", "0x5D, 0x30 @ 400 kHz"),
        ("TWIM2", "ID 11", "P0.23 / P0.24", "U2 nPM1300", "0x6B @ 400 kHz"),
        ("SPIM3", "ID 12", "P0.13-P0.18", "U7 MX35UF1G24AD NAND", "8 MHz, 1-bit"),
        ("USBD", "-", "D+ / D-", "J1 USB-C", "12 Mbps FS"),
    ]
    root.text("Bus map", 20, 243, size=1.8, bold=True)
    for r, cells in enumerate(rows):
        for c, cell in enumerate(cells):
            root.text(cell, cols[c], 248 + r * 3.4, size=1.35, bold=(r == 0))


# ------------------------------------------------------------------------------ library
def write_library(proj: Project, path: Path):
    lib = ["kicad_symbol_lib", ["version", 20231120], ["generator", Q("kicad_symbol_editor")],
           ["generator_version", Q("8.0")]]
    syms = {**catalog_parts(), **proj.lib}
    for name in sorted(syms):
        sym = syms[name]
        node = list(sym.node)
        node[1] = Q(name)
        lib.append(node)
    path.write_text(dumps(lib) + "\n", encoding="utf-8")


# ----------------------------------------------------------------------------- verify
def _cli(*args) -> subprocess.CompletedProcess:
    return subprocess.run([KICAD_CLI, *args], capture_output=True, text=True)


def upgrade(out_dir: Path, proj: Project):
    for sh in proj.sheets:
        r = _cli("sch", "upgrade", str(out_dir / sh.filename))
        if r.returncode:
            print(r.stdout, r.stderr)
    r = _cli("sym", "upgrade", str(out_dir / "HKS.kicad_sym"))
    if r.returncode:
        print(r.stdout, r.stderr)


def verify(out_dir: Path) -> bool:
    golden = json.loads((HERE / "design_data.json").read_text())
    with tempfile.TemporaryDirectory() as td:
        net_path = Path(td) / "out.net"
        r = _cli("sch", "export", "netlist", "-o", str(net_path), str(out_dir / "hockey_sensor.kicad_sch"))
        if r.returncode:
            print(r.stdout, r.stderr)
            return False
        net = parse(net_path.read_text())
    ok = True
    got_nets = collections.defaultdict(set)
    pin_net = {}
    for n in find(get(net, "nets"), "net"):
        name = str(val(n, "name"))
        for nd in find(n, "node"):
            key = (str(val(nd, "ref")), str(val(nd, "pin")))
            got_nets[name].add(key)
            pin_net[key] = name
    # component properties must survive the redraw too
    for c in find(get(net, "components"), "comp"):
        ref = str(val(c, "ref"))
        props = {str(p[1][1]): (str(p[2][1]) if len(p) > 2 else "") for p in find(c, "property")}
        g = golden.get(ref)
        if g is None:
            ok = False
            print(f"EXTRA component {ref}")
            continue
        got = {"value": str(val(c, "value")), "footprint": str(val(c, "footprint")),
               "mpn": props.get("MPN", ""), "manufacturer": props.get("Manufacturer", ""),
               "dnp": "dnp" in props}
        want = {k: g[k] for k in ("value", "footprint", "mpn", "manufacturer", "dnp")}
        if got != want:
            ok = False
            print(f"PROPS  {ref}: got {got} want {want}")
    want_nets = collections.defaultdict(set)
    for ref, c in golden.items():
        for pin, nname in c["pins"].items():
            if nname:
                want_nets[nname].add((ref, pin))
    # every golden net must be exactly one netlist net with the same members
    rename = {}
    for wname, members in want_nets.items():
        got = {pin_net.get(m) for m in members}
        if len(got) != 1 or None in got:
            ok = False
            print(f"SPLIT  {wname}: {sorted(got, key=str)}")
            continue
        g = got.pop()
        if got_nets[g] != members:
            ok = False
            print(f"MERGE  {wname} -> {g}: extra {sorted(got_nets[g] - members)}")
        rename[wname] = g
    for ref, c in golden.items():
        for pin, nname in c["pins"].items():
            if nname is None:
                g = pin_net.get((ref, pin))
                if g is None or len(got_nets[g]) != 1:
                    ok = False
                    print(f"NC pin {ref}.{pin} got connected to {g}")
    missing = {(r, p) for r, c in golden.items() for p in c["pins"]} - set(pin_net)
    if missing:
        ok = False
        print("MISSING pins:", sorted(missing))
    verify.rename = rename  # old net name -> new net name (used to sync the PCB)
    print(f"netlist check: {'PASS' if ok else 'FAIL'}  ({len(want_nets)} nets, "
          f"{sum(len(c['pins']) for c in golden.values())} pins)")
    return ok


def erc(out_dir: Path) -> dict:
    with tempfile.TemporaryDirectory() as td:
        rep = Path(td) / "erc.json"
        _cli("sch", "erc", "--format", "json", "--severity-all", "-o", str(rep), str(out_dir / "hockey_sensor.kicad_sch"))
        d = json.loads(rep.read_text())
    c = collections.Counter()
    details = []
    for s in d.get("sheets", []):
        for v in s["violations"]:
            c[(v["severity"], v["type"])] += 1
            details.append((s["path"], v["severity"], v["type"], v["description"],
                            "; ".join(i["description"] for i in v.get("items", []))))
    print("ERC:", dict(c) or "clean")
    return {"summary": c, "details": details}


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(KICAD_DIR))
    ap.add_argument("--no-verify", action="store_true")
    ap.add_argument("--erc-details", action="store_true")
    a = ap.parse_args(argv)
    out = Path(a.out)
    proj = build(out)
    if a.no_verify or not Path(KICAD_CLI).exists():
        return 0
    upgrade(out, proj)
    ok = verify(out)
    res = erc(out)
    if a.erc_details:
        for d in res["details"]:
            print("  ", *d)
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
