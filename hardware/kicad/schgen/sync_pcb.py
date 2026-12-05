"""Bring hockey_sensor.kicad_pcb in line with the regenerated schematic.

Connectivity is unchanged; only *names* move:
  * net names   ("/VDD_1V8" -> "VDD_1V8", "/DECD" -> "/MCU/DECD", unconnected-(...) pin names)
  * F.Fab Value  ("4.7k_I2C0_SDA" -> "4.7k")

The mapping comes from a fresh netlist export, matched pad-by-pad, so it is exact. Run after
`python3 -m schgen.build`, then check with
`kicad-cli pcb drc --schematic-parity hockey_sensor.kicad_pcb` (expects 0 parity issues).

    python3 -m schgen.sync_pcb [--pcb hockey_sensor.kicad_pcb]
"""

from __future__ import annotations

import argparse
import json
import re
import tempfile
from pathlib import Path

from .build import HERE, KICAD_DIR, _cli
from .sexpr import find, get, parse, val


def new_pin_nets(sch: Path) -> dict[tuple[str, str], str]:
    with tempfile.TemporaryDirectory() as td:
        out = Path(td) / "n.net"
        r = _cli("sch", "export", "netlist", "-o", str(out), str(sch))
        if r.returncode:
            raise SystemExit(r.stdout + r.stderr)
        net = parse(out.read_text())
    pin_net = {}
    for n in find(get(net, "nets"), "net"):
        for nd in find(n, "node"):
            pin_net[(str(val(nd, "ref")), str(val(nd, "pin")))] = str(val(n, "name"))
    return pin_net


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--pcb", default=str(KICAD_DIR / "hockey_sensor.kicad_pcb"))
    a = ap.parse_args(argv)
    pcb_path = Path(a.pcb)
    text = pcb_path.read_text(encoding="utf-8")
    pin_net = new_pin_nets(KICAD_DIR / "hockey_sensor.kicad_sch")

    # pad-by-pad: old PCB net name -> new schematic net name
    pcb = parse(text)
    rename: dict[str, str] = {}
    for fp in find(pcb, "footprint"):
        ref = next(str(p[2]) for p in find(fp, "property") if p[1] == "Reference")
        for pad in find(fp, "pad"):
            n = get(pad, "net")
            if n is None or str(pad[1]) == "":
                continue
            old, new = str(n[-1]), pin_net.get((ref, str(pad[1])))
            if new is None:
                raise SystemExit(f"{ref} pad {pad[1]} has no schematic pin")
            if rename.setdefault(old, new) != new:
                raise SystemExit(f"net {old} maps to both {rename[old]} and {new}: connectivity differs")
    if len(set(rename.values())) != len(rename):
        raise SystemExit("two PCB nets would merge: connectivity differs")

    n_net = 0
    for old, new in rename.items():
        if old == new:
            continue
        pat = re.compile(r'\(net "' + re.escape(old) + r'"\)')
        text, k = pat.subn(f'(net "{new}")', text)
        n_net += k
    # leftover references (e.g. zone net names) use the same quoted form inside (net ...)
    data = json.loads((HERE / "design_data.json").read_text())
    n_val = 0
    for old, new in sorted({(c["value_legacy"], c["value"]) for c in data.values()}):
        if old == new:
            continue
        text, k = re.subn(r'\(property "Value" "' + re.escape(old) + r'"', f'(property "Value" "{new}"', text)
        n_val += k
    pcb_path.write_text(text, encoding="utf-8")
    print(f"renamed {sum(o != n for o, n in rename.items())} nets ({n_net} references), {n_val} values")


if __name__ == "__main__":
    main()
