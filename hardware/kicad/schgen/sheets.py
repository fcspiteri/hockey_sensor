"""Sheet layouts. Coordinates are in mm, y grows downward.

Conventions used on every sheet:
* signal flow left -> right; supplies point up, ground points down
* local support parts (decoupling, regulators, crystals, RF match, pull-ups, LED drivers)
  are wired straight to the pins they serve, and the wire carries the original net name
* buses and inter-sheet signals use labels whose names include the nRF5340 GPIO
* each functional group sits in a dashed, titled box with a one-line explanation
"""

from __future__ import annotations

from .parts import catalog_parts
from .engine import POWER_NETS, Placed, Sheet, snap
from .symbols import G


# ============================================================================ helpers
def _flip(sh: Sheet, ref: str) -> bool:
    d = sh.project.design
    n1, n2 = d.net(ref, "1"), d.net(ref, "2")
    return (n2 in POWER_NETS and n2 != "GND") or n1 == "GND"


def vpart(sh: Sheet, sym, ref: str, x: float, y: float, **kw):
    """2-pin part standing vertically: supply on top, ground at the bottom."""
    return sh.place(ref, sym, x, y, 180 if _flip(sh, ref) else 0, **kw)


def row(sh: Sheet, sym, refs, x0: float, y: float, pitch: float = 7.62, **kw):
    for i, r in enumerate(refs):
        vpart(sh, sym, r, x0 + i * pitch, y, **kw)


def at_pin(sh: Sheet, ref: str, sym, pin: str, x: float, y: float, rot: int = 0, unit: int = 1, **kw):
    """Place a symbol so that `pin` lands exactly on (x, y)."""
    px, py, _ = Placed(ref, sym, 0, 0, rot, unit).pin_geom(pin)
    return sh.place(ref, sym, x - px, y - py, rot, unit, **kw)


def hang(sh: Sheet, sym, ref: str, x: float, y: float) -> str:
    """Hang a vertical 2-pin part below (x, y); returns the pin number now sitting on (x, y)."""
    top = "2" if _flip(sh, ref) else "1"
    at_pin(sh, ref, sym, top, x, y, 180 if top == "2" else 0)
    sh.mark(ref, top)
    return top


def stand(sh: Sheet, sym, ref: str, x: float, y: float, signal_pin: str = "1") -> None:
    """Stand a vertical 2-pin part on (x, y) with `signal_pin` at the bottom (pull-up style)."""
    other = "2" if signal_pin == "1" else "1"
    rot = 180 if signal_pin == "1" else 0
    at_pin(sh, ref, sym, signal_pin, x, y, rot)
    sh.mark(ref, signal_pin)
    del other


def out(sh: Sheet, ref: str, pin: str, length: float):
    """Wire straight out of a pin; returns (end_x, end_y, dx)."""
    x, y, (dx, dy) = sh.find(ref, pin).pin_geom(pin)
    ex, ey = snap(x + dx * length), snap(y + dy * length)
    sh.wire((x, y), (ex, ey))
    sh.mark(ref, pin)
    return ex, ey, dx


def name_wire(sh: Sheet, ref: str, pin: str, x: float, y: float, toward_pin: int):
    """Put the pin's net name on a horizontal wire, text running toward the pin."""
    net = sh.project.design.net(ref, pin)
    sh.net_label(net, x, y, (toward_pin, 0))


def decap_on_pin(sh: Sheet, P, ic: str, pin: str, cap: str, dist: float = 12.7, named: bool = True):
    ex, ey, dx = out(sh, ic, pin, dist)
    hang(sh, P["C"], cap, ex, ey)
    if named:
        name_wire(sh, ic, pin, ex - dx * 1.27, ey, -dx)
    return ex, ey


def pullup_on_pin(sh: Sheet, P, ic: str, pin: str, res: str, at: float = 7.62, length: float = 12.7):
    """Pin -> wire with a pull-up standing on it, net label at the far end."""
    ex, ey, dx = out(sh, ic, pin, length)
    rx = snap(sh.pin_xy(ic, pin)[0] + dx * at)
    sig = "1" if sh.project.design.net(res, "2") in POWER_NETS else "2"
    stand(sh, P["R"], res, rx, ey, sig)
    sh.junction(rx, ey)
    net = sh.project.design.net(ic, pin)
    sh.net_label(net, ex, ey, (dx, 0), "input")


def flag(sh: Sheet, net: str, x: float, y: float):
    """Rail symbol + PWR_FLAG joined by a short wire (tells ERC the rail is driven)."""
    x, y = snap(x), snap(y)
    if net == "GND":
        sh.power("GND", x, y, (0, 1))
        sh.wire((x, y), (x, y - 2.54))
        sh.pwr_flag(x, y - 2.54)
    else:
        sh.power(net, x, y, (0, -1))
        sh.wire((x, y), (x, y + 2.54))
        sh.pwr_flag(x, y + 2.54, 180)


def note(sh: Sheet, x, y, lines, size=1.27, **kw):
    for i, ln in enumerate(lines):
        sh.text(ln, x, y + i * (size * 1.7), size=size, **kw)


def tag(sh: Sheet, s: str, x, y):
    sh.text(s, x, y, size=1.5, bold=True)


# ============================================================================ POWER
def sheet_power(sh: Sheet, P):
    sh.comments = ["USB-C -> nPM1300 -> BUCK1 1.8 V + BUCK2 3.0 V",
                   "PMIC I2C = TWIM2 (contract 'TWIM1'), 0x6B, 400 kHz",
                   "Charge current 225 mA set over I2C"]

    # ---- USB-C input & protection -------------------------------------------------
    sh.box(15, 15, 150, 120, "USB-C input & protection",
           "USB 2.0 FS device. 5.1k Rd on CC1/CC2 = sink. ESD clamp next to the connector.")
    sh.place("J1", P["USB_C"], 38, 55)
    sh.place("U10", P["TPD4E05U06"], 112, 57.15)
    for i, r in enumerate(["R3", "R4"]):
        hang(sh, P["R"], r, 112 + i * 15.24 - 7.62, 88)
        sh.net_label(sh.project.design.net(r, "1"), 112 + i * 15.24 - 7.62, 88, (1, 0))
    tag(sh, "CC sink pull-downs", 98, 82)
    sh.place("D1", P["D_TVS"], 30, 100, 270)
    vpart(sh, P["C"], "C19", 44, 100)
    note(sh, 20, 113, ["D1 (TVS) + C19 clamp VBUS hot-plug transients ahead of the PMIC (22 V OVP)."])

    # ---- Battery ----------------------------------------------------------------------
    sh.box(15, 130, 150, 195, "Battery",
           "502535 3.7 V 450 mAh LiPo, built-in protection PCM and 10k NTC (soldered to pads)")
    sh.place("BT1", P["Battery"], 45, 162)
    vpart(sh, P["R_NTC"], "RT1", 120, 165, hlabel=True)
    note(sh, 100, 180, ["RT1: optional on-board NTC (DNP)", "if the pack has no thermistor."])

    # ---- Button / ship-mode -------------------------------------------------------------
    sh.box(15, 205, 150, 275, "User button / ship mode",
           "SW1 pulls SHPHLD low (wake / ship-mode). D2 lets the MCU read the same button.")
    at_pin(sh, "SW1", P["SW_Push"], "1", 35, 238, 270)
    sx, sy = sh.pin_xy("SW1", "1")
    node = (sx, sy - 7.62)
    sh.wire((sx, sy), node)
    sh.wire(node, (sx - 7.62, node[1]))
    sh.net_label("PMIC_SHPHLD", sx - 7.62, node[1], (-1, 0))
    at_pin(sh, "D2", P["D_Schottky"], "1", sx + 12.7, node[1])
    sh.wire(node, sh.pin_xy("D2", "1"))
    sh.junction(*node)
    ax, ay = sh.pin_xy("D2", "2")
    b = (ax + 12.7, ay)
    sh.wire((ax, ay), b, (b[0] + 12.7, ay))
    stand(sh, P["R"], "R14", b[0], ay, "1")
    sh.junction(*b)
    sh.net_label("BTN_USER_N_P1.06", b[0] + 12.7, ay, (1, 0), "output")
    sh.mark("SW1", "1"); sh.mark("D2", "1", "2")
    note(sh, 20, 260, ["SHPHLD idles at VBAT (up to 4.35 V): D2 is reverse-biased, so the 1.8 V GPIO is safe.",
                       "Pressed: D2 conducts and P1.06 reads low (Vf ~0.2 V)."])

    # ---- PMIC -------------------------------------------------------------------------
    sh.box(160, 15, 405, 228, "Charger / PMIC  (nPM1300)",
           "BUCK1 = 1.8 V system rail.  BUCK2 = 3.0 V magnetometer + status-LED rail.")
    sh.place("U2", P["nPM1300"], 235, 105)
    # CC links to the PMIC's own Rd + charger detection. Fitted as built: R3/R4 (fallback, original
    # behaviour). Swap the DNP flags to R3/R4 to let the nPM1300 detect the charger type instead.
    for i, r in enumerate(["R20", "R21"]):
        sh.place(r, catalog_parts()["R_0R_0402"], 190.5, 38.1 + i * 10.16, 90)
    tag(sh, "CC to PMIC (DNP, see DESIGN_CHANGES.md #5)", 172, 30)

    def buck(sw_pin, vout_pin, vset_pin, Lref, Cref, Rref, rail, title):
        sx, sy = sh.pin_xy("U2", sw_pin)
        vx, vy = sh.pin_xy("U2", vout_pin)
        at_pin(sh, Lref, P["L"], "1", sx + 15.24, sy, 90)
        l1, l2 = sh.pin_xy(Lref, "1"), sh.pin_xy(Lref, "2")
        sh.wire((sx, sy), l1)
        name_wire(sh, "U2", sw_pin, sx + 1.27, sy, 1)
        nx = l2[0] + 7.62
        sh.wire(l2, (nx, sy))
        sh.wire((vx, vy), (nx, vy), (nx, sy))
        cx = nx + 10.16
        sh.wire((nx, sy), (cx, sy))
        hang(sh, P["C"], Cref, cx, sy)
        sh.power(rail, nx, sy, (0, -1))
        sh.junction(nx, sy)
        sh.mark("U2", sw_pin, vout_pin); sh.mark(Lref, "1", "2")
        # VSET resistor hangs off its pin
        ex, ey, _ = out(sh, "U2", vset_pin, 12.7)
        hang(sh, P["R"], Rref, ex, ey)
        name_wire(sh, "U2", vset_pin, sx + 1.27, ey, 1)
        tag(sh, title, cx + 5, sy + 2)

    buck("3", "1", "17", "L1", "C20", "R1", "VDD_1V8", "BUCK1  1.8 V")
    buck("5", "32", "16", "L2", "C21", "R2", "VDD_3V0", "BUCK2  3.0 V")
    note(sh, 300, 150, ["VSETn resistor -> VOUTn (read at power-on)", "  R1  47k -> 1.8 V", "  R2 150k -> 3.0 V"])

    tag(sh, "Bulk capacitors", 170, 178)
    row(sh, P["C"], ["C29", "C30"], 175, 192, 12.7)
    vpart(sh, P["C"], "C31", 200, 192, hlabel=True)
    tag(sh, "PMIC I2C pull-ups (1.8 V)", 250, 178)
    row(sh, P["R"], ["R7", "R8"], 258, 192, 35.56, hlabel=True)

    # ---- ERC flags ----------------------------------------------------------------------
    sh.box(160, 238, 282, 275, "Rail sources", "PWR_FLAGs tell ERC where each rail is driven")
    for i, net in enumerate(["VBUS_5V", "VBAT", "VDD_1V8", "VDD_3V0", "GND"]):
        flag(sh, net, 172 + i * 24, 262 if net != "GND" else 268)


# ============================================================================ MCU
def sheet_mcu(sh: Sheet, P):
    sh.comments = ["1.8 V Normal Voltage mode: VDD = VDDH = BUCK1",
                   "DC/DC on VREGMAIN + VREGRADIO (10 uH each)",
                   "HFXO 32 MHz; LFXO 32.768 kHz +/-20 ppm"]
    U = sh.place("U1", P["nRF5340"], 250, 145, hlabel=True)
    lx = sh.pin_xy("U1", "B2")[0]  # left pin column
    rx = sh.pin_xy("U1", "N1")[0]  # right pin column

    # USB decoupling
    decap_on_pin(sh, P, "U1", "B6", "C22")
    tag(sh, "USB", lx - 30, sh.pin_xy("U1", "B2")[1] + 1)
    # simple DECx caps
    for pin, cap in (("A13", "C26"), ("A23", "C1"), ("G31", "C2")):
        decap_on_pin(sh, P, "U1", pin, cap)
    tag(sh, "Regulator decoupling", lx - 52, sh.pin_xy("U1", "A13")[1] + 1)

    # DC/DC stages: DCCx -> 10 uH -> DECx (+4.7 uF)
    def dcdc(dec_pin, dcc_pin, Lref, Cref):
        x, y = sh.pin_xy("U1", dec_pin)
        sh.wire((x, y), (x - 22.86, y))
        hang(sh, P["C"], Cref, x - 22.86, y)
        at_pin(sh, Lref, P["L"], "2", x - 12.7, y, 180)
        sh.junction(x - 12.7, y)
        dx, dy = sh.pin_xy("U1", dcc_pin)
        lb = sh.pin_xy(Lref, "1")
        assert abs(lb[1] - dy) < 0.01, (Lref, lb, dy)
        sh.wire((dx, dy), lb)
        name_wire(sh, "U1", dec_pin, x - 21.59, y, 1)
        name_wire(sh, "U1", dcc_pin, x - 11.43, dy, 1)
        sh.mark("U1", dec_pin, dcc_pin); sh.mark(Lref, "1", "2")

    dcdc("A15", "B10", "L3", "C24")
    dcdc("A27", "A21", "L4", "C25")
    tag(sh, "DC/DC: VREGMAIN (L3), VREGRADIO (L4)", lx - 52, sh.pin_xy("U1", "A15")[1] - 2)

    # HFXO: crystal wired between XC1 and XC2
    x1, y1 = sh.pin_xy("U1", "C31")
    x2, y2 = sh.pin_xy("U1", "B30")
    at_pin(sh, "Y1", P["Crystal_GND24"], "1", x1 - 12.7, y1, 270,
           Reference=(-3.0, -5.6, 0, None), Value=(-12.0, -5.6, 0, None))
    sh.wire((x1, y1), sh.pin_xy("Y1", "1"))
    sh.wire((x2, y2), sh.pin_xy("Y1", "3"))
    name_wire(sh, "U1", "C31", x1 - 11.43, y1, 1)
    name_wire(sh, "U1", "B30", x1 - 11.43, y2, 1)
    sh.mark("U1", "C31", "B30"); sh.mark("Y1", "1", "3")
    tag(sh, "HFXO 32 MHz", lx - 33, y1 - 3)

    # RF: ANT -> shunt C28 (DNP) -> series C27 -> shunt L5 -> series L6 -> antenna
    ax, ay = sh.pin_xy("U1", "L31")
    n1 = ax - 7.62
    at_pin(sh, "C27", P["C"], "1", ax - 17.78, ay, 270)
    c27b = sh.pin_xy("C27", "2")
    sh.wire((ax, ay), sh.pin_xy("C27", "1"))
    hang(sh, P["C"], "C28", n1, ay)
    sh.junction(n1, ay)
    n2 = c27b[0] - 10.16
    at_pin(sh, "L6", P["L"], "1", n2 - 10.16, ay, 270)
    sh.wire(c27b, sh.pin_xy("L6", "1"))
    hang(sh, P["L"], "L5", n2, ay)
    sh.junction(n2, ay)
    l6b = sh.pin_xy("L6", "2")
    at_pin(sh, "A1", P["Antenna"], "1", l6b[0] - 17.78, ay)
    sh.wire(l6b, sh.pin_xy("A1", "1"))
    sh.net_label("RF_ANT_OUT", n1 - 1.27, ay, (-1, 0))
    sh.net_label("RF_MATCH_MID", c27b[0] - 1.27, ay, (-1, 0))
    sh.net_label("RF_ANT_FEED", l6b[0] - 1.27, ay, (-1, 0))
    sh.mark("U1", "L31"); sh.mark("C27", "1", "2"); sh.mark("L6", "1", "2"); sh.mark("A1", "1")
    tag(sh, "2.4 GHz match (50 ohm GCPW)", l6b[0] - 30, ay - 8)
    note(sh, l6b[0] - 30, ay + 18, ["Tee: C27 1.2 pF series, L5 2.7 nH shunt, L6 3.3 nH series.",
                                    "C28 = optional shunt for VNA tuning in the final housing (DNP).",
                                    "Keep the antenna corner copper-free on all 4 layers."])

    # SWD header wired straight across
    sx, sy = sh.pin_xy("U1", "AA31")
    at_pin(sh, "J2", P["TC2050"], "2", sx - 30.48, sy)
    for upin, jpin in (("AA31", "2"), ("W31", "4"), ("AC31", "10")):
        a, b = sh.pin_xy("U1", upin), sh.pin_xy("J2", jpin)
        sh.wire(a, b)
        name_wire(sh, "U1", upin, b[0] + 2.54, b[1], 1)
        sh.mark("U1", upin); sh.mark("J2", jpin)
    tag(sh, "SWD (Tag-Connect TC2050, no part fitted)", sx - 75, sy - 10)

    # LFXO on P0.00 / P0.01
    p0, p1 = sh.pin_xy("U1", "N1"), sh.pin_xy("U1", "R1")
    at_pin(sh, "Y2", P["Crystal"], "1", rx + 10.16, p0[1], 270)
    for upin, ypin, pt in (("N1", "1", p0), ("R1", "2", p1)):
        yp = sh.pin_xy("Y2", ypin)
        sh.wire(pt, yp, (yp[0] + 5.08, yp[1]))
        sh.net_label(sh.project.design.net("U1", upin), yp[0] + 5.08, yp[1], (1, 0))
        sh.mark("U1", upin); sh.mark("Y2", ypin)
    tag(sh, "LFXO 32.768 kHz", rx + 18, p0[1] + 4.5)

    # VDD decoupling bank
    sh.box(120, 15, 225, 55, "VDD decoupling", "100 nF per VDD ball group + 4.7 uF bulk, all at the SoC")
    row(sh, P["C"], ["C3", "C4", "C5", "C6", "C7", "C23"], 128, 40, 15.24)

    note(sh, 15, 255, [
        "Balls A25, AG31, B12, B26, D2, F2, G1, H2, J31, K2, T2 are N.C. in the nRF5340 PS;",
        "this board ties them to GND (drawn stacked under VSS). Harmless, but not required.",
    ], italic=True)


# ============================================================================ SENSORS
def sheet_sensors(sh: Sheet, P):
    sh.comments = ["SPIM4 10 MHz: U3 IMU.  SPIM1 8 MHz: U4 (DNP)",
                   "TWIM0 400 kHz: U6 0x5D (1.8 V), U5 0x30 (3.0 V)",
                   "U3/U4/U5 axes aligned to sensor frame S"]

    # ---- IMU --------------------------------------------------------------------
    sh.box(15, 15, 140, 110, "6-DoF IMU  (SPIM4, 10 MHz)",
           "4-wire SPI; SDx/SCx tied to VDDIO, aux pins open (ST DS12814)")
    sh.place("U3", P["LSM6DSOX"], 88, 62)
    pullup_on_pin(sh, P, "U3", "12", "R9", at=10.16, length=17.78)
    row(sh, P["C"], ["C8", "C9"], 110, 92, 12.7)

    # ---- High-g -------------------------------------------------------------------
    sh.box(147, 15, 272, 110, "High-g accel  (SPIM1, 8 MHz) - DNP",
           "High-g build only. Pins NOT yet checked vs ADI datasheet.")
    sh.place("U4", P["ADXL372"], 215, 60)
    pullup_on_pin(sh, P, "U4", "8", "R10", at=10.16, length=17.78)
    decap_on_pin(sh, P, "U4", "2", "C14", dist=10.16)
    row(sh, P["C"], ["C10"], 255, 95)

    # ---- Barometer --------------------------------------------------------------------
    sh.box(279, 15, 405, 110, "Barometer  (TWIM0 0x5D, 1.8 V)", "CS high = I2C mode; SA0 high = address 0x5D")
    sh.place("U6", P["LPS22DF"], 345, 55)
    row(sh, P["C"], ["C11"], 390, 40)
    tag(sh, "TWIM0 pull-ups, 1.8 V side", 285, 86)
    row(sh, P["R"], ["R5", "R6"], 292, 98, 40.64, hlabel=True)

    # ---- Magnetometer + level shifting ----------------------------------------------
    sh.box(15, 120, 285, 235, "Magnetometer  (TWIM0 0x30, 3.0 V domain)",
           "MMC5983MA needs 2.8-3.6 V, so its I2C (U8 PCA9306) and interrupt (U9) are shifted to 1.8 V.")
    sh.place("U5", P["MMC5983MA"], 65, 178)
    decap_on_pin(sh, P, "U5", "10", "C17", dist=10.16)
    row(sh, P["C"], ["C15", "C16"], 95, 140, 12.7)

    sh.place("U8", P["PCA9306"], 165, 170)
    vx, vy = sh.pin_xy("U8", "7")
    ex_, ey_ = sh.pin_xy("U8", "8")
    xb = vx + 7.62
    sh.wire((vx, vy), (xb, vy))
    sh.wire((ex_, ey_), (xb, ey_))
    sh.wire((xb, vy), (xb, ey_))
    stand(sh, P["R"], "R17", xb, vy, "1")
    xc = ex_ + 22.86
    sh.wire((xb, ey_), (xc, ey_))
    hang(sh, P["C"], "C18", xc, ey_)
    sh.junction(xb, ey_)
    sh.net_label("PCA9306_EN", xb + 1.27, ey_, (1, 0))
    sh.mark("U8", "7", "8")
    tag(sh, "3.0 V-side pull-ups", 125, 200)
    row(sh, P["R"], ["R15", "R16"], 130, 212, 38.1, hlabel=True)

    sh.place("U9", P["SN74AXC1T45"], 250, 185)
    row(sh, P["C"], ["C13"], 275, 160)
    note(sh, 225, 210, ["DIR = GND: B -> A", "U5 INT (3.0 V) -> P1.01 (1.8 V)"])

    # design-issue callout (found while redrawing) + pointer to U5
    sh.rect(292, 120, 405, 242, width=0.5, style="solid", fill=(255, 235, 235, 1))
    note(sh, 296, 128, [
        "DESIGN ISSUES FOUND DURING THE REDRAW",
        "(not fixed here: needs a netlist + PCB change)",
        "",
        "1. U5 MMC5983MA: I2C data on the wrong pin.",
        "   Pin 5 = SPI_SDO (output only) carries",
        "   I2C0_SDA_3V0; pin 16 SDA/SPI_SDI is open.",
        "   -> magnetometer cannot be read over I2C.",
        "   Fix: move I2C0_SDA_3V0 to pin 16,",
        "   leave pin 5 open.",
        "",
        "2. U5 CAP (pin 10): MEMSIC specifies a",
        "   >= 10 uF low-ESR cap; C17 is 100 nF.",
        "",
        "3. U8 VREF2/EN: TI reference uses 100 pF;",
        "   200k x 100 nF (C18) = ~20 ms enable delay.",
        "",
        "Source: MMC5983MA datasheet,",
        "'Pin Description: LGA Package'.",
    ], size=1.4)
    p5 = sh.pin_xy("U5", "5")
    sh.text("^ ISSUE 1: I2C SDA is on pin 5 (SPI_SDO);", 18, p5[1] + 24, size=1.5, bold=True, color=(200, 0, 0, 1))
    sh.text("  pin 16 (SDA/SPI_SDI) is unconnected. See note ->", 18, p5[1] + 27, size=1.5, bold=True,
            color=(200, 0, 0, 1))


# ============================================================================ STORAGE + UI
def sheet_storage_ui(sh: Sheet, P):
    sh.comments = ["NAND on QSPI pins via SPIM3, 8 MHz, 1-bit",
                   "LEDs on 3.0 V, low-side switched by Q1"]

    sh.box(10, 12, 140, 95, "Session storage  (1 Gbit SPI NAND)", "Contract bus 'QSPI' = SPIM3 in silicon")
    sh.place("U7", P["MX35UF"], 95, 60)
    pullup_on_pin(sh, P, "U7", "1", "R11", at=10.16, length=17.78)
    row(sh, P["C"], ["C12"], 125, 35)

    sh.box(150, 12, 287, 95, "Status LEDs",
           "3.0 V -> 1k -> LED -> N-FET -> GND.  100k pull-downs keep LEDs off in reset.")

    def led_chain(xc, rref, ldref, qunit, gate_pin, rg_ref, title):
        y0 = 38
        sh.place(rref, P["R"], xc, y0)                         # pin1 = 3V0 (top)
        r2 = sh.pin_xy(rref, "2")
        at_pin(sh, ldref, P["LED"], "1", xc, r2[1] + 2.54, 90)  # anode on top
        la, lk = sh.pin_xy(ldref, "1"), sh.pin_xy(ldref, "2")
        sh.wire(r2, la)
        d_pin = {1: "6", 2: "3"}[qunit]
        at_pin(sh, "Q1", P["Q_Dual"], d_pin, xc, lk[1] + 2.54, 0, unit=qunit)
        sh.wire(lk, sh.pin_xy("Q1", d_pin))
        gx, gy = sh.pin_xy("Q1", gate_pin)
        nx = gx - 7.62
        sh.wire((gx, gy), (nx, gy), (nx - 7.62, gy))
        hang(sh, P["R"], rg_ref, nx, gy)
        sh.junction(nx, gy)
        net = sh.project.design.net("Q1", gate_pin)
        sh.net_label(net, nx - 7.62, gy, (-1, 0), "input")
        sh.net_label(sh.project.design.net(ldref, "1"), xc, r2[1] + 1.27, (-1, 0))   # anode
        sh.net_label(sh.project.design.net(ldref, "2"), xc, lk[1] + 1.27, (-1, 0))   # cathode
        sh.mark(rref, "2"); sh.mark(ldref, "1", "2"); sh.mark("Q1", d_pin, gate_pin)
        sh.text(title, xc - 12, y0 - 10, size=1.5, bold=True)

    led_chain(195, "R18", "LD1", 1, "2", "R12", "Green - P1.07")
    led_chain(260, "R19", "LD2", 2, "5", "R13", "Red - P1.08")
    note(sh, 154, 90, ["LED footprint pad 1 = anode (reverse of the usual pad-1 = cathode):",
                       "confirm LED orientation with the assembler before ordering."], italic=True)

    sh.box(10, 105, 140, 150, "Mechanical", "Not electrically connected")
    for i, r in enumerate(["FID1", "FID2", "FID3"]):
        sh.place(r, P["Fiducial"], 22 + i * 16, 125)
    for i, r in enumerate(["MH1", "MH2", "MH3", "MH4"]):
        sh.place(r, P["MountingHole"], 22 + i * 16, 140)
