"""Part symbols for every component on the board.

Pin names come from the manufacturers' datasheets (see README_schematic.md for sources);
pin numbers are the HKS footprint pad numbers. Pin types are set so ERC is meaningful.
"""

from __future__ import annotations

from .symbols import (Symbol, add_hidden_stacked_pins, finalize, from_kicad, ic, set_pin_numbers)

PI, PO, IN, OUT, BI, PAS, OC = "power_in", "power_out", "input", "output", "bidirectional", "passive", "open_collector"


def _stock(lib, name, new, ref, desc=None, renumber=None, stack=None) -> Symbol:
    node = from_kicad(lib, name, new, ref, desc)
    if renumber:
        set_pin_numbers(node, renumber)
    for base, extra in (stack or {}).items():
        add_hidden_stacked_pins(node, base, extra)
    return finalize(new, node, ref)


def _orderable(base: Symbol, name: str, value: str, footprint: str, mpn: str, manufacturer: str,
               lcsc: str, description: str) -> Symbol:
    """A copy of a generic passive symbol with one real, orderable part's fields filled in."""
    from .sexpr import Q, find
    from .symbols import _prop

    node = from_kicad("Device", str(base.node[1]), name, base.ref_prefix, description)
    for p in find(node, "property"):
        if p[1] == "Value":
            p[2] = Q(value)
        elif p[1] == "Footprint":
            p[2] = Q(footprint)
    at = len(node) - next(i for i, c in enumerate(reversed(node)) if isinstance(c, list) and c[0] == "property")
    node[at:at] = [_prop(k, v, 0, 0, hide=True) for k, v in
                   (("MPN", mpn), ("Manufacturer", manufacturer), ("LCSC", lcsc))]
    return finalize(name, node, base.ref_prefix)


def catalog_parts() -> dict[str, Symbol]:
    """Orderable parts kept in HKS.kicad_sym even when no sheet uses them yet.

    Place one with Add Symbol (A) and every field is already filled in.
    """
    S = build_parts()
    parts = [
        _orderable(S["R"], "R_0R_0402", "0R", "HKS:R_0402_1005Metric", "0402WGF0000TCE", "UNI-ROYAL",
                   "C17168", "0 Ω jumper, 0402, 1/16 W (UNI-ROYAL 0402WGF0000TCE, LCSC C17168)"),
        _orderable(S["C"], "C_1u_0402", "1u 25V", "HKS:C_0402_1005Metric", "CL05A105KA5NQNC", "Samsung",
                   "C52923", "1 µF 25 V X5R ±10 %, 0402 (Samsung CL05A105KA5NQNC, LCSC C52923)"),
        _orderable(S["C"], "C_100p_0402", "100p 50V C0G", "HKS:C_0402_1005Metric", "0402CG101J500NT", "FH",
                   "C1546", "100 pF 50 V C0G ±5 %, 0402 (FH 0402CG101J500NT, LCSC C1546)"),
    ]
    return {p.name: p for p in parts}


def build_parts() -> dict[str, Symbol]:
    S: dict[str, Symbol] = {}

    # ------------------------------------------------------------------ passives
    S["R"] = _stock("Device", "R", "R", "R", "Resistor")
    S["C"] = _stock("Device", "C", "C", "C", "Unpolarized capacitor")
    S["L"] = _stock("Device", "L", "L", "L", "Inductor")
    S["R_NTC"] = _stock("Device", "Thermistor_NTC", "Thermistor_NTC", "RT", "10k NTC thermistor")
    # HKS LED footprint: pad 1 = anode, pad 2 = cathode (stock symbol is 1=K, 2=A)
    S["LED"] = _stock("Device", "LED", "LED_A1K2", "LD", "LED (pad 1 = anode, pad 2 = cathode)",
                      renumber={"1": "__K", "2": "1"})
    set_pin_numbers(S["LED"].node, {"__K": "2"})
    S["LED"] = finalize("LED_A1K2", S["LED"].node, "LD")
    S["D_Schottky"] = _stock("Device", "D_Schottky", "D_Schottky", "D", "Schottky diode (1 = K, 2 = A)")
    S["D_TVS"] = _stock("Device", "D_Zener", "D_TVS_Uni", "D", "Unidirectional TVS (1 = K, 2 = A)")
    S["Crystal_GND24"] = _stock("Device", "Crystal_GND24", "Crystal_GND24", "Y", "Crystal, 4-pad, pads 2/4 = case GND")
    S["Crystal"] = _stock("Device", "Crystal", "Crystal", "Y", "Crystal, 2-pad")
    S["SW_Push"] = _stock("Switch", "SW_Push", "SW_Push_4pad", "SW",
                          "Tactile switch, 4 pads (1,2 = terminal A; 3,4 = terminal B)",
                          renumber={"2": "3"}, stack={"1": ["2"], "3": ["4"]})
    S["Fiducial"] = _stock("Mechanical", "Fiducial", "Fiducial", "FID", "Fiducial mark")
    S["MountingHole"] = _stock("Mechanical", "MountingHole", "MountingHole", "MH", "Mounting hole (NPTH)")

    # ------------------------------------------------------------------ MCU
    gpio = [
        ("N1", "P0.00/XL1"), None, None, ("R1", "P0.01/XL2"), None, ("W1", "P0.02/NFC1"), ("AA1", "P0.03/NFC2"),
        ("V2", "P0.04/AIN0"), ("Y2", "P0.05/AIN1"), ("AB2", "P0.06/AIN2"), ("AD2", "P0.07/AIN3"),
        ("AH2", "P0.08/SCK/TRACEDATA3"), ("AJ1", "P0.09/MOSI/TRACEDATA2"), ("AK2", "P0.10/MISO/TRACEDATA1"),
        ("AK4", "P0.11/CSN/TRACEDATA0"), ("AK6", "P0.12/DCX/TRACECLK"), ("AL5", "P0.13/QSPI_IO0"),
        ("AK8", "P0.14/QSPI_IO1"), ("AK10", "P0.15/QSPI_IO2"), ("AL9", "P0.16/QSPI_IO3"),
        ("AK12", "P0.17/QSPI_SCK"), ("AK14", "P0.18/QSPI_CSN"), ("AL13", "P0.19"), ("AK16", "P0.20"),
        ("AL15", "P0.21"), ("AK18", "P0.22"), ("AK20", "P0.23"), ("AL27", "P0.24"), ("AK28", "P0.25/AIN4"),
        ("AL29", "P0.26/AIN5"), ("AK30", "P0.27/AIN6"), ("AE31", "P0.28/AIN7"), ("U31", "P0.29"),
        ("B24", "P0.30"), ("B22", "P0.31"), None,
        ("M2", "P1.00"), ("P2", "P1.01"), ("AE1", "P1.02/TWI"), ("AF2", "P1.03/TWI"), ("AL19", "P1.04"),
        ("AK22", "P1.05"), ("AL21", "P1.06"), ("AK24", "P1.07"), ("AL23", "P1.08"), ("AK26", "P1.09"),
        ("R31", "P1.10"), ("B20", "P1.11"), ("B18", "P1.12"), ("A17", "P1.13"), ("B16", "P1.14"),
        ("B14", "P1.15"),
    ]
    S["nRF5340"] = ic(
        "nRF5340-QKAA", "U",
        top=[(["A19", "AC1", "AG1", "AJ31", "AL11", "AL17", "AL25", "AL3", "AL7", "B28", "B8", "C1",
               "E31", "L1", "N31", "U1"], "VDD", PI), ("E1", "VDDH", PI), ("A5", "VBUS", PI)],
        left=[("B2", "D+", BI), ("B4", "D-", BI), ("B6", "DECUSB", PAS), None, None, None, None,
              ("A13", "DECA", PAS), None, None, None, None,
              ("A23", "DECN", PAS), None, None, None, None,
              ("G31", "DECRF", PAS), None, None, None, None, None,
              ("A15", "DECD", PAS), None, None, ("B10", "DCCD", PO), None, None,
              ("A27", "DECR", PAS), None, None, ("A21", "DCC", PO), None, None,
              ("J1", "DCCH", PAS), None, None,
              ("AA31", "SWDIO", BI), ("W31", "SWDCLK", IN), ("AC31", "~{RESET}", IN), None, None, None, None, None,
              ("C31", "XC1", IN), None, None, ("B30", "XC2", PAS), None, None,
              ("L31", "ANT", PAS)],
        right=[(g[0], g[1], BI) if g else None for g in gpio],
        bottom=[(["EP", "A25", "AG31", "B12", "B26", "D2", "F2", "G1", "H2", "J31", "K2", "T2"], "VSS", PI)],
        description="Nordic nRF5340 dual-core BLE SoC, aQFN-94. Balls A25/AG31/B12/B26/D2/F2/G1/H2/J31/K2/T2 "
                    "are N.C. per Nordic; this board ties them to GND (stacked under VSS).",
        body_label="nRF5340",
    )

    # ------------------------------------------------------------------ PMIC (Nordic PS v1.x, QFN32)
    S["nPM1300"] = ic(
        "nPM1300-QEAA", "U",
        left=[("21", "VBUS", PI), ("22", "VBUSOUT", PO), ("23", "CC1", IN), ("24", "CC2", IN), None,
              ("19", "VBAT", PAS), ("18", "NTC", IN), None,
              ("15", "SHPHLD", IN), None,
              ("12", "VDDIO", PI), ("13", "SDA", BI), ("14", "SCL", IN), None,
              ("7", "GPIO0", BI), ("8", "GPIO1", BI), ("9", "GPIO2", BI), ("10", "GPIO3", BI), ("11", "GPIO4", BI)],
        right=[("20", "VSYS", PO), ("4", "PVDD", PI), None,
               ("3", "SW1", PO), ("1", "VOUT1", IN), ("17", "VSET1", IN), None, None, None, None,
               ("5", "SW2", PO), ("32", "VOUT2", IN), ("16", "VSET2", IN), None, None, None, None,
               ("25", "LED0", OC), ("26", "LED1", OC), ("27", "LED2", OC), None,
               ("28", "LSIN1/VINLDO1", PAS), ("29", "LSOUT1/VOUTLDO1", PAS),
               ("30", "LSIN2/VINLDO2", PAS), ("31", "LSOUT2/VOUTLDO2", PAS)],
        bottom=[("2", "PVSS1", PI), ("6", "PVSS2", PI), ("EP", "AVSS", PI)],
        description="Nordic nPM1300 PMIC: USB-C charger, 2x buck, 2x load switch/LDO, fuel gauge",
        body_label="nPM1300",
    )

    # ------------------------------------------------------------------ sensors
    S["LSM6DSOX"] = ic(
        "LSM6DSOXTR", "U",
        top=[("8", "VDD", PI), ("5", "VDDIO", PI)],
        left=[("12", "CS", IN), ("13", "SCL/SPC", IN), ("14", "SDA/SDI", BI), ("1", "SDO/SA0", OUT), None,
              ("2", "SDx", PAS), ("3", "SCx", PAS)],
        right=[("4", "INT1", OUT), ("9", "INT2", OUT), None, ("10", "OCS_Aux", PAS), ("11", "SDO_Aux", PAS)],
        bottom=[(["6", "7"], "GND", PI)],
        description="ST LSM6DSOX 6-axis IMU (DS12814 Table 1)", body_label="6-DoF IMU",
    )
    S["ADXL372"] = ic(
        "ADXL372BCCZ", "U",
        top=[(["14", "16"], "VS", PI), ("1", "VDDIO", PI)],
        left=[("8", "~{CS}", IN), ("4", "SCLK", IN), ("6", "MOSI", IN), ("7", "MISO", OUT), None,
              ("2", "BYP", PAS)],
        right=[("11", "INT1", OUT), ("9", "INT2", OUT), None, ("3", "RES", PAS), ("10", "RES", PAS)],
        bottom=[(["5", "12", "13", "15"], "GND", PI)],
        description="ADI ADXL372 +/-200 g accelerometer (DNP). Pin names follow the original design; "
                    "NOT yet checked against the ADI datasheet.",
        body_label="200g accel",
    )
    S["MMC5983MA"] = ic(
        "MMC5983MA", "U",
        top=[("2", "VDD", PI), ("13", "VDDIO", PI)],
        left=[("4", "SPI_CS", IN), None, ("1", "SCL/SPI_SCK", IN), ("16", "SDA/SPI_SDI", BI), ("5", "SPI_SDO", OUT)],
        right=[("15", "INT", OUT), None, ("10", "CAP", PAS), None,
               ("3", "NC", PAS), ("7", "NC", PAS), ("8", "NC", PAS), ("12", "NC", PAS), ("14", "NC", PAS)],
        bottom=[(["9", "11"], "GND", PI), ("6", "NC", PAS)],
        description="MEMSIC MMC5983MA 3-axis magnetometer (datasheet 'Pin Description: LGA Package')",
        body_label="Magnetometer",
    )
    S["LPS22DF"] = ic(
        "LPS22DFTR", "U",
        top=[("10", "VDD", PI), ("1", "VDD_IO", PI)],
        left=[("6", "CS", IN), ("5", "SDO/SA0", IN), None, ("2", "SCL/SPC", IN), ("4", "SDA/SDI/SDO", BI)],
        right=[("7", "INT_DRDY", OUT)],
        bottom=[("9", "GND", PI), ("8", "GND_IO", PI), ("3", "RES", PAS)],
        description="ST LPS22DF barometer (DS13316 Table 1)", body_label="Barometer",
    )
    S["PCA9306"] = ic(
        "PCA9306DCU", "U",
        left=[("2", "VREF1", PI), ("3", "SCL1", BI), ("4", "SDA1", BI)],
        right=[("7", "VREF2", PAS), ("6", "SCL2", BI), ("5", "SDA2", BI), ("8", "EN", IN)],
        bottom=[("1", "GND", PI)],
        description="TI PCA9306 dual bidirectional I2C level translator", body_label="I2C 1V8<->3V0",
    )
    S["SN74AXC1T45"] = ic(
        "SN74AXC1T45DRL", "U",
        top=[("1", "VCCA", PI), None, None, None, None, ("6", "VCCB", PI)],
        left=[("3", "A", BI), ("5", "DIR", IN)],
        right=[("4", "B", BI)],
        bottom=[("2", "GND", PI)],
        description="TI SN74AXC1T45 1-bit dual-supply translator (DIR=0: B->A)", body_label="1T45",
    )

    # ------------------------------------------------------------------ memory
    S["MX35UF"] = ic(
        "MX35UF1G24AD", "U",
        top=[("8", "VCC", PI)],
        left=[("1", "~{CS}", IN), ("6", "SCLK", IN), ("5", "SI/SIO0", BI), ("2", "SO/SIO1", BI),
              ("3", "~{WP}/SIO2", BI), ("7", "~{HOLD}/SIO3", BI)],
        bottom=[("4", "GND", PI), ("9", "EP", PAS)],
        description="Macronix MX35UF1G24AD 1 Gbit 1.8 V SPI NAND, WSON-8 (pinout per Macronix SPI-NAND family)",
        body_label="1 Gb SPI NAND",
    )

    # ------------------------------------------------------------------ USB / protection / connectors
    S["USB_C"] = ic(
        "USB_C_Receptacle_16P", "J",
        right=[(["A4", "B4"], "VBUS", PAS), None, ("A5", "CC1", BI), ("B5", "CC2", BI), (["A6", "B6"], "D+", BI),
               (["A7", "B7"], "D-", BI), ("A8", "SBU1", BI), ("B8", "SBU2", BI)],
        bottom=[(["A1", "B1"], "GND", PAS), (["S1", "S2", "S3", "S4"], "SHIELD", PAS)],
        description="USB 2.0 Type-C receptacle, 16-pin (HRO TYPE-C-31-M-12)", body_label="USB-C",
    )
    S["TPD4E05U06"] = ic(
        "TPD4E05U06DQA", "U",
        left=[(["4", "7"], "D2+", PAS), (["5", "6"], "D2-", PAS), (["1", "10"], "D1+", PAS), (["2", "9"], "D1-", PAS)],
        bottom=[(["3", "8"], "GND", PI)],
        description="TI TPD4E05U06 4-ch ESD clamp; pins 6/7/9/10 are flow-through partners of 5/4/2/1",
        body_label="ESD",
    )
    S["TC2050"] = ic(
        "TC2050-SWD", "J",
        right=[("1", "VTREF", PAS), ("2", "SWDIO", BI), ("4", "SWDCLK", PAS), ("10", "~{RESET}", PAS),
              ("6", "SWO", PAS), ("7", "KEY", PAS), ("8", "NC/TDI", PAS)],
        bottom=[(["3", "5", "9"], "GND", PAS)],
        description="Tag-Connect TC2050-IDC-NL footprint, ARM Cortex 10-pin SWD mapping",
        body_label="SWD",
    )
    S["Antenna"] = ic(
        "Chip_Antenna_3pad", "A",
        right=[("1", "FEED", PAS), None, ("2", "P2", PAS), ("3", "P3", PAS)],
        description="Walsin RFANT3216120A5T 2.4 GHz chip antenna; P1 = feed, P3 = isolated solder tab",
        body_label="2.4 GHz",
    )
    S["Battery"] = ic(
        "LiPo_Pack_3pad", "BT",
        right=[("1", "+", PAS), None, ("2", "NTC", PAS), None, ("3", "-", PAS)],
        description="502535 450 mAh LiPo with PCM and 10k NTC, solder pads", body_label="LiPo 450mAh",
    )
    # dual N-MOSFET, two units sharing one SOT-563 (S1 G1 D2 S2 G2 D1)
    q = from_kicad("Device", "Q_NMOS", "Q_Dual_NMOS", "Q", "Dual N-MOSFET (DMG1024UV): 1=S1 2=G1 6=D1, 4=S2 5=G2 3=D2")
    S["Q_Dual"] = _dual_fet(q)
    return S


def _dual_fet(node: list) -> Symbol:
    """Turn a 3-pin GSD NMOS into a 2-unit dual FET with SOT-563 numbering (shared body graphic)."""
    import copy
    from .sexpr import Q, find
    out = []
    for c in node:
        if isinstance(c, list) and c and c[0] == "symbol" and str(c[1]).endswith("_1_1"):
            for unit, (g, s, d) in ((1, ("2", "1", "6")), (2, ("5", "4", "3"))):
                pn = copy.deepcopy(c)
                pn[1] = Q(f"Q_Dual_NMOS_{unit}_1")
                for p in find(pn, "pin"):
                    num = [x for x in p if isinstance(x, list) and x[0] == "number"][0]
                    num[1] = Q({"G": g, "S": s, "D": d}[str(num[1])])
                out.append(pn)
        else:
            out.append(c)
    return finalize("Q_Dual_NMOS", out, "Q")
