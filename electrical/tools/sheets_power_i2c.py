"""Power and I2C wiring sheets (6.5 in wide). All labels come from wiring_data.py.

Run: /usr/local/bin/python3.12 sheets_power_i2c.py  -> media/diagrams/wiring_power.* and wiring_i2c.*
"""
import os
import textwrap

from matplotlib.font_manager import FontProperties
from matplotlib.textpath import TextPath

from draw_wiring import (Sheet, C, BODY, SMALL, NR, DIAGRAMS, D, part, dev, edge, hx)

FOOTNOTE = ("Solid line: confirmed on the robot. Dashed: rc5 design value, not contradicted. "
            "Data: electrical/tools/wiring_data.py")
W = 6.5


def node_name(key):
    names = dict(pca9685="PCA9685 V+", esp32=D.ESP32["label"], encoders="Encoders (5 V)",
                 qwiic=D.QWIIC_HUB["label"] + " tree", pi=D.PI["model"].replace("Raspberry ", ""))
    if key in names:
        return names[key]
    return next((p["label"] for p in D.POWER_PARTS if p["id"] == key), key)


def text_w(s, size):
    """Width of s in inches, measured with the Times font."""
    return TextPath((0, 0), s, size=size, prop=FontProperties(family="Times New Roman")).get_extents().width / 72.0


def wrap_to(s, w, size):
    words, lines, cur = str(s).split(" "), [], ""
    for wd in words:
        t = (cur + " " + wd).strip()
        if cur and text_w(t, size) > w:
            lines.append(cur)
            cur = wd
        else:
            cur = t
    return lines + [cur]


def table(s, y_top, cols, rows, x0=0.08, x1=None, size=SMALL, line=0.13):
    """Own table: wraps on measured text width (word breaks only). Returns y below."""
    x1 = x1 or s.w - 0.08
    scale = (x1 - x0) / sum(w for _, w in cols)
    widths = [w * scale for _, w in cols]
    xs = [x0]
    for w in widths[:-1]:
        xs.append(xs[-1] + w)
    y = y_top
    s.ax.plot([x0, x1], [y, y], color="#333333", lw=0.8)
    for (h, _), x in zip(cols, xs):
        s.text(x + 0.03, y - 0.1, h, size, ha="left", weight="bold")
    y -= 0.19
    s.ax.plot([x0, x1], [y, y], color="#333333", lw=0.6)
    for r in rows:
        wrapped = [wrap_to(v, w - 0.07, size) for v, w in zip(r, widths)]
        n = max(len(c) for c in wrapped)
        for lines, x in zip(wrapped, xs):
            for i, t in enumerate(lines):
                s.text(x + 0.03, y - 0.085 - i * line, t, size, ha="left")
        y -= 0.045 + n * line
        s.ax.plot([x0, x1], [y, y], color="#BBBBBB", lw=0.4)
    s.ax.plot([x0, x1], [y, y], color="#333333", lw=0.8)
    return y


# ------------------------------------------------------------------ power
def power_sheet(out_png):
    H = 7.5
    s = Sheet(W, H)
    s.title("Power distribution", "12 V battery tree, 5 V and 3.3 V rails, Pi supply")
    bh = 0.42
    RA, RB, RC = 6.6, 6.0, 5.4

    def b(key, x0, x1, yc, title, sub="", fill="plain", status="as-built", h=bh):
        return s.box(key, x0, yc - h / 2, x1, yc + h / 2, title, sub, fill, status)

    bat, fuse, sw, mdd = part("battery"), part("fuse"), part("switch"), part("mdd3a")
    sd, reg, lc, pb = part("stepdown"), part("reg5"), part("levelconv"), part("powerbank")
    b("battery", 0.08, 1.0, RA, bat["label"], bat["sub"], "power", bat["status"])
    b("fuse", 1.18, 1.78, RA, fuse["label"], fuse["sub"].replace(" blade", ""), "power", fuse["status"])
    b("switch", 1.96, 2.56, RA, "Switch", sw["sub"], "power", sw["status"])
    s.wire([(1.0, RA), (1.18, RA)], "power", edge("battery", "fuse")["status"])
    s.wire([(1.78, RA), (1.96, RA)], "power", edge("fuse", "switch")["status"])
    BX = 2.76
    st = edge("switch", "mdd3a")["status"]
    s.wire([(2.56, RA), (BX, RA)], "power", st, arrow=False, lw=1.4)
    s.wire([(BX, RA), (BX, RC)], "power", st, arrow=False, lw=1.4)
    s.label(BX - 0.06, (RB + RC) / 2, "12 V bus", "power", ha="right")
    X0, X1 = 2.9, 4.24
    b("mdd3a", X0, X1, RA, "MDD3A", mdd["sub"], "pwm", mdd["status"])
    b("stepdown", X0, X1, RB, "Step-down", "model, set V: " + NR, "power", "design")
    b("reg5", X0, X1, RC, reg["label"], reg["sub"], "power", reg["status"])
    for k, y in (("mdd3a", RA), ("stepdown", RB), ("reg5", RC)):
        s.wire([(BX, y), (X0, y)], "power", edge("switch", k)["status"])
    s.text(X1 + 0.08, RA, "to motors M1, M2", SMALL, ha="left", color=C["soft"])
    # step-down -> PCA9685 V+ -> servos
    e = edge("stepdown", "pca9685")
    b("pca", 4.55, 5.35, RB, "PCA9685", "V+ terminal", "pwm", e["status"])
    s.wire([(X1, RB), (4.55, RB)], "power", e["status"])
    s.label((X1 + 4.55) / 2, RB + 0.12, "V+", "power")
    b("servos", 5.5, 6.42, RB, "%d x %s" % (len(D.SERVOS), D.SERVOS[0]["servo"]),
      "ch %d-%d" % (min(x["ch"] for x in D.SERVOS), max(x["ch"] for x in D.SERVOS)), "pwm")
    s.wire([(5.35, RB), (5.5, RB)], "power", e["status"])
    # 5 V regulator outputs
    NX = 4.38
    RL = 4.8
    s.wire([(X1, RC), (NX, RC)], "power", edge("reg5", "encoders")["status"], arrow=False)
    s.label(NX + 0.05, RC + 0.12, "+5 V", "power", ha="left")
    b("enc", 4.75, 5.75, RC, "Encoders", "2 x Hall, 5 V", "enc", edge("reg5", "encoders")["status"])
    s.wire([(NX, RC), (4.75, RC)], "power", edge("reg5", "encoders")["status"])
    s.wire([(NX, RC), (NX, RL), (4.75, RL)], "power", edge("reg5", "levelconv")["status"])
    s.label(NX + 0.06, (RC + RL) / 2 - 0.02, "HV", "power", ha="left")
    b("lc", 4.75, 5.85, RL, lc["label"], "HV 5 V / LV 3.3 V", "power", lc["status"])
    # ESP32
    E0, E1, EY0, EY1 = 1.5, 3.66, 3.98, 4.62
    s.box("esp32", E0, EY0, E1, EY1, D.ESP32["label"], "", "plain", D.ESP32["status"], title_y=EY1 - 0.14)
    s.text((E0 + E1) / 2, EY1 - 0.3, D.ESP32["part"].replace("Freenove ", ""), SMALL, color=C["soft"], zorder=4)
    e = edge("reg5", "esp32")
    s.wire([(3.3, RC - bh / 2), (3.3, EY1)], "power", e["status"])
    s.label(3.24, (RC - bh / 2 + EY1) / 2, "+5 V to 5V pin", "power", ha="right")
    e = edge("esp32", "levelconv")
    s.wire([(E1, 4.4), (5.3, 4.4), (5.3, RL - bh / 2)], "power", e["status"])
    s.label(E1 + 0.06, 4.4 + 0.1, "3V3 pin: LV", "power", ha="left")
    e = edge("esp32", "qwiic")
    b("qwiic", 5.5, 6.42, 4.12, D.QWIIC_HUB["label"], "+3.3 V tree", "i2c", D.QWIIC_HUB["status"])
    s.wire([(E1, 4.12), (5.5, 4.12)], "power", e["status"])
    s.label(E1 + 0.06, 4.12 - 0.1, "3V3 pin: Qwiic", "power", ha="left")
    # power bank -> Pi -> ESP32
    PX0, PX1 = 0.08, 1.0
    b("pb", PX0, PX1, RC, "Power bank", "USB, 5 V", "usb", pb["status"])
    b("pi", PX0, PX1, 4.3, "Raspberry Pi", D.PI["model"].replace("Raspberry Pi ", ""), "usb", "as-built")
    e = edge("powerbank", "pi")
    s.wire([(0.54, RC - bh / 2), (0.54, 4.3 + bh / 2)], "power", e["status"])
    s.label(0.6, (RC - bh / 2 + 4.3 + bh / 2) / 2, "micro-USB 5 V", "power", ha="left")
    e = edge("pi", "esp32")
    s.wire([(PX1, 4.3), (E0, 4.3)], "power", e["status"])
    s.label((PX1 + E0) / 2, 4.3 - 0.12, "VBUS", "power")
    s.label((PX1 + E0) / 2, 4.3 + 0.12, "USB", "power")
    # notes
    y = 3.75
    for i, t in enumerate(wrap_to(D.GROUND["text"], W - 0.2, SMALL) + wrap_to("Power-on order: " + D.POWER_ORDER, W - 0.2, SMALL)):
        s.text(0.08, y - i * 0.14, t, SMALL, ha="left", color=C["gnd"] if i == 0 else C["text"])
    # table
    rows = [(r["net"], node_name(r["frm"]), node_name(r["to"]), r["status"], r["src"]) for r in D.POWER]
    table(s, 3.42, [("Net", 1.75), ("From", 0.95), ("To", 1.15), ("Status", 0.55), ("Source", 2.1)], rows)
    s.legend(0.33, [("power", "power"), ("pwm", "motor/servo part"), ("usb", "USB part"),
                    ("i2c", "I2C part")])
    s.footnote(FOOTNOTE, y=0.12)
    return s.save(out_png)


# ------------------------------------------------------------------ I2C
def i2c_sheet(out_png):
    H = 6.9
    s = Sheet(W, H)
    b0, b1 = D.I2C_BUSES
    s.title("I2C bus", "Bus %d: GPIO%d SDA / GPIO%d SCL at %d kHz, 3.3 V Qwiic" % (b0["bus"], b0["sda"], b0["scl"], b0["khz"]))
    EY = 5.75
    s.box("esp32", 0.08, EY - 0.45, 1.15, EY + 0.45, "ESP32-S3", "I2C bus %d" % b0["bus"], "plain", D.ESP32["status"])
    hub = D.QWIIC_HUB
    s.box("hub", 1.95, EY - 0.45, 2.85, EY + 0.45, "Qwiic hub", "passive", "i2c", hub["status"])
    s.wire([(1.15, EY), (1.95, EY)], "i2c", "as-built", lw=1.4)
    s.label(1.55, EY + 0.13, "GPIO%d SDA" % b0["sda"], "i2c")
    s.label(1.55, EY - 0.13, "GPIO%d SCL" % b0["scl"], "i2c")
    s.text(0.08, EY - 0.62, "Bus %d: GPIO%d SDA / GPIO%d SCL" % (b1["bus"], b1["sda"], b1["scl"]), SMALL, ha="left", color=C["i2c"])
    s.text(0.08, EY - 0.78, b1["use"], SMALL, ha="left", color=C["soft"])
    # trunk from hub
    TX = 3.15
    imu, pca, mux = dev("IMU"), dev("Servo driver"), dev("I2C mux")
    YP, YI, YM = 6.25, 5.65, 4.4
    s.wire([(2.85, EY), (TX, EY)], "i2c", "as-built", arrow=False, lw=1.4)
    s.wire([(TX, YP), (TX, YM)], "i2c", "as-built", arrow=False, lw=1.4)
    DX0, DX1 = 3.45, 4.75
    s.box("pca", DX0, YP - 0.21, DX1, YP + 0.21, "PCA9685 %s" % hx(pca["addr"]), "hub port: " + NR, "pwm", pca["status"])
    s.box("imu", DX0, YI - 0.21, DX1, YI + 0.21, "IMU %s" % hx(imu["addr"]), imu["part"], "i2c", imu["status"])
    s.box("mux", DX0, 3.0, DX1, 5.05, "I2C mux %s" % hx(mux["addr"]), "PCA9546", "i2c", mux["status"], title_y=4.75)
    for d, y in ((pca, YP), (imu, YI), (mux, YM)):
        s.wire([(TX, y), (DX0, y)], "i2c", d["status"])
    # mux channels
    chans = sorted([d for d in D.I2C_DEVICES if d["mux_ch"] is not None], key=lambda d: d["mux_ch"])
    ys = [4.6, 4.05, 3.5, 2.95]
    for d, y in zip(chans, ys):
        fill = "plain" if d["name"].startswith("ToF") else "plain"
        s.box("ch%d" % d["mux_ch"], 5.25, y - 0.2, 6.42, y + 0.2, "%s %s" % (d["name"], hx(d["addr"])),
              d["part"].split(" (")[0], "i2c", d["status"])
        yy = min(max(y, 3.12), 4.9)
        s.wire([(DX1, yy), (5.25, y)] if abs(yy - y) < 1e-6 else [(DX1, yy), (5.0, yy), (5.0, y), (5.25, y)],
               "i2c", d["status"])
        s.label((DX1 + 5.0) / 2, yy + 0.1, "ch%d" % d["mux_ch"], "i2c")
    s.text((DX0 + DX1) / 2, 4.2, "4 channels;", SMALL, color=C["soft"], zorder=4)
    s.text((DX0 + DX1) / 2, 4.05, "same address 0x29", SMALL, color=C["soft"], zorder=4)
    s.text((DX0 + DX1) / 2, 3.9, "behind each channel", SMALL, color=C["soft"], zorder=4)
    lc = part("levelconv")
    s.text(0.08, 2.55, "Level converter: " + lc["sub"] + ".  Qwiic supply: " + edge("esp32", "qwiic")["net"] + " from the ESP32.",
           SMALL, ha="left")
    rows = [(d["name"], d["part"], hx(d["addr"]), d["bus"], "-" if d["mux_ch"] is None else d["mux_ch"], d["src"])
            for d in D.I2C_DEVICES]
    table(s, 2.38, [("Device", 0.8), ("Part", 1.3), ("Address", 0.5), ("Bus", 0.3), ("Mux ch", 0.45), ("Source", 3.0)], rows)
    s.legend(0.27, [("i2c", "I2C"), ("pwm", "servo driver")])
    s.footnote(FOOTNOTE, y=0.12)
    return s.save(out_png)


if __name__ == "__main__":
    for fn, name in ((power_sheet, "wiring_power.png"), (i2c_sheet, "wiring_i2c.png")):
        print(*fn(os.path.join(DIAGRAMS, name)))
