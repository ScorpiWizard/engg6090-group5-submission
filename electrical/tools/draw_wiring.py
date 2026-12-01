"""Draw the wiring sheets of the Group 5 maze robot from wiring_data.py (the one data block).

    python3 draw_wiring.py                 # all sheets: overview + five subsystem sheets
    python3 draw_wiring.py --overview OUT.png

Outputs (PNG at 300 dpi + SVG, drawn at print size, 6.5 in wide):
    media/diagrams/wiring_power, wiring_i2c, wiring_motors_encoders, wiring_servos, wiring_pi_esp32_link
Every label comes from wiring_data.py. Solid line = as-built, dashed = rc5 design value.
"""
import os
import re
import sys
import textwrap

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import matplotlib.font_manager as fm
from matplotlib.patches import FancyBboxPatch
from matplotlib.lines import Line2D

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import wiring_data as D  # noqa: E402

REPO = os.path.dirname(os.path.dirname(HERE))
DIAGRAMS = os.path.join(REPO, "media", "diagrams")

plt.rcParams.update({"font.family": "serif", "font.serif": ["Times New Roman"],
                     "mathtext.fontset": "stix", "svg.fonttype": "none",
                     "svg.hashsalt": "g5-wiring", "path.simplify": False})
_font = fm.findfont(fm.FontProperties(family="Times New Roman"), fallback_to_default=False)
assert "times" in os.path.basename(_font).lower(), "Times New Roman not found: " + _font

# Okabe-Ito colours, fixed meanings
C = dict(power="#D55E00", i2c="#0072B2", pwm="#E69F00", usb="#009E73", gnd="#7F7F7F",
         enc="#56B4E9", csi="#000000", box="#333333", text="#000000", soft="#555555")
FILL = dict(power="#FBEDE5", i2c="#E5F0F7", pwm="#FDF4E2", usb="#E3F4EF", plain="#F5F5F5", enc="#EAF5FB")
BODY, SMALL = 9, 8
LW = 1.0
FOOT = ("Solid line: confirmed on the robot. Dashed: rc5 design value, not contradicted. "
        "Data: electrical/tools/wiring_data.py")
NR = "not recorded"


def style(status):
    return "-" if status == "as-built" else (0, (4, 2))


def short_src(s):
    return s


# ------------------------------------------------------------------ drawing helpers (units: inches)
class Sheet:
    def __init__(self, w, h):
        self.fig = plt.figure(figsize=(w, h), facecolor="white")
        self.ax = self.fig.add_axes([0, 0, 1, 1])
        self.ax.set_xlim(0, w)
        self.ax.set_ylim(0, h)
        self.ax.axis("off")
        self.w, self.h = w, h
        self.boxes = {}

    def text(self, x, y, s, size=BODY, **kw):
        kw.setdefault("ha", "center")
        kw.setdefault("va", "center")
        kw.setdefault("color", C["text"])
        return self.ax.text(x, y, s, fontsize=size, **kw)

    def box(self, key, x0, y0, x1, y1, title, sub="", fill="plain", status="as-built", title_y=None):
        p = FancyBboxPatch((x0, y0), x1 - x0, y1 - y0, boxstyle="round,pad=0,rounding_size=0.03",
                           fc=FILL.get(fill, fill), ec=C["box"], lw=0.8,
                           ls="-" if status == "as-built" else (0, (4, 2)), zorder=3)
        self.ax.add_patch(p)
        cx = (x0 + x1) / 2
        if title_y is not None:
            self.text(cx, title_y, title, BODY, weight="bold", zorder=4)
            if sub:
                self.text(cx, title_y - 0.15, sub, SMALL, color=C["soft"], zorder=4)
        elif sub:
            self.text(cx, (y0 + y1) / 2 + 0.075, title, BODY, weight="bold", zorder=4)
            self.text(cx, (y0 + y1) / 2 - 0.085, sub, SMALL, color=C["soft"], zorder=4)
        else:
            self.text(cx, (y0 + y1) / 2, title, BODY, weight="bold", zorder=4)
        self.boxes[key] = (x0, y0, x1, y1)
        return (x0, y0, x1, y1)

    def wire(self, pts, kind, status="as-built", arrow=True, lw=LW):
        xs, ys = zip(*pts)
        self.ax.plot(xs, ys, color=C[kind], lw=lw, ls=style(status), solid_capstyle="butt",
                     dash_capstyle="butt", zorder=2)
        if arrow:
            # arrow head only: start the arrow a short way before the end so a dashed
            # wire is not drawn over by a solid arrow shaft
            (xa, ya), (xb, yb) = pts[-2], pts[-1]
            seg = max(((xb - xa) ** 2 + (yb - ya) ** 2) ** 0.5, 1e-9)
            k = min(0.08 / seg, 1.0)
            self.ax.annotate("", xy=pts[-1], xytext=(xb - (xb - xa) * k, yb - (yb - ya) * k), zorder=2,
                             arrowprops=dict(arrowstyle="-|>", color=C[kind], lw=lw,
                                             shrinkA=0, shrinkB=0, mutation_scale=7))

    def label(self, x, y, s, kind, size=SMALL, ha="center", va="center", bg=True, **kw):
        bbox = dict(boxstyle="square,pad=0.08", fc="white", ec="none") if bg else None
        return self.text(x, y, s, size, ha=ha, va=va, color=C[kind], bbox=bbox, zorder=5, **kw)

    def title(self, s, sub=None):
        self.text(0.08, self.h - 0.16, s, 11, ha="left", weight="bold")
        if sub:
            self.text(0.08, self.h - 0.36, sub, BODY, ha="left", color=C["soft"])

    def legend(self, y, items, x0=0.08, status_key=True):
        handles = [Line2D([0], [0], color=C[k], lw=1.4) for k, _ in items]
        labels = [t for _, t in items]
        if status_key:
            handles += [Line2D([0], [0], color="#333333", lw=1.0),
                        Line2D([0], [0], color="#333333", lw=1.0, ls=(0, (4, 2)))]
            labels += ["as-built", "rc5 design"]
        self.ax.legend(handles, labels, loc="lower left", bbox_to_anchor=(x0 / self.w, y / self.h),
                       ncol=len(labels), frameon=False, fontsize=SMALL, handlelength=1.8,
                       columnspacing=1.0, handletextpad=0.4, borderaxespad=0, borderpad=0)

    def footnote(self, s=FOOT, y=0.12):
        self.text(0.08, y, s, SMALL, ha="left", color=C["soft"])

    def table(self, y_top, cols, rows, x0=0.08, x1=None, size=SMALL, line=0.135):
        """cols: [(header, width_in)]; rows: list of tuples. Wraps text to column width. Returns y below."""
        x1 = x1 or self.w - 0.08
        scale = (x1 - x0) / sum(w for _, w in cols)
        widths = [w * scale for _, w in cols]
        xs = [x0]
        for w in widths[:-1]:
            xs.append(xs[-1] + w)
        cpi = 1.0 / (0.0072 * size * 0.92 * 5.6)  # rough characters per inch for Times at this size

        def cell_lines(s, w):
            return textwrap.wrap(str(s), max(6, int((w - 0.06) * cpi))) or [""]

        y = y_top
        self.ax.plot([x0, x1], [y, y], color="#333333", lw=0.8)
        for (h, _), x, w in zip(cols, xs, widths):
            self.text(x + 0.03, y - 0.1, h, size, ha="left", weight="bold")
        y -= 0.19
        self.ax.plot([x0, x1], [y, y], color="#333333", lw=0.6)
        for r in rows:
            wrapped = [cell_lines(v, w) for v, w in zip(r, widths)]
            n = max(len(c) for c in wrapped)
            for lines, x in zip(wrapped, xs):
                for i, t in enumerate(lines):
                    self.text(x + 0.03, y - 0.085 - i * line, t, size, ha="left")
            y -= 0.05 + n * line
            self.ax.plot([x0, x1], [y, y], color="#BBBBBB", lw=0.4)
        self.ax.plot([x0, x1], [y, y], color="#333333", lw=0.8)
        return y

    def save(self, out_png):
        os.makedirs(os.path.dirname(os.path.abspath(out_png)), exist_ok=True)
        self.fig.savefig(out_png, dpi=300, facecolor="white", metadata={"Software": None})
        svg = os.path.splitext(out_png)[0] + ".svg"
        self.fig.savefig(svg, facecolor="white", metadata={"Date": None, "Creator": None})
        plt.close(self.fig)
        fix_svg_fonts(svg)
        return out_png, svg


def fix_svg_fonts(path):
    s = open(path, encoding="utf-8").read()
    s = re.sub(r"font-family:[^;\"']*", "font-family:'Times New Roman', Times, serif", s)
    s = re.sub(r'font-family="[^"]*"', "font-family=\"'Times New Roman', Times, serif\"", s)
    s = re.sub(r"(font:\s*[^;\"']*?\d+(?:\.\d+)?px)\s+'?Times New Roman'?", r"\1 'Times New Roman', Times, serif", s)
    s = s.replace("Times, serif, serif", "Times, serif")
    open(path, "w", encoding="utf-8").write(s)


# ------------------------------------------------------------------ data lookups
def part(pid):
    return next(p for p in D.POWER_PARTS if p["id"] == pid)


def dev(name):
    return next(d for d in D.I2C_DEVICES if d["name"] == name)


def gpio(n):
    return next(g for g in D.GPIO if g["gpio"] == n)


def edge(frm, to):
    return next(e for e in D.POWER if e["frm"] == frm and e["to"] == to)


def mot(side):
    return next(m for m in D.MOTORS if m["side"] == side)


def hx(a):
    return "0x%02X" % a


def tof_ch_text():
    t = D.TOF_MUX_CH
    return "L ch %d  F ch %d  R ch %d" % (t["left"], t["front"], t["right"])


# ------------------------------------------------------------------ 1. overview
def draw_overview(out_png, report=False):
    # report=True: no baked-in title (the report caption has it), no repo path in the
    # footnote, and the empty title band cropped off the top
    W, H = 6.5, (3.8 if report else 4.0)
    s = Sheet(W, H)
    if not report:
        s.text(0.08, H - 0.15, "Power and signal overview (as built)", 10, ha="left", weight="bold")
    bh = 0.40
    R1, R2, R3 = 3.36, 2.72, 2.08

    def b(key, x0, x1, yc, title, sub="", fill="plain", status="as-built", h=bh):
        return s.box(key, x0, yc - h / 2, x1, yc + h / 2, title, sub, fill, status)

    bat, fuse, sw = part("battery"), part("fuse"), part("switch")
    b("battery", 0.06, 0.98, R1, bat["label"], bat["sub"], "power", bat["status"])
    b("fuse", 1.18, 1.76, R1, fuse["label"], fuse["sub"].replace(" blade", ""), "power", fuse["status"])
    b("switch", 1.96, 2.56, R1, "Switch", sw["sub"], "power", sw["status"])
    s.wire([(0.98, R1), (1.18, R1)], "power", edge("battery", "fuse")["status"])
    s.wire([(1.76, R1), (1.96, R1)], "power", edge("fuse", "switch")["status"])
    # 12 V bus
    BX = 2.78
    st = edge("switch", "mdd3a")["status"]
    s.wire([(2.56, R1), (BX, R1)], "power", st, arrow=False, lw=1.4)
    s.wire([(BX, R1), (BX, R3)], "power", st, arrow=False, lw=1.4)
    s.label(BX - 0.07, (R2 + R3) / 2, "12 V bus", "power", ha="right")
    mdd, sd, reg = part("mdd3a"), part("stepdown"), part("reg5")
    b("mdd3a", 2.98, 3.98, R1, "MDD3A", mdd["sub"], "pwm", mdd["status"])
    b("stepdown", 2.98, 3.98, R2, "Step-down", "set V: " + NR, "power", "design")
    b("reg5", 2.98, 3.98, R3, "5 V regulator", reg["sub"], "power", reg["status"])
    s.wire([(BX, R1), (2.98, R1)], "power", edge("switch", "mdd3a")["status"])
    s.wire([(BX, R2), (2.98, R2)], "power", edge("switch", "stepdown")["status"])
    s.wire([(BX, R3), (2.98, R3)], "power", edge("switch", "reg5")["status"])
    # motors
    m = D.MOTORS[0]
    b("motors", 4.4, 5.6, R1, "2 x " + m["motor"].split(",")[0], "Hall encoders, 5 V", "pwm")
    s.wire([(3.98, R1 + 0.08), (4.4, R1 + 0.08)], "pwm", "as-built")
    s.label(4.19, R1 + 0.3, "M2 left, M1 right", "pwm")
    # servo chain
    pca = dev("Servo driver")
    b("pca", 4.4, 5.3, R2, "PCA9685", hx(pca["addr"]) + ", %d Hz" % D.SERVO_PWM["hz"], "pwm", pca["status"])
    b("servos", 5.52, 6.36, R2, "%d x %s" % (len(D.SERVOS), D.SERVOS[0]["servo"]),
      "ch %d-%d" % (min(x["ch"] for x in D.SERVOS), max(x["ch"] for x in D.SERVOS)), "pwm")
    s.wire([(3.98, R2), (4.4, R2)], "power", edge("stepdown", "pca9685")["status"])
    s.label(4.29, R2 + 0.11, "V+", "power")
    s.wire([(5.3, R2), (5.52, R2)], "pwm", "as-built")
    # level converter
    lc = part("levelconv")
    b("lc", 5.3, 6.36, R3, "Level conv.", "LV 3.3 V / HV 5 V", "power", lc["status"])
    s.wire([(3.98, R3), (5.3, R3)], "power", edge("reg5", "levelconv")["status"])
    s.label(4.52, R3 + 0.11, "5 V", "power")
    s.label(5.0, R3 + 0.11, "HV side", "power")
    # ESP32
    E0, E1, EY0, EY1 = 2.2, 3.62, 0.62, 1.56
    s.box("esp32", E0, EY0, E1, EY1, "ESP32-S3", "Freenove FNK0085", "plain", "as-built", title_y=EY1 - 0.13)
    s.wire([(3.2, R3 - bh / 2), (3.2, EY1)], "power", edge("reg5", "esp32")["status"])
    s.label(3.15, (R3 - bh / 2 + EY1) / 2 + 0.04, "5V pin", "power", ha="right")
    # PWM ESP32 -> MDD3A (channel x=PX, into the bottom of the MDD3A)
    lm, rm = mot("left"), mot("right")
    PX, PY = 4.16, 1.38
    s.wire([(E1, PY), (PX, PY), (PX, 3.05), (3.82, 3.05), (3.82, R1 - bh / 2)], "pwm", "as-built")
    s.label(E1 + 0.04, PY - 0.05, "PWM %d kHz" % D.MOTOR_PWM_KHZ, "pwm", ha="left", va="top")
    gy = [1.12, 0.99, 0.86, 0.73]
    s.label(E0 + 0.07, gy[0], "GPIO %d/%d: left (%s)" % (lm["in_a"], lm["in_b"], lm["channel"]), "pwm", ha="left")
    s.label(E0 + 0.07, gy[1], "GPIO %d/%d: right (%s)" % (rm["in_a"], rm["in_b"], rm["channel"]), "pwm", ha="left")
    s.label(E0 + 0.07, gy[2], "GPIO %d/%d: left enc." % (lm["enc_a"], lm["enc_b"]), "enc", ha="left")
    s.label(E0 + 0.07, gy[3], "GPIO %d/%d: right enc." % (rm["enc_a"], rm["enc_b"]), "enc", ha="left")
    # encoders motors -> ESP32 (right margin x=6.44, then along y=EY)
    EY = 1.71
    s.wire([(5.6, R1), (6.44, R1), (6.44, EY), (3.45, EY), (3.45, EY1)], "enc", "as-built")
    s.label(6.02, R1 + 0.11, "enc. A/B", "enc")
    # I2C: ESP32 -> hub -> IMU, PCA9685, mux
    b0 = D.I2C_BUSES[0]
    HX0, HX1, HY = 4.4, 5.06, 0.95
    s.box("hub", HX0, HY - 0.2, HX1, HY + 0.2, "Qwiic hub", "", "i2c")
    s.wire([(E1, HY), (HX0, HY)], "i2c", "as-built")
    s.label((E1 + HX0) / 2, HY + 0.11, "I2C %d" % b0["bus"], "i2c")
    s.label((E1 + HX0) / 2, HY - 0.12, "SDA %d, SCL %d" % (b0["sda"], b0["scl"]), "i2c")
    HV = 4.73
    s.wire([(HV, HY + 0.2), (HV, R2 - bh / 2)], "i2c", pca["status"])
    s.label(E1 + 0.06, 0.58, "PCA9685 hub port: " + NR, "i2c", ha="left")
    imu, mux = dev("IMU"), dev("I2C mux")
    IX0, IX1 = 5.24, 6.36
    s.box("imu", IX0, 1.22, IX1, 1.52, "IMU %s" % hx(imu["addr"]), "", "i2c", imu["status"])
    s.wire([(HX1, HY + 0.1), (5.15, HY + 0.1), (5.15, 1.37), (IX0, 1.37)], "i2c", imu["status"])
    MY0, MY1 = 0.49, 1.12
    s.box("mux", IX0, MY0, IX1, MY1, "Mux %s" % hx(mux["addr"]), "", "i2c", mux["status"], title_y=MY1 - 0.11)
    s.wire([(HX1, HY - 0.1), (IX0, HY - 0.1)], "i2c", mux["status"])
    tof = {d["name"].split()[-1]: d for d in D.I2C_DEVICES if d["name"].startswith("ToF")}
    col = dev("Colour sensor")
    s.ax.plot([IX0 + 0.06, IX1 - 0.06], [MY1 - 0.2] * 2, color=C["i2c"], lw=0.4, zorder=4)
    for i, t in enumerate(["ToF (%s): left ch %d," % (hx(tof["left"]["addr"]), tof["left"]["mux_ch"]),
                           "front ch %d, right ch %d" % (tof["front"]["mux_ch"], tof["right"]["mux_ch"]),
                           "colour (%s): ch %d" % (hx(col["addr"]), col["mux_ch"])]):
        s.text((IX0 + IX1) / 2, MY1 - 0.29 - i * 0.12, t, SMALL, color=C["i2c"], zorder=4)
    # Pi side
    pb = part("powerbank")
    s.box("pb", 0.06, R2 - 0.2, 0.88, R2 + 0.2, "Power bank", "5 V", "usb", pb["status"])
    s.box("cam", 1.06, R2 - 0.2, 1.84, R2 + 0.2, "Camera", "Module 3", "plain", "as-built")
    PX0, PX1, PY0, PY1 = 0.06, 1.5, 0.82, 1.56
    s.box("pi", PX0, PY0, PX1, PY1, "Raspberry Pi 3B+", "run logic, vision", "usb", "as-built", title_y=PY1 - 0.14)
    s.text((PX0 + PX1) / 2, PY1 - 0.45, "own supply: power bank", SMALL, color=C["soft"], zorder=4)
    s.wire([(0.3, R2 - 0.2), (0.3, PY1)], "power", edge("powerbank", "pi")["status"])
    s.label(0.36, 2.2, "micro-USB", "power", ha="left")
    s.label(0.36, 2.07, "5 V", "power", ha="left")
    s.wire([(1.38, R2 - 0.2), (1.38, PY1)], "csi", "as-built")
    s.label(1.44, 2.13, "CSI", "csi", ha="left")
    s.wire([(PX1, 1.0), (E0, 1.0)], "usb", "as-built", arrow=False)
    s.ax.annotate("", xy=(E0, 1.0), xytext=(PX1, 1.0), arrowprops=dict(arrowstyle="<|-|>",
                  color=C["usb"], lw=LW, shrinkA=0, shrinkB=0, mutation_scale=7), zorder=2)
    s.label((PX1 + E0) / 2, 1.13, "USB (CH343)", "usb")
    s.label((PX1 + E0) / 2, 0.87, "%d Bd" % D.LINK["baud"], "usb")
    # common ground (not drawn as wires)
    gnd = D.GROUND
    s.text(0.08, 0.42, gnd["text"], SMALL, ha="left", color=C["gnd"])
    s.legend(0.19, [("power", "power"), ("i2c", "I2C"), ("pwm", "PWM / motor"), ("enc", "encoder"),
                    ("usb", "USB serial"), ("csi", "camera")])
    s.footnote(FOOT.split(" Data:")[0] if report else FOOT, y=0.08)
    return s.save(out_png)


def overview(out_png, report=False):
    return draw_overview(out_png, report=report)



SHEETS = {}

if __name__ == "__main__":
    if len(sys.argv) > 2 and sys.argv[1] == "--overview":
        print(*overview(sys.argv[2]))
    else:
        # all sheets: the overview plus the five subsystem sheets
        import sheets_power_i2c as s1
        import sheets_drive_arm_link as s2
        SHEETS.update(wiring_overview=overview, wiring_power=s1.power_sheet, wiring_i2c=s1.i2c_sheet,
                      wiring_motors_encoders=s2.motors_sheet, wiring_servos=s2.servos_sheet,
                      wiring_pi_esp32_link=s2.link_sheet)
        for name, fn in SHEETS.items():
            fn(os.path.join(DIAGRAMS, name + ".png"))
            print("wrote", name)
