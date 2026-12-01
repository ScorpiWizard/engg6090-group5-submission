"""Subsystem wiring sheets: motors + encoders, servos, Pi-ESP32 link.

Every label comes from wiring_data.py. Run: python3 sheets_drive_arm_link.py
"""
import os
import sys
import textwrap

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from draw_wiring import Sheet, C, D, NR, SMALL, gpio, mot, part, edge, dev, hx, DIAGRAMS  # noqa: E402

FOOT = ("Solid line: confirmed on the robot. Dashed: rc5 design value, not contradicted. "
        "Data: electrical/tools/wiring_data.py")
W = 6.5


def table(s, y_top, cols, rows, x0=0.08, x1=None, size=SMALL, line=0.125):
    """Like Sheet.table, with a wrap width measured for Times (about 0.48 em per character)."""
    x1 = x1 or s.w - 0.08
    scale = (x1 - x0) / sum(w for _, w in cols)
    widths = [w * scale for _, w in cols]
    xs = [x0]
    for w in widths[:-1]:
        xs.append(xs[-1] + w)
    cpi = 72.0 / (0.48 * size)
    y = y_top
    s.ax.plot([x0, x1], [y, y], color="#333333", lw=0.8)
    for (h, _), x in zip(cols, xs):
        s.text(x + 0.03, y - 0.09, h, size, ha="left", weight="bold")
    y -= 0.17
    s.ax.plot([x0, x1], [y, y], color="#333333", lw=0.6)
    for r in rows:
        wrapped = [textwrap.wrap(str(v), max(4, int((w - 0.06) * cpi))) or [""] for v, w in zip(r, widths)]
        n = max(len(c) for c in wrapped)
        for lines, x in zip(wrapped, xs):
            for i, t in enumerate(lines):
                s.text(x + 0.03, y - 0.08 - i * line, t, size, ha="left")
        y -= 0.04 + n * line
        s.ax.plot([x0, x1], [y, y], color="#BBBBBB", lw=0.4)
    s.ax.plot([x0, x1], [y, y], color="#333333", lw=0.8)
    return y


def st(d):
    return d.get("status", "as-built")


def motors_sheet(out_png):
    s = Sheet(W, 6.0)
    s.title("Drive motors and encoders",
            "ESP32-S3 GPIO to MDD3A driver to two %s motors" % mot("left")["motor"].split(",")[0])
    e = D.ESP32
    s.box("esp", 0.1, 2.55, 1.45, 4.6, "ESP32-S3", "Freenove board", status=e["status"])
    md = part("mdd3a")
    s.box("mdd", 2.55, 3.35, 3.85, 4.6, md["label"].split()[0], md["sub"], fill="pwm", status=md["status"])
    L, R = mot("left"), mot("right")
    s.box("lm", 4.85, 4.0, 6.05, 4.6, "Left motor", L["motor"].split(",")[0], fill="pwm", status=L["status"])
    s.box("rm", 4.85, 3.15, 6.05, 3.7, "Right motor", R["motor"].split(",")[0], fill="pwm", status=R["status"])
    # +12 V into MDD3A
    e12 = edge("switch", "mdd3a")
    s.wire([(3.2, 5.1), (3.2, 4.6)], "power", e12["status"])
    s.label(3.2, 5.18, e12["net"], "power")
    # 5 V encoder supply
    r5 = part("reg5")
    s.box("reg", 4.85, 4.95, 6.05, 5.3, r5["label"], fill="power", status=r5["status"])
    e5 = edge("reg5", "encoders")
    s.wire([(5.45, 4.95), (5.45, 4.6)], "power", e5["status"])
    s.label(5.4, 4.78, e5["net"] + " (both)", "power", ha="right", bg=False, size=7)
    # GPIO -> MDD3A inputs
    for m, ys, ch in ((L, (4.45, 4.3), L["channel"]), (R, (3.65, 3.5), R["channel"])):
        for pin, y, ab in ((m["in_a"], ys[0], "A"), (m["in_b"], ys[1], "B")):
            g = gpio(pin)
            s.wire([(1.45, y), (2.55, y)], "pwm", g["status"])
            s.label(2.0, y, "GPIO%d → %s%s" % (pin, ch, ab), "pwm", size=7)
    s.label(2.0, 4.66, "PWM %d kHz" % D.MOTOR_PWM_KHZ, "pwm", bg=False)
    # MDD3A outputs -> motors
    s.wire([(3.85, 4.3), (4.85, 4.3)], "pwm", L["status"])
    s.label(4.35, 4.3, "%s out" % L["channel"], "pwm", size=7)
    s.wire([(3.85, 3.45), (4.85, 3.45)], "pwm", R["status"])
    s.label(4.35, 3.45, "%s out" % R["channel"], "pwm", size=7)
    # encoders back to the ESP32
    for dx, dy in ((0.0, 0.0), (0.08, -0.08)):
        s.wire([(5.4 + dx, 3.15), (5.4 + dx, 2.95 + dy), (1.45, 2.95 + dy)], "enc", R["status"], arrow=dx == 0)
        s.wire([(6.05, 4.35 + dy), (6.25 + dx, 4.35 + dy), (6.25 + dx, 2.75 + dy), (1.45, 2.75 + dy)],
               "enc", L["status"], arrow=dx == 0)
    s.label(3.3, 2.91, "Right encoder A/B → GPIO%d/%d" % (R["enc_a"], R["enc_b"]), "enc", size=7)
    s.label(3.3, 2.71, "Left encoder A/B → GPIO%d/%d" % (L["enc_a"], L["enc_b"]), "enc", size=7)
    s.legend(2.42, [("power", "power"), ("pwm", "motor PWM / output"), ("enc", "encoder")])
    rows = [(g["gpio"], g["signal"], g["to"], g["src"]) for g in D.GPIO if g["group"] in ("motor", "encoder")]
    rows += [("-", k, v, src) for k, v, _st, src in D.ENCODER_NOTES]
    table(s, 2.3, [("GPIO", 0.4), ("Signal", 1.55), ("Goes to", 2.35), ("Source", 2.05)], rows, size=7, line=0.11)
    s.footnote(FOOT, y=0.1)
    return s.save(out_png)


def servos_sheet(out_png):
    s = Sheet(W, 5.7)
    p = D.SERVO_PWM
    s.title("Arm servos", "PCA9685 servo driver, %d Hz, %d-%d us pulses" % (p["hz"], p["min_us"], p["max_us"]))
    sd = part("stepdown")
    s.box("sd", 0.1, 4.4, 1.75, 4.95, sd["label"], "set voltage: " + NR, fill="power", status=sd["status"])
    s.box("esp", 0.1, 2.5, 1.75, 3.95, "ESP32-S3", "Freenove board", status=D.ESP32["status"])
    pca = dev("Servo driver")
    s.box("pca", 2.75, 2.5, 4.0, 4.95, "PCA9685", "", fill="i2c", status=pca["status"], title_y=3.9)
    s.text(3.375, 3.72, "bus %d, %s" % (pca["bus"], hx(pca["addr"])), SMALL, color=C["soft"], zorder=4)
    s.text(3.375, 3.57, "%d Hz" % p["hz"], SMALL, color=C["soft"], zorder=4)
    s.text(3.375, 3.42, "%d-%d us" % (p["min_us"], p["max_us"]), SMALL, color=C["soft"], zorder=4)
    ev = edge("stepdown", "pca9685")
    s.wire([(1.75, 4.68), (2.75, 4.68)], "power", ev["status"])
    s.label(2.25, 4.78, "V+ terminal", "power", size=7, bg=False)
    sda, scl = D.I2C_BUSES[0]["sda"], D.I2C_BUSES[0]["scl"]
    s.wire([(1.75, 3.6), (2.75, 3.6)], "i2c", pca["status"], arrow=False)
    s.label(2.25, 3.72, "I2C bus 0 via hub", "i2c", size=7, bg=False)
    s.label(2.25, 3.48, "SDA %d / SCL %d" % (sda, scl), "i2c", size=7, bg=False)
    oe = gpio(40)
    s.wire([(1.75, 2.85), (2.75, 2.85)], "pwm", oe["status"])
    s.label(2.25, 2.97, "GPIO40 → /OE", "pwm", size=7, bg=False)
    s.label(2.25, 2.73, "wire not confirmed", "pwm", size=7, bg=False)
    for i, sv in enumerate(D.SERVOS):
        y1 = 4.95 - i * 0.41
        y0 = y1 - 0.3
        s.box("s%d" % i, 4.95, y0, 6.4, y1, "%s (%s)" % (sv["joint"], sv["servo"]), fill="pwm",
              status=st(sv))
        s.wire([(4.0, y0 + 0.15), (4.95, y0 + 0.15)], "pwm", st(sv))
        s.label(4.45, y0 + 0.15, "ch%d" % sv["ch"], "pwm", size=7)
    s.legend(2.2, [("power", "servo power"), ("i2c", "I2C"), ("pwm", "servo PWM / enable")])
    rows = [(sv["ch"], sv["joint"], sv["servo"], sv["src"]) for sv in D.SERVOS]
    rows.append(("all", "PWM %d Hz, %d-%d us" % (p["hz"], p["min_us"], p["max_us"]), "", p["src"]))
    rows.append(("/OE", "GPIO40: " + oe["signal"], "", oe["src"]))
    table(s, 2.07, [("Ch", 0.45), ("Joint", 1.9), ("Servo", 0.9), ("Source", 3.0)], rows, line=0.125)
    s.footnote(FOOT, y=0.1)
    return s.save(out_png)


def link_sheet(out_png):
    s = Sheet(W, 6.0)
    k, pi, cam = D.LINK, D.PI, D.CAMERA
    s.title("Pi to ESP32 link", "USB serial, %d baud, %s" % (k["baud"], k["framing"]))
    s.box("cam", 0.1, 4.75, 1.9, 5.1, "Camera Module 3", fill="plain", status=st(cam))
    s.box("pi", 0.1, 3.5, 1.9, 4.4, "Raspberry Pi", "3 Model B+", status=st(pi), title_y=4.2)
    s.text(1.0, 3.75, k["pi_device"].split()[0], SMALL, color=C["soft"], zorder=4)
    s.box("pb", 0.1, 2.95, 1.9, 3.25, part("powerbank")["label"], fill="power", status=part("powerbank")["status"])
    s.wire([(1.0, 4.75), (1.0, 4.4)], "csi", st(cam))
    s.label(1.05, 4.575, "CSI ribbon", "csi", size=7, ha="left", bg=False)
    epb = edge("powerbank", "pi")
    s.wire([(1.0, 3.25), (1.0, 3.5)], "power", epb["status"])
    s.label(1.05, 3.375, epb["net"], "power", size=7, ha="left", bg=False)
    s.box("board", 3.0, 2.95, 6.4, 4.75, "Freenove ESP32-S3 board", fill="none",
          status=D.ESP32["status"], title_y=4.58)
    s.box("usbc", 3.15, 3.8, 4.15, 4.3, "USB-C", '"UART" port', fill="usb", status=st(k))
    s.box("ch343", 4.6, 3.8, 6.25, 4.3, "CH343", "USB-serial chip", fill="usb", status=st(k))
    s.box("core", 4.6, 3.05, 6.25, 3.45, "ESP32-S3", "UART0", fill="usb", status=st(k))
    s.wire([(1.9, 4.05), (3.15, 4.05)], "usb", st(k), arrow=False)
    s.label(2.52, 4.17, "USB-A to USB-C", "usb", size=7, bg=False)
    s.label(2.52, 3.93, "DTR/RTS off", "usb", size=7, bg=False)
    s.wire([(4.15, 4.05), (4.6, 4.05)], "usb", st(k), arrow=False)
    tx, rx = gpio(43), gpio(44)
    s.wire([(5.0, 3.45), (5.0, 3.8)], "usb", tx["status"])
    s.label(4.97, 3.625, "GPIO43 TX", "usb", size=7, ha="right", bg=False)
    s.wire([(5.85, 3.8), (5.85, 3.45)], "usb", rx["status"])
    s.label(5.88, 3.625, "GPIO44 RX", "usb", size=7, ha="left", bg=False)
    s.legend(2.66, [("usb", "USB serial"), ("power", "power"), ("csi", "camera")])
    rows = [("Pi", pi["model"], pi["src"]), ("Pi power", pi["power"], pi["src"]),
            ("Cable", k["cable"], k["src"]), ("USB-serial", k["chip"], k["src"]),
            ("ESP32 pins", k["esp_pins"], tx["src"]), ("Speed", "%d baud" % k["baud"], k["src"]),
            ("Framing", k["framing"], k["src"]),
            ("Heartbeat / watchdog", "%d ms / %d ms" % (k["heartbeat_ms"], k["watchdog_ms"]), k["src"]),
            ("DTR / RTS", k["dtr_rts"], k["src"]), ("Pi device", k["pi_device"], k["src"]),
            ("Camera", "%s, %s" % (cam["part"], cam["link"]), cam["src"])]
    table(s, 2.54, [("Item", 0.85), ("Value", 2.35), ("Source", 3.15)], rows, line=0.11, size=7)
    s.footnote(FOOT, y=0.1)
    return s.save(out_png)


if __name__ == "__main__":
    motors_sheet(os.path.join(DIAGRAMS, "wiring_motors_encoders.png"))
    servos_sheet(os.path.join(DIAGRAMS, "wiring_servos.png"))
    link_sheet(os.path.join(DIAGRAMS, "wiring_pi_esp32_link.png"))
    print("wrote 3 sheets to", DIAGRAMS)
