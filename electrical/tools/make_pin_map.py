#!/usr/bin/env python3
"""Generate electrical/pin-map.md from the robot software (the truth for pins).

GPIO numbers, I2C addresses, mux channels and servo channels are parsed from the
software tree:
    esp32/src/config/pins.rs   pin macros (link_pins!, drive_pins!, ...) and PCA9685_BUS
    esp32/src/config/mod.rs    ADDR_*, TOF_MUX_CH, I2C_KHZ, MOTOR_PWM_KHZ, SERVO_*
    config/robot.toml          [arm] joint_names and channel
    protocol/src/lib.rs        link baud rate, heartbeat, watchdog
wiring_data.py (next to this script) only adds words: header labels, where a wire goes,
how sure we are (status).

Usage:
    python3 electrical/tools/make_pin_map.py                  # software/ next to electrical/
    python3 electrical/tools/make_pin_map.py --sw <robot-software-checkout>
    python3 electrical/tools/make_pin_map.py --stdout         # print, do not write
Standard library only (Python 3.11 or newer, for tomllib).
"""
from __future__ import annotations

import argparse
import re
import sys
import tomllib
from pathlib import Path

HERE = Path(__file__).resolve().parent
ELECTRICAL = HERE.parent
REPO = ELECTRICAL.parent
DEFAULT_SW = REPO / "software"
OUT = ELECTRICAL / "pin-map.md"

sys.path.insert(0, str(HERE))
import wiring_data as wd  # noqa: E402

# Freenove ESP32-S3 WROOM (FNK0085) header: GPIO -> header position (L = left row, R = right
# row, counted from the USB end). Board fact, same as the rc5 pin-map.csv.
FREENOVE_HEADER = {
    4: "L3", 5: "L4", 6: "L5", 7: "L6", 15: "L7", 16: "L8", 17: "L9", 18: "L10", 8: "L11",
    3: "L12", 46: "L13", 9: "L14", 10: "L15", 11: "L16", 12: "L17", 13: "L18", 14: "L19",
    43: "R1", 44: "R2", 1: "R3", 2: "R4", 42: "R5", 41: "R6", 40: "R7", 39: "R8", 38: "R9",
    37: "R10", 36: "R11", 35: "R12", 0: "R13", 45: "R14", 48: "R15", 47: "R16", 21: "R17",
    20: "R18", 19: "R19",
}

# Pin macros in pins.rs and the meaning of each pin they return, in order.
MACRO_ROLES = {
    "link_pins": ["link_tx", "link_rx"],
    "status_led_pin": ["led"],
    "drive_pins": ["drive_left_a", "drive_left_b", "drive_right_a", "drive_right_b"],
    "encoder_pins": ["enc_left_a", "enc_left_b", "enc_right_a", "enc_right_b"],
    "i2c0_pins": ["i2c0_sda", "i2c0_scl"],
    "i2c1_pins": ["i2c1_sda", "i2c1_scl"],
    "servo_oe_pin": ["servo_oe"],
}
ROLE_TEXT = {
    "link_tx": "UART0 TX (Pi link)", "link_rx": "UART0 RX (Pi link)", "led": "Status LED",
    "drive_left_a": "Left motor input A", "drive_left_b": "Left motor input B",
    "drive_right_a": "Right motor input A", "drive_right_b": "Right motor input B",
    "enc_left_a": "Left encoder A", "enc_left_b": "Left encoder B",
    "enc_right_a": "Right encoder A", "enc_right_b": "Right encoder B",
    "i2c0_sda": "I2C bus 0 SDA", "i2c0_scl": "I2C bus 0 SCL",
    "i2c1_sda": "I2C bus 1 SDA", "i2c1_scl": "I2C bus 1 SCL",
    "servo_oe": "PCA9685 /OE (low = servos on)",
}
ROLE_ORDER = [r for roles in MACRO_ROLES.values() for r in roles]

SW_FILES = {
    "pins": "esp32/src/config/pins.rs",
    "mod": "esp32/src/config/mod.rs",
    "toml": "config/robot.toml",
    "lib": "protocol/src/lib.rs",
}


def data_role(row: dict) -> str | None:
    """Role of a wiring_data GPIO row, read from its signal text."""
    s = row["signal"].lower()
    m = re.match(r"(left|right) motor ([ab])\b", s)
    if m:
        return f"drive_{m[1]}_{m[2]}"
    m = re.match(r"(left|right) encoder ([ab])\b", s)
    if m:
        return f"enc_{m[1]}_{m[2]}"
    m = re.match(r"i2c bus (\d) (sda|scl)", s)
    if m:
        return f"i2c{m[1]}_{m[2]}"
    if s.startswith("uart0 tx"):
        return "link_tx"
    if s.startswith("uart0 rx"):
        return "link_rx"
    if "status led" in s:
        return "led"
    if "/oe" in s:
        return "servo_oe"
    return None


def _int(text: str) -> int:
    t = text.strip().replace("_", "")
    return int(t, 16) if t.lower().startswith("0x") else int(t)


def _line_of(text: str, pos: int) -> int:
    return text.count("\n", 0, pos) + 1


def parse_sources(sw: Path) -> dict:
    """Read the software tree. Every number comes with the line it was found on."""
    sw = Path(sw)
    missing = [rel for key, rel in SW_FILES.items() if key != "lib" and not (sw / rel).is_file()]
    if missing:
        raise SystemExit(f"software tree {sw.name!r} lacks: {', '.join(missing)} (use --sw <dir>)")
    pins_txt = (sw / SW_FILES["pins"]).read_text(encoding="utf-8")
    mod_txt = (sw / SW_FILES["mod"]).read_text(encoding="utf-8")
    toml_txt = (sw / SW_FILES["toml"]).read_text(encoding="utf-8")
    lib_path = sw / SW_FILES["lib"]
    lib_txt = lib_path.read_text(encoding="utf-8") if lib_path.is_file() else ""
    src = {"roles": {}, "role_line": {}, "macro_line": {},
           "text": {"pins.rs": pins_txt, "mod.rs": mod_txt, "robot.toml": toml_txt, "lib.rs": lib_txt}}

    # pin macros: macro_rules! name { ($p:ident) => { ($p.GPIO13, $p.GPIO14, ...) }; }
    for m in re.finditer(r"macro_rules!\s+(\w+)\s*\{(.*?)\n\}", pins_txt, re.S):
        name, body = m[1], m[2]
        if name not in MACRO_ROLES:
            continue
        nums = [int(n) for n in re.findall(r"\bGPIO(\d+)\b", body)]
        roles = MACRO_ROLES[name]
        if len(nums) != len(roles):
            raise SystemExit(f"pins.rs {name}!: expected {len(roles)} pins, found {nums}")
        line = _line_of(pins_txt, m.start())
        src["macro_line"][name] = line
        for role, n in zip(roles, nums):
            src["roles"][role] = n
            src["role_line"][role] = f"pins.rs:{line} {name}!"
    lost = [n for n in MACRO_ROLES if n not in src["macro_line"]]
    if lost:
        raise SystemExit(f"pins.rs: macro(s) not found: {', '.join(lost)}")
    m = re.search(r"const\s+PCA9685_BUS\s*:\s*u8\s*=\s*(\d+)", pins_txt)
    if not m:
        raise SystemExit("pins.rs: const PCA9685_BUS not found")
    src["pca_bus"], src["pca_bus_line"] = int(m[1]), _line_of(pins_txt, m.start())
    # MDD3A input name per GPIO, from the doc comment "pin-map L16 GPIO11 MDD_M1A, ..."
    src["mdd_input"] = {int(g): n for g, n in re.findall(r"GPIO(\d+)\s+MDD_(M\d[AB])", pins_txt)}
    # Pins to avoid, from the header comment: "GPIO35-37 = octal PSRAM (never use), GPIO0/3/45/46 = ..."
    head = " ".join(l[3:].strip() for l in pins_txt.splitlines() if l.startswith("//!"))
    avoid = []
    for spec, why in re.findall(r"GPIO([\d/\-]+)\s*=\s*(.+?)(?=,\s*GPIO[\d/\-]+\s*=|\.\s|\.$|$)", head):
        nums = []
        for part in spec.split("/"):
            if "-" in part:
                a, b = part.split("-")
                nums += list(range(int(a), int(b) + 1))
            else:
                nums.append(int(part))
        avoid.append((nums, why.strip().rstrip(".")))
    src["avoid"] = avoid

    # mod.rs constants
    consts, const_line = {}, {}
    for m in re.finditer(r"pub const (\w+)\s*:\s*([^=]+?)=\s*([^;]+);", mod_txt):
        name, val = m[1], m[3].strip()
        const_line[name] = _line_of(mod_txt, m.start())
        try:
            if val.startswith("["):
                consts[name] = [_int(v) for v in val.strip("[]").split(",") if v.strip()]
            else:
                consts[name] = _int(val)
        except ValueError:
            consts[name] = val
    src["mod"], src["mod_line"] = consts, const_line
    for need in ("ADDR_PCA9685", "ADDR_MUX", "ADDR_VL53L4CD", "ADDR_TCS34725", "TOF_MUX_CH",
                 "I2C_KHZ", "MOTOR_PWM_KHZ", "SERVO_MIN_US", "SERVO_MAX_US"):
        if need not in consts:
            raise SystemExit(f"mod.rs: const {need} not found")
    m = re.search(r"IMU \(BMI270, bus (\d+), (0x[0-9a-fA-F]+)", mod_txt)
    src["imu"] = (int(m[1]), _int(m[2]), _line_of(mod_txt, m.start())) if m else None

    # robot.toml [arm]
    arm = tomllib.loads(toml_txt)["arm"]
    src["joint_names"], src["servo_channel"] = list(arm["joint_names"]), list(arm["channel"])
    src["toml_line"] = next(i for i, l in enumerate(toml_txt.splitlines(), 1)
                            if re.match(r"\s*channel\s*=", l))

    # protocol/src/lib.rs
    lib = {}
    for name in ("BAUD", "WATCHDOG_MS", "HEARTBEAT_MS"):
        m = re.search(rf"pub const {name}\s*:\s*\w+\s*=\s*([\d_]+)\s*;", lib_txt)
        if m:
            lib[name] = (_int(m[1]), _line_of(lib_txt, m.start()))
    src["lib"] = lib
    return src


def joint_label(name: str) -> str:
    return {"wrist": "wrist pitch", "wrist_roll": "wrist roll"}.get(name, name.replace("_", " "))


def derived(src: dict) -> dict:
    """Facts that follow from the parsed values."""
    tof = src["mod"]["TOF_MUX_CH"]
    free = [c for c in range(4) if c not in tof]
    joints = {ch: joint_label(n) for n, ch in zip(src["joint_names"], src["servo_channel"])}
    period = src["mod"].get("SERVO_PERIOD_US")
    return {
        "tof_mux": dict(zip(("left", "front", "right"), tof)),
        # mod.rs ColourSpot::Bus0FreeMux: the lowest mux channel that TOF_MUX_CH does not use
        "colour_mux": free[0] if free else None,
        "servo_joint": dict(sorted(joints.items())),
        "servo_hz": round(1e6 / period) if isinstance(period, int) else None,
        "used": {r: src["roles"][r] for r in ROLE_ORDER},
    }


def device_expect(src: dict, d: dict) -> dict:
    """Expected (bus, addr, mux_ch) per wiring_data I2C device name, from the source."""
    c = src["mod"]
    imu_bus, imu_addr = (src["imu"][0], src["imu"][1]) if src["imu"] else (None, None)
    out = {
        "IMU": (imu_bus, imu_addr, None),
        "I2C mux": (0, c["ADDR_MUX"], None),
        "Servo driver": (src["pca_bus"], c["ADDR_PCA9685"], None),
        "Colour sensor": (0, c["ADDR_TCS34725"], d["colour_mux"]),
    }
    for side, ch in d["tof_mux"].items():
        out[f"ToF {side}"] = (0, c["ADDR_VL53L4CD"], ch)
    return out


def table(head: list[str], rows: list[list]) -> list[str]:
    out = ["| " + " | ".join(head) + " |", "|" + "|".join("---" for _ in head) + "|"]
    out += ["| " + " | ".join(str(c).replace("|", "/") for c in r) + " |" for r in rows]
    return out


def build(sw: Path) -> str:
    src = parse_sources(sw)
    d = derived(src)
    mod, ml, mline = src["mod"], src["mod_line"], src["macro_line"]
    by_role = {data_role(r): r for r in wd.GPIO}
    L = ["# ESP32 pin map (as built)", ""]
    L.append("Generated by `tools/make_pin_map.py` from the robot software "
             "(`software/esp32/src/config/pins.rs`, `software/esp32/src/config/mod.rs`, "
             "`software/config/robot.toml`, `software/protocol/src/lib.rs`) plus the wording in "
             "`tools/wiring_data.py`. Do not edit by hand. Regenerate from the repository root: "
             "`python3 electrical/tools/make_pin_map.py`; check: `python3 electrical/tools/check_pins.py`.")
    L.append("")
    L.append("Board: Freenove ESP32-S3 WROOM (FNK0085). Header pin L*n* / R*n* = left / right row, "
             "pin *n* counted from the USB end. Status: **as-built** = confirmed on the robot; "
             "**design** = from the rc5 wiring drawings, nothing on the robot contradicts it; "
             "**not recorded** = nobody wrote it down.")
    L.append("")

    # ---- GPIO
    L += ["## ESP32 GPIO in use", ""]
    rows = []
    for role in ROLE_ORDER:
        g = d["used"][role]
        r = by_role.get(role)
        if r is not None and r["gpio"] == g:
            sig, to, st = r["signal"], r["to"], r["status"]
        else:
            sig, to, st = ROLE_TEXT[role], "(no matching row in wiring_data.py)", "check"
        rows.append([f"GPIO{g}", FREENOVE_HEADER.get(g, "not on header"), sig, to, st, src["role_line"][role]])
    rows.sort(key=lambda x: int(x[0][4:]))
    L += table(["GPIO", "Header pin", "Signal", "Goes to", "Status", "Source"], rows)
    L.append("")

    # ---- I2C buses
    L += ["## I2C buses", ""]
    words = {b["bus"]: b["use"] for b in wd.I2C_BUSES}
    rows = []
    for bus in (0, 1):
        sda, scl = d["used"][f"i2c{bus}_sda"], d["used"][f"i2c{bus}_scl"]
        rows.append([bus, f"GPIO{sda}", f"GPIO{scl}", f"{mod['I2C_KHZ']} kHz", words.get(bus, ""),
                     f"pins.rs:{mline[f'i2c{bus}_pins']}; mod.rs:{ml['I2C_KHZ']}"])
    L += table(["Bus", "SDA", "SCL", "Clock", "What is on it", "Source"], rows)
    L.append("")

    # ---- I2C devices
    L += ["## I2C devices", ""]
    exp = device_expect(src, d)
    rows = []
    for dev in wd.I2C_DEVICES:
        bus, addr, ch = exp.get(dev["name"], (dev["bus"], dev["addr"], dev["mux_ch"]))
        conn = dev["via"] if ch is None else f"PCA9546 mux channel {ch}"
        rows.append([dev["name"], dev["part"], "?" if addr is None else f"0x{addr:02X}",
                     "?" if bus is None else bus, "-" if ch is None else ch, conn, dev["status"]])
    L += table(["Device", "Part", "Address", "Bus", "Mux ch", "Connection", "Status"], rows)
    L.append("")
    L.append(f"The three ToF sensors and the colour sensor all answer at 0x{mod['ADDR_VL53L4CD']:02X}, "
             "so each sits on its own mux channel. The PCA9685 also answers the all-call address 0x70 "
             "(same as the mux); the firmware switches all-call off at boot, before it talks to the mux. "
             f"Sources: mod.rs:{ml['ADDR_PCA9685']}-{ml['ADDR_TCS34725']} (addresses), "
             f"mod.rs:{ml['TOF_MUX_CH']} TOF_MUX_CH (ToF channels), "
             f"mod.rs:{ml.get('COLOUR_SEARCH', '?')} COLOUR_SEARCH (colour sensor on the free mux channel), "
             f"pins.rs:{src['pca_bus_line']} PCA9685_BUS (servo driver bus).")
    L.append("")

    # ---- Motors
    L += ["## Motor driver (Cytron MDD3A) and encoders", ""]
    rows = []
    mdd = src["mdd_input"]
    for side in ("left", "right"):
        a, b = d["used"][f"drive_{side}_a"], d["used"][f"drive_{side}_b"]
        ea, eb = d["used"][f"enc_{side}_a"], d["used"][f"enc_{side}_b"]
        mot = next((m["motor"] for m in wd.MOTORS if m["side"] == side), "")
        rows.append([side.capitalize(), mdd.get(a, "?")[:2],
                     f"{mdd.get(a, '?')} = GPIO{a}, {mdd.get(b, '?')} = GPIO{b}",
                     f"A = GPIO{ea}, B = GPIO{eb}", mot])
    L += table(["Wheel", "MDD3A channel", "Driver inputs", "Encoder", "Motor"], rows)
    L.append("")
    L.append(f"PWM at {mod['MOTOR_PWM_KHZ']} kHz on the two inputs of each channel (mod.rs:{ml['MOTOR_PWM_KHZ']}). "
             "The left wheel is on channel M2 and the right wheel on M1, the reverse of the rc5 drawing; "
             f"this was found on the robot and fixed in software (pins.rs:{mline['drive_pins']}, "
             f":{mline['encoder_pins']}).")
    L.append("")
    for name, val, st, _s in getattr(wd, "ENCODER_NOTES", []):
        L.append(f"- {name} ({st}): {val}.")
    L.append("")

    # ---- Servos
    L += ["## Arm servos (PCA9685 channels)", ""]
    servo = {s["ch"]: s for s in wd.SERVOS}
    rows = [[ch, joint, servo.get(ch, {}).get("servo", "")] for ch, joint in d["servo_joint"].items()]
    L += table(["Channel", "Joint", "Servo"], rows)
    L.append("")
    L.append(f"Source: robot.toml:{src['toml_line']} [arm] channel. Pulses at {d['servo_hz']} Hz, "
             f"clamped to {mod['SERVO_MIN_US']}-{mod['SERVO_MAX_US']} us "
             f"(mod.rs:{ml.get('SERVO_PRESCALE', '?')}, :{ml['SERVO_MIN_US']}-{ml['SERVO_MAX_US']}). "
             f"The servo outputs stay off (limp) until the firmware pulls /OE (GPIO{d['used']['servo_oe']}) low.")
    L.append("")

    # ---- Link
    L += ["## Raspberry Pi to ESP32 link", ""]
    lib = src["lib"]
    rows = [
        ["Pi", f"{wd.PI['model']}, {wd.PI['power']}"],
        ["Cable", wd.LINK["cable"]],
        ["ESP32 side", f"{wd.LINK['chip']} on the board, UART0 TX GPIO{d['used']['link_tx']} / "
                       f"RX GPIO{d['used']['link_rx']} (pins.rs:{mline['link_pins']})"],
        ["Pi side", wd.LINK["pi_device"]],
    ]
    if "BAUD" in lib:
        rows.append(["Serial", f"{lib['BAUD'][0]} baud, {wd.LINK['framing']} (lib.rs:{lib['BAUD'][1]})"])
    if "HEARTBEAT_MS" in lib and "WATCHDOG_MS" in lib:
        rows.append(["Safety", f"the Pi sends a frame at least every {lib['HEARTBEAT_MS'][0]} ms; the ESP32 "
                               f"stops motors and servos after {lib['WATCHDOG_MS'][0]} ms without one "
                               f"(lib.rs:{lib['WATCHDOG_MS'][1]}-{lib['HEARTBEAT_MS'][1]})"])
    rows.append(["Opening the port", f"DTR and RTS {wd.LINK['dtr_rts']}"])
    rows.append(["Camera", f"{wd.CAMERA['part']}, {wd.CAMERA['link']}"])
    L += table(["Item", "Value"], rows)
    L.append("")

    # ---- Avoid
    L += ["## Pins to avoid on this board", ""]
    used = {g: r for r, g in d["used"].items()}
    rows = []
    for nums, why in src["avoid"]:
        inuse = [n for n in nums if n in used]
        note = "not used" if not inuse else "used: " + ", ".join(f"GPIO{n} = {ROLE_TEXT[used[n]]}" for n in inuse)
        rows.append([", ".join(f"GPIO{n}" for n in nums), why, note])
    L += table(["GPIO", "Why", "On this robot"], rows)
    L.append("")
    L.append("Source: the header comment of pins.rs. GPIO46 is a strapping pin used here as I2C SDA: its "
             "pull-up holds it high at reset, which is safe for a normal boot; if flashing ever fails to "
             f"connect, suspect this pin first (pins.rs, comment above i2c0_pins! at line {mline['i2c0_pins']}). "
             "GPIO40 is also a micro-SD data line, so the SD slot stays empty "
             f"(comment above servo_oe_pin! at line {mline['servo_oe_pin']}).")
    L.append("")

    # ---- Not recorded
    L += ["## Not recorded", "", "Nobody wrote these down; the drawings say \"not recorded\" instead of guessing.", ""]
    L += [f"- {x}" for x in wd.NOT_RECORDED]
    L.append("")
    return "\n".join(L)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Generate electrical/pin-map.md from the robot software.")
    ap.add_argument("--sw", type=Path, default=DEFAULT_SW,
                    help="robot software tree (holds esp32/src/config/ and config/robot.toml); "
                         "default: software/ next to electrical/")
    ap.add_argument("--out", type=Path, default=OUT, help="output file (default: electrical/pin-map.md)")
    ap.add_argument("--stdout", action="store_true", help="print instead of writing")
    a = ap.parse_args(argv)
    text = build(a.sw)
    if a.stdout:
        print(text)
    else:
        a.out.write_text(text, encoding="utf-8")
        print(f"wrote {a.out.name} ({text.count(chr(10)) + 1} lines)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
