#!/usr/bin/env python3
"""Check every pin, address and channel against the robot software (the truth for pins).

Compares, against the parsed software tree (same parser as make_pin_map.py):
  (a) tools/wiring_data.py: GPIO rows (number, header pin, cited source line), I2C buses,
      I2C devices (address, bus, mux channel), TOF_MUX_CH, COLOUR_MUX_CH, MOTOR_PWM_KHZ,
      MOTORS (driver inputs, channel, encoders), SERVOS (channel -> joint), SERVO_PWM, LINK;
  (b) electrical/pin-map.md: must equal what make_pin_map.py writes now;
  (c) optional --netlist <netlist.csv> from the rc5 schematic generator: I2C, motor driver,
      encoder, /OE, mux channel and (if named) servo nets.
Prints every mismatch and "N mismatches" at the end; exit 1 on any.

Usage (from the repository root):
    python3 electrical/tools/check_pins.py [--sw <software tree>] [--netlist <netlist.csv>] [--bom <bom.csv>]
"""
from __future__ import annotations

import argparse
import csv
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import make_pin_map as mpm  # noqa: E402
import wiring_data as wd  # noqa: E402

PROBLEMS: list[str] = []


def bad(area: str, msg: str) -> None:
    PROBLEMS.append(f"[{area}] {msg}")


def same(area: str, what: str, got, want) -> None:
    if got != want:
        bad(area, f"{what}: has {got!r}, source says {want!r}")


def norm_joint(s: str) -> str:
    return re.sub(r"[\s_]+", " ", s.strip().lower())


# ------------------------------------------------------------------ (a) data block
def check_data(src: dict, d: dict) -> None:
    A = "wiring_data"
    used = d["used"]
    seen = {}
    for row in wd.GPIO:
        role = mpm.data_role(row)
        if role is None:
            bad(A, f"GPIO row {row['gpio']} {row['signal']!r}: no firmware pin role matches this signal")
            continue
        if role in seen:
            bad(A, f"two GPIO rows for {role}: GPIO{seen[role]} and GPIO{row['gpio']}")
        seen[role] = row["gpio"]
        same(A, f"GPIO row {row['signal']!r} gpio", row["gpio"], used[role])
        same(A, f"GPIO{row['gpio']} header pin", row["header"], mpm.FREENOVE_HEADER.get(row["gpio"], "not on header"))
    for role, g in used.items():
        if role not in seen:
            bad(A, f"firmware uses GPIO{g} ({mpm.ROLE_TEXT[role]}) but GPIO has no row for it")
    same(A, "ALL_GPIO", sorted(getattr(wd, "ALL_GPIO", [])), sorted(used.values()))

    khz = src["mod"]["I2C_KHZ"]
    buses = {b["bus"]: b for b in wd.I2C_BUSES}
    for bus in (0, 1):
        b = buses.get(bus)
        if b is None:
            bad(A, f"I2C_BUSES has no bus {bus}")
            continue
        same(A, f"I2C bus {bus} sda", b["sda"], used[f"i2c{bus}_sda"])
        same(A, f"I2C bus {bus} scl", b["scl"], used[f"i2c{bus}_scl"])
        same(A, f"I2C bus {bus} khz", b["khz"], khz)

    exp = mpm.device_expect(src, d)
    names = set()
    for dev in wd.I2C_DEVICES:
        names.add(dev["name"])
        if dev["name"] not in exp:
            bad(A, f"I2C device {dev['name']!r}: not a device the firmware knows")
            continue
        bus, addr, ch = exp[dev["name"]]
        same(A, f"{dev['name']} bus", dev["bus"], bus)
        same(A, f"{dev['name']} address", hex(dev["addr"]), hex(addr) if addr is not None else None)
        same(A, f"{dev['name']} mux channel", dev["mux_ch"], ch)
        if ch is not None and not re.search(rf"\bch(annel)?\s*{ch}\b", dev.get("via", "")):
            bad(A, f"{dev['name']} via text {dev.get('via')!r} does not say mux ch {ch}")
    for n in exp:
        if n not in names:
            bad(A, f"I2C_DEVICES has no row for {n}")
    same(A, "TOF_MUX_CH", dict(wd.TOF_MUX_CH), d["tof_mux"])
    same(A, "COLOUR_MUX_CH", wd.COLOUR_MUX_CH, d["colour_mux"])
    same(A, "MOTOR_PWM_KHZ", wd.MOTOR_PWM_KHZ, src["mod"]["MOTOR_PWM_KHZ"])

    mdd = src["mdd_input"]
    sides = {m["side"]: m for m in wd.MOTORS}
    for side in ("left", "right"):
        m = sides.get(side)
        if m is None:
            bad(A, f"MOTORS has no {side} row")
            continue
        for key, role in (("in_a", "drive_%s_a"), ("in_b", "drive_%s_b"), ("enc_a", "enc_%s_a"), ("enc_b", "enc_%s_b")):
            same(A, f"{side} motor {key}", m[key], used[role % side])
        want_ch = mdd.get(used[f"drive_{side}_a"], "?")[:2]
        same(A, f"{side} motor driver channel", m["channel"], want_ch)

    want = d["servo_joint"]
    got = {s["ch"]: norm_joint(s["joint"]) for s in wd.SERVOS}
    same(A, "SERVOS channel -> joint", got, {k: norm_joint(v) for k, v in want.items()})
    same(A, "SERVO_PWM min_us", wd.SERVO_PWM["min_us"], src["mod"]["SERVO_MIN_US"])
    same(A, "SERVO_PWM max_us", wd.SERVO_PWM["max_us"], src["mod"]["SERVO_MAX_US"])
    same(A, "SERVO_PWM hz", wd.SERVO_PWM["hz"], d["servo_hz"])

    lib = src["lib"]
    if "BAUD" in lib:
        same(A, "LINK baud", wd.LINK["baud"], lib["BAUD"][0])
    if "HEARTBEAT_MS" in lib:
        same(A, "LINK heartbeat_ms", wd.LINK["heartbeat_ms"], lib["HEARTBEAT_MS"][0])
    if "WATCHDOG_MS" in lib:
        same(A, "LINK watchdog_ms", wd.LINK["watchdog_ms"], lib["WATCHDOG_MS"][0])
    pins = [int(x) for x in re.findall(r"GPIO(\d+)", wd.LINK["esp_pins"])]
    same(A, "LINK esp_pins", pins, [used["link_tx"], used["link_rx"]])

    check_citations(src)


def _rows_with_src():
    for group in ("GPIO", "I2C_BUSES", "I2C_DEVICES", "MOTORS", "SERVOS", "POWER_PARTS", "POWER"):
        for row in getattr(wd, group, []):
            yield group, row.get("src", "")
    for k in ("SERVO_PWM", "PI", "LINK", "CAMERA"):
        yield k, getattr(wd, k, {}).get("src", "")


WARNINGS = []


def warn(msg: str) -> None:
    WARNINGS.append(msg)
    print("warning:", msg)


def _no_lines(s: str) -> str:
    """A pin-map line with its source line numbers blanked out."""
    s = re.sub(r"(\.rs|\.toml):\d+(-\d+)?", r"\1:#", s)
    s = re.sub(r":\d+(-\d+)?\b", ":#", s)
    return re.sub(r"\bline \d+", "line #", s)


def check_citations(src: dict) -> None:
    """A cite like 'pins.rs:39 drive_pins!' or 'mod.rs:30 TOF_MUX_CH' must name that line."""
    lines = {f: t.splitlines() for f, t in src["text"].items()}
    for group, s in _rows_with_src():
        for f, n, word in re.findall(r"\b(pins\.rs|mod\.rs|robot\.toml|lib\.rs):(\d+)\s+([A-Za-z_][\w]*)!?", s):
            ln = lines.get(f, [])
            n = int(n)
            text = ln[n - 1] if 0 < n <= len(ln) else ""
            if word not in text:
                hit = [i for i, l in enumerate(ln, 1) if re.search(rf"\b{re.escape(word)}\b", l)]
                if hit:   # comment-only edits move lines: the value check above still holds
                    warn(f"wiring_data {group} cite '{f}:{n} {word}' is now on line {hit[0]}")
                else:
                    bad("wiring_data", f"{group} cite '{f}:{n} {word}': {word} not found in {f}")


# ------------------------------------------------------------------ (b) pin-map.md
def check_pin_map(sw: Path) -> None:
    path = mpm.OUT
    if not path.is_file():
        bad("pin-map.md", f"{path.name} missing: run make_pin_map.py")
        return
    want = mpm.build(sw).splitlines()
    got = path.read_text(encoding="utf-8").splitlines()
    if want != got and [_no_lines(l) for l in want] == [_no_lines(l) for l in got]:
        # only source line numbers moved (comment edits): values are unchanged
        warn("pin-map.md: source line numbers are out of date (values match); rerun make_pin_map.py")
        return
    if want != got:
        diff = [(i + 1, g, w) for i, (g, w) in enumerate(zip(got, want)) if g != w]
        if len(got) != len(want):
            diff.append((min(len(got), len(want)) + 1, f"<{len(got)} lines>", f"<{len(want)} lines>"))
        for i, g, w in diff[:10]:
            bad("pin-map.md", f"line {i}: file has {g!r}, source gives {w!r}")
        if len(diff) > 10:
            bad("pin-map.md", f"... {len(diff) - 10} more differing lines (rerun make_pin_map.py)")


# ------------------------------------------------------------------ (c) netlist
PIN_RE = re.compile(r"^\s*([A-Za-z]+\d+)\.([^\s(]+)(?:\(([^)]*)\))?\s*$")


def expand_refdes(field: str) -> list[str]:
    out = []
    for part in re.split(r"[,;]\s*", field):
        part = part.strip()
        m = re.fullmatch(r"([A-Za-z]+)(\d+)\s*-\s*(?:[A-Za-z]+)?(\d+)", part)
        if m:
            out += [f"{m[1]}{i}" for i in range(int(m[2]), int(m[3]) + 1)]
        elif re.fullmatch(r"[A-Za-z]+\d+", part):
            out.append(part)
    return out


def read_bom(path: Path | None) -> dict:
    """refdes -> one lower-case text (part + value + notes)."""
    parts = {}
    if not path or not path.is_file():
        return parts
    with path.open(newline="", encoding="utf-8") as fh:
        for row in csv.DictReader(fh):
            ref = row.get("refdes") or row.get("Refdes") or row.get("ref") or ""
            text = " ".join(v for v in row.values() if isinstance(v, str)).lower()
            for r in expand_refdes(ref):
                parts.setdefault(r, "")
                parts[r] += " " + text
    return parts


def read_netlist(path: Path) -> dict:
    """net name -> list of (refdes, pin, name)."""
    nets = {}
    with path.open(newline="", encoding="utf-8") as fh:
        rd = csv.reader(fh)
        head = [h.strip().lower() for h in next(rd)]
        ni = next((i for i, h in enumerate(head) if h in ("net", "net name", "name")), 0)
        pi = next((i for i, h in enumerate(head) if h.startswith("pins") or h == "nodes"), None)
        if pi is None:
            raise SystemExit(f"{path.name}: no 'pins' column in {head}")
        for row in rd:
            if len(row) <= max(ni, pi) or not row[ni].strip():
                continue
            pins = []
            for tok in row[pi].split(";"):
                m = PIN_RE.match(tok)
                if m:
                    pins.append((m[1], m[2], m[3] or ""))
            nets[row[ni].strip()] = pins
    return nets


def find_ref(bom: dict, *words, default=None):
    for r, t in sorted(bom.items()):
        if all(w in t for w in words):
            return r
    return default


def check_netlist(path: Path, bom_path: Path | None, src: dict, d: dict) -> None:
    N = "netlist"
    nets = read_netlist(path)
    bom = read_bom(bom_path or path.with_name("bom.csv"))
    esp = find_ref(bom, "esp32", default="U1")
    mdd = find_ref(bom, "mdd3a", default="A2")
    mux = find_ref(bom, "pca9546", default="A6")
    pca = find_ref(bom, "pca9685", default="A4")
    used = d["used"]

    def gpios(net: str) -> list[int]:
        out = []
        for ref, pin, name in nets.get(net, []):
            if ref != esp:
                continue
            m = re.fullmatch(r"GPIO(\d+)", name or "")
            if m:
                out.append(int(m[1]))
            else:  # header position only: look it up
                g = next((k for k, v in mpm.FREENOVE_HEADER.items() if v == pin), None)
                if g is not None:
                    out.append(g)
        return out

    def want_net(net: str, gpio: int, what: str) -> None:
        if net not in nets:
            bad(N, f"net {net} ({what}) not in the netlist")
            return
        got = gpios(net)
        if got != [gpio]:
            bad(N, f"net {net} ({what}): ESP32 pin {', '.join(f'GPIO{g}' for g in got) or 'none'}, "
                   f"firmware uses GPIO{gpio}")

    want_net("I2C0_SDA", used["i2c0_sda"], "I2C bus 0 SDA")
    want_net("I2C0_SCL", used["i2c0_scl"], "I2C bus 0 SCL")
    for net, role in (("I2C1_SDA", "i2c1_sda"), ("I2C1_SCL", "i2c1_scl")):
        if net in nets:
            want_net(net, used[role], net)
    want_net("PCA_OE", used["servo_oe"], "PCA9685 /OE")

    # driver inputs: MDD_M2A etc. carry the GPIO the firmware drives for that side
    side_of_chan = {}
    for side in ("left", "right"):
        for ab in ("a", "b"):
            g = used[f"drive_{side}_{ab}"]
            inp = src["mdd_input"].get(g)
            if inp:
                side_of_chan[inp[:2]] = side
                want_net(f"MDD_{inp}", g, f"{side} motor input {ab.upper()}")

    # driver outputs: MOTORn_x on the MDD3A must reach the motor drawn on that side
    def side_of_net(net: str):
        n = net.upper()
        if re.search(r"(^|_)(L|LEFT)(_|$)", n):
            return "left"
        if re.search(r"(^|_)(R|RIGHT)(_|$)", n):
            return "right"
        return None

    motor_ref = {}
    for net, pins in nets.items():
        for ref, pin, _ in pins:
            m = re.fullmatch(r"MOTOR(\d)_[AB]", pin.upper())
            if ref == mdd and m:
                chan = f"M{m[1]}"
                side = side_of_net(net)
                others = [r for r, _p, _n in pins if r != mdd]
                if side is None:
                    bad(N, f"net {net}: MDD3A {chan} output, net name does not say left or right")
                elif side_of_chan.get(chan) and side != side_of_chan[chan]:
                    bad(N, f"net {net}: MDD3A {chan} output drives the {side} motor "
                           f"({', '.join(others)}), firmware drives the {side_of_chan[chan]} wheel on {chan}")
                for r in others:
                    motor_ref.setdefault(side, set()).add(r)

    # encoders: ENC_L_A = left A etc.
    for side, s in (("left", "L"), ("right", "R")):
        for ab in ("a", "b"):
            net = next((n for n in (f"ENC_{s}_{ab.upper()}", f"ENC_{side.upper()}_{ab.upper()}") if n in nets), None)
            if net is None:
                bad(N, f"no encoder net for {side} {ab.upper()}")
                continue
            want_net(net, used[f"enc_{side}_{ab}"], f"{side} encoder {ab.upper()}")
            mots = {r for r, _p, _n in nets[net] if r.startswith("M")}
            if motor_ref.get(side) and mots and not (mots & motor_ref[side]):
                bad(N, f"net {net}: encoder of motor {', '.join(sorted(mots))}, but the {side} motor "
                       f"output nets go to {', '.join(sorted(motor_ref[side]))}")

    # any ESP32 GPIO on a signal net that the firmware does not use
    allowed = set(used.values())
    for net, pins in nets.items():
        for ref, pin, name in pins:
            m = re.fullmatch(r"GPIO(\d+)", name or "")
            if ref == esp and m and int(m[1]) not in allowed:
                bad(N, f"net {net}: GPIO{m[1]} is not used by the firmware")

    # mux channels: which part hangs on each PCA9546 channel
    want_ch = {f"ToF {k}": v for k, v in d["tof_mux"].items()}
    want_ch["Colour sensor"] = d["colour_mux"]

    def part_of(ref: str):
        t = bom.get(ref, "")
        if "tcs34725" in t or "colour" in t or "color" in t:
            return "Colour sensor"
        if "vl53" in t or "tof" in t:
            m = re.search(rf"\b{ref.lower()}\s+(left|front|right)\b", t)
            if m:
                return f"ToF {m[1]}"
            m = re.search(r"\b(left|front|right)\b", t)
            return f"ToF {m[1]}" if m else "ToF ?"
        return None

    found = {}
    for net, pins in nets.items():
        chans = set()
        for ref, pin, _ in pins:
            if ref == mux:
                m = re.search(r"ch(\d)", pin.lower())
                if m:
                    chans.add(int(m[1]))
        if len(chans) != 1 or not re.search(r"SDA|SCL", net.upper()):
            continue
        ch = chans.pop()
        for ref, _p, _n in pins:
            if ref != mux:
                part = part_of(ref) or f"{ref} (unknown part)"
                found.setdefault(part, set()).add(ch)
    for part, ch in want_ch.items():
        got = found.get(part)
        if not got:
            bad(N, f"{part}: not found on any mux channel (expected ch {ch})")
        elif got != {ch}:
            bad(N, f"{part}: on mux ch {', '.join(map(str, sorted(got)))}, firmware expects ch {ch}")

    # servo channels, only if the netlist or BOM names the joints
    joint_words = {norm_joint(v): k for k, v in d["servo_joint"].items()}
    named = 0
    for net, pins in nets.items():
        chs = [int(m[1]) for ref, pin, _ in pins if ref == pca for m in [re.fullmatch(r"CH(\d+)", pin.upper())] if m]
        if len(chs) != 1:
            continue
        text = norm_joint(net) + " " + " ".join(bom.get(r, "") for r, _p, _n in pins if r != pca)
        text = text.replace("_", " ")
        hits = [j for j in sorted(joint_words, key=len, reverse=True) if re.search(rf"\b{j}\b", text)]
        if "wrist pitch" not in hits and "wrist roll" not in hits and re.search(r"\bwrist\b(?! roll)", text):
            hits.insert(0, "wrist pitch")
        if hits:
            named += 1
            j = hits[0]
            if joint_words[j] != chs[0]:
                bad(N, f"net {net}: PCA9685 ch{chs[0]} drawn as {j}, robot.toml puts {j} on ch{joint_words[j]}")
    if not named:
        print("note: the netlist does not name the arm joints on its servo nets; servo channels not checked")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Check pins in wiring_data.py, pin-map.md and a netlist against the software.")
    ap.add_argument("--sw", type=Path, default=mpm.DEFAULT_SW, help="robot software tree (default: software/ next to electrical/)")
    ap.add_argument("--netlist", type=Path, help="netlist.csv from the schematic generator (optional)")
    ap.add_argument("--bom", type=Path, help="bom.csv for --netlist (default: bom.csv next to it)")
    ap.add_argument("--skip-pin-map", action="store_true", help="do not compare pin-map.md")
    a = ap.parse_args(argv)
    src = mpm.parse_sources(a.sw)
    d = mpm.derived(src)
    check_data(src, d)
    if not a.skip_pin_map:
        check_pin_map(a.sw)
    if a.netlist:
        check_netlist(a.netlist, a.bom, src, d)
    for p in PROBLEMS:
        print(p)
    print(f"{len(PROBLEMS)} mismatch{'es' if len(PROBLEMS) != 1 else ''}")
    return 1 if PROBLEMS else 0


if __name__ == "__main__":
    sys.exit(main())
