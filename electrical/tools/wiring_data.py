"""As-built wiring data for the Group 5 maze robot: the ONE data block that the pin map,
the wiring sheets and the pin checker all read.

Every row carries "src": where the fact comes from.
  pins.rs   = software/esp32/src/config/pins.rs   (ESP32 GPIO assignment; the truth for pins)
  mod.rs    = software/esp32/src/config/mod.rs    (I2C addresses, ToF mux channels, PWM settings)
  robot.toml= software/config/robot.toml          (servo channel per arm joint)
  lib.rs    = software/protocol/src/lib.rs        (Pi-ESP32 link settings)
  encoders.rs = software/esp32/src/encoders.rs    (encoder input set-up)
  docs/HARDWARE.md = the repository's hardware summary (parts the software talks to)
  test log  = dated bench/robot test in the team's log (not shipped)
  rc5       = rc5 wiring release (electrical/schematic.pdf, netlist.csv): design value, not contradicted
"status" says how sure we are:
  as-built     = confirmed on the robot (probe, test or firmware that runs the robot)
  design       = from the rc5 wiring release; nothing on the robot contradicts it
  not recorded = nobody wrote it down; the sheets print "not recorded", never a guess
"""

# ---------------------------------------------------------------- ESP32 GPIO in use
# Freenove ESP32-S3 WROOM board (FNK0085). header = Freenove header position (rc5 pin-map.csv).
GPIO = [
    dict(gpio=43, header="R1", signal="UART0 TX", group="link",
         to="CH343 USB-serial chip on the board, then USB to the Pi", status="as-built",
         src="pins.rs link_pins!; lib.rs:31"),
    dict(gpio=44, header="R2", signal="UART0 RX", group="link",
         to="CH343 USB-serial chip on the board, then USB to the Pi", status="as-built",
         src="pins.rs link_pins!; lib.rs:31"),
    dict(gpio=2, header="R4", signal="Status LED", group="board",
         to="on-board LED (high = on), nothing on the header", status="as-built",
         src="pins.rs status_led_pin!"),
    dict(gpio=13, header="L18", signal="Left motor A (MDD3A M2A)", group="motor",
         to="MDD3A input M2A", status="as-built", src="pins.rs drive_pins! (swap found 2026-11-24)"),
    dict(gpio=14, header="L19", signal="Left motor B (MDD3A M2B)", group="motor",
         to="MDD3A input M2B", status="as-built", src="pins.rs drive_pins!"),
    dict(gpio=11, header="L16", signal="Right motor A (MDD3A M1A)", group="motor",
         to="MDD3A input M1A", status="as-built", src="pins.rs drive_pins!"),
    dict(gpio=12, header="L17", signal="Right motor B (MDD3A M1B)", group="motor",
         to="MDD3A input M1B", status="as-built", src="pins.rs drive_pins!"),
    dict(gpio=17, header="L9", signal="Left encoder A", group="encoder",
         to="left motor Hall encoder A", status="as-built", src="pins.rs encoder_pins!; mod.rs encoder wiring comment"),
    dict(gpio=18, header="L10", signal="Left encoder B", group="encoder",
         to="left motor Hall encoder B", status="as-built", src="pins.rs encoder_pins!"),
    dict(gpio=15, header="L7", signal="Right encoder A", group="encoder",
         to="right motor Hall encoder A", status="as-built", src="pins.rs encoder_pins!; mod.rs encoder wiring comment"),
    dict(gpio=16, header="L8", signal="Right encoder B", group="encoder",
         to="right motor Hall encoder B", status="as-built", src="pins.rs encoder_pins!"),
    dict(gpio=46, header="L13", signal="I2C bus 0 SDA", group="i2c",
         to="Qwiic hub (IMU, mux, PCA9685)", status="as-built",
         src="pins.rs i2c0_pins! (probe 2026-11-22); strapping pin, pins.rs i2c0_pins! comment"),
    dict(gpio=8, header="L11", signal="I2C bus 0 SCL", group="i2c",
         to="Qwiic hub (IMU, mux, PCA9685)", status="as-built", src="pins.rs i2c0_pins!"),
    dict(gpio=9, header="L14", signal="I2C bus 1 SDA (spare)", group="i2c",
         to="nothing fitted (colour sensor fallback search only)", status="as-built",
         src="pins.rs i2c1_pins!; mod.rs COLOUR_SEARCH"),
    dict(gpio=10, header="L15", signal="I2C bus 1 SCL (spare)", group="i2c",
         to="nothing fitted", status="as-built", src="pins.rs i2c1_pins!"),
    dict(gpio=40, header="R7", signal="PCA9685 /OE (low = servos on)", group="servo",
         to="PCA9685 OE pin", status="design",
         src="pins.rs servo_oe_pin! (wire not confirmed on the breadboard, pins.rs servo_oe_pin! comment)"),
]

# ---------------------------------------------------------------- I2C
I2C_BUSES = [
    dict(bus=0, sda=46, scl=8, khz=100, use="IMU, mux (3 ToF + colour sensor), PCA9685",
         src="pins.rs i2c0_pins!; mod.rs I2C_KHZ"),
    dict(bus=1, sda=9, scl=10, khz=100, use="spare, nothing fitted", src="pins.rs i2c1_pins!; mod.rs I2C_KHZ"),
]

# mux_ch None = upstream of the mux (on the passive Qwiic hub).
I2C_DEVICES = [
    dict(name="IMU", part="BMI270", bus=0, addr=0x68, mux_ch=None, via="Qwiic hub port",
         status="as-built", src="pins.rs i2c0_pins! comment (probe: chip id 0x24 at 0x68); mod.rs IMU settings"),
    dict(name="I2C mux", part="Adafruit PCA9546 (5664)", bus=0, addr=0x70, mux_ch=None, via="Qwiic hub port",
         status="as-built", src="mod.rs ADDR_MUX; pins.rs i2c0_pins! comment (probe)"),
    dict(name="Servo driver", part="PCA9685 (clone)", bus=0, addr=0x40, mux_ch=None, via="Qwiic hub port (which port: not recorded)",
         status="as-built", src="pins.rs PCA9685_BUS = 0; mod.rs ADDR_PCA9685; test log 2026-11-24 (bus0 0x40 PASS)"),
    dict(name="ToF left", part="VL53L4CD", bus=0, addr=0x29, mux_ch=3, via="mux ch 3",
         status="as-built", src="mod.rs TOF_MUX_CH [left, front, right] = [3, 1, 0]"),
    dict(name="ToF front", part="VL53L4CD", bus=0, addr=0x29, mux_ch=1, via="mux ch 1",
         status="as-built", src="mod.rs TOF_MUX_CH"),
    dict(name="ToF right", part="VL53L4CD", bus=0, addr=0x29, mux_ch=0, via="mux ch 0",
         status="as-built", src="mod.rs TOF_MUX_CH"),
    dict(name="Colour sensor", part="TCS34725 (CJMCU-34725)", bus=0, addr=0x29, mux_ch=2, via="mux ch 2",
         status="as-built", src="mod.rs ADDR_TCS34725; docs/HARDWARE.md; test log 2026-11-24 boot (bus 0 mux ch 2)"),
]
TOF_MUX_CH = dict(left=3, front=1, right=0)      # mod.rs TOF_MUX_CH
COLOUR_MUX_CH = 2                                 # docs/HARDWARE.md

# ---------------------------------------------------------------- Drive
MOTOR_PWM_KHZ = 20                                # mod.rs MOTOR_PWM_KHZ
MOTORS = [
    dict(side="left", driver="MDD3A", channel="M2", in_a=13, in_b=14, enc_a=17, enc_b=18,
         motor="SPG30E-20K, Hall encoder", status="as-built", src="pins.rs drive_pins!, encoder_pins!"),
    dict(side="right", driver="MDD3A", channel="M1", in_a=11, in_b=12, enc_a=15, enc_b=16,
         motor="SPG30E-20K, Hall encoder", status="as-built", src="pins.rs drive_pins!, encoder_pins!"),
]
ENCODER_NOTES = [
    ("Encoder supply", "5 V (Hall sensors, open drain)", "design", "docs/HARDWARE.md; rc5"),
    ("Encoder pull-ups", "ESP32 internal pull-ups on; external 4.7 k to 3.3 V: not recorded", "not recorded", "encoders.rs:60 (internal pull-up); rc5 drew 4 x 4.7 k"),
    ("Counts per wheel turn", "560 (nominal, not measured)", "design", "robot.toml counts_per_rev_left/right"),
]

# ---------------------------------------------------------------- Servos (PCA9685, 50 Hz)
SERVO_PWM = dict(hz=50, min_us=400, max_us=2700, src="mod.rs SERVO_PRESCALE, SERVO_MIN_US, SERVO_MAX_US")
SERVOS = [   # robot.toml [arm] channel = [0, 1, 2, 4, 3, 5] for [base, shoulder, elbow, wrist, wrist_roll, gripper]
    dict(ch=0, joint="base", servo="MG996R", src="robot.toml [arm] channel"),
    dict(ch=1, joint="shoulder", servo="MG996R", src="robot.toml [arm] channel"),
    dict(ch=2, joint="elbow", servo="MG996R", src="robot.toml [arm] channel"),
    dict(ch=3, joint="wrist roll", servo="MG996R", src="robot.toml [arm] channel"),
    dict(ch=4, joint="wrist pitch", servo="MG996R", src="robot.toml [arm] channel"),
    dict(ch=5, joint="gripper", servo="MG996R", src="robot.toml [arm] channel"),
]

# ---------------------------------------------------------------- Power
# kind: power (vermillion) / ground. Order = drawing order of the overview, left to right.
POWER_PARTS = [
    dict(id="battery", label="3S LiPo", sub="11.1 V, 4000 mAh", status="as-built", src="test log 2026-11-25 (pack in use)"),
    dict(id="fuse", label="Fuse", sub="15 A ATO blade", status="as-built", src="test log 2026-11-22"),
    dict(id="switch", label="Power switch", sub="rocker", status="design", src="rc5"),
    dict(id="mdd3a", label="MDD3A motor driver", sub="2 ch, 4-16 V", status="as-built", src="docs/HARDWARE.md; 4-16 V = Cytron MDD3A datasheet"),
    dict(id="stepdown", label="Step-down (servo)", sub="model and set voltage: not recorded", status="not recorded", src="rc5 kit part, 5-6 V design"),
    dict(id="reg5", label="5 V regulator", sub="R-78K5.0-1.0", status="design", src="rc5; test log 2026-11-22 (5 V row from it)"),
    dict(id="levelconv", label="Level converter", sub="LV = ESP32 3V3; parts on 5 V side: not recorded", status="as-built", src="test log 2026-11-23"),
    dict(id="powerbank", label="USB power bank", sub="5 V, micro-USB to the Pi", status="as-built", src="docs/HARDWARE.md; test log 2026-11-23 (power order)"),
]
POWER = [
    dict(frm="battery", to="fuse", net="+12 V battery (11.1 V nominal, 9.0-12.6 V)", status="as-built", src="rc5 W1"),
    dict(frm="fuse", to="switch", net="+12 V fused", status="design", src="rc5 W2"),
    dict(frm="switch", to="mdd3a", net="+12 V switched", status="design", src="rc5 W3"),
    dict(frm="switch", to="stepdown", net="+12 V switched", status="design", src="rc5 W4"),
    dict(frm="switch", to="reg5", net="+12 V switched", status="design", src="rc5 W5"),
    dict(frm="stepdown", to="pca9685", net="servo V+ (PCA9685 screw terminal)", status="as-built", src="test log 2026-11-23 (V+ only from the step-down)"),
    dict(frm="reg5", to="esp32", net="+5 V to ESP32 5V pin", status="as-built", src="rc5 W12; bring-up test log 2026-11-23 (battery side powers the ESP32; breadboard routing not recorded)"),
    dict(frm="reg5", to="encoders", net="+5 V encoder supply", status="design", src="rc5 W15/W16"),
    dict(frm="reg5", to="levelconv", net="+5 V (high side)", status="as-built", src="test log 2026-11-22/23"),
    dict(frm="esp32", to="levelconv", net="+3.3 V (low side)", status="as-built", src="test log 2026-11-23"),
    dict(frm="esp32", to="qwiic", net="+3.3 V Qwiic tree", status="design", src="rc5 W36; test log 2026-11-23 (hub red = 3.3 V)"),
    dict(frm="powerbank", to="pi", net="+5 V micro-USB", status="as-built", src="docs/HARDWARE.md"),
    dict(frm="pi", to="esp32", net="USB VBUS (with the data link)", status="design", src="rc5 W40"),
]
POWER_ORDER = "Battery switch on first, then the power bank into the Pi. Off: shut the Pi down, unplug the power bank, battery switch off."

# ---------------------------------------------------------------- Pi - ESP32 link and camera
PI = dict(model="Raspberry Pi 3 Model B+", power="micro-USB 5 V from a USB power bank",
          src="docs/HARDWARE.md")
LINK = dict(cable="USB-A (Pi) to USB-C port marked UART on the ESP32 board", chip="CH343 USB-serial",
            esp_pins="UART0 GPIO43 TX / GPIO44 RX", pi_device="/dev/esp32 (udev name for the CH343)",
            baud=921600, framing="8N1; COBS frames, postcard messages, CRC-16",
            heartbeat_ms=100, watchdog_ms=500, dtr_rts="off (else the ESP32 resets)",
            src="pins.rs link_pins!; lib.rs:3-12, :31-35; Pi link rules (DTR/RTS off)")
CAMERA = dict(part="Raspberry Pi Camera Module 3", link="15-pin CSI ribbon to the Pi camera port",
              src="docs/HARDWARE.md")

# ---------------------------------------------------------------- Known gaps
NOT_RECORDED = [
    "Which Qwiic hub port the PCA9685 uses",
    "Whether the PCA9685 /OE wire to GPIO40 is fitted on the breadboard",
    "Which parts sit on the level converter's 5 V side",
    "Whether external 4.7 k encoder pull-ups are fitted (the ESP32 internal pull-ups are on)",
    "Step-down model and set voltage",
    "Breadboard layout (same nets as the rc5 perfboard drawing)",
]

ALL_GPIO = sorted(r["gpio"] for r in GPIO)


# ---------------------------------------------------------------- Boards and hub (added for the wiring sheets)
ESP32 = dict(label="ESP32-S3 board", part="Freenove ESP32-S3 WROOM (FNK0085)", status="as-built",
             src="pins.rs header comment; docs/HARDWARE.md")
QWIIC_HUB = dict(label="Qwiic hub", part="Adafruit STEMMA QT 5-port hub (5625), passive", status="as-built",
                 src="pins.rs PCA9685_BUS comment (passive Qwiic hub, bus 0); rc5 bom.csv A5")
GROUND = dict(text="Common ground: battery -, MDD3A, step-down, 5 V regulator, PCA9685, encoders, ESP32 GND; "
                   "the Pi joins through the USB cable.", status="design",
              src="rc5 netlist.csv GND net (W1-W40); breadboard routing not recorded")
