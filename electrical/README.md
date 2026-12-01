# Electrical: how the robot is wired

This folder documents the wiring of the Group 5 maze robot as it was built and run in the final maze tests.
The ESP32 firmware's pin file (`software/esp32/src/config/pins.rs`) is the reference for every pin: it is what the robot actually runs.
The wiring data, the pin map and the schematic netlist are checked against it by a script (see "Checking the pins" below); the wiring sheets are drawn from that same checked data.

## Files

| File | What it shows |
|---|---|
| [pin-map.md](pin-map.md) | Every ESP32 pin in use, the I2C buses and addresses, the I2C mux channels, the motor driver channels, the encoder pins, the servo channels and the Pi-ESP32 link. Generated from the firmware source. Start here. |
| [Power and signal overview](../media/diagrams/wiring_overview.png) | One page: the whole robot, power on the left, signals on the right. Same figure as in the report. |
| [Power wiring](../media/diagrams/wiring_power.png) | Battery, fuse, switch, 12 V bus, motor driver, servo step-down, 5 V regulator, level converter, Pi power bank. |
| [I2C wiring](../media/diagrams/wiring_i2c.png) | I2C bus 0 (GPIO46/8): Qwiic hub, IMU, servo driver, mux, three distance sensors and the colour sensor, with addresses and mux channels. |
| [Motors and encoders](../media/diagrams/wiring_motors_encoders.png) | Motor driver inputs and the Hall encoder pins for each wheel. |
| [Servos](../media/diagrams/wiring_servos.png) | PCA9685 servo driver: which channel drives which arm joint, servo power. |
| [Pi-ESP32 link](../media/diagrams/wiring_pi_esp32_link.png) | The USB cable between the Raspberry Pi and the ESP32, the camera cable, and the serial settings. |
| [schematic.pdf](schematic.pdf) | 9-sheet schematic of the full harness (power, board, motors, ESP32, I2C, servos, Pi, cable list, open items), updated to the as-built pins. |
| [netlist.csv](netlist.csv) | Every electrical net of the schematic and the pins on it. |
| [bom.csv](bom.csv) | The schematic's part list: reference designators (U1, A6, ...) with part names and values. |
| [wiring-steps.html](wiring-steps.html) | Step-by-step wiring guide, one wire at a time, with part pictures. Opens offline in any browser. |
| [tools/](tools/) | The data and scripts behind the pin map and the wiring sheets (see "Regenerating"). |

Each wiring sheet marks how sure each connection is: a solid line was confirmed on the robot (by a test or by the firmware that runs it); a dashed line is a value from the design drawings that nothing on the robot contradicts. Anything nobody recorded is printed as "not recorded".
"rc5" is the last release of the design drawings before the robot was built (wire numbers such as W12 come from it).
The source column of each table points to the robot software (`pins.rs`, `mod.rs`, `robot.toml`, `lib.rs`, with line numbers), to `docs/HARDWARE.md`, to the rc5 drawings, or to a dated bench test on the robot ("test log"); the test logs themselves are not part of this repository.

Each wiring sheet has an SVG copy beside the PNG. The sheets are sized to print on one page.

## How the robot is wired, in plain words

**Power.** A 3-cell LiPo battery (11.1 V nominal, 4000 mAh) feeds a 15 A blade fuse and the main switch.
After the switch, the 12 V bus goes to three places: the MDD3A motor driver (both wheel motors), a step-down converter that powers the arm servos through the PCA9685 servo board, and a 5 V regulator for the logic (ESP32, wheel encoders, and the 5 V side of a level converter).
The Raspberry Pi is not on the battery: it runs from its own USB power bank through its micro-USB socket.
Switch the battery on first, then plug the power bank into the Pi. To switch off, shut the Pi down, unplug the power bank, then switch the battery off.

**Brain and link.** The Raspberry Pi 3 Model B+ runs the high-level software and the camera (Camera Module 3 on the CSI ribbon).
It talks to the ESP32-S3 board over one USB cable plugged into the ESP32 port marked UART (a CH343 USB-serial chip wired to the ESP32's UART0, GPIO43/44) at 921600 baud.
If the Pi stops sending for 500 ms, the ESP32 stops the motors and servos.

**Sensors.** All sensors share I2C bus 0 (SDA GPIO46, SCL GPIO8, 100 kHz) through a passive Qwiic hub.
On the hub: the BMI270 IMU (0x68), the PCA9685 servo driver (0x40) and a PCA9546 I2C mux (0x70).
The three VL53L4CD distance sensors all have address 0x29, so each sits on its own mux channel: left on channel 3, front on channel 1, right on channel 0.
The TCS34725 colour sensor (also 0x29) is on mux channel 2.
I2C bus 1 (GPIO9/10) is wired in firmware but nothing is plugged into it.

**Wheels.** The ESP32 drives the MDD3A with two PWM inputs per motor at 20 kHz.
The left wheel is on driver channel M2 (GPIO13/14) and its encoder on GPIO17/18; the right wheel is on M1 (GPIO11/12) with its encoder on GPIO15/16.

**Arm.** Six MG996R servos plug into PCA9685 channels 0 to 5: base, shoulder, elbow, wrist roll, wrist pitch, gripper.
GPIO40 drives the PCA9685 output-enable pin (low = servos powered, high = limp).

## Known differences and facts not recorded

The schematic and the wiring guide started as the design drawings of the planned build and were then updated to the pins the robot uses.
These points could not be drawn exactly, because nobody wrote them down while building:

| Item | What we know |
|---|---|
| Breadboard | The robot is wired on a breadboard, not on the perfboard drawn on schematic sheet 2. The nets are the same; the breadboard layout is not recorded. |
| Servo board hub port | The PCA9685 is plugged into one port of the passive Qwiic hub. Which port is not recorded; all hub ports are the same bus, so it makes no electrical difference. |
| Servo output-enable wire | The firmware drives GPIO40 as the PCA9685 output enable. Whether that wire is fitted on the breadboard is not confirmed. |
| Level converter | A level converter is fitted (low side = ESP32 3.3 V, high side = 5 V). Which parts sit on its 5 V side is not recorded. It is shown on the overview and power sheets but not in the schematic part list. |
| Encoder pull-ups | The ESP32's internal pull-ups are on. Whether the 4.7 kOhm external pull-ups drawn in the schematic are fitted is not recorded. |
| Servo step-down | The model and the set output voltage of the servo step-down converter are not recorded (design value 5-6 V). |
| Encoder resolution | 560 counts per wheel turn is the nominal value; it was never measured. |
| Pi picture | The wiring guide uses a Raspberry Pi 4 board picture as a stand-in for the Pi 3 Model B+ (same 40-pin header and camera port; the Pi 3 Model B+ takes power on micro-USB). |

## Regenerating

The pin map and the wiring sheets come from one data file, `tools/wiring_data.py`, where every row names its source and whether it was confirmed on the robot.

```
python3 electrical/tools/make_pin_map.py     # rewrites electrical/pin-map.md from the firmware source
python3 electrical/tools/draw_wiring.py      # redraws the six sheets in media/diagrams/
python3 electrical/tools/check_pins.py --netlist electrical/netlist.csv   # data, pin map and netlist against pins.rs
```

Run them from the repository root. They need Python 3 with matplotlib and the Times New Roman font. By default they read the firmware from `software/` in this repository; `--sw <path>` points them at another copy of the robot software.
The schematic, netlist, part list and wiring guide were generated by the wiring scripts of the CAD release from its own wiring data (edited to the as-built pins) and are shipped as finished files.

## Checking the pins

`check_pins.py` reads `pins.rs`, `mod.rs` and `config/robot.toml` and compares every GPIO number, I2C address, mux channel, motor channel and servo channel in the data file, in `pin-map.md` and in `netlist.csv` against them. It prints each mismatch and ends with the count; the shipped files give 0 mismatches. Source line numbers are only cited for orientation: when an edit to comments moves them, the script prints a warning, not a mismatch, and rerunning `make_pin_map.py` refreshes them.
