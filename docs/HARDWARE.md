# Hardware

ENGG*6090 Group 5, University of Guelph, Fall 2026.

This page lists the parts on the robot as built, the buses that connect them and how the robot is powered. Pins come from the firmware files [pins.rs](../software/esp32/src/config/pins.rs) and [config/mod.rs](../software/esp32/src/config/mod.rs). If this page and those files disagree, the files win. The full pin table is in [electrical/pin-map.md](../electrical/pin-map.md), the wiring drawings in [electrical/README.md](../electrical/README.md), and part numbers and quantities in [bom/README.md](../bom/README.md). How the software uses these parts is in [SYSTEM-OVERVIEW.md](SYSTEM-OVERVIEW.md).

![Power and signal overview, as built](../media/diagrams/wiring_overview.png)

## As built compared with the drawings

The robot as built differs from the original design plan in these points. [electrical/README.md](../electrical/README.md) says which of them the drawings show.

- The electronics sit on a breadboard, not on the drawn perfboard. The nets are the same; no layout of the breadboard was recorded.
- The Pi is a Raspberry Pi 3B+ with micro-USB power, not a Pi 4.
- I2C bus 0 is on SDA GPIO46 / SCL GPIO8 (found by a pin scan on the robot).
- ToF mux channels are left 3, front 1, right 0. The colour sensor is on mux channel 2.
- The left wheel is on MDD3A channel M2 (GPIO13/14) with its encoder on GPIO17/18. The right wheel is on M1.
- The PCA9685 servo board is on I2C bus 0 through a passive Qwiic hub.
- A logic level converter is fitted.
- The battery is a 3S LiPo of 4000 mAh, not the 1500 mAh pack in the drawings.

## Parts

| Part | Model | Role | Connection |
|---|---|---|---|
| Single-board computer | Raspberry Pi 3 Model B+ (1 GB RAM, Wi-Fi) | Route logic, vision, dashboard | Own USB power bank on its micro-USB input; camera on CSI; ESP32 on USB |
| Camera | Raspberry Pi Camera Module 3 (IMX708) | Traffic light and bottle | 15-pin CSI ribbon to the Pi; sits on the printed "radar dish" camera mount |
| Microcontroller | Freenove ESP32-S3 WROOM board, 16 MB flash | 100 Hz control, sensors, motors, servos, safety stops | Its "UART" USB-C port (CH343 chip, ESP32 UART0 on GPIO43/44) to a Pi USB port, 921600 baud |
| Motor driver | Cytron Maker MDD3A | Drives both wheel motors | Left motor on M2 (GPIO13/14), right motor on M1 (GPIO11/12); PWM 20 kHz |
| Drive motors | 2 x Cytron SPG30E-20K (12 V, 20:1) with Hall quadrature encoders (open drain, 5 V supply) | Differential drive | Encoders: left GPIO17/18, right GPIO15/16, read by the ESP32 pulse counters |
| Wheels | Du-Bro 2.75 in treaded wheels on printed hubs, steel swivel caster at the front | Support and traction | Effective diameters 67.52 mm (left), 67.93 mm (right); track width 268.7 mm |
| Distance sensors | 3 x Adafruit VL53L4CD time-of-flight | Wall distance left, front, right; front stops; bottle sweep | I2C bus 0 through the mux; 20 ms per reading |
| I2C mux | Adafruit PCA9546 (4 channels) | Lets the sensors with the same address share one bus | I2C bus 0, address 0x70 |
| IMU | SparkFun BMI270 | Gyro z rate for heading, 200 Hz, +-500 deg/s | I2C bus 0, address 0x68 |
| Colour sensor | TCS34725 (CJMCU-34725 board), lamp off | Second source for the traffic light | Mux channel 2, address 0x29 |
| Servo driver | PCA9685 16-channel PWM board | 50 Hz pulses for the arm servos | I2C bus 0, address 0x40, through the Qwiic hub; the firmware drives output enable /OE on GPIO40 (high = servos limp); whether /OE is wired to GPIO40 on the breadboard is not recorded |
| Arm | 6-DOF aluminium arm with claw, 6 x MG996R servos | Picks up and carries the bottle | PCA9685 channels below; forearm 125 mm (measured with callipers) |
| I2C hub | Adafruit STEMMA QT / Qwiic 5-port hub | Plug-in I2C wiring | Passive: all ports are the same bus |
| Level converter | Logic level converter | Level shifting between 5 V and 3.3 V signals | Fitted; which parts sit on its 5 V side is not recorded |
| Status LED | On-board LED of the ESP32 board | Link and fault status | GPIO2, active high |
| Printed parts | 39 part files, all PETG | Chassis, body, sensor and camera mounts | See [mechanical/README.md](../mechanical/README.md) |

Arm servo channels on the PCA9685 (from `[arm] channel` in [robot.toml](../software/config/robot.toml)):

| Joint | Base | Shoulder | Elbow | Wrist pitch | Wrist roll | Gripper |
|---|---|---|---|---|---|---|
| Channel | 0 | 1 | 2 | 4 | 3 | 5 |

The encoders are taken as 560 counts per wheel turn (7 pulses x 20:1 gearbox x 4 edges). This is a nominal value and was never measured on its own; the measured wheel diameters absorb any error in it.

## Buses

| Bus | Pins | Devices | Address / channel |
|---|---|---|---|
| USB serial (Pi to ESP32) | ESP32 UART0: TX GPIO43, RX GPIO44, through the on-board CH343 | Raspberry Pi | 921600 baud, 8N1; DTR and RTS held off |
| I2C bus 0, 100 kHz | SDA GPIO46, SCL GPIO8 | PCA9546 mux | 0x70 |
| | | BMI270 IMU | 0x68 |
| | | PCA9685 servo driver (via Qwiic hub) | 0x40 |
| | | VL53L4CD ToF, left | 0x29, mux channel 3 |
| | | VL53L4CD ToF, front | 0x29, mux channel 1 |
| | | VL53L4CD ToF, right | 0x29, mux channel 0 |
| | | TCS34725 colour sensor | 0x29, mux channel 2 |
| I2C bus 1 | SDA GPIO9, SCL GPIO10 | None (spare; the firmware looks for the colour sensor here as a second place) | - |
| Motor PWM | GPIO13/14 (left, MDD3A M2), GPIO11/12 (right, M1) | MDD3A | 20 kHz |
| Encoders | GPIO17/18 (left), GPIO15/16 (right) | Motor Hall encoders | Hardware pulse counters, 10 us glitch filter |
| Servo PWM | PCA9685 outputs 0 to 5 | 6 x MG996R | 50 Hz, pulses clamped to 400 to 2700 us |
| Camera | CSI ribbon | Camera Module 3 on the Pi | - |

Two notes on bus 0. GPIO46 is a strapping pin of the ESP32-S3; normal boot and flashing through the Pi both worked with the I2C pull-up on it. The PCA9685 also answers the "all call" address 0x70, the same as the mux, so the firmware turns that off at boot before it talks to the mux.

## Power

| Source | Rail | Loads |
|---|---|---|
| 3S LiPo battery, 11.1 V nominal, 4000 mAh | Battery rail, through a 15 A ATO blade fuse and the power switch | MDD3A motor driver and the two drive motors; feeds the step-down converter and the 5 V regulator |
| Step-down converter from the battery | Servo rail | PCA9685 servo power (V+) and the 6 arm servos |
| 5 V regulator, Recom R-78K5.0-1.0 (5 V, 1 A), from the battery rail | 5 V logic row on the breadboard | ESP32 board (5 V pin), wheel encoders, and the 5 V side of the level converter |
| USB power bank, 5 V | Pi micro-USB input | Raspberry Pi 3B+ and the camera |

The Pi has its own power bank so that motor current spikes cannot reset it. The Pi's log shows under-voltage events on this supply. If the bank runs flat, the Pi stops and the ESP32 link watchdog stops the robot within 500 ms (a leg already running ends on its own stop rules). There is no battery voltage sensing; it is still an open item in [pins.rs](../software/esp32/src/config/pins.rs).

## Not recorded

These facts were not recorded during the build, so this page leaves them open.

- Which Qwiic hub port the PCA9685 uses.
- Which parts sit on the 5 V side of the level converter.
- Whether the encoder lines have external pull-ups, and their value.
- Step-down converter model and its set voltage.
- Whether the PCA9685 /OE pin is wired to GPIO40 (the servos ran with the firmware driving it low).
- The layout of the breadboard.
- Robot mass on a scale and measured overall height.
- Battery runtime.
- Measured encoder counts per wheel turn.
