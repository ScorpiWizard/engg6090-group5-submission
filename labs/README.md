# Course labs (before the project)

These are the two course labs that came before the robot project. They use an Arduino Mega 2560 (Lab 2 sketches also run on an Uno). Only the code is kept here.

- Lab 1: Arduino basics (LED, button, serial input) and calibration of a Sharp IR distance sensor. The lab's sensor was the long-range GP2Y0A02YK0F (20 to 150 cm, labelled "2Y0A02"); the manual's sample code and curve are for the GP2D12, so thresholds taken from the manual (such as 0.75 V at 40 cm) do not match this sensor.
- Lab 2: HC-SR04 ultrasonic distance sensor, then a DC gear motor with an encoder: open-loop tests, speed measurement and a PI speed controller.

The final robot does not run this code. It uses an ESP32-S3 and a Raspberry Pi: see [../software/README.md](../software/README.md).

Every sketch is a folder with one `.ino` file of the same name. Open the file in the Arduino IDE, pick the board, then Upload. Serial Monitor settings are listed in the header comment of each sketch.

## Lab 1

Board: Arduino Mega 2560 (Tools > Board > Arduino Mega or Mega 2560). Serial Monitor at 9600 baud. The external LED is wired active-low: it sits between 5 V and pin 7, so LOW turns it on.

| Folder | What it does | Pins and parts | How to run |
|---|---|---|---|
| [board_check/](lab1/board_check/) | Blinks the on-board LED and prints "alive N" once a second. Checks the upload path before any wiring. | On-board LED (pin 13) | Upload, open Serial Monitor |
| [ex1a_blink/](lab1/ex1a_blink/) | Blinks the LED 1 s on, 1 s off. | LED on pin 7, 1 kOhm or 200 Ohm resistor | Upload |
| [ex1b_blink_n_times/](lab1/ex1b_blink_n_times/) | Reads a number N from Serial Monitor and blinks the LED N times (500 ms on, 1 s off). | LED on pin 7 | Upload, type N, press Enter |
| [ex2_button/](lab1/ex2_button/) | LED on while a pushbutton is pressed. Prints "Button pressed!" and "Button released!" on each change. | Button on pin 10 with a 10 kOhm pull-down, LED on pin 7 | Upload, press the button |
| [ex3_ir_sensor/](lab1/ex3_ir_sensor/) | Reads the IR sensor once a second, prints raw count and volts, and lights the LED above 0.75 V (the manual's 40 cm value for the GP2D12). | Sharp GP2Y0A02YK0F output on A0, LED on pin 7 | Upload, open Serial Monitor |
| [deliv_sos/](lab1/deliv_sos/) | Blinks SOS in Morse code with the manual's timings (6.8 s cycle). | LED on pin 7 | Upload |
| [deliv_hi/](lab1/deliv_hi/) | Blinks "HI" in Morse code. Each letter is a string of dots and dashes. | LED on pin 7 | Upload |
| [ir_calibration/](lab1/ir_calibration/) | Takes 50 readings per distance, averages them and prints one CSV line per distance: `true_cm,raw_avg,volts,est_cm,error_cm`. | Sensor on A0, LED on pin 7 | Upload. Place white paper at a measured distance, type the distance in cm, press Enter. Repeat for 5 or more distances between 10 and 80 cm. |
| [fit_ir_curve.py](lab1/fit_ir_curve.py) | Fits the power law `distance_cm = A * volts^B` to the calibration data and prints A, B and the error per point. | Python 3 (standard library only) | `python3 labs/lab1/fit_ir_curve.py my_ir_data.csv`. The input is the CSV lines copied from Serial Monitor (columns: true_cm, raw, volts; extra columns are ignored, other lines are skipped). With no file it fits datasheet points. Paste the printed `FIT_A` and `FIT_B` into `ir_calibration.ino` and upload again. |

## Lab 2

Board: Arduino Mega 2560 or Uno (Tools > Board). Serial Monitor at 115200 baud. Output is CSV: lines that start with `#` are comments, then one header line, then numbers.

Shared wiring for the motor sketches: L293D motor driver with Enable on pin 9 (PWM), Input 1 on pin 8, Input 2 on pin 7; encoder channel A on pin 2 (interrupt) and channel B on pin 3; motor supply 12 V maximum on L293D pin 8 with a common ground. The motor is a Cytron SPG30E-20K (20:1 gearbox). The sketches use 7 encoder pulses per rear-shaft turn, so 140 counts per output-shaft turn. The motor data sheet is ambiguous about this number, so run `encoder_check` first and change `ENC_PPR_MOTOR` if the count differs.

| Folder | What it does | Pins and parts | How to run |
|---|---|---|---|
| [task1_ultrasonic/](lab2/task1_ultrasonic/) | Task 1. Measures distance with the HC-SR04 (10 us trigger, echo time x 0.0343 cm/us / 2). Prints `t_ms,echo_us,dist_cm,tape_cm`. The on-board LED turns on at 50 cm or closer. | HC-SR04 Trig on pin 5, Echo on pin 6, 5 V | Upload. To check accuracy, place a flat object at a tape-measured distance and type that distance in cm. |
| [encoder_check/](lab2/encoder_check/) | Bench check. Counts channel A and B edges to find the real counts per output-shaft turn and to confirm direction sensing. Prints `t_ms,pwm,rise_a,rise_b,quad,rev_est`. | Encoder on pins 2 and 3 | Upload. Type `z` to zero, turn the output shaft 5 turns by hand, read `rise_a` / 5. Optionally `m60` runs the motor at PWM 60 for 10 s, `x` stops it. |
| [motor_open_loop/](lab2/motor_open_loop/) | Drives fixed PWM values with no feedback and logs speed: a step (PWM 200), then a sweep up and down in steps of 25. Gives plant gain, dead zone, time constant and top speed. Prints `t_ms,pwm,counts,rpm`. | L293D, motor, encoder (HC-SR04 not used) | Upload. It starts 3 s after reset, about 55 s long. `x` stops, `g` runs again. Keep the shaft free. |
| [task2_speed_control/](lab2/task2_speed_control/) | Task 2. The obstacle distance picks a speed band (up to 50 cm low, 50 to 150 cm medium, above 150 cm maximum). A PI controller holds that speed from the encoder reading. Prints `t_ms,dist_cm,dist_f,band,sp_rpm,rpm,pwm,counts,kp,ki`. | HC-SR04 on pins 5 and 6, plus the motor wiring above | Upload. Tune over Serial: `p0.8` sets KP, `i5` sets KI, `l40` `m90` `h130` set band speeds in rpm, `s80` fixes a setpoint, `a` returns to auto, `x` stops, `?` prints settings. The motor starts 2 s after reset. |
| [upload.sh](lab2/upload.sh) | Optional helper. Compiles and uploads one Lab 2 sketch with `arduino-cli`. It finds the serial port itself. | macOS, `arduino-cli` installed | `./upload.sh task1`, `encoder`, `openloop` or `task2`, with an optional second argument `mega` or `uno`. |

The analysis scripts and logged data from these labs are not part of this repository.
