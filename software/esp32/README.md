# ESP32-S3 firmware (g5-firmware)

The firmware for the ESP32-S3 board (Freenove ESP32-S3, 16 MB flash, CH343 USB-serial chip). It is written in Rust with no operating system (esp-hal and embassy). It runs the motors, encoders, ToF sensors, gyro, colour sensor and arm servos, and talks to the Raspberry Pi over a serial link. Pins are in [src/config/pins.rs](src/config/pins.rs).

## Toolchain

The ESP32-S3 uses an Xtensa CPU, which needs the `esp` Rust toolchain ([rust-toolchain.toml](rust-toolchain.toml): `channel = "esp"`; [Cargo.toml](Cargo.toml): `rust-version = "1.95"`). It is installed with `espup`:

```sh
# Ubuntu 24.04: build tools first
sudo apt install build-essential pkg-config libudev-dev curl git
# Rust (rustup), then espup and the Xtensa toolchain for the ESP32-S3
curl -sSf https://sh.rustup.rs | sh -s -- -y
mkdir -p ~/.local/bin
curl -sSfL -o ~/.local/bin/espup https://github.com/esp-rs/espup/releases/latest/download/espup-x86_64-unknown-linux-gnu
chmod +x ~/.local/bin/espup   # ~/.local/bin must be on PATH
espup install --targets esp32s3 --export-file ~/export-esp.sh
# in every new shell, before building the firmware:
. ~/export-esp.sh
```

To flash from a laptop you also need espflash 4.7.0, the version `pi/bringup/provision.sh` installs on the Pi:

```sh
cargo install espflash --version 4.7.0 --locked
```

## Features: bring-up build and robot build

What is built is chosen with cargo features ([Cargo.toml](Cargo.toml), `[features]`):

| Feature | What it builds |
|---|---|
| `bringup` (the **default**) | Status LED, Pi link and an I2C scan. Drives nothing. For first contact with a new board. |
| `full` | **The robot firmware**: link, status LED, I2C, drive, encoders, ToF, colour sensor, arm, IMU and the motion controller. This is the build the robot ran. |
| `probe` | Pin discovery by test (link + status LED only). |
| `text-log` | Debug only: plain text on the serial port instead of the binary protocol. |

Because `default = ["bringup"]`, a plain `cargo build --release` builds the **bring-up** firmware, not the robot firmware. For the robot, select `full` explicitly.

## Build

From `software/`:

```sh
just esp-build full
# same as:
cd esp32 && . ~/export-esp.sh && cargo build --release --no-default-features --features full
```

The ELF is written to `esp32/target/xtensa-esp32s3-none-elf/release/g5-firmware`.

## Flash

Through the Pi (the normal way; the ESP32 stays plugged into the Pi). From `software/`, with `G5_HOST` set to the Pi (default `robot@g5-robot`):

```sh
just flash-esp32 esp32/target/xtensa-esp32s3-none-elf/release/g5-firmware
```

[tools/flash-esp32.sh](../tools/flash-esp32.sh) copies the ELF to the Pi. On the Pi, [tools/pi/g5-flash-esp32](../tools/pi/g5-flash-esp32) stops `robotd` (it owns the serial port), runs espflash on `/dev/esp32` and starts `robotd` again. The Pi needs espflash, which `just pi-provision` installs.

From a laptop: plug the ESP32's USB-serial port into the laptop, then from `software/`:

```sh
just esp-flash-local full
# or, from esp32/: cargo run --release --no-default-features --features full   (runner: espflash flash --monitor --chip esp32s3)
```

espflash finds the port by itself. On Linux, your user needs access to the serial device (the `dialout` group).

## Serial port

The Pi link uses UART0 through the CH343 USB-serial chip at 921600 baud, 8N1, with COBS-framed postcard messages from the `g5-protocol` crate ([src/link.rs](src/link.rs)). On the Pi, a udev rule from `pi/bringup/provision.sh` names the port `/dev/esp32` (USB id 1a86:55d3). The board's auto-reset circuit is driven by DTR and RTS, so opening the port can reset the ESP32. `robotd` sets RTS and DTR off when it opens the port ([pi/rust/crates/g5-link/src/serial.rs](../pi/rust/crates/g5-link/src/serial.rs)).

If the firmware gets nothing valid from the Pi for 500 ms, it stops the drive.

## Status LED

The on-board LED (GPIO2) shows the link state ([src/status_led.rs](src/status_led.rs)):

| LED | Meaning |
|---|---|
| slow blink, 1 Hz | waiting for the Pi |
| fast blink, 4 Hz | link up |
| on, steady | watchdog tripped |
