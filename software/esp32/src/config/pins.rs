//! EVERY GPIO the firmware uses, in one place. Change a wire -> change it here only.
//!
//! The pins were first planned in the rc5 design pin map (not in this repo), cited as `pin-map Lnn/Rnn`
//! (L = left row, R = right row of the Freenove board header). The robot was built on a BREADBOARD,
//! not the rc5 perfboard. Where the build differs from that plan, the probe build (design notes) or a
//! test on the robot wins and is cited with its date. This file is the as-built pin map.
//!
//! Each macro moves the pins out of `esp_hal::peripherals::Peripherals` (`$p`), so a pin
//! can only be claimed once and the compiler catches double use.
//!
//! Board facts (design notes: GPIO35-37 = octal PSRAM (never use),
//! GPIO0/3/45/46 = strapping, GPIO43/44 = UART0 -> CH343 (the Pi link), GPIO19/20 = native USB,
//! GPIO2 = on-board LED (high = on), GPIO48 = on-board WS2812, GPIO38-40 = micro-SD slot if a card is fitted.

/// UART0 to the CH343 USB-serial chip = the Pi link (W40). (tx, rx)
/// pin-map R1 GPIO43 "UART0 TX", R2 GPIO44 "UART0 RX" (on-board trace to the CH343, nothing on the header).
#[macro_export]
macro_rules! link_pins {
    ($p:ident) => {
        ($p.GPIO43, $p.GPIO44)
    };
}

/// On-board status LED, active high. Freenove tutorial / pinout "LED ON" = GPIO2. pin-map R4 GPIO2 = NC on the header.
#[macro_export]
macro_rules! status_led_pin {
    ($p:ident) => {
        $p.GPIO2
    };
}

/// MDD3A motor driver inputs, in firmware order (left_a, left_b, right_a, right_b).
/// pin-map L16 GPIO11 MDD_M1A, L17 GPIO12 MDD_M1B, L18 GPIO13 MDD_M2A, L19 GPIO14 MDD_M2B (wire W33).
/// SWAPPED on the robot (test 2026-11-24 ~15:45, robot on its stand): The team turned the LEFT wheel forward
/// by hand and only the GPIO17/18 encoder counted; a raw pulse on GPIO13 moves that same wheel. So the
/// M2 channel (13/14) is the LEFT wheel and M1 (11/12) the RIGHT one. Fixed here, no rewiring.
#[macro_export]
macro_rules! drive_pins {
    ($p:ident) => {
        ($p.GPIO13, $p.GPIO14, $p.GPIO11, $p.GPIO12)
    };
}

/// Hall encoders (left_a, left_b, right_a, right_b). Encoder pull-ups on the breadboard: not recorded
/// (the rc5 perfboard plan had 3.3 V pull-ups R1-R4).
/// pin-map L7 GPIO15 ENC_L_A, L8 GPIO16 ENC_L_B (W38), L9 GPIO17 ENC_R_A, L10 GPIO18 ENC_R_B (W39).
/// SWAPPED on the robot (2026-11-24, see drive_pins!): the physical LEFT wheel counts on GPIO17/18.
#[macro_export]
macro_rules! encoder_pins {
    ($p:ident) => {
        ($p.GPIO17, $p.GPIO18, $p.GPIO15, $p.GPIO16)
    };
}

/// I2C bus 0 (sda, scl): PCA9546 mux + BMI270 IMU + PCA9685 servo driver (see PCA9685_BUS).
/// Behind the mux: VL53L4CD ToF left on ch3, front ch1, right ch0 (config::TOF_MUX_CH); TCS34725
/// colour sensor on ch2.
/// probe 2026-11-22, breadboard, 12 V on: `i2c --all` (420 ordered pairs) found ONE bus,
/// sda=GPIO46 scl=GPIO8: 0x68 = BMI270 (chip id reg 0x00 = 0x24), 0x70 = PCA9546 (control
/// register reads back each mask). Swapped roles (sda=8 scl=46) and every other pair: nothing.
/// (rc5 pin-map L11 GPIO8 SDA / L14 GPIO9 SCL no longer matches; GPIO9 floats.)
/// Power note (2026-11-22): the breadboard sensor row was first measured at 5 V, and ESP32 GPIO is not
/// 5 V tolerant. A level converter was fitted afterwards; which parts sit on its 5 V side is not recorded.
///
/// GPIO46 is a strapping pin (ESP32-S3 datasheet, boot-mode table). Its I2C pull-up holds it
/// HIGH at reset. Normal boot is safe: GPIO0 is high (BOOT pull-up) = SPI boot, and GPIO46 is
/// "don't care" then. The datasheet lists GPIO0=0 + GPIO46=1 as an invalid combination, which is
/// what download mode (espflash pulling GPIO0 low) sees; even so, flashing through the Pi worked
/// twice with this bus pulled up (2026-11-22). If a flash ever fails to connect, suspect this
/// first. GPIO46 also gates ROM boot printing only when an eFuse is burnt (not on this board).
#[macro_export]
macro_rules! i2c0_pins {
    ($p:ident) => {
        ($p.GPIO46, $p.GPIO8)
    };
}

/// Which I2C bus the PCA9685 servo driver (0x40) is on: 0 or 1.
/// 2026-11-23: moved to a port of the passive Qwiic hub = bus 0 (GPIO46/8; which hub port is not
/// recorded), because it never
/// answered on bus 1 (9/10). Bus 0 also has the PCA9546 mux at 0x70, which the PCA9685's ALLCALL
/// address clashes with: boot puts the PCA9685 to sleep with ALLCALL off BEFORE any mux traffic.
/// Set back to 1 to use GPIO9/10 again.
pub const PCA9685_BUS: u8 = 0;

/// I2C bus 1 (sda, scl): normally nothing on it (no pull-ups but the ESP32's internal ones).
/// The colour firmware looks here second, after the free mux channels on bus 0
/// (config::COLOUR_SEARCH; the team plugs the TCS34725 into the mux board, rule 8).
/// The team 2026-11-22 used this pair for the PCA9685, which never ACKed here and moved to bus 0
/// (PCA9685_BUS). rc5 pin-map L3/L4 had the colour sensor alone on GPIO4/GPIO5: to use that pair,
/// change this macro (not built as an automatic fallback, team 2026-11-24).
#[macro_export]
macro_rules! i2c1_pins {
    ($p:ident) => {
        ($p.GPIO9, $p.GPIO10)
    };
}

/// PCA9685 /OE: LOW = servo outputs on, HIGH = limp. pin-map R7 GPIO40 PCA_OE (W34).
/// Whether /OE is wired to GPIO40 on the breadboard is not recorded; the servos ran with the firmware
/// driving it LOW. Driven HIGH at boot in every build. GPIO40 floats until then (a pull-up on /OE
/// would hold the servos limp; whether one is fitted is not recorded) and is SD_DATA on this board,
/// so keep the micro-SD slot empty.
#[macro_export]
macro_rules! servo_oe_pin {
    ($p:ident) => {
        $p.GPIO40
    };
}

/// Raw GPIO numbers forced to a safe level by the panic handler (safety::custom_halt), which cannot
/// use the macros above. KEEP IN SYNC with drive_pins! (driven LOW) and servo_oe_pin! (driven HIGH).
pub const PANIC_LOW_GPIOS: [u8; 4] = [11, 12, 13, 14];
pub const PANIC_HIGH_GPIOS: [u8; 1] = [40];

// Not wired: no battery voltage sense (no ADC pin or divider) and no BMI270 interrupt pin
// (the IMU is polled over I2C).
