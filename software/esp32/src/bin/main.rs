#![no_std]
#![no_main]
#![deny(
    clippy::mem_forget,
    reason = "mem::forget is generally not safe to do with esp_hal types, especially those \
    holding buffers for the duration of a data transfer."
)]
#![deny(clippy::large_stack_frames)]

use embassy_executor::Spawner;
use esp_backtrace as _;
use esp_hal::clock::CpuClock;
use esp_hal::timer::timg::TimerGroup;
#[allow(unused_imports)]
use g5_firmware::{config, safety, state};
#[allow(unused_imports)]
use g5_firmware::{
    drive_pins, encoder_pins, i2c0_pins, i2c1_pins, link_pins, servo_oe_pin, status_led_pin,
};

// This creates a default app-descriptor required by the esp-idf bootloader.
// For more information see: <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/system/app_image_format.html#application-description>
esp_bootloader_esp_idf::esp_app_desc!();

#[allow(
    clippy::large_stack_frames,
    reason = "it's not unusual to allocate larger buffers etc. in main"
)]
#[esp_rtos::main]
async fn main(spawner: Spawner) -> ! {
    let config = esp_hal::Config::default().with_cpu_clock(CpuClock::max());
    let p = esp_hal::init(config);

    // Safety first, in every build, before anything else: release the pad holds a panic reset
    // may have left (pins driven to the same safe levels first), then servos limp (/OE HIGH)
    // and motor inputs LOW (drive::init at 0 % duty, or parked LOW).
    safety::release_pad_holds();
    safety::init(servo_oe_pin!(p));
    #[cfg(feature = "drive")]
    let drive_result = {
        let (m1a, m1b, m2a, m2b) = drive_pins!(p);
        g5_firmware::drive::init(p.LEDC, m1a, m1b, m2a, m2b)
    };
    #[cfg(not(any(feature = "drive", feature = "probe")))]
    {
        let (m1a, m1b, m2a, m2b) = drive_pins!(p);
        for pin in [m1a.into(), m1b.into(), m2a.into(), m2b.into()] as [esp_hal::gpio::AnyPin; 4] {
            safety::park_low(pin);
        }
    }
    g5_firmware::logger::init();

    let timg0 = TimerGroup::new(p.TIMG0);
    esp_rtos::start(timg0.timer0, p.FROM_CPU_INTR0);

    // g5-motion Device exists before the link can hand it messages.
    #[cfg(feature = "motion")]
    g5_firmware::control::init();

    #[cfg(feature = "link")]
    {
        use esp_hal::uart::Uart;
        use g5_firmware::link;
        let (tx_pin, rx_pin) = link_pins!(p);
        let uart = Uart::new(p.UART0, link::uart_config())
            .expect("uart0 config")
            .with_tx(tx_pin)
            .with_rx(rx_pin)
            .into_async();
        let (rx, tx) = uart.split();
        link::send_boot_hello();
        spawner.spawn(link::tx_task(tx).unwrap());
        spawner.spawn(link::rx_task(rx).unwrap());
        spawner.spawn(link::dispatch_task().unwrap());
        spawner.spawn(link::telemetry_task().unwrap());
        spawner.spawn(link::watchdog_task().unwrap());
    }
    #[cfg(feature = "text-log")]
    spawner.spawn(g5_firmware::text_drain_task().unwrap());

    log::info!(
        "g5-firmware {}.{}.{} features {:#x}",
        config::FW_VERSION.major,
        config::FW_VERSION.minor,
        config::FW_VERSION.patch,
        state::FEATURES
    );

    #[cfg(feature = "status-led")]
    {
        use esp_hal::gpio::{Level, Output, OutputConfig};
        let led = Output::new(status_led_pin!(p), Level::Low, OutputConfig::default());
        spawner.spawn(g5_firmware::status_led::task(led).unwrap());
    }

    #[cfg(feature = "drive")]
    match drive_result {
        Ok(()) => log::info!("drive up (motors off)"),
        Err(e) => log::error!("drive init: {}", e),
    }

    #[cfg(feature = "probe")]
    spawner.spawn(g5_firmware::probe::task(p.I2C0, p.LEDC).unwrap());

    #[cfg(feature = "encoders")]
    {
        let (la, lb, ra, rb) = encoder_pins!(p);
        let enc = g5_firmware::encoders::init(p.PCNT, la, lb, ra, rb);
        spawner.spawn(g5_firmware::encoders::task(enc).unwrap());
    }

    // Control task after encoders; ToF / IMU tasks below feed it when built (None until then).
    #[cfg(feature = "motion")]
    spawner.spawn(g5_firmware::control::task().unwrap());

    #[cfg(feature = "i2c")]
    {
        use g5_firmware::i2c_bus::{self, BUS0, BUS1};
        let (sda0, scl0) = i2c0_pins!(p);
        let (sda1, scl1) = i2c1_pins!(p);
        let bus0 = i2c_bus::new_bus(&BUS0, p.I2C0, sda0, scl0);
        // Colour task log only: the bus 1 GPIO numbers.
        #[cfg(feature = "colour")]
        let bus1_pins = {
            use esp_hal::gpio::Pin;
            (sda1.number(), scl1.number())
        };
        let bus1 = i2c_bus::new_bus(&BUS1, p.I2C1, sda1, scl1);
        // A missing or stuck device must never stop boot: each init gets 200 ms at most.
        let t = embassy_time::Duration::from_millis(200);
        use g5_firmware::config::pins::PCA9685_BUS;
        let pca_bus = if PCA9685_BUS == 0 { bus0 } else { bus1 };
        // PCA9685 first: asleep + ALLCALL off before anything talks to the mux at 0x70.
        if let Some(b) = pca_bus
            && embassy_time::with_timeout(t, i2c_bus::pca_sleep(b, PCA9685_BUS))
                .await
                .is_err()
        {
            log::warn!("pca9685 init timed out");
        }
        if let Some(b) = bus0
            && embassy_time::with_timeout(t, i2c_bus::init_bus0(b)).await.is_err()
        {
            log::warn!("i2c0 init timed out");
        }
        spawner.spawn(i2c_bus::scan_task(bus0, bus1, cfg!(feature = "bringup")).unwrap());

        #[cfg(feature = "tof")]
        if let Some(b) = bus0 {
            spawner.spawn(g5_firmware::tof::task(b).unwrap());
        }
        // Colour: free mux channels on bus 0, then bus 1 (config::COLOUR_SEARCH).
        #[cfg(feature = "colour")]
        if bus0.is_some() || bus1.is_some() {
            spawner.spawn(g5_firmware::colour::task(bus0, bus1, bus1_pins).unwrap());
        }
        #[cfg(feature = "imu")]
        if let Some(b) = bus0 {
            spawner.spawn(g5_firmware::imu::task(b).unwrap());
        }
        #[cfg(feature = "arm")]
        if let Some(b) = pca_bus {
            spawner.spawn(g5_firmware::arm::task(b).unwrap());
        }
        let _ = (bus0, bus1, pca_bus);
    }

    // Hardware watchdog last, after every boot-time await (hwdt.rs says who feeds it).
    #[cfg(not(feature = "probe"))]
    {
        g5_firmware::hwdt::init(p.TIMG1);
        #[cfg(not(feature = "motion"))]
        spawner.spawn(g5_firmware::hwdt::feed_task().unwrap());
    }

    let _ = &spawner; // unused when no feature spawns a task
    // Everything runs in tasks; main just idles.
    loop {
        embassy_time::Timer::after(embassy_time::Duration::from_secs(60)).await;
    }
}
