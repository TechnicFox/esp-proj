#![no_std]
#![no_main]
#![deny(
    clippy::mem_forget,
    reason = "mem::forget is generally not safe to do with esp_hal types, especially those \
    holding buffers for the duration of a data transfer."
)]
#![deny(clippy::large_stack_frames)]

use embassy_executor::Spawner;
use embassy_time::{Duration, Instant, Timer};
use esp_hal::clock::CpuClock;
use esp_hal::i2c::master::Config as I2cConfig;
use esp_hal::peripherals::BT;
use esp_hal::timer::timg::TimerGroup;
use esp_hal::uart::{Config as UartConfig, UartTx};
use log::{error, info};
use esp_proj::ble::run_ble_hid;
use esp_proj::ble::BleHidTransport;
use esp_proj::drivers::{
    init_shared_i2c, ImuDriver, MuxFingers, PalmImu, SharedI2c,
};
use esp_proj::telemetry::TelemetryBuilder;
use esp_proj::transport::{SerialUart, Transport};

#[panic_handler]
fn panic(panic_info: &core::panic::PanicInfo) -> ! {
    error!("{}", panic_info);
    loop {}
}

extern crate alloc;

const POLL_HZ: u32 = 200;
const EMIT_DECIMATION: u32 = 2; // 200 Hz poll / 100 Hz emit

// This creates a default app-descriptor required by the esp-idf bootloader.
esp_bootloader_esp_idf::esp_app_desc!();

#[embassy_executor::task]
async fn ble_task(bt: BT<'static>) {
    run_ble_hid(bt).await;
}

#[allow(
    clippy::large_stack_frames,
    reason = "it's not unusual to allocate larger buffers etc. in main"
)]
#[esp_rtos::main]
async fn main(spawner: Spawner) -> ! {
    // generator version: 2.0.0
    // generator parameters: -o esp32s3 -o unstable-hal -o alloc -o embassy -o ble-trouble -o wifi -o log -o wokwi -o agents -o vscode -o esp

    esp_println::logger::init_logger_from_env();

    let config = esp_hal::Config::default().with_cpu_clock(CpuClock::max());
    let peripherals = esp_hal::init(config);

    esp_alloc::heap_allocator!(#[esp_hal::ram(reclaimed)] size: 73744);
    esp_alloc::heap_allocator!(size: 64 * 1024);

    let timg0 = TimerGroup::new(peripherals.TIMG0);
    esp_rtos::start(timg0.timer0, peripherals.FROM_CPU_INTR0);

    info!("BIHMO Air firmware starting!");

    // ---- BLE HID task (production transport) ----
    spawner.spawn(ble_task(peripherals.BT).expect("ble task spawn"));

    // ---- I2C bus (GPIO8 SDA / GPIO9 SCL) shared by palm + mux ----
    let i2c = esp_hal::i2c::master::I2c::new(peripherals.I2C0, I2cConfig::default().with_frequency(esp_hal::time::Rate::from_khz(400)))
        .expect("I2C init")
        .with_sda(peripherals.GPIO8)
        .with_scl(peripherals.GPIO9);
    let _bus: SharedI2c = init_shared_i2c(i2c);

    // ---- Sensors ----
    let mut palm = PalmImu::new(SharedI2c, PalmImu::default_address());
    let mut fingers = MuxFingers::new(SharedI2c);

    if let Err(e) = palm.init() {
        error!("palm init failed: {:?}", e);
    } else if !palm.probe().unwrap_or(false) {
        error!("palm probe failed");
    }

    for i in 0..5 {
        let s = fingers.sensor_mut(i);
        if let Err(e) = s.init() {
            error!("finger {} init failed: {:?}", i, e);
        } else if !s.probe().unwrap_or(false) {
            error!("finger {} probe failed", i);
        }
    }

    info!("Sensors probed");

    // ---- Transports ----
    let mut serial = SerialUart::new(
        UartTx::new(peripherals.UART1, UartConfig::default())
            .expect("UART1 init")
            .with_tx(peripherals.GPIO4),
    );
    let mut ble = BleHidTransport;

    // ---- Fusion ----
    let dt_nominal = 1.0 / POLL_HZ as f32;
    let mut builder = TelemetryBuilder::new(dt_nominal, 0.1);

    let mut poll_count: u32 = 0;
    let mut t_us: u64 = 0;
    let mut last_instant = Instant::now();

    loop {
        let now = Instant::now();
        let dt = now.duration_since(last_instant).as_micros() as f32 / 1_000_000.0;
        last_instant = now;

        // Read all 6 IMUs (palm direct, fingers via mux channels)
        let mut samples = [esp_proj::drivers::ImuSample::zero(); 6];

        match palm.read() {
            Ok(s) => samples[0] = s,
            Err(e) => error!("palm read: {:?}", e),
        }

        for i in 0..5 {
            if let Err(e) = fingers.select(i as u8) {
                error!("mux select ch {}: {:?}", i, e);
                continue;
            }
            match fingers.sensor_mut(i).read() {
                Ok(s) => samples[i + 1] = s,
                Err(e) => error!("finger {} read: {:?}", i, e),
            }
        }
        let _ = fingers.select(0); // leave mux on ch 0

        t_us = t_us.wrapping_add(1_000_000 / POLL_HZ as u64);

        // Emit at 100 Hz (decimate)
        if poll_count % EMIT_DECIMATION == 0 {
            let frame = builder.build_frame(samples, t_us, dt);
            let json = serde_json::to_string(&frame).unwrap_or_default();

            // Clean JSON on UART0 (/dev/ttyACM0) for desktop app — no log prefix.
            esp_println::println!("{}", json);

            // Send to serial debug (UART1 GPIO4) and BLE HID (production).
            let _ = serial.send(&frame);
            let _ = ble.send(&frame);
        }

        poll_count = poll_count.wrapping_add(1);
        Timer::after(Duration::from_micros(1_000_000 / POLL_HZ as u64)).await;
    }
}
