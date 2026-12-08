//!
//! | nRF52840 pin | LSM6DSO pin    |
//! |--------------|----------------|
//! | P1.01        | SCL/SPC (SCK)  |
//! | P1.02        | SDO/SA0 (MISO) |
//! | P1.03        | SDA/SDI (MOSI) |
//! | P1.04        | CS             |
//! | VDD          | VDD, VDDIO     |
//! | GND          | GND            |
//!

#![no_std]
#![no_main]

use defmt::{info, unwrap};
use embassy_executor::Spawner;
use embassy_nrf::gpio::{Level, Output, OutputDrive};
use embassy_nrf::{bind_interrupts, peripherals, spim};
use embassy_time::{Delay, Duration, Timer};
use embedded_hal_bus::spi::ExclusiveDevice;
use lsm6dso_dd::{AccelFullScale, AccelOdr, GyroFullScale, GyroOdr, Lsm6dso};
use {defmt_rtt as _, panic_probe as _};

bind_interrupts!(struct Irqs {
    SPI2 => spim::InterruptHandler<peripherals::SPI2>;
});

const ACC_FS: AccelFullScale = AccelFullScale::Scale4G;
const GYRO_FS: GyroFullScale = GyroFullScale::Scale500Dps;

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_nrf::init(Default::default());

    let mut config = spim::Config::default();
    // The LSM6DSO supports up to 10 MHz; keep it low for jumper wires.
    config.frequency = spim::Frequency::M1;
    config.mode = spim::MODE_3;

    //                                     SCK      MISO     MOSI
    let spim = spim::Spim::new(p.SPI2, Irqs, p.P1_01, p.P1_02, p.P1_03, config);
    let cs = Output::new(p.P1_04, Level::High, OutputDrive::Standard);
    let spi = unwrap!(ExclusiveDevice::new(spim, cs, Delay));

    let mut imu = Lsm6dso::new_spi(spi);
    info!(
        "WHO_AM_I = {=u8:#04x}",
        unwrap!(imu.read_who_am_i().await)[0]
    );

    unwrap!(imu.sw_reset().await);
    Timer::after(Duration::from_millis(10)).await;
    unwrap!(imu.set_acc_full_scale(ACC_FS).await);
    unwrap!(imu.set_acc_odr(AccelOdr::Rate104Hz).await);
    unwrap!(imu.set_gyro_full_scale(GYRO_FS, false).await);
    unwrap!(imu.set_gyro_odr(GyroOdr::Rate104Hz).await);

    let acc_s = ACC_FS.sensitivity_g();
    let gyro_s = GYRO_FS.sensitivity_dps(false);
    loop {
        Timer::after(Duration::from_millis(500)).await;

        let acc = unwrap!(imu.read_acc().await).map(|v| v as f32 * acc_s);
        let gyro = unwrap!(imu.read_gyro().await).map(|v| v as f32 * gyro_s);
        let temp = unwrap!(imu.read_temperature().await) as f32
            * lsm6dso_dd::TEMPERATURE_SENSITIVITY_C_PER_LSB
            + lsm6dso_dd::TEMPERATURE_OFFSET_C;
        info!("acc [g] {}  gyro [dps] {}  temp {=f32} C", acc, gyro, temp);
    }
}
