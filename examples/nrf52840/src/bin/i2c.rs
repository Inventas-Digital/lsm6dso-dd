//! Uses the same wiring as the SPI example, so you can switch between the two
//! without rewiring. CS is driven high to select I2C mode, and SDO/SA0 is
//! driven low to select I2C address 0x6A.
//!
//! | nRF52840 pin | LSM6DSO pin | Role                     |
//! |--------------|-------------|--------------------------|
//! | P1.01        | SCL/SPC     | SCL                      |
//! | P1.03        | SDA/SDI     | SDA                      |
//! | P1.04        | CS          | high = I2C               |
//! | P1.02        | SDO/SA0     | low = I2C address I0x6A  |
//! | VDD          | VDD, VDDIO  |                          |
//! | GND          | GND         |                          |
//!

#![no_std]
#![no_main]

use defmt::{info, unwrap};
use embassy_executor::Spawner;
use embassy_nrf::gpio::{Level, Output, OutputDrive};
use embassy_nrf::{bind_interrupts, peripherals, twim};
use embassy_time::{Duration, Timer};
use lsm6dso_dd::{AccelFullScale, AccelOdr, GyroFullScale, GyroOdr, Lsm6dso};
use {defmt_rtt as _, panic_probe as _};

bind_interrupts!(struct Irqs {
    TWISPI0 => twim::InterruptHandler<peripherals::TWISPI0>;
});

const ADDR: u8 = 0x6A; // SA0 low
const ACC_FS: AccelFullScale = AccelFullScale::Scale4G;
const GYRO_FS: GyroFullScale = GyroFullScale::Scale500Dps;

#[embassy_executor::main]
async fn main(_spawner: Spawner) {
    let p = embassy_nrf::init(Default::default());

    // Keep both bound so the pins stay driven for the whole program.
    let _cs = Output::new(p.P1_04, Level::High, OutputDrive::Standard);
    let _sa0 = Output::new(p.P1_02, Level::Low, OutputDrive::Standard);
    Timer::after(Duration::from_millis(10)).await;

    let mut config = twim::Config::default();
    config.sda_pullup = true;
    config.scl_pullup = true;
    let mut tx_buf = [0u8; 16];
    //                                         SDA      SCL
    let i2c = twim::Twim::new(p.TWISPI0, Irqs, p.P1_03, p.P1_01, config, &mut tx_buf);

    let mut imu = Lsm6dso::new_i2c(i2c, ADDR);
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
