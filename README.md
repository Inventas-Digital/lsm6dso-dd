# lsm6dso-dd

An async, `no_std` Rust driver for the STMicroelectronics **LSM6DSO**
6-axis IMU.

This driver uses [`device-driver`](https://github.com/diondokter/device-driver).
This makes it possible to describe the register map declaratively in [`device.ddsl`](device.ddsl)
and generate the typed register access functions at build time.

## Usage sketch

```rust
// I²C: pass the bus and the 7-bit address (0x6A or 0x6B depending on SDO/SA0)
let mut imu = Lsm6dso::new_i2c(i2c, 0x6A);
// SPI: pass an `embedded_hal_async::spi::SpiDevice` (mode 0 or 3)
// let mut imu = Lsm6dso::new_spi(spi_device);

imu.sw_reset().await?;
let who = imu.read_who_am_i().await?;

imu.set_acc_odr(AccelOdr::Rate104Hz).await?;
imu.set_acc_full_scale(AccelFullScale::Scale4G).await?;

let raw = imu.read_acc().await?;            // [i16; 3]
let g = raw[0] as f32 * AccelFullScale::Scale4G.sensitivity_g();
```

## Examples

[`examples/nrf52840`](examples/nrf52840) holds Embassy examples for the
nRF52840-DK: `spi` and `i2c`. Both use the same wiring, which is described
at the top of each file. They flash with probe-rs:

```sh
cd examples/nrf52840
cargo run --release --bin spi
```

## Implementation status

- [x] Raw accel/gyro/temperature read
- [x] I²C
- [x] SPI
- [x] FIFO batching
- [x] Sensor hub (I²C master)
- [ ] Filter-chain configuration
- [ ] Finite state machine
- [ ] OIS (optical image stabilization) output

**SPI with sensor hub:** The driver can only configure slave sensors with pass-through
mode if the host communication is over I²C. The chip itself supports configuring slaves
via the `DATAWRITE_SLV0` mechanism both for SPI and I²C, but this mechanism is not yet
exposed by this driver.

## License

Licensed under either of [Apache License, Version 2.0](LICENSE-APACHE) or
[MIT license](LICENSE-MIT) at your option.
