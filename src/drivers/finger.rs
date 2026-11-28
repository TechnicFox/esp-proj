use core::f32::consts::PI;

use crate::drivers::bus::SharedI2c;
use crate::drivers::DriverError;
use crate::drivers::ImuDriver;
use crate::drivers::ImuSample;

/// One MPU6050 finger sensor reached through the TCA9548A mux on the shared bus.
pub struct FingerImu {
    mpu: mpu6050_dmp::sensor::Mpu6050<SharedI2c>,
    channel: u8,
}

impl FingerImu {
    pub fn new(i2c: SharedI2c, channel: u8, addr: mpu6050_dmp::address::Address) -> Self {
        Self {
            mpu: mpu6050_dmp::sensor::Mpu6050::new(i2c, addr).expect("mpu6050 construct"),
            channel,
        }
    }

    pub fn default_address() -> mpu6050_dmp::address::Address {
        mpu6050_dmp::address::Address::default()
    }
}

impl ImuDriver for FingerImu {
    fn init(&mut self) -> Result<(), DriverError> {
        self.mpu
            .disable_sleep()
            .map_err(|_| DriverError::DeviceNotFound)?;
        Ok(())
    }

    fn read(&mut self) -> Result<ImuSample, DriverError> {
        // `motion6()` reads accel+gyro in a single 14-byte I2C transaction from 0x68.
        // The mux channel must already be selected on the shared bus before calling.
        let (accel, gyro) = self.mpu.motion6().map_err(|_| DriverError::Bus)?;
        // MPU6050 defaults: accel ±2g (16384 LSB/g), gyro ±250 dps (131 LSB/dps).
        let g2ms2 = 9.80665 / 16384.0;
        let dps2rads = PI / (131.0 * 180.0);
        Ok(ImuSample {
            accel: [
                accel.x() as f32 * g2ms2,
                accel.y() as f32 * g2ms2,
                accel.z() as f32 * g2ms2,
            ],
            gyro: [
                gyro.x() as f32 * dps2rads,
                gyro.y() as f32 * dps2rads,
                gyro.z() as f32 * dps2rads,
            ],
        })
    }

    fn probe(&mut self) -> Result<bool, DriverError> {
        let _ = self.mpu.motion6();
        Ok(true)
    }
}

pub struct MuxFingers {
    mux: xca9548a::Xca9548a<SharedI2c>,
    sensors: [FingerImu; 5],
}

impl MuxFingers {
    pub fn new(i2c: SharedI2c) -> Self {
        let mut mux = xca9548a::Xca9548a::new(i2c, xca9548a::SlaveAddr::default());
        let addr = mpu6050_dmp::address::Address::default();

        // Select each mux channel before constructing the sensor, because
        // Mpu6050::new() performs a WHO_AM_I probe on the bus. All MPU6050s
        // share address 0x68, so the mux channel must be active first.
        let s0 = {
            mux.select_channels(1 << 0).expect("mux select ch0");
            FingerImu::new(i2c, 0, addr)
        };
        let s1 = {
            mux.select_channels(1 << 1).expect("mux select ch1");
            FingerImu::new(i2c, 1, addr)
        };
        let s2 = {
            mux.select_channels(1 << 2).expect("mux select ch2");
            FingerImu::new(i2c, 2, addr)
        };
        let s3 = {
            mux.select_channels(1 << 3).expect("mux select ch3");
            FingerImu::new(i2c, 3, addr)
        };
        let s4 = {
            mux.select_channels(1 << 4).expect("mux select ch4");
            FingerImu::new(i2c, 4, addr)
        };

        Self {
            mux,
            sensors: [s0, s1, s2, s3, s4],
        }
    }

    pub fn select(&mut self, channel: u8) -> Result<(), DriverError> {
        self.mux
            .select_channels(1 << channel)
            .map_err(|_| DriverError::Bus)?;
        Ok(())
    }

    pub fn sensor_mut(&mut self, index: usize) -> &mut FingerImu {
        &mut self.sensors[index]
    }
}
