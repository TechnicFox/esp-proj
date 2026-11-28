use crate::drivers::bus::SharedI2c;
use crate::drivers::DriverError;
use crate::drivers::ImuDriver;
use crate::drivers::ImuSample;

/// Palm LSM6DSO32 on the shared I2C bus (address 0x6A / 0x6B).
pub struct PalmImu {
    imu: lsm6dso::Lsm6dso<SharedI2c>,
    addr: u8,
}

impl PalmImu {
    pub fn new(i2c: SharedI2c, addr: u8) -> Self {
        Self {
            imu: lsm6dso::Lsm6dso::new(i2c, addr),
            addr,
        }
    }

    pub fn default_address() -> u8 {
        0x6A
    }
}

impl ImuDriver for PalmImu {
    fn init(&mut self) -> Result<(), DriverError> {
        self.imu.check().map_err(|_| DriverError::DeviceNotFound)?;
        self.imu
            .set_accelerometer_output(lsm6dso::AccelerometerOutput::Rate416)
            .map_err(|_| DriverError::Bus)?;
        self.imu
            .set_gyroscope_output(lsm6dso::GyroscopeOutput::Rate416)
            .map_err(|_| DriverError::Bus)?;
        self.imu
            .set_accelerometer_scale(lsm6dso::AccelerometerScale::G02)
            .map_err(|_| DriverError::Bus)?;
        self.imu
            .set_gyroscope_scale(lsm6dso::GyroscopeFullScale::Dps250)
            .map_err(|_| DriverError::Bus)?;
        Ok(())
    }

    fn read(&mut self) -> Result<ImuSample, DriverError> {
        // lsm6dso::read_all already returns SI units (m/s^2, rad/s).
        let data = self.imu.read_all().map_err(|_| DriverError::Bus)?;
        Ok(ImuSample {
            accel: [data.accel_x, data.accel_y, data.accel_z],
            gyro: [data.gyro_x, data.gyro_y, data.gyro_z],
        })
    }

    fn probe(&mut self) -> Result<bool, DriverError> {
        Ok(self.imu.check().is_ok())
    }
}
