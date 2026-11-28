use core::fmt;

/// Error returned by the IMU driver layer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DriverError {
    Bus,
    DeviceNotFound,
}

impl fmt::Display for DriverError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            DriverError::Bus => write!(f, "i2c bus error"),
            DriverError::DeviceNotFound => write!(f, "imu device not found"),
        }
    }
}

impl core::error::Error for DriverError {}

/// Fused-ready IMU sample in SI units (m/s^2, rad/s).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ImuSample {
    pub accel: [f32; 3],
    pub gyro: [f32; 3],
}

impl ImuSample {
    pub fn zero() -> Self {
        Self {
            accel: [0.0; 3],
            gyro: [0.0; 3],
        }
    }
}

/// An IMU driver producing SI-unit samples.
pub trait ImuDriver {
    fn init(&mut self) -> Result<(), DriverError>;
    fn read(&mut self) -> Result<ImuSample, DriverError>;
    fn probe(&mut self) -> Result<bool, DriverError>;
}
