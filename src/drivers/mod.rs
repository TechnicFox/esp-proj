pub mod imu;

/// ESP32-S3 I2C bus sharing and library sensor drivers.
///
/// These modules depend on `esp-hal` and are only compiled on the xtensa target.
#[cfg(feature = "esp-hal")]
pub mod bus;
#[cfg(feature = "esp-hal")]
pub mod finger;
#[cfg(feature = "esp-hal")]
pub mod palm;

pub use imu::{DriverError, ImuDriver, ImuSample};

#[cfg(feature = "esp-hal")]
pub use bus::{init_shared_i2c, SharedI2c};
#[cfg(feature = "esp-hal")]
pub use finger::{FingerImu, MuxFingers};
#[cfg(feature = "esp-hal")]
pub use palm::PalmImu;
