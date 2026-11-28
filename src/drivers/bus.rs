use core::cell::RefCell;

use critical_section::Mutex;
use esp_hal::i2c::master::{Error, I2c};
use esp_hal::Blocking;

/// A zero-sized handle to the single shared I2C bus.
///
/// Multiple library-owned drivers (`Lsm6dso`, `Mpu6050`, `Xca9548a`) each take
/// ownership of an `I2c`. Since ESP32-S3 shares one I2C bus between the palm
/// LSM6DSO32 (direct, 0x6A/0x6B) and the TCA9548A mux (0x70, fingers 0x68 per
/// channel), every driver receives a copy of this `SharedI2c` ZST and all
/// operations delegate to the single bus stored in the static mutex.
///
/// Access is single-threaded (one embassy task), so `critical_section` only
/// satisfies shared ownership; there is no real concurrency.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SharedI2c;

static I2C_BUS: Mutex<RefCell<Option<I2c<'static, Blocking>>>> =
    Mutex::new(RefCell::new(None));

impl SharedI2c {
    /// Install the bus once during Embassy init. Must be called before any
    /// driver operation.
    pub fn init(i2c: I2c<'static, Blocking>) {
        critical_section::with(|cs| {
            *I2C_BUS.borrow(cs).borrow_mut() = Some(i2c);
        });
    }
}

impl embedded_hal::i2c::ErrorType for SharedI2c {
    type Error = Error;
}

impl embedded_hal::i2c::I2c for SharedI2c {
    fn write(&mut self, addr: u8, bytes: &[u8]) -> Result<(), Self::Error> {
        critical_section::with(|cs| {
            I2C_BUS
                .borrow(cs)
                .borrow_mut()
                .as_mut()
                .expect("I2C bus not initialized via SharedI2c::init")
                .write(addr, bytes)
        })
    }

    fn read(&mut self, addr: u8, buffer: &mut [u8]) -> Result<(), Self::Error> {
        critical_section::with(|cs| {
            I2C_BUS
                .borrow(cs)
                .borrow_mut()
                .as_mut()
                .expect("I2C bus not initialized via SharedI2c::init")
                .read(addr, buffer)
        })
    }

    fn write_read(
        &mut self,
        addr: u8,
        bytes: &[u8],
        buffer: &mut [u8],
    ) -> Result<(), Self::Error> {
        critical_section::with(|cs| {
            I2C_BUS
                .borrow(cs)
                .borrow_mut()
                .as_mut()
                .expect("I2C bus not initialized via SharedI2c::init")
                .write_read(addr, bytes, buffer)
        })
    }

    fn transaction(
        &mut self,
        address: u8,
        operations: &mut [embedded_hal::i2c::Operation<'_>],
    ) -> Result<(), Self::Error> {
        critical_section::with(|cs| {
            let mut bus = I2C_BUS.borrow(cs).borrow_mut();
            let bus = bus
                .as_mut()
                .expect("I2C bus not initialized via SharedI2c::init");
            for op in operations.iter_mut() {
                match op {
                    embedded_hal::i2c::Operation::Write(bytes) => bus.write(address, bytes)?,
                    embedded_hal::i2c::Operation::Read(buf) => bus.read(address, buf)?,
                }
            }
            Ok(())
        })
    }
}

/// Install the shared bus handle from a pre-constructed `I2c` (pins applied in
/// `main.rs`, e.g. GPIO8/GPIO9).
pub fn init_shared_i2c(i2c: I2c<'static, Blocking>) -> SharedI2c {
    SharedI2c::init(i2c);
    SharedI2c
}
