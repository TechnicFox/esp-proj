use shared::TelemetryFrame;

/// Error type for transport operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TransportError {
    Bus,
    NotConnected,
}

impl core::fmt::Display for TransportError {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        match self {
            TransportError::Bus => write!(f, "transport bus error"),
            TransportError::NotConnected => write!(f, "transport not connected"),
        }
    }
}

impl core::error::Error for TransportError {}

/// Abstraction over the two output paths: BLE HID (production) and serial UART (debug).
pub trait Transport {
    type Error: core::error::Error + core::fmt::Debug;
    fn send(&mut self, frame: &TelemetryFrame) -> Result<(), Self::Error>;
}

/// BLE HID mouse transport (production path).
///
/// Wires into `ble/` module once advertising/connection are established.
/// Stubbed here so the firmware compiles and serial debug works end-to-end;
/// `send` returns Ok until BLE is plumbed in.
pub struct BleHid {
    connected: bool,
}

impl BleHid {
    pub fn new() -> Self {
        Self { connected: false }
    }

    pub fn set_connected(&mut self, connected: bool) {
        self.connected = connected;
    }
}

impl Transport for BleHid {
    type Error = TransportError;

    fn send(&mut self, _frame: &TelemetryFrame) -> Result<(), Self::Error> {
        if !self.connected {
            return Err(TransportError::NotConnected);
        }
        // TODO: pack palm attitude -> HID mouse X/Y deltas, fingers -> buttons.
        // Packed report goes over trouble-host GATT/HOGP interrupt endpoint.
        Ok(())
    }
}

/// Serial debug transport: newline-delimited JSON at 921600 baud.
/// Only available on the ESP32-S3 target (esp-hal feature).
#[cfg(feature = "esp-hal")]
pub struct SerialUart {
    uart: esp_hal::uart::UartTx<'static, esp_hal::Blocking>,
}

#[cfg(feature = "esp-hal")]
impl SerialUart {
    pub fn new(uart: esp_hal::uart::UartTx<'static, esp_hal::Blocking>) -> Self {
        Self { uart }
    }
}

#[cfg(feature = "esp-hal")]
impl Transport for SerialUart {
    type Error = TransportError;

    fn send(&mut self, frame: &TelemetryFrame) -> Result<(), Self::Error> {
        let json = serde_json::to_string(frame).map_err(|_| TransportError::Bus)?;
        // Write JSON + newline directly without heapless buffering (avoids
        // collect() panic when payload exceeds 512 bytes).
        let bytes = json.as_bytes();
        let mut written = 0;
        while written < bytes.len() {
            let n = self
                .uart
                .write(&bytes[written..])
                .map_err(|_| TransportError::Bus)?;
            if n == 0 {
                return Err(TransportError::Bus);
            }
            written += n;
        }
        let nl = [b'\n'];
        let mut written = 0;
        while written < nl.len() {
            let n = self
                .uart
                .write(&nl[written..])
                .map_err(|_| TransportError::Bus)?;
            if n == 0 {
                return Err(TransportError::Bus);
            }
            written += n;
        }
        Ok(())
    }
}
