#![no_std]

use core::fmt;

use serde::{Deserialize, Serialize};

pub const SCHEMA_VERSION: u8 = 1;
pub const FINGER_COUNT: usize = 5;

/// Status of a single IMU sensor.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[repr(u8)]
pub enum SensorStatus {
    Ready = 0,
    Missing = 1,
    Error = 2,
}

/// Roll/pitch/yaw attitude in radians.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Attitude {
    pub roll: f32,
    pub pitch: f32,
    pub yaw: f32,
}

/// Single IMU sample: status + fused attitude.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct SensorSample {
    pub status: SensorStatus,
    pub attitude: Attitude,
}

/// Versioned telemetry frame sent over serial (JSON) or BLE HID (packed).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct TelemetryFrame {
    pub v: u8,
    pub seq: u32,
    pub t_us: u64,
    pub calibrated: bool,
    pub palm: SensorSample,
    pub fingers: [SensorSample; FINGER_COUNT],
}

impl TelemetryFrame {
    pub fn new(seq: u32, t_us: u64, calibrated: bool) -> Self {
        let zero = Attitude {
            roll: 0.0,
            pitch: 0.0,
            yaw: 0.0,
        };
        let missing = SensorSample {
            status: SensorStatus::Missing,
            attitude: zero,
        };
        Self {
            v: SCHEMA_VERSION,
            seq,
            t_us,
            calibrated,
            palm: missing,
            fingers: [missing; FINGER_COUNT],
        }
    }
}

impl Default for TelemetryFrame {
    fn default() -> Self {
        Self::new(0, 0, false)
    }
}

impl fmt::Display for TelemetryFrame {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(f, "TelemetryFrame v={} seq={} t_us={}", self.v, self.seq, self.t_us)
    }
}
