use crate::drivers::ImuSample;
use crate::fusion::alignment::align_sample;
use crate::fusion::alignment::default_mountings;
use crate::fusion::Madgwick;
use shared::Attitude;
use shared::SensorSample;
use shared::SensorStatus;
use shared::TelemetryFrame;

/// Builds a versioned telemetry frame from raw IMU samples via Madgwick AHRS.
pub struct TelemetryBuilder {
    filters: [Madgwick; 6],
    mountings: [crate::fusion::alignment::Mounting; 6],
    seq: u32,
}

impl TelemetryBuilder {
    pub fn new(dt: f32, beta: f32) -> Self {
        Self {
            filters: [Madgwick::new(beta, dt); 6],
            mountings: default_mountings(),
            seq: 0,
        }
    }

    pub fn build_frame(&mut self, samples: [ImuSample; 6], t_us: u64, dt: f32) -> TelemetryFrame {
        let mut frame = TelemetryFrame::new(self.seq, t_us, false);
        self.seq = self.seq.wrapping_add(1);

        // Palm (index 0)
        let palm = self.fuse(0, samples[0], dt);
        frame.palm = palm;

        // Fingers (indices 1..=5), relative to palm
        for i in 1..=5 {
            let raw = self.fuse(i, samples[i], dt);
            // Convert palm-relative attitude via alignment helper
            let palm_rpy = attitude_to_rpy(&frame.palm.attitude);
            let finger_rpy = attitude_to_rpy(&raw.attitude);
            let rel_rpy =
                crate::fusion::alignment::relative_to_palm(palm_rpy, finger_rpy);
            frame.fingers[i - 1] = SensorSample {
                status: raw.status,
                attitude: Attitude {
                    roll: rel_rpy[0],
                    pitch: rel_rpy[1],
                    yaw: rel_rpy[2],
                },
            }
        }

        frame
    }

    fn fuse(&mut self, index: usize, sample: ImuSample, dt: f32) -> SensorSample {
        let aligned = align_sample(&self.mountings[index], sample);
        self.filters[index].update(&aligned, dt);
        let [roll, pitch, yaw] = self.filters[index].attitude();
        SensorSample {
            status: SensorStatus::Ready,
            attitude: Attitude { roll, pitch, yaw },
        }
    }
}

fn attitude_to_rpy(att: &Attitude) -> [f32; 3] {
    [att.roll, att.pitch, att.yaw]
}
