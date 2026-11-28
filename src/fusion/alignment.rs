use crate::drivers::ImuSample;
use libm::{asinf, atan2f, cosf, sinf, sqrtf};

type Mat3 = [[f32; 3]; 3];
type Vec3 = [f32; 3];

/// Per-sensor mounting orientation: rotates sensor-frame vectors into the
/// anatomical (hand) frame before fusion.
#[derive(Debug, Clone, Copy)]
pub struct Mounting {
    pub matrix: Mat3,
}

impl Mounting {
    pub fn identity() -> Self {
        Self {
            matrix: [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]],
        }
    }

    pub fn apply(&self, v: Vec3) -> Vec3 {
        let m = self.matrix;
        [
            m[0][0] * v[0] + m[0][1] * v[1] + m[0][2] * v[2],
            m[1][0] * v[0] + m[1][1] * v[1] + m[1][2] * v[2],
            m[2][0] * v[0] + m[2][1] * v[1] + m[2][2] * v[2],
        ]
    }
}

/// Apply a mounting matrix to an IMU sample (accel + gyro vectors).
pub fn align_sample(mounting: &Mounting, sample: ImuSample) -> ImuSample {
    ImuSample {
        accel: mounting.apply(sample.accel),
        gyro: mounting.apply(sample.gyro),
    }
}

/// Default per-sensor mounting matrices (palm + 5 fingers).
/// Index 0 = palm, 1..=5 = fingers. Identity until measured.
pub fn default_mountings() -> [Mounting; 6] {
    [Mounting::identity(); 6]
}

/// Quaternion helpers (scalar-first [w, x, y, z]).
fn q_mul(a: [f32; 4], b: [f32; 4]) -> [f32; 4] {
    [
        a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3],
        a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2],
        a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1],
        a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0],
    ]
}

fn q_conj(q: [f32; 4]) -> [f32; 4] {
    [q[0], -q[1], -q[2], -q[3]]
}

fn q_norm(q: [f32; 4]) -> f32 {
    sqrtf(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3])
}

fn q_normalize(q: [f32; 4]) -> [f32; 4] {
    let n = q_norm(q);
    if n > 1e-6 {
        [q[0] / n, q[1] / n, q[2] / n, q[3] / n]
    } else {
        [1.0, 0.0, 0.0, 0.0]
    }
}

fn euler_to_quat(rpy: Vec3) -> [f32; 4] {
    let (cr, sr) = (cosf(rpy[0] / 2.0), sinf(rpy[0] / 2.0));
    let (cp, sp) = (cosf(rpy[1] / 2.0), sinf(rpy[1] / 2.0));
    let (cy, sy) = (cosf(rpy[2] / 2.0), sinf(rpy[2] / 2.0));
    [
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    ]
}

fn quat_to_euler(q: [f32; 4]) -> Vec3 {
    let [w, x, y, z] = q;
    let roll = atan2f(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y));
    let sinp = 2.0 * (w * y - z * x);
    let pitch = asinf(sinp.clamp(-1.0, 1.0));
    let yaw = atan2f(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
    [roll, pitch, yaw]
}

/// Finger attitude expressed relative to the palm.
pub fn relative_to_palm(palm_rpy: Vec3, finger_rpy: Vec3) -> Vec3 {
    let q_rel = q_mul(q_conj(euler_to_quat(palm_rpy)), euler_to_quat(finger_rpy));
    quat_to_euler(q_normalize(q_rel))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn approx3(a: [f32; 3], b: [f32; 3]) -> bool {
        a.iter().zip(b.iter()).all(|(x, y)| (x - y).abs() < 1e-3)
    }

    #[test]
    fn relative_to_palm_identity_when_same() {
        let rpy = [0.2, 0.3, 0.4];
        assert!(approx3(relative_to_palm(rpy, rpy), [0.0, 0.0, 0.0]));
    }

    #[test]
    fn align_sample_applies_mounting() {
        let mounting = Mounting {
            matrix: [[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]],
        };
        let sample = ImuSample {
            accel: [1.0, 0.0, 0.0],
            gyro: [0.0, 1.0, 0.0],
        };
        let out = align_sample(&mounting, sample);
        assert!(approx3(out.accel, [0.0, 1.0, 0.0]));
        assert!(approx3(out.gyro, [-1.0, 0.0, 0.0]));
    }

    #[test]
    fn mounting_identity_passthrough() {
        let m = Mounting::identity();
        let v = [1.0, 2.0, 3.0];
        assert!(approx3(m.apply(v), v));
    }
}
