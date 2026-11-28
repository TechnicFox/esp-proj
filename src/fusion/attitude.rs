use crate::drivers::ImuSample;
use libm::{atan2f, asinf, sqrtf};

/// Madgwick gradient-descent AHRS filter.
///
/// Fuses gyroscope integration with accelerometer gravity correction to track
/// orientation as a quaternion. No magnetometer: yaw is not absolute and drifts
/// slowly, but roll/pitch are well anchored to gravity.
#[derive(Debug, Clone, Copy)]
pub struct Madgwick {
    q: [f32; 4],
    beta: f32,
    dt: f32,
}

impl Madgwick {
    pub fn new(beta: f32, dt: f32) -> Self {
        Self {
            q: [1.0, 0.0, 0.0, 0.0],
            beta,
            dt,
        }
    }

    pub fn reset(&mut self) {
        self.q = [1.0, 0.0, 0.0, 0.0];
    }

    pub fn update(&mut self, sample: &ImuSample) {
        let [q0, q1, q2, q3] = self.q;
        let [gx, gy, gz] = sample.gyro;
        let [ax, ay, az] = sample.accel;

        // Normalise accelerometer (gravity vector).
        let norm = sqrtf(ax * ax + ay * ay + az * az);
        let (ax, ay, az) = if norm > 1e-6 {
            (ax / norm, ay / norm, az / norm)
        } else {
            (0.0, 0.0, -1.0)
        };

        // Objective function (gradient descent error terms).
        let f1 = 2.0 * (q1 * q3 - q0 * q2) - ax;
        let f2 = 2.0 * (q0 * q1 + q2 * q3) - ay;
        let f3 = 2.0 * (0.5 - q1 * q1 - q2 * q2) - az;

        // Jacobian transpose times objective function (gradient direction).
        let s0 = -2.0 * q2 * f1 + 2.0 * q1 * f2;
        let s1 = 2.0 * q3 * f1 + 2.0 * q0 * f2 - 4.0 * q1 * f3;
        let s2 = -2.0 * q0 * f1 + 2.0 * q3 * f2 - 4.0 * q2 * f3;
        let s3 = 2.0 * q1 * f1 + 2.0 * q2 * f2;

        let snorm = sqrtf(s0 * s0 + s1 * s1 + s2 * s2 + s3 * s3);
        let (s0, s1, s2, s3) = if snorm > 1e-6 {
            (s0 / snorm, s1 / snorm, s2 / snorm, s3 / snorm)
        } else {
            (0.0, 0.0, 0.0, 0.0)
        };

        // Quaternion rate from gyro, corrected by gradient descent.
        let qd0 = -0.5 * (q1 * gx + q2 * gy + q3 * gz) - self.beta * s0;
        let qd1 = 0.5 * (q0 * gx + q2 * gz - q3 * gy) - self.beta * s1;
        let qd2 = 0.5 * (q0 * gy - q1 * gz + q3 * gx) - self.beta * s2;
        let qd3 = 0.5 * (q0 * gz + q1 * gy - q2 * gx) - self.beta * s3;

        self.q[0] += qd0 * self.dt;
        self.q[1] += qd1 * self.dt;
        self.q[2] += qd2 * self.dt;
        self.q[3] += qd3 * self.dt;

        let qnorm = sqrtf(self.q.iter().map(|v| v * v).sum::<f32>());
        if qnorm > 1e-6 {
            self.q = [self.q[0] / qnorm, self.q[1] / qnorm, self.q[2] / qnorm, self.q[3] / qnorm];
        }
    }

    pub fn attitude(&self) -> [f32; 3] {
        let [q0, q1, q2, q3] = self.q;
        let roll = atan2f(2.0 * (q0 * q1 + q2 * q3), 1.0 - 2.0 * (q1 * q1 + q2 * q2));
        let sinp = 2.0 * (q0 * q2 - q3 * q1);
        let pitch = asinf(sinp.clamp(-1.0, 1.0));
        let yaw = atan2f(2.0 * (q0 * q3 + q1 * q2), 1.0 - 2.0 * (q2 * q2 + q3 * q3));
        [roll, pitch, yaw]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn approx(a: f32, b: f32) -> bool {
        (a - b).abs() < 1e-3
    }

    #[test]
    fn gravity_aligned_roll_pitch_near_zero() {
        // Device level: accel z = +1g, gyro zero → roll/pitch ~ 0.
        let mut f = Madgwick::new(0.1, 0.005);
        for _ in 0..200 {
            f.update(&ImuSample {
                accel: [0.0, 0.0, 9.80665],
                gyro: [0.0, 0.0, 0.0],
            });
        }
        let [r, p, _] = f.attitude();
        assert!(approx(r, 0.0), "roll={}", r);
        assert!(approx(p, 0.0), "pitch={}", p);
    }

    #[test]
    fn quaternion_stays_normalized() {
        let mut f = Madgwick::new(0.1, 0.005);
        for i in 0..1000 {
            f.update(&ImuSample {
                accel: [0.0, 0.0, 9.80665],
                gyro: [0.1 * (i as f32), 0.0, 0.0],
            });
        }
        let q = f.q;
        let norm = (q.iter().map(|v| v * v).sum::<f32>()).sqrt();
        assert!(approx(norm, 1.0), "quat norm={}", norm);
    }
}
