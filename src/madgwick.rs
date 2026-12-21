use core::time::Duration;

use crate::accel_prefilter::AccelPrefilter;
use crate::accel_prefilter::is_finite_orientation;
use crate::accel_prefilter::is_finite_vector;
use crate::accel_prefilter::try_normalize_finite;
use crate::gyro_integration::integrate_gyro;
use crate::traits::Ahrs;
use crate::traits::AhrsWithDt;

use nalgebra::Quaternion;
use nalgebra::UnitQuaternion;
use nalgebra::Vector2;
use nalgebra::Vector3;

/// Tuning parameters for the [`Madgwick`] filter.
#[derive(Debug, Copy, Clone, PartialEq)]
pub struct MadgwickParams {
    /// Gradient descent gain.
    ///
    /// Larger values increase correction aggressiveness and noise sensitivity.
    pub beta: f32,
    /// Acceleration low-pass time constant in a gyro-stabilized frame.
    /// Zero (the default) disables preprocessing and retains original feedback.
    /// Based on Laidig and Seel, VQF (2023): <https://arxiv.org/abs/2203.17024>.
    pub tau_accelerometer: Duration,
}

impl Default for MadgwickParams {
    fn default() -> Self {
        Self {
            beta: 0.05,
            tau_accelerometer: Duration::ZERO,
        }
    }
}

/// Madgwick gradient-descent AHRS filter.
///
/// Uses a quaternion exponential for gyroscope propagation. The gradient
/// correction is evaluated at the start of the sample and applied with a
/// first-order step, followed by quaternion normalization.
#[derive(Debug)]
pub struct Madgwick {
    sample_period: Duration,
    sample_period_secs: f32,
    accel_prefilter: Option<AccelPrefilter>,
    params: MadgwickParams,
    quaternion: UnitQuaternion<f32>,
}

impl Default for Madgwick {
    fn default() -> Madgwick {
        Madgwick::new(
            Duration::from_secs_f32(1.0 / 256.0),
            MadgwickParams::default(),
        )
    }
}

impl Madgwick {
    /// Creates a filter with identity orientation.
    ///
    /// `sample_period` controls gyroscope integration step size.
    #[must_use]
    pub fn new(sample_period: Duration, params: MadgwickParams) -> Self {
        Madgwick::new_with_orientation(
            sample_period,
            params,
            UnitQuaternion::new_unchecked(Quaternion::new(1.0, 0.0, 0.0, 0.0)),
        )
    }

    /// Creates a filter with a custom initial orientation.
    #[must_use]
    pub fn new_with_orientation(
        sample_period: Duration,
        params: MadgwickParams,
        orientation: UnitQuaternion<f32>,
    ) -> Self {
        Madgwick {
            sample_period,
            sample_period_secs: sample_period.as_secs_f32(),
            accel_prefilter: AccelPrefilter::new(params.tau_accelerometer),
            params,
            quaternion: orientation,
        }
    }

    /// Returns the current tuning parameters.
    #[must_use]
    pub fn params(&self) -> MadgwickParams {
        self.params
    }

    /// Replaces the tuning parameters; they apply from the next update.
    /// Changing tau clears acceleration history, preserving attitude and the
    /// independent frame when both old and new tau are positive. Gain-only
    /// changes preserve history. Zero tau drops the preprocessing state.
    ///
    /// Useful for gain scheduling, e.g. reducing `beta` while the
    /// accelerometer is dominated by non-gravitational acceleration.
    pub fn set_params(&mut self, params: MadgwickParams) {
        if params.tau_accelerometer != self.params.tau_accelerometer {
            self.accel_prefilter =
                AccelPrefilter::reconfigure(self.accel_prefilter.take(), params.tau_accelerometer);
        }
        self.params = params;
    }

    fn update_marg_raw(
        &mut self,
        gyroscope: Vector3<f32>,
        accelerometer: Vector3<f32>,
        magnetometer: Vector3<f32>,
        dt: f32,
    ) -> UnitQuaternion<f32> {
        let predicted = integrate_gyro(self.quaternion, gyroscope, dt);
        self.correct_marg(accelerometer, magnetometer, dt, predicted)
    }

    fn correct_marg(
        &mut self,
        accelerometer: Vector3<f32>,
        magnetometer: Vector3<f32>,
        dt: f32,
        predicted: UnitQuaternion<f32>,
    ) -> UnitQuaternion<f32> {
        let q = self.quaternion.as_ref();
        let qw = q.coords.w;
        let qx = q.coords.x;
        let qy = q.coords.y;
        let qz = q.coords.z;

        let half: f32 = 0.5;
        let Some(accel) = accelerometer.try_normalize(f32::EPSILON) else {
            self.quaternion = predicted;
            return self.quaternion;
        };

        let Some(mag) = magnetometer.try_normalize(f32::EPSILON) else {
            return self.correct_imu(accelerometer, dt, predicted);
        };

        let h = q * (Quaternion::from_parts(0.0, mag) * q.conjugate());
        let bx = Vector2::new(h.coords.x, h.coords.y).norm();
        let bz = h.coords.z;

        let f0 = 2.0 * (qx * qz - qw * qy) - accel.x;
        let f1 = 2.0 * (qw * qx + qy * qz) - accel.y;
        let f2 = 2.0 * (half - qx * qx - qy * qy) - accel.z;
        let f3 = 2.0 * bx * (half - qy * qy - qz * qz) + 2.0 * bz * (qx * qz - qw * qy) - mag.x;
        let f4 = 2.0 * bx * (qx * qy - qw * qz) + 2.0 * bz * (qw * qx + qy * qz) - mag.y;
        let f5 = 2.0 * bx * (qw * qy + qx * qz) + 2.0 * bz * (half - qx * qx - qy * qy) - mag.z;

        let g0 = ((((-2.0 * qy) * f0 + (2.0 * qx) * f1) + (-2.0 * bz * qy) * f3)
            + (-2.0 * bx * qz + 2.0 * bz * qx) * f4)
            + (2.0 * bx * qy) * f5;
        let g1 = (((((2.0 * qz) * f0 + (2.0 * qw) * f1) + (-4.0 * qx) * f2)
            + (2.0 * bz * qz) * f3)
            + (2.0 * bx * qy + 2.0 * bz * qw) * f4)
            + (2.0 * bx * qz - 4.0 * bz * qx) * f5;
        let g2 = (((((-2.0 * qw) * f0 + (2.0 * qz) * f1) + (-4.0 * qy) * f2)
            + (-4.0 * bx * qy - 2.0 * bz * qw) * f3)
            + (2.0 * bx * qx + 2.0 * bz * qz) * f4)
            + (2.0 * bx * qw - 4.0 * bz * qy) * f5;
        let g3 = ((((2.0 * qx) * f0 + (2.0 * qy) * f1) + (-4.0 * bx * qz + 2.0 * bz * qx) * f3)
            + (-2.0 * bx * qw + 2.0 * bz * qy) * f4)
            + (2.0 * bx * qx) * f5;

        let step_norm = libm::sqrtf(((g0 * g0 + g1 * g1) + g2 * g2) + g3 * g3);
        if step_norm <= f32::EPSILON {
            self.quaternion = predicted;
            return self.quaternion;
        }
        let correction = Quaternion::new(
            g0 / step_norm,
            g1 / step_norm,
            g2 / step_norm,
            g3 / step_norm,
        ) * self.params.beta;
        let next = UnitQuaternion::from_quaternion(predicted.into_inner() - correction * dt);
        self.quaternion = next;
        next
    }

    fn update_imu_raw(
        &mut self,
        gyroscope: Vector3<f32>,
        accelerometer: Vector3<f32>,
        dt: f32,
    ) -> UnitQuaternion<f32> {
        let predicted = integrate_gyro(self.quaternion, gyroscope, dt);
        self.correct_imu(accelerometer, dt, predicted)
    }

    fn correct_imu(
        &mut self,
        accelerometer: Vector3<f32>,
        dt: f32,
        predicted: UnitQuaternion<f32>,
    ) -> UnitQuaternion<f32> {
        let q = self.quaternion.as_ref();
        let qw = q.coords.w;
        let qx = q.coords.x;
        let qy = q.coords.y;
        let qz = q.coords.z;

        let half: f32 = 0.5;

        let Some(accel) = accelerometer.try_normalize(f32::EPSILON) else {
            self.quaternion = predicted;
            return self.quaternion;
        };

        let f0 = 2.0 * (qx * qz - qw * qy) - accel.x;
        let f1 = 2.0 * (qw * qx + qy * qz) - accel.y;
        let f2 = 2.0 * (half - qx * qx - qy * qy) - accel.z;

        let g0 = (-2.0 * qy) * f0 + (2.0 * qx) * f1;
        let g1 = ((2.0 * qz) * f0 + (2.0 * qw) * f1) + (-4.0 * qx) * f2;
        let g2 = ((-2.0 * qw) * f0 + (2.0 * qz) * f1) + (-4.0 * qy) * f2;
        let g3 = (2.0 * qx) * f0 + (2.0 * qy) * f1;

        let step_norm = libm::sqrtf((g0 * g0 + g2 * g2) + (g1 * g1 + g3 * g3));
        if step_norm <= f32::EPSILON {
            self.quaternion = predicted;
            return self.quaternion;
        }
        let correction = Quaternion::new(
            g0 / step_norm,
            g1 / step_norm,
            g2 / step_norm,
            g3 / step_norm,
        ) * self.params.beta;
        let next = UnitQuaternion::from_quaternion(predicted.into_inner() - correction * dt);
        self.quaternion = next;
        next
    }

    fn update_gyro_raw(&mut self, gyroscope: Vector3<f32>, dt: f32) -> UnitQuaternion<f32> {
        let next = integrate_gyro(self.quaternion, gyroscope, dt);
        self.quaternion = next;
        next
    }

    fn update_filtered(
        &mut self,
        dt: Duration,
        seconds: f32,
        gyro: Vector3<f32>,
        accel: Option<Vector3<f32>>,
        mag: Option<Vector3<f32>>,
    ) -> UnitQuaternion<f32> {
        let Some(prefilter) = self.accel_prefilter.as_mut() else {
            return match (accel, mag) {
                (Some(accel), Some(mag)) => self.update_marg_raw(gyro, accel, mag, seconds),
                (Some(accel), None) => self.update_imu_raw(gyro, accel, seconds),
                (None, _) => self.update_gyro_raw(gyro, seconds),
            };
        };
        if dt.is_zero() || !is_finite_vector(gyro) {
            return self.quaternion;
        }
        let fallback = integrate_gyro(self.quaternion, gyro, seconds);
        if !is_finite_orientation(fallback) || !prefilter.integrate_gyro_frame(gyro, dt, seconds) {
            return self.quaternion;
        }
        let accel = accel.and_then(|accel| prefilter.filter(accel, self.params.tau_accelerometer));
        let candidate = match (accel, mag.and_then(try_normalize_finite)) {
            (Some(accel), Some(mag)) => self.correct_marg(accel, mag, seconds, fallback),
            (Some(accel), None) => self.correct_imu(accel, seconds, fallback),
            (None, _) => {
                self.quaternion = fallback;
                fallback
            }
        };
        if !is_finite_orientation(candidate) {
            self.quaternion = fallback;
        }
        self.quaternion
    }
}

impl Ahrs for Madgwick {
    fn set_orientation(&mut self, quat: UnitQuaternion<f32>) {
        self.quaternion = quat;
        self.accel_prefilter = AccelPrefilter::new(self.params.tau_accelerometer);
    }

    fn orientation(&self) -> UnitQuaternion<f32> {
        self.quaternion
    }

    fn update(
        &mut self,
        gyroscope: Vector3<f32>,
        accelerometer: Vector3<f32>,
        magnetometer: Vector3<f32>,
    ) -> UnitQuaternion<f32> {
        if self.accel_prefilter.is_none() {
            return self.update_marg_raw(
                gyroscope,
                accelerometer,
                magnetometer,
                self.sample_period_secs,
            );
        }
        self.update_filtered(
            self.sample_period,
            self.sample_period_secs,
            gyroscope,
            Some(accelerometer),
            Some(magnetometer),
        )
    }

    fn update_imu(
        &mut self,
        gyroscope: Vector3<f32>,
        accelerometer: Vector3<f32>,
    ) -> UnitQuaternion<f32> {
        if self.accel_prefilter.is_none() {
            return self.update_imu_raw(gyroscope, accelerometer, self.sample_period_secs);
        }
        self.update_filtered(
            self.sample_period,
            self.sample_period_secs,
            gyroscope,
            Some(accelerometer),
            None,
        )
    }

    fn update_gyro(&mut self, gyroscope: Vector3<f32>) -> UnitQuaternion<f32> {
        if self.accel_prefilter.is_none() {
            return self.update_gyro_raw(gyroscope, self.sample_period_secs);
        }
        self.update_filtered(
            self.sample_period,
            self.sample_period_secs,
            gyroscope,
            None,
            None,
        )
    }
}

impl AhrsWithDt for Madgwick {
    fn update_with_dt(
        &mut self,
        dt: Duration,
        gyroscope: Vector3<f32>,
        accelerometer: Vector3<f32>,
        magnetometer: Vector3<f32>,
    ) -> UnitQuaternion<f32> {
        let seconds = dt.as_secs_f32();
        if self.accel_prefilter.is_none() {
            return self.update_marg_raw(gyroscope, accelerometer, magnetometer, seconds);
        }
        self.update_filtered(
            dt,
            seconds,
            gyroscope,
            Some(accelerometer),
            Some(magnetometer),
        )
    }

    fn update_imu_with_dt(
        &mut self,
        dt: Duration,
        gyroscope: Vector3<f32>,
        accelerometer: Vector3<f32>,
    ) -> UnitQuaternion<f32> {
        let seconds = dt.as_secs_f32();
        if self.accel_prefilter.is_none() {
            return self.update_imu_raw(gyroscope, accelerometer, seconds);
        }
        self.update_filtered(dt, seconds, gyroscope, Some(accelerometer), None)
    }

    fn update_gyro_with_dt(
        &mut self,
        dt: Duration,
        gyroscope: Vector3<f32>,
    ) -> UnitQuaternion<f32> {
        let seconds = dt.as_secs_f32();
        if self.accel_prefilter.is_none() {
            return self.update_gyro_raw(gyroscope, seconds);
        }
        self.update_filtered(dt, seconds, gyroscope, None, None)
    }
}

// Tests live in `tests/ahrs_test.rs` to share coverage across algorithms.

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;

    #[test]
    fn test_finite_gyro_with_overflowing_norm_preserves_all_state() {
        let dt = Duration::from_millis(5);
        let mut filter = Madgwick::new(
            dt,
            MadgwickParams {
                tau_accelerometer: Duration::from_secs(2),
                ..Default::default()
            },
        );
        filter.update_imu(Vector3::new(0.1, 0.2, 0.3), Vector3::z());
        let orientation = filter.orientation();
        let history = std::format!("{:?}", filter.accel_prefilter);
        let gyro = Vector3::repeat(1e25);
        assert!((gyro * dt.as_secs_f32()).iter().all(|v| v.is_finite()));
        assert_eq!(filter.update(gyro, Vector3::x(), Vector3::z()), orientation);
        assert_eq!(std::format!("{:?}", filter.accel_prefilter), history);
    }

    #[test]
    fn test_feedback_overflow_reuses_valid_prediction() {
        let dt = Duration::from_millis(5);
        let mut filter = Madgwick::new(
            dt,
            MadgwickParams {
                beta: f32::MAX,
                tau_accelerometer: Duration::from_secs(2),
            },
        );
        let gyro = Vector3::new(0.1, -0.2, 0.3);
        let expected = integrate_gyro(filter.orientation(), gyro, dt.as_secs_f32());
        assert_eq!(filter.update(gyro, Vector3::x(), Vector3::z()), expected);
    }
}
