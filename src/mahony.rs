use core::time::Duration;

use crate::accel_prefilter::AccelPrefilter;
use crate::accel_prefilter::is_finite_orientation;
use crate::accel_prefilter::is_finite_vector;
use crate::accel_prefilter::try_normalize_finite;
use crate::gyro_integration::can_integrate_gyro;
use crate::gyro_integration::integrate_gyro;
use crate::gyro_integration::integrate_gyro_cold;
use crate::traits::Ahrs;
use crate::traits::AhrsWithDt;

use nalgebra::Quaternion;
use nalgebra::UnitQuaternion;
use nalgebra::Vector2;
use nalgebra::Vector3;

/// Tuning parameters for the [`Mahony`] filter.
#[derive(Debug, Copy, Clone, PartialEq)]
pub struct MahonyParams {
    /// Proportional gain for orientation error correction.
    pub kp: f32,
    /// Integral gain for gyroscope bias estimation.
    pub ki: f32,
    /// Acceleration low-pass time constant in a gyro-stabilized frame.
    /// Zero (the default) disables preprocessing and retains original feedback.
    /// Based on Laidig and Seel, VQF (2023): <https://arxiv.org/abs/2203.17024>.
    pub tau_accelerometer: Duration,
}

impl Default for MahonyParams {
    fn default() -> Self {
        Self {
            kp: 0.74,
            ki: 0.0012,
            tau_accelerometer: Duration::ZERO,
        }
    }
}

/// Mahony nonlinear complementary filter for orientation estimation.
///
/// Integrates the feedback-corrected angular velocity using a quaternion
/// exponential, with angular velocity held constant during each sample interval.
#[derive(Debug)]
pub struct Mahony {
    sample_period: Duration,
    sample_period_secs: f32,
    accel_prefilter: Option<AccelPrefilter>,
    params: MahonyParams,
    /// Estimated gyroscope bias in radians per second.
    pub bias: Vector3<f32>,
    quaternion: UnitQuaternion<f32>,
}

impl Default for Mahony {
    fn default() -> Mahony {
        Mahony::new(
            Duration::from_secs_f32(1.0 / 256.0),
            MahonyParams::default(),
        )
    }
}

impl Mahony {
    /// Creates a filter with identity orientation.
    ///
    /// `sample_period` controls gyroscope integration step size.
    #[must_use]
    pub fn new(sample_period: Duration, params: MahonyParams) -> Self {
        let orientation = UnitQuaternion::from_euler_angles(0.0, 0.0, 0.0);
        Mahony::new_with_orientation(sample_period, params, orientation)
    }

    /// Creates a filter with a custom initial orientation.
    #[must_use]
    pub fn new_with_orientation(
        sample_period: Duration,
        params: MahonyParams,
        orientation: UnitQuaternion<f32>,
    ) -> Self {
        Mahony {
            sample_period,
            sample_period_secs: sample_period.as_secs_f32(),
            accel_prefilter: AccelPrefilter::new(params.tau_accelerometer),
            params,
            bias: Vector3::new(0.0, 0.0, 0.0),
            quaternion: orientation,
        }
    }

    /// Returns the current tuning parameters.
    #[must_use]
    pub fn params(&self) -> MahonyParams {
        self.params
    }

    /// Replaces the tuning parameters; they apply from the next update.
    /// Changing tau clears acceleration history, preserving attitude and the
    /// independent frame when both old and new tau are positive. Gain-only
    /// changes preserve history. Zero tau drops the preprocessing state.
    ///
    /// The estimated gyroscope [`bias`](Self::bias) is kept.
    pub fn set_params(&mut self, params: MahonyParams) {
        if params.tau_accelerometer != self.params.tau_accelerometer {
            self.accel_prefilter =
                AccelPrefilter::reconfigure(self.accel_prefilter.take(), params.tau_accelerometer);
        }
        self.params = params;
    }

    #[inline]
    fn update_gyro_raw(&mut self, gyroscope: Vector3<f32>, dt: f32) -> UnitQuaternion<f32> {
        let q = integrate_gyro(self.quaternion, gyroscope, dt);
        self.quaternion = q;
        q
    }

    #[cold]
    #[inline(never)]
    fn update_gyro_cold(&mut self, gyroscope: Vector3<f32>, dt: f32) -> UnitQuaternion<f32> {
        let q = integrate_gyro_cold(self.quaternion, gyroscope, dt);
        self.quaternion = q;
        q
    }

    fn update_imu_raw(
        &mut self,
        gyroscope: Vector3<f32>,
        accelerometer: Vector3<f32>,
        dt: f32,
    ) -> UnitQuaternion<f32> {
        let q = self.quaternion.as_ref();

        let Some(accel) = accelerometer.try_normalize(f32::EPSILON) else {
            return self.update_gyro_cold(gyroscope, dt);
        };
        let v = Vector3::new(
            2.0 * (q.coords.x * q.coords.z - q.coords.w * q.coords.y),
            2.0 * (q.coords.w * q.coords.x + q.coords.y * q.coords.z),
            q.coords.w * q.coords.w - q.coords.x * q.coords.x - q.coords.y * q.coords.y
                + q.coords.z * q.coords.z,
        );

        let e = accel.cross(&v);
        let b_dot = -self.params.ki * e;
        self.bias += b_dot * dt;
        let corrected = gyroscope + e * self.params.kp - self.bias;
        self.update_gyro_raw(corrected, dt)
    }

    fn update_marg_raw(
        &mut self,
        gyroscope: Vector3<f32>,
        accelerometer: Vector3<f32>,
        magnetometer: Vector3<f32>,
        dt: f32,
    ) -> UnitQuaternion<f32> {
        let Some(accel) = accelerometer.try_normalize(f32::EPSILON) else {
            return self.update_gyro_cold(gyroscope, dt);
        };

        let Some(mag) = magnetometer.try_normalize(f32::EPSILON) else {
            return self.update_imu_raw(gyroscope, accelerometer, dt);
        };

        let q = self.quaternion.as_ref();
        let h = q * (Quaternion::from_parts(0.0, mag) * q.conjugate());
        let b = Quaternion::new(
            0.0,
            Vector2::new(h.coords.x, h.coords.y).norm(),
            0.0,
            h.coords.z,
        );

        let two = 2.0;
        let v = Vector3::new(
            two * (q.coords.x * q.coords.z - q.coords.w * q.coords.y),
            two * (q.coords.w * q.coords.x + q.coords.y * q.coords.z),
            q.coords.w * q.coords.w - q.coords.x * q.coords.x - q.coords.y * q.coords.y
                + q.coords.z * q.coords.z,
        );

        let w = Vector3::new(
            2.0 * b.coords.x * (0.5 - q.coords.y * q.coords.y - q.coords.z * q.coords.z)
                + 2.0 * b.coords.z * (q.coords.x * q.coords.z - q.coords.w * q.coords.y),
            2.0 * b.coords.x * (q.coords.x * q.coords.y - q.coords.w * q.coords.z)
                + 2.0 * b.coords.z * (q.coords.w * q.coords.x + q.coords.y * q.coords.z),
            2.0 * b.coords.x * (q.coords.w * q.coords.y + q.coords.x * q.coords.z)
                + 2.0 * b.coords.z * (0.5 - q.coords.x * q.coords.x - q.coords.y * q.coords.y),
        );

        let e: Vector3<f32> = accel.cross(&v) + mag.cross(&w);
        let b_dot = -self.params.ki * e;
        self.bias += b_dot * dt;

        let corrected = gyroscope + e * self.params.kp - self.bias;
        self.update_gyro_raw(corrected, dt)
    }

    fn update_raw(
        &mut self,
        gyro: Vector3<f32>,
        accel: Option<Vector3<f32>>,
        mag: Option<Vector3<f32>>,
        seconds: f32,
    ) -> UnitQuaternion<f32> {
        match (accel, mag) {
            (Some(accel), Some(mag)) => self.update_marg_raw(gyro, accel, mag, seconds),
            (Some(accel), None) => self.update_imu_raw(gyro, accel, seconds),
            (None, _) => self.update_gyro_raw(gyro, seconds),
        }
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
            return self.update_raw(gyro, accel, mag, seconds);
        };
        let previous_orientation = self.quaternion;
        let previous_bias = self.bias;

        // Validate the raw rotation before changing prefilter state, even if bias
        // cancellation would make the prefilter's rotation finite.
        if dt.is_zero() || !can_integrate_gyro(gyro, seconds) || !is_finite_vector(previous_bias) {
            return previous_orientation;
        }
        // Unchecked UnitQuaternions can still be normalizable; reject before
        // advancing the prefilter if gyro prediction cannot recover a unit quaternion.
        if !is_finite_orientation(previous_orientation)
            && !is_finite_orientation(integrate_gyro_cold(previous_orientation, gyro, seconds))
        {
            return previous_orientation;
        }
        if !prefilter.integrate_gyro_frame(gyro - previous_bias, dt, seconds) {
            return previous_orientation;
        }

        let accel = accel.and_then(|accel| prefilter.filter(accel, self.params.tau_accelerometer));
        let candidate = self.update_raw(gyro, accel, mag.and_then(try_normalize_finite), seconds);
        if !is_finite_orientation(candidate) || !is_finite_vector(self.bias) {
            self.quaternion = integrate_gyro_cold(previous_orientation, gyro, seconds);
            self.bias = previous_bias;
        }
        self.quaternion
    }
}

impl Ahrs for Mahony {
    fn orientation(&self) -> UnitQuaternion<f32> {
        self.quaternion
    }

    fn set_orientation(&mut self, quat: UnitQuaternion<f32>) {
        self.bias = Vector3::new(0.0, 0.0, 0.0);
        self.quaternion = quat;
        self.accel_prefilter = AccelPrefilter::new(self.params.tau_accelerometer);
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
}

impl AhrsWithDt for Mahony {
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

// Shared algorithm tests live in `tests/ahrs_test.rs`; unit tests below cover internal state.

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn filtered_feedback_overflow_falls_back_and_restores_bias() {
        let dt = Duration::from_millis(5);
        let mut filter = Mahony::new(
            dt,
            MahonyParams {
                kp: f32::MAX,
                tau_accelerometer: Duration::from_secs(1),
                ..Default::default()
            },
        );
        let bias = Vector3::new(0.01, 0.02, -0.03);
        filter.bias = bias;
        let gyro = Vector3::new(0.1, -0.2, 0.3);
        let expected = integrate_gyro(filter.orientation(), gyro, dt.as_secs_f32());

        assert_eq!(filter.update_imu(gyro, Vector3::x()), expected);
        assert_eq!(filter.bias, bias);
    }

    #[test]
    fn filtered_raw_rotation_overflow_is_rejected_before_bias_cancellation() {
        let dt = Duration::from_millis(5);
        let params = MahonyParams {
            tau_accelerometer: Duration::from_secs(1),
            ..Default::default()
        };
        let mut filter = Mahony::new(dt, params);
        let mut control = Mahony::new(dt, params);
        let gyro = Vector3::repeat(1e25);
        filter.bias = gyro;
        assert_eq!(filter.update_imu(gyro, Vector3::x()), control.orientation());
        assert_eq!(filter.bias, gyro);

        filter.bias = Vector3::zeros();
        assert_eq!(
            filter.update_imu(Vector3::zeros(), Vector3::y()),
            control.update_imu(Vector3::zeros(), Vector3::y())
        );
    }
}
