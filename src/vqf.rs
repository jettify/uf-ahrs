use crate::gyro_integration::sincosf_fast;
use crate::traits::Ahrs;
use core::time::Duration;
use libm::powf;
use libm::sqrtf;

use nalgebra::Matrix3;
use nalgebra::Quaternion;
use nalgebra::SVector;
use nalgebra::SimdPartialOrd;
use nalgebra::UnitQuaternion;
use nalgebra::Vector2;
use nalgebra::Vector3;

use crate::mean_init_lfp::MeanInitializedLowPassFilter;
use crate::mean_init_lfp::second_order_butterworth;

const BIAS_SCALE: f32 = 100.0;

/// Mutable runtime state of the [`Vqf`] filter.
#[derive(Debug, Clone, PartialEq)]
pub struct VqfState {
    /// Gyroscope-integrated orientation component.
    pub gyroscope: UnitQuaternion<f32>,
    /// Accelerometer inclination correction component.
    pub accelerometer: UnitQuaternion<f32>,
    /// Heading correction angle (radians).
    pub delta: f32,
    rest: Option<Duration>,
    /// Whether the current magnetic field is considered disturbed.
    pub is_magnetometer_disturbed: bool,
    /// Bootstrap gain for initial heading convergence.
    pub magnetometer_k_init: f32,
    /// Last heading disagreement angle between magnetic north estimate and state (radians).
    pub last_magnetometer_disagreement_angle: f32,
    /// Last applied heading correction angular rate (radians/second).
    pub last_magnetometer_correction_angular_rate: f32,
    /// Low-pass filter for earth-frame acceleration.
    pub accelerometer_low_pass: MeanInitializedLowPassFilter<3, 1>,
    /// Low-pass filter used by gyroscope rest detection.
    pub rest_gyro_low_pass: MeanInitializedLowPassFilter<3, 1>,
    /// Low-pass filter used by accelerometer rest detection.
    pub rest_accel_low_pass: MeanInitializedLowPassFilter<3, 1>,
    /// Low-pass filter for rotation matrix terms used in bias estimation.
    pub motion_bias_estimate_rotation_low_pass: MeanInitializedLowPassFilter<3, 3>,
    /// Low-pass filter for motion-based bias estimate observations.
    pub motion_bias_estimate_low_pass: MeanInitializedLowPassFilter<2, 1>,
    /// Low-pass filter for magnetic norm and dip estimate.
    pub magnetometer_norm_dip_low_pass: MeanInitializedLowPassFilter<2, 1>,
    /// Estimated gyroscope bias (radians/second).
    pub bias: SVector<f32, 3>,
    /// Bias covariance matrix for the Kalman-style estimator.
    pub bias_p: Matrix3<f32>,
    /// Learned magnetic field norm reference.
    pub magnetometer_reference_norm: f32,
    /// Learned magnetic dip reference (radians).
    pub magnetometer_reference_dip: f32,
    /// Continuous time where magnetic measurements were considered undisturbed.
    pub magnetometer_undisturbed_duration: Duration,
    /// Time spent in magnetometer rejection mode.
    pub magnetometer_rejection_duration: Duration,
    /// Candidate magnetic field norm for reference replacement.
    pub magnetometer_candidate_norm: f32,
    /// Candidate magnetic dip (radians) for reference replacement.
    pub magnetometer_candidate_dip: f32,
    /// Accumulated time for the current magnetometer candidate.
    pub magnetometer_candidate_duration: Duration,
}

impl VqfState {
    /// Creates the initial runtime state for the provided parameters and sampling rates.
    #[must_use]
    pub fn new(
        coefficients: &VqfCoefficients,
        params: &VqfParams,
        gyro_rate: Duration,
        accel_rate: Duration,
        mag_rate: Duration,
    ) -> Self {
        Self {
            gyroscope: UnitQuaternion::identity(),
            accelerometer: UnitQuaternion::identity(),
            delta: 0.0,
            rest: None,
            is_magnetometer_disturbed: true,
            magnetometer_k_init: 1.0,
            last_magnetometer_disagreement_angle: 0.0,
            last_magnetometer_correction_angular_rate: 0.0,
            accelerometer_low_pass: MeanInitializedLowPassFilter::with_coeffs(
                params.tau_accelerometer,
                accel_rate,
                coefficients.accel_b,
                coefficients.accel_a,
            ),
            rest_gyro_low_pass: MeanInitializedLowPassFilter::with_coeffs(
                params.rest_filter_tau,
                gyro_rate,
                coefficients.rest_gyro_b,
                coefficients.rest_gyro_a,
            ),
            rest_accel_low_pass: MeanInitializedLowPassFilter::with_coeffs(
                params.rest_filter_tau,
                accel_rate,
                coefficients.rest_accel_b,
                coefficients.rest_accel_a,
            ),
            motion_bias_estimate_rotation_low_pass: MeanInitializedLowPassFilter::with_coeffs(
                params.tau_accelerometer,
                accel_rate,
                coefficients.accel_b,
                coefficients.accel_a,
            ),
            motion_bias_estimate_low_pass: MeanInitializedLowPassFilter::with_coeffs(
                params.tau_accelerometer,
                accel_rate,
                coefficients.accel_b,
                coefficients.accel_a,
            ),
            magnetometer_norm_dip_low_pass: MeanInitializedLowPassFilter::with_coeffs(
                params.magnetometer_current_tau,
                mag_rate,
                coefficients.magnetometer_norm_dip_b,
                coefficients.magnetometer_norm_dip_a,
            ),
            bias: Vector3::zeros(),
            bias_p: coefficients.bias.p0 * Matrix3::identity(),
            magnetometer_reference_norm: 0.0,
            magnetometer_reference_dip: 0.0,
            magnetometer_undisturbed_duration: Duration::ZERO,
            magnetometer_rejection_duration: params.magnetometer_max_rejection_time,
            magnetometer_candidate_norm: -1.0,
            magnetometer_candidate_dip: 0.0,
            magnetometer_candidate_duration: Duration::ZERO,
        }
    }
}

/// Configuration parameters for [`Vqf`].
#[derive(Debug, Clone, PartialEq)]
pub struct VqfParams {
    /// Time constant for accelerometer inclination correction low-pass filtering.
    pub tau_accelerometer: Duration,
    /// Time constant for heading correction from magnetometer.
    pub tau_magnetometer: Duration,
    /// Enables disturbance-aware magnetometer update logic.
    pub do_magnetometer_update: bool,
    /// Enables motion-based gyroscope bias estimation.
    pub do_bias_estimation: bool,
    /// Enables rest-phase gyroscope bias estimation.
    pub do_rest_bias_estimation: bool,
    /// Initial standard deviation of bias estimate (degrees/second).
    pub bias_sigma_initial: f32,
    /// Time scale controlling bias covariance growth.
    pub bias_forgetting_time: Duration,
    /// Absolute clip for bias and innovation values (degrees/second).
    pub bias_clip: f32,
    /// Bias measurement standard deviation during motion (degrees/second).
    pub bias_sigma_motion: f32,
    /// Additional forgetting factor for vertical bias term.
    pub bias_vertical_forgetting_factor: f32,
    /// Bias measurement standard deviation during rest (degrees/second).
    pub bias_sigma_rest: f32,
    /// Minimum continuous rest duration before rest bias updates are trusted.
    pub rest_min_duration: Duration,
    /// Time constant for rest detection low-pass filters.
    pub rest_filter_tau: Duration,
    /// Rest detection threshold for gyroscope deviation.
    pub rest_threshold_gyro: f32,
    /// Rest detection threshold for accelerometer deviation.
    pub rest_threshold_accel: f32,
    /// Time constant for current magnetic norm/dip filtering.
    pub magnetometer_current_tau: Duration,
    /// Time constant for magnetic reference adaptation.
    pub magnetometer_reference_tau: Duration,
    /// Relative norm deviation threshold for magnetometer disturbance checks.
    pub magnetometer_norm_threshold: f32,
    /// Dip deviation threshold for magnetometer disturbance checks (degrees).
    pub magnetometer_dip_threshold: f32,
    /// Required candidate duration before replacing reference during disturbances.
    pub magnetometer_new_time: Duration,
    /// Candidate duration required for the very first reference.
    pub magnetometer_new_first_time: Duration,
    /// Minimum angular rate to accumulate candidate duration (degrees/second).
    pub magnetometer_new_min_gyro: f32,
    /// Minimum stable undisturbed time before reference adaptation starts.
    pub magnetometer_min_undisturbed_time: Duration,
    /// Maximum full magnetometer rejection duration.
    pub magnetometer_max_rejection_time: Duration,
    /// Reduction factor used when leaving rejection mode.
    pub magnetometer_rejection_factor: f32,
}

impl Default for VqfParams {
    fn default() -> Self {
        Self {
            tau_accelerometer: Duration::from_secs_f32(3.0),
            tau_magnetometer: Duration::from_secs_f32(9.0),
            do_magnetometer_update: true,
            do_bias_estimation: true,
            do_rest_bias_estimation: true,
            bias_sigma_initial: 0.5,
            bias_forgetting_time: Duration::from_secs(100),
            bias_clip: 2.0,
            bias_sigma_motion: 0.1,
            bias_vertical_forgetting_factor: 0.0001,
            bias_sigma_rest: 0.03,
            rest_min_duration: Duration::from_secs_f32(1.5),
            rest_filter_tau: Duration::from_secs_f32(0.5),
            rest_threshold_gyro: 2.0,
            rest_threshold_accel: 0.5,
            magnetometer_current_tau: Duration::from_secs_f32(0.05),
            magnetometer_reference_tau: Duration::from_secs_f32(20.0),
            magnetometer_norm_threshold: 0.1,
            magnetometer_dip_threshold: 10.0,
            magnetometer_new_time: Duration::from_secs(20),
            magnetometer_new_first_time: Duration::from_secs(5),
            magnetometer_new_min_gyro: 20.0,
            magnetometer_min_undisturbed_time: Duration::from_secs_f32(0.5),
            magnetometer_max_rejection_time: Duration::from_mins(1),
            magnetometer_rejection_factor: 2.0,
        }
    }
}

/// Coefficients for gyroscope bias estimation.
#[derive(Debug, Clone, PartialEq)]
pub struct VqfBiasCoefficients {
    p0: f32,
    v: f32,
    motion_w: f32,
    vertical_w: f32,
    rest_w: f32,
}

impl VqfBiasCoefficients {
    #[must_use]
    fn new(accelerometer_rate: Duration, params: &VqfParams) -> Self {
        // line 17 of Algorithm 2, the initial variance of the bias
        let p0 = powf(params.bias_sigma_initial * BIAS_SCALE, 2.0);

        // line 18 of Algorithm 2
        // System noise increases the variance from 0 to (0.1 °/s)^2 in
        // `bias_forgetting_time` duration
        let v = powf(0.1 * 100_f32, 2.0) * accelerometer_rate.as_secs_f32()
            / params.bias_forgetting_time.as_secs_f32();

        // line 19 of Algorithm 2
        let p_motion = powf(params.bias_sigma_motion * BIAS_SCALE, 2.0);
        let motion_w = p_motion * p_motion / v + p_motion;
        let vertical_w = motion_w / params.bias_vertical_forgetting_factor.max(1e-10);

        // line 20 of Algorithm 2
        let p_rest = powf(params.bias_sigma_rest * BIAS_SCALE, 2.0);
        let rest_w = p_rest * p_rest / v + p_rest;

        Self {
            p0,
            v,
            motion_w,
            vertical_w,
            rest_w,
        }
    }
}

/// Precomputed filter coefficients used by [`Vqf`].
#[derive(Debug, Clone, PartialEq)]
pub struct VqfCoefficients {
    accel_b: [f32; 3],
    accel_a: [f32; 2],
    rest_gyro_b: [f32; 3],
    rest_gyro_a: [f32; 2],
    rest_accel_b: [f32; 3],
    rest_accel_a: [f32; 2],
    magnetometer_norm_dip_b: [f32; 3],
    magnetometer_norm_dip_a: [f32; 2],
    magnetometer_k: f32,
    magnetometer_reference_k: f32,
    bias: VqfBiasCoefficients,
}

/// VQF orientation filter with optional bias estimation and magnetometer rejection.
pub struct Vqf {
    /// Precomputed coefficients derived from [`VqfParams`] and sample rates.
    pub coefficients: VqfCoefficients,
    parameters: VqfParams,
    /// Current internal filter state.
    pub state: VqfState,
    gyro_rate: Duration,
    accel_rate: Duration,
    mag_rate: Duration,
    gyro_rate_secs: f32,
    accel_rate_secs: f32,
    mag_rate_secs: f32,
    tau_magnetometer_secs: f32,
}

fn gain_from_tau(tau: Duration, t_s: Duration) -> f32 {
    if tau.is_zero() {
        1.0
    } else if tau.as_secs_f32() < 0.0 {
        0.0
    } else {
        1.0 - libm::expf(-t_s.as_secs_f32() / tau.as_secs_f32())
    }
}

impl Vqf {
    /// Creates a filter with potentially different sample periods for gyro/accel/mag streams.
    #[must_use]
    pub fn new_with_sensor_rates(
        gyro_sampling_rate: Duration,
        accel_sampling_rate: Duration,
        mag_sampling_rate: Duration,
        params: VqfParams,
    ) -> Self {
        let (accel_coefficients_b, accel_coefficients_a) =
            second_order_butterworth(params.tau_accelerometer, accel_sampling_rate);

        let (rest_gyro_coefficients_b, rest_gyro_coefficients_a) =
            second_order_butterworth(params.rest_filter_tau, gyro_sampling_rate);

        let (rest_accel_coefficients_b, rest_accel_coefficients_a) =
            second_order_butterworth(params.rest_filter_tau, accel_sampling_rate);

        let (mag_norm_dip_b, mag_norm_dip_a) =
            second_order_butterworth(params.magnetometer_current_tau, mag_sampling_rate);

        let magnetometer_k = gain_from_tau(params.tau_magnetometer, mag_sampling_rate);
        let magnetometer_reference_k =
            gain_from_tau(params.magnetometer_reference_tau, mag_sampling_rate);

        let bias = VqfBiasCoefficients::new(accel_sampling_rate, &params);

        let coefficients = VqfCoefficients {
            accel_b: accel_coefficients_b,
            accel_a: accel_coefficients_a,
            rest_gyro_b: rest_gyro_coefficients_b,
            rest_gyro_a: rest_gyro_coefficients_a,
            rest_accel_b: rest_accel_coefficients_b,
            rest_accel_a: rest_accel_coefficients_a,
            magnetometer_norm_dip_b: mag_norm_dip_b,
            magnetometer_norm_dip_a: mag_norm_dip_a,
            magnetometer_k,
            magnetometer_reference_k,
            bias,
        };

        let tau_magnetometer_secs = params.tau_magnetometer.as_secs_f32();
        Self {
            state: VqfState::new(
                &coefficients,
                &params,
                gyro_sampling_rate,
                accel_sampling_rate,
                mag_sampling_rate,
            ),
            coefficients,
            parameters: params,
            gyro_rate: gyro_sampling_rate,
            accel_rate: accel_sampling_rate,
            mag_rate: mag_sampling_rate,
            gyro_rate_secs: gyro_sampling_rate.as_secs_f32(),
            accel_rate_secs: accel_sampling_rate.as_secs_f32(),
            mag_rate_secs: mag_sampling_rate.as_secs_f32(),
            tau_magnetometer_secs,
        }
    }

    /// Creates a filter with a shared sampling period for all sensor streams.
    #[must_use]
    pub fn new(sample_period: Duration, params: VqfParams) -> Self {
        Vqf::new_with_sensor_rates(sample_period, sample_period, sample_period, params)
    }

    /// Creates a filter with custom initial orientation and shared sensor sampling period.
    #[must_use]
    pub fn new_with_orientation(
        sample_period: Duration,
        params: VqfParams,
        orientation: UnitQuaternion<f32>,
    ) -> Self {
        Vqf::new_with_sensor_rates_and_orientation(
            sample_period,
            sample_period,
            sample_period,
            params,
            orientation,
        )
    }

    /// Creates a filter with custom initial orientation and individual sensor sample periods.
    #[must_use]
    pub fn new_with_sensor_rates_and_orientation(
        gyro_sampling_rate: Duration,
        accel_sampling_rate: Duration,
        mag_sampling_rate: Duration,
        params: VqfParams,
        orientation: UnitQuaternion<f32>,
    ) -> Self {
        let mut vqf = Vqf::new_with_sensor_rates(
            gyro_sampling_rate,
            accel_sampling_rate,
            mag_sampling_rate,
            params,
        );
        vqf.state.gyroscope = orientation;
        vqf
    }

    #[inline]
    #[must_use]
    /// Returns `true` when rest has been detected for at least `rest_min_duration`.
    pub fn is_rest_phase(&self) -> bool {
        self.state
            .rest
            .is_some_and(|rest_duration| rest_duration >= self.parameters.rest_min_duration)
    }

    /// Returns roll/pitch orientation estimate without heading correction.
    #[must_use]
    pub fn orientation(&self) -> UnitQuaternion<f32> {
        self.state.accelerometer * self.state.gyroscope
    }

    #[inline]
    fn apply_heading(&self, orientation: UnitQuaternion<f32>) -> UnitQuaternion<f32> {
        if self.state.delta == 0.0 {
            return orientation;
        }
        let (sin_half, cos_half) = libm::sincosf(self.state.delta * 0.5);
        let q = orientation.as_ref();
        UnitQuaternion::new_unchecked(Quaternion::new(
            cos_half * q.coords.w - sin_half * q.coords.z,
            cos_half * q.coords.x - sin_half * q.coords.y,
            cos_half * q.coords.y + sin_half * q.coords.x,
            cos_half * q.coords.z + sin_half * q.coords.w,
        ))
    }

    /// Returns full orientation estimate including heading correction.
    #[must_use]
    pub fn heading_orientation(&self) -> UnitQuaternion<f32> {
        self.apply_heading(self.orientation())
    }

    /// Runs one gyroscope + accelerometer update step.
    ///
    /// `gyro` must be in radians per second.
    pub fn update2(&mut self, gyro: Vector3<f32>, accel: Vector3<f32>) {
        self.gyroscope_update(gyro);
        self.accelerometer_update(accel);
    }

    fn do_magnetometer_update(&mut self, mag_earth: Vector3<f32>) {
        let mag_earth_norm = mag_earth.norm();
        let mut mag_norm_dip =
            Vector2::new(mag_earth_norm, -libm::asinf(mag_earth.z / mag_earth_norm));
        if self.parameters.magnetometer_current_tau > Duration::ZERO {
            mag_norm_dip = self
                .state
                .magnetometer_norm_dip_low_pass
                .filter(mag_norm_dip);
        }

        let mag_norm_th =
            self.parameters.magnetometer_norm_threshold * self.state.magnetometer_reference_norm;
        let mag_dip_th = self.parameters.magnetometer_dip_threshold.to_radians();

        if (mag_norm_dip.x - self.state.magnetometer_reference_norm).abs() < mag_norm_th
            && (mag_norm_dip.y - self.state.magnetometer_reference_dip).abs() < mag_dip_th
        {
            self.state.magnetometer_undisturbed_duration += self.mag_rate;
            if self.state.magnetometer_undisturbed_duration
                >= self.parameters.magnetometer_min_undisturbed_time
            {
                self.state.is_magnetometer_disturbed = false;
                self.state.magnetometer_reference_norm +=
                    self.coefficients.magnetometer_reference_k
                        * (mag_norm_dip.x - self.state.magnetometer_reference_norm);
                self.state.magnetometer_reference_dip += self.coefficients.magnetometer_reference_k
                    * (mag_norm_dip.y - self.state.magnetometer_reference_dip);
            }
        } else {
            self.state.magnetometer_undisturbed_duration = Duration::ZERO;
            self.state.is_magnetometer_disturbed = true;
        }

        let mag_candidate_norm_th =
            self.parameters.magnetometer_norm_threshold * self.state.magnetometer_candidate_norm;
        if (mag_norm_dip.x - self.state.magnetometer_candidate_norm).abs() < mag_candidate_norm_th
            && (mag_norm_dip.y - self.state.magnetometer_candidate_dip).abs() < mag_dip_th
        {
            if self.state.rest_gyro_low_pass.last_output.norm()
                >= self.parameters.magnetometer_new_min_gyro.to_radians()
            {
                self.state.magnetometer_candidate_duration += self.mag_rate;
            }
            self.state.magnetometer_candidate_norm += self.coefficients.magnetometer_reference_k
                * (mag_norm_dip.x - self.state.magnetometer_candidate_norm);
            self.state.magnetometer_candidate_dip += self.coefficients.magnetometer_reference_k
                * (mag_norm_dip.y - self.state.magnetometer_candidate_dip);

            if self.state.is_magnetometer_disturbed
                && (self.state.magnetometer_candidate_duration
                    >= self.parameters.magnetometer_new_time
                    || (self.state.magnetometer_reference_norm == 0.0
                        && self.state.magnetometer_candidate_duration
                            >= self.parameters.magnetometer_new_first_time))
            {
                self.state.magnetometer_reference_norm = self.state.magnetometer_candidate_norm;
                self.state.magnetometer_reference_dip = self.state.magnetometer_candidate_dip;
                self.state.is_magnetometer_disturbed = false;
                self.state.magnetometer_undisturbed_duration =
                    self.parameters.magnetometer_min_undisturbed_time;
            }
        } else {
            self.state.magnetometer_candidate_duration = Duration::ZERO;
            self.state.magnetometer_candidate_norm = mag_norm_dip.x;
            self.state.magnetometer_candidate_dip = mag_norm_dip.y;
        }
    }

    /// Performs heading correction and disturbance handling with magnetometer data.
    ///
    /// `mag` may be in arbitrary units; absolute scale is not important because
    /// it is normalized internally. Keep units consistent across samples.
    /// Zero vectors are ignored.
    pub fn magnetometer_update(&mut self, mag: Vector3<f32>) {
        self.magnetometer_update_with_orientation(mag, self.orientation());
    }

    fn magnetometer_update_with_orientation(
        &mut self,
        mag: Vector3<f32>,
        orientation: UnitQuaternion<f32>,
    ) {
        if mag.norm() <= f32::EPSILON {
            return;
        }

        let mag_earth = orientation * mag;

        if self.parameters.do_magnetometer_update {
            self.do_magnetometer_update(mag_earth);
        }
        self.state.last_magnetometer_disagreement_angle =
            libm::atan2f(-mag_earth.y, mag_earth.x) - self.state.delta;
        //libm::atan2f(mag_earth.x, mag_earth.y) - self.state.delta;
        if self.state.last_magnetometer_disagreement_angle > core::f32::consts::PI {
            self.state.last_magnetometer_disagreement_angle -= 2.0 * core::f32::consts::PI;
        } else if self.state.last_magnetometer_disagreement_angle < -core::f32::consts::PI {
            self.state.last_magnetometer_disagreement_angle += 2.0 * core::f32::consts::PI;
        }

        let mut k = self.coefficients.magnetometer_k;
        if self.parameters.do_magnetometer_update {
            if self.state.is_magnetometer_disturbed {
                if self.state.magnetometer_rejection_duration
                    <= self.parameters.magnetometer_max_rejection_time
                {
                    self.state.magnetometer_rejection_duration += self.mag_rate;
                    k = 0.0;
                } else {
                    k /= self.parameters.magnetometer_rejection_factor;
                }
            } else {
                let reduction = self.parameters.magnetometer_rejection_factor * self.mag_rate_secs;
                self.state.magnetometer_rejection_duration = Duration::from_secs_f32(
                    (self.state.magnetometer_rejection_duration.as_secs_f32() - reduction).max(0.0),
                );
            }
        }

        if self.state.magnetometer_k_init != 0.0 {
            if k < self.state.magnetometer_k_init {
                k = self.state.magnetometer_k_init;
            }
            self.state.magnetometer_k_init /= self.state.magnetometer_k_init + 1.0;
            if self.state.magnetometer_k_init * self.tau_magnetometer_secs < self.mag_rate_secs {
                self.state.magnetometer_k_init = 0.0;
            }
        }

        self.state.delta += k * self.state.last_magnetometer_disagreement_angle;
        self.state.last_magnetometer_correction_angular_rate =
            k * self.state.last_magnetometer_disagreement_angle / self.mag_rate_secs;

        if self.state.delta > core::f32::consts::PI {
            self.state.delta -= 2.0 * core::f32::consts::PI;
        } else if self.state.delta < -core::f32::consts::PI {
            self.state.delta += 2.0 * core::f32::consts::PI;
        }
    }

    /// Integrates gyroscope measurements and applies bias compensation.
    ///
    /// `gyro` must be in radians per second. Zero-norm vectors are ignored.
    pub fn gyroscope_update(&mut self, gyro: Vector3<f32>) {
        if self.parameters.do_rest_bias_estimation {
            self.gyro_rest_detection(gyro);
        }

        let unbiased_gyro = gyro - self.state.bias;
        let gyro_norm = unbiased_gyro.norm();

        // if the gyro norm is approaching zero, do not perform update
        if gyro_norm <= f32::EPSILON {
            return;
        }

        // predict the new orientation (eq. 3)
        let half_angle = (self.gyro_rate_secs * gyro_norm) / 2.;

        let (sin_half, cosine) = sincosf_fast(half_angle);
        let sine = sin_half / gyro_norm;
        let gyro_step = Quaternion::new(
            cosine,
            sine * unbiased_gyro.x,
            sine * unbiased_gyro.y,
            sine * unbiased_gyro.z,
        );

        self.state.gyroscope =
            UnitQuaternion::from_quaternion(self.state.gyroscope.quaternion() * gyro_step);
    }

    #[inline]
    fn gyro_rest_detection(&mut self, gyro: Vector3<f32>) {
        let gyro_lp = self.state.rest_gyro_low_pass.filter(gyro);
        let deviation = gyro - gyro_lp;
        let squared_deviation = deviation.dot(&deviation);

        let bias_clip = self.parameters.bias_clip.to_radians();
        if squared_deviation
            >= self.parameters.rest_threshold_gyro * self.parameters.rest_threshold_gyro
            || gyro_lp.abs().max() > bias_clip
        {
            self.state.rest = None;
        }
    }

    /// Updates inclination correction from accelerometer and advances bias estimation.
    ///
    /// `accel` may be in arbitrary units; absolute scale is not important because
    /// it is normalized internally. Keep units consistent across samples.
    /// Zero vectors are ignored.
    pub fn accelerometer_update(&mut self, accel: Vector3<f32>) {
        if accel.norm() <= f32::EPSILON {
            return;
        }

        if self.parameters.do_rest_bias_estimation {
            self.accel_rest_detection(accel);
        }

        let acc_earth = self.state.gyroscope * accel;
        let accel_low_pass = self.state.accelerometer_low_pass.filter(acc_earth);
        let acc_earth = (self.state.accelerometer * accel_low_pass).normalize();
        let q_w = sqrtf(f32::midpoint(acc_earth.z, 1.0)); // equation 4
        // equation 5
        let inclination_correction = if q_w > f32::EPSILON {
            let q_x = acc_earth.y / (2.0 * q_w);
            let q_y = -acc_earth.x / (2.0 * q_w);
            let q_z = 0.0;

            let inclination_correction = Quaternion::new(q_w, q_x, q_y, q_z);
            UnitQuaternion::from_quaternion(inclination_correction)
        } else {
            UnitQuaternion::from_quaternion(Quaternion::new(0., 1., 0., 0.))
        };

        self.state.accelerometer = inclination_correction * self.state.accelerometer;
        self.bias_estimation_step(acc_earth);
    }

    #[inline]
    fn accel_rest_detection(&mut self, acc: Vector3<f32>) {
        let accel_lp = self.state.rest_accel_low_pass.filter(acc);
        let deviation = acc - accel_lp;
        let squared_deviation = deviation.dot(&deviation);

        if squared_deviation
            >= self.parameters.rest_threshold_accel * self.parameters.rest_threshold_accel
        {
            self.state.rest = None;
        } else {
            self.state.rest = Some(self.state.rest.unwrap_or_default() + self.accel_rate);
        }
    }

    fn bias_estimation_step(&mut self, acc_earth: Vector3<f32>) {
        let bias_clip = self.parameters.bias_clip.to_radians();
        let mut bias = self.state.bias;

        let accel_gyro_quat = self.orientation();
        // R from line 23
        let r = accel_gyro_quat.to_rotation_matrix();

        // R b_hat from line 25, only x and y components are used
        // as the z component is the bias of the magnetometer
        let r_mat = r.matrix();
        let rb_hat = Vector2::new(
            r_mat.m11 * bias.x + r_mat.m12 * bias.y + r_mat.m13 * bias.z,
            r_mat.m21 * bias.x + r_mat.m22 * bias.y + r_mat.m23 * bias.z,
        );

        // line 24 from Algorithm 2
        let r = self
            .state
            .motion_bias_estimate_rotation_low_pass
            .filter(*r.matrix());

        // line 25 from Algorithm 2
        let bias_lp = self.state.motion_bias_estimate_low_pass.filter(rb_hat);

        // update the bias estimate for the respective Kalman filter
        let (e, r, w) = if self.is_rest_phase() && self.parameters.do_rest_bias_estimation {
            (
                self.state.rest_gyro_low_pass.last_output - bias,
                Matrix3::identity(),
                Some(Vector3::from_element(self.coefficients.bias.rest_w)),
            )
        } else if self.parameters.do_bias_estimation {
            let acc_rate = self.accel_rate_secs;
            (
                Vector3::new(
                    -acc_earth.y / acc_rate + bias_lp.x
                        - r.m11 * bias.x
                        - r.m12 * bias.y
                        - r.m13 * bias.z,
                    acc_earth.x / acc_rate + bias_lp.y
                        - r.m21 * bias.x
                        - r.m22 * bias.y
                        - r.m23 * bias.z,
                    0.0,
                ),
                r,
                Some(Vector3::new(
                    self.coefficients.bias.motion_w,
                    self.coefficients.bias.motion_w,
                    self.coefficients.bias.vertical_w,
                )),
            )
        } else {
            (Vector3::zeros(), r, None)
        };

        // Kalman filter update
        // step 1: P = P + V (also increase covariance if there is no measurement
        // update!)
        if self.state.bias_p.m11 < self.coefficients.bias.p0 {
            self.state.bias_p.m11 += self.coefficients.bias.v;
        }

        if self.state.bias_p.m22 < self.coefficients.bias.p0 {
            self.state.bias_p.m22 += self.coefficients.bias.v;
        }

        if self.state.bias_p.m33 < self.coefficients.bias.p0 {
            self.state.bias_p.m33 += self.coefficients.bias.v;
        }

        if let Some(w) = w {
            // clip disagreement to -2..2 degrees
            let bias_clip_vector = Vector3::repeat(bias_clip);
            let e = e.simd_clamp(-bias_clip_vector, bias_clip_vector);

            // step 2: K = P  R^T (W + R P R^T)^-1 (line 36)
            let r_transpose = r.transpose();
            let r_p = r * self.state.bias_p;

            let regularization = 1e-9;
            let mut w_r_p_r_t = r_p * r_transpose;
            w_r_p_r_t.m11 += w.x;
            w_r_p_r_t.m22 += w.y;
            w_r_p_r_t.m33 += w.z;

            let mut regularized = w_r_p_r_t;
            regularized.m11 += regularization;
            regularized.m22 += regularization;
            regularized.m33 += regularization;
            let w_r_p_r_t_inv = regularized.try_inverse().or_else(|| {
                let mut fallback = w_r_p_r_t;
                let reg = regularization * 100.0;
                fallback.m11 += reg;
                fallback.m22 += reg;
                fallback.m33 += reg;
                fallback.try_inverse()
            });
            let Some(w_r_p_r_t_inv) = w_r_p_r_t_inv else {
                return;
            };
            let k = self.state.bias_p * r_transpose * w_r_p_r_t_inv;

            // step 3: b = b + k e (line 37)
            bias += k * e;

            // step 4: Joseph form for numerical stability.
            let p = self.state.bias_p;
            let mut i_minus_kr = -(k * r);
            i_minus_kr.m11 += 1.0;
            i_minus_kr.m22 += 1.0;
            i_minus_kr.m33 += 1.0;
            let kw = Matrix3::new(
                k.m11 * w.x,
                k.m12 * w.y,
                k.m13 * w.z,
                k.m21 * w.x,
                k.m22 * w.y,
                k.m23 * w.z,
                k.m31 * w.x,
                k.m32 * w.y,
                k.m33 * w.z,
            );
            self.state.bias_p = i_minus_kr * p * i_minus_kr.transpose() + kw * k.transpose();

            // ensure that the new bias estimate is within the allowed range
            self.state.bias = bias.simd_clamp(-bias_clip_vector, bias_clip_vector);
        }
    }

    /// Resets the filter orientation to a specific quaternion.
    ///
    /// This will reset both the gyroscope and accelerometer quaternions,
    /// reinitialize the bias estimation, and reset all filter states.
    pub fn reset_orientation(&mut self, quat: UnitQuaternion<f32>) {
        // Reset quaternions
        self.state.gyroscope = quat;
        self.state.accelerometer = UnitQuaternion::identity();

        // Reset rest detection
        self.state.rest = None;

        // Reset all filter states
        self.state.accelerometer_low_pass = MeanInitializedLowPassFilter::with_coeffs(
            self.parameters.tau_accelerometer,
            self.accel_rate,
            self.coefficients.accel_b,
            self.coefficients.accel_a,
        );

        self.state.rest_gyro_low_pass = MeanInitializedLowPassFilter::with_coeffs(
            self.parameters.rest_filter_tau,
            self.gyro_rate,
            self.coefficients.rest_gyro_b,
            self.coefficients.rest_gyro_a,
        );

        self.state.rest_accel_low_pass = MeanInitializedLowPassFilter::with_coeffs(
            self.parameters.rest_filter_tau,
            self.accel_rate,
            self.coefficients.rest_accel_b,
            self.coefficients.rest_accel_a,
        );

        self.state.motion_bias_estimate_rotation_low_pass =
            MeanInitializedLowPassFilter::with_coeffs(
                self.parameters.tau_accelerometer,
                self.accel_rate,
                self.coefficients.accel_b,
                self.coefficients.accel_a,
            );

        self.state.motion_bias_estimate_low_pass = MeanInitializedLowPassFilter::with_coeffs(
            self.parameters.tau_accelerometer,
            self.accel_rate,
            self.coefficients.accel_b,
            self.coefficients.accel_a,
        );

        // Reset bias estimation
        self.state.bias = Vector3::zeros();
        self.state.bias_p = self.coefficients.bias.p0 * Matrix3::identity();
    }
}

impl Default for Vqf {
    fn default() -> Self {
        Vqf::new(Duration::from_millis(10), VqfParams::default())
    }
}

impl Ahrs for Vqf {
    fn orientation(&self) -> UnitQuaternion<f32> {
        self.heading_orientation()
    }
    fn set_orientation(&mut self, quat: UnitQuaternion<f32>) {
        self.reset_orientation(quat);
    }

    fn update_gyro(&mut self, gyroscope: Vector3<f32>) -> UnitQuaternion<f32> {
        self.gyroscope_update(gyroscope);
        self.orientation()
    }

    fn update_imu(
        &mut self,
        gyroscope: Vector3<f32>,
        accelerometer: Vector3<f32>,
    ) -> UnitQuaternion<f32> {
        self.gyroscope_update(gyroscope);
        self.accelerometer_update(accelerometer);
        self.heading_orientation()
    }
    fn update(
        &mut self,
        gyroscope: Vector3<f32>,
        accelerometer: Vector3<f32>,
        magnetometer: Vector3<f32>,
    ) -> UnitQuaternion<f32> {
        self.gyroscope_update(gyroscope);
        self.accelerometer_update(accelerometer);
        let orientation = self.orientation();
        self.magnetometer_update_with_orientation(magnetometer, orientation);
        self.apply_heading(orientation)
    }
}

#[cfg(test)]
mod tests {
    extern crate std;
    use super::*;
    use approx::assert_relative_eq;
    use core::time::Duration;
    use std::panic::AssertUnwindSafe;
    use std::panic::catch_unwind;

    #[test]
    fn test_gyro_update_applies_bias() {
        let params = VqfParams::default();
        let sample_period = Duration::from_millis(100);
        let mut ahrs =
            Vqf::new_with_sensor_rates(sample_period, sample_period, sample_period, params);

        ahrs.state.bias = Vector3::new(0.1, -0.2, 0.3);
        let gyro = Vector3::new(0.4, 0.5, -0.6);
        let unbiased = gyro - ahrs.state.bias;

        ahrs.gyroscope_update(gyro);

        let gyro_norm = unbiased.norm();
        let half_angle = (sample_period.as_secs_f32() * gyro_norm) / 2.0;
        let cosine = libm::cosf(half_angle);
        let sine = libm::sinf(half_angle) / gyro_norm;
        let expected = UnitQuaternion::from_quaternion(Quaternion::new(
            cosine,
            sine * unbiased.x,
            sine * unbiased.y,
            sine * unbiased.z,
        ));

        assert_relative_eq!(ahrs.state.gyroscope, expected, epsilon = 1e-6);
    }

    #[test]
    fn test_bias_estimation_singular_innovation_does_not_panic_and_bias_p_finite() {
        let mut params = VqfParams::default();
        params.do_bias_estimation = true;
        params.do_rest_bias_estimation = true;
        params.bias_sigma_initial = 0.0;
        params.bias_sigma_motion = 0.0;
        params.bias_sigma_rest = 0.0;
        params.bias_forgetting_time = Duration::from_secs(u64::MAX);

        let sample_period = Duration::from_millis(10);
        let mut ahrs = Vqf::new(sample_period, params);

        let gyro = Vector3::new(0.01, 0.02, -0.03);
        let accel = Vector3::new(0.0, 0.0, 9.81);

        let result = catch_unwind(AssertUnwindSafe(|| {
            for _ in 0..10 {
                ahrs.update_imu(gyro, accel);
            }
        }));

        assert!(result.is_ok());

        for i in 0..3 {
            for j in 0..3 {
                let v = ahrs.state.bias_p[(i, j)];
                assert!(v.is_finite());
            }
        }
    }

    #[test]
    fn test_gain_from_tau_zero_is_one() {
        let gain = gain_from_tau(Duration::ZERO, Duration::from_millis(10));
        assert_relative_eq!(gain, 1.0, epsilon = 1e-6);
    }

    #[test]
    fn test_accelerometer_update_handles_opposite_gravity_vector() {
        let mut ahrs = Vqf::new(Duration::from_millis(10), VqfParams::default());
        ahrs.accelerometer_update(Vector3::new(0.0, 0.0, -1.0));
        assert!(
            ahrs.state
                .accelerometer
                .quaternion()
                .coords
                .iter()
                .all(|x| x.is_finite())
        );
    }

    #[test]
    fn test_accel_rest_detection_resets_rest_on_large_deviation() {
        let mut ahrs = Vqf::new(Duration::from_millis(10), VqfParams::default());
        ahrs.accelerometer_update(Vector3::new(0.0, 0.0, 9.81));
        ahrs.accelerometer_update(Vector3::new(50.0, 0.0, 0.0));
        assert!(!ahrs.is_rest_phase());
    }

    #[test]
    fn test_bias_estimation_none_measurement_when_disabled() {
        let mut params = VqfParams::default();
        params.do_bias_estimation = false;
        params.do_rest_bias_estimation = false;
        let mut ahrs = Vqf::new(Duration::from_millis(10), params);
        ahrs.accelerometer_update(Vector3::new(0.0, 0.0, 9.81));
        assert!(ahrs.state.bias.iter().all(|x| x.is_finite()));
    }

    #[test]
    fn test_magnetometer_update_wraps_disagreement_and_delta_high() {
        let mut params = VqfParams::default();
        params.do_magnetometer_update = false;
        params.tau_magnetometer = Duration::ZERO;
        let mut ahrs = Vqf::new(Duration::from_millis(10), params);
        ahrs.state.delta = 4.0;

        ahrs.magnetometer_update(Vector3::new(1.0, 0.0, 0.0));

        assert!(ahrs.state.last_magnetometer_disagreement_angle <= core::f32::consts::PI);
        assert!(ahrs.state.last_magnetometer_disagreement_angle >= -core::f32::consts::PI);
        assert!(ahrs.state.delta <= core::f32::consts::PI);
    }

    #[test]
    fn test_magnetometer_update_wraps_disagreement_and_delta_low() {
        let mut params = VqfParams::default();
        params.do_magnetometer_update = false;
        params.tau_magnetometer = Duration::ZERO;
        let mut ahrs = Vqf::new(Duration::from_millis(10), params);
        ahrs.state.delta = -4.0;

        ahrs.magnetometer_update(Vector3::new(1.0, 0.0, 0.0));

        assert!(ahrs.state.last_magnetometer_disagreement_angle <= core::f32::consts::PI);
        assert!(ahrs.state.last_magnetometer_disagreement_angle >= -core::f32::consts::PI);
        assert!(ahrs.state.delta >= -core::f32::consts::PI);
    }

    #[test]
    fn test_magnetometer_rejection_duration_decays_when_undisturbed() {
        let params = VqfParams::default();
        let mut ahrs = Vqf::new(Duration::from_millis(10), params);
        ahrs.state.is_magnetometer_disturbed = false;
        ahrs.state.magnetometer_reference_norm = 1.0;
        ahrs.state.magnetometer_reference_dip = 0.0;
        ahrs.state.magnetometer_rejection_duration = Duration::from_secs_f32(1.0);
        let before = ahrs.state.magnetometer_rejection_duration;

        ahrs.magnetometer_update(Vector3::new(1.0, 0.0, 0.0));

        assert!(ahrs.state.magnetometer_rejection_duration < before);
    }

    #[test]
    fn test_magnetometer_candidate_adoption_when_disturbed() {
        let mut params = VqfParams::default();
        params.magnetometer_current_tau = Duration::ZERO;
        let mut ahrs = Vqf::new(Duration::from_millis(10), params.clone());

        ahrs.state.is_magnetometer_disturbed = true;
        ahrs.state.magnetometer_candidate_norm = 1.0;
        ahrs.state.magnetometer_candidate_dip = 0.0;
        ahrs.state.magnetometer_candidate_duration = params.magnetometer_new_time;
        ahrs.state.rest_gyro_low_pass.last_output = Vector3::new(1.0, 0.0, 0.0);

        ahrs.magnetometer_update(Vector3::new(1.0, 0.0, 0.0));

        assert!(!ahrs.state.is_magnetometer_disturbed);
        assert!(ahrs.state.magnetometer_reference_norm > 0.0);
        assert!(
            ahrs.state.magnetometer_undisturbed_duration
                >= params.magnetometer_min_undisturbed_time
        );
    }
}
// Rest of tests live in `tests/ahrs_test.rs` to share coverage across algorithms.
