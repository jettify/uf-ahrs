use libm::sincosf;
use nalgebra::Quaternion;
use nalgebra::UnitQuaternion;
use nalgebra::Vector3;

/// Returns whether [`integrate_gyro`] produces a finite rotation increment
/// for the given angular velocity and timestep.
pub(crate) fn can_integrate_gyro(gyro: Vector3<f32>, dt: f32) -> bool {
    (gyro * (0.5 * dt)).norm_squared().is_finite()
}

#[cold]
#[inline(never)]
fn sincosf_fallback(x: f32) -> (f32, f32) {
    sincosf(x)
}

/// Evaluates `(sin(x), cos(x))` for any `f32`, inlining the common
/// `0 <= x <= pi/4` range (matching `libm::sincosf` to 0 ULP) and falling
/// back to `libm::sincosf` for negative, larger, or non-finite inputs.
#[inline]
pub(crate) fn sincosf_fast(x: f32) -> (f32, f32) {
    // SunPro/FreeBSD `k_sinf` / `k_cosf` minimax polynomial coefficients (`libm`).
    const S1: f64 = f64::from_bits(0xbfc5_5555_54cb_ac77); // -0.16666666641626524
    const S2: f64 = f64::from_bits(0x3f81_1110_896e_fbb2); //  0.008333329385889463
    const S3: f64 = f64::from_bits(0xbf2a_00f9_e2ca_e774); // -0.00019839334836096632
    const S4: f64 = f64::from_bits(0x3ec6_cd87_8c3b_46a7); //  2.718311493989822e-6
    const C0: f64 = f64::from_bits(0xbfdf_ffff_fd0c_5e81); // -0.499999997251031
    const C1: f64 = f64::from_bits(0x3fa5_5553_e105_3a42); //  0.04166662332373906
    const C2: f64 = f64::from_bits(0xbf56_c087_e80f_1e27); // -0.001388676377460993
    const C3: f64 = f64::from_bits(0x3ef9_9342_e0ee_5069); //  2.439044879627741e-5

    // Unsigned bit comparison covers `+0.0 <= x <= pi/4` while routing negative
    // values (including `-0.0`), values `> pi/4`, infinities, and NaNs to `libm`.
    let ix = x.to_bits();
    if ix <= 0x3f49_0fda {
        if ix < 0x3980_0000 {
            return (x, 1.0);
        }
        let x64 = f64::from(x);
        let z = x64 * x64;
        let w = z * z;
        let s = z * x64;
        let sin_r = S3 + z * S4;
        let cos_r = C2 + z * C3;
        #[expect(
            clippy::cast_possible_truncation,
            reason = "polynomial evaluates f32 sine/cosine in f64 precision to match libm"
        )]
        let sv = ((x64 + s * (S1 + z * S2)) + s * w * sin_r) as f32;
        #[expect(
            clippy::cast_possible_truncation,
            reason = "polynomial evaluates f32 sine/cosine in f64 precision to match libm"
        )]
        let cv = (((1.0 + z * C0) + w * C1) + (w * z) * cos_r) as f32;
        return (sv, cv);
    }
    sincosf_fallback(x)
}

/// Integrates a body-frame angular velocity (rad/s), held constant for `dt` seconds.
#[expect(
    clippy::inline_always,
    reason = "hot gyro exponential step; avoids spilling quaternion/rate across call boundary"
)]
#[inline(always)]
pub(crate) fn integrate_gyro(
    orientation: UnitQuaternion<f32>,
    gyro: Vector3<f32>,
    dt: f32,
) -> UnitQuaternion<f32> {
    if dt == 0.0 {
        return orientation;
    }

    let half_rotation = gyro * (0.5 * dt);
    let half_angle = half_rotation.norm();
    // sin(x)/x approaches 1 at zero. This expansion also preserves tiny rotations
    // whose squared norm underflows, without dividing by their angular speed.
    let (sin_half, cos_half) = sincosf_fast(half_angle);
    let sinc = if half_angle < 1e-3 {
        1.0 - half_angle * half_angle / 6.0
    } else {
        sin_half / half_angle
    };
    let increment = Quaternion::from_parts(cos_half, half_rotation * sinc);

    // Body-frame increments multiply on the right: q_next = q * exp([0, gyro] dt/2).
    UnitQuaternion::from_quaternion(orientation.quaternion() * increment)
}

/// Out-of-line wrapper for cold fallback paths so they do not duplicate [`integrate_gyro`].
#[cold]
#[inline(never)]
pub(crate) fn integrate_gyro_cold(
    orientation: UnitQuaternion<f32>,
    gyro: Vector3<f32>,
    dt: f32,
) -> UnitQuaternion<f32> {
    integrate_gyro(orientation, gyro, dt)
}

#[cfg(test)]
mod tests {
    use super::sincosf_fast;

    #[test]
    fn sincosf_fast_matches_libm_bit_for_bit() {
        let cases = [
            0.0_f32,
            -0.0_f32,
            f32::from_bits(1),
            f32::MIN_POSITIVE,
            f32::from_bits(0x397f_ffff),
            f32::from_bits(0x3980_0000),
            1e-3_f32,
            0.01_f32,
            0.25_f32,
            0.5_f32,
            f32::from_bits(0x3f49_0fda),
            f32::from_bits(0x3f49_0fdb),
            1.0_f32,
            core::f32::consts::PI,
            10.0_f32,
            -0.25_f32,
            -3.0_f32,
            f32::INFINITY,
            f32::NEG_INFINITY,
            f32::NAN,
        ];
        for x in cases {
            let (s_fast, c_fast) = sincosf_fast(x);
            let (s_ref, c_ref) = (libm::sinf(x), libm::cosf(x));
            if x.is_nan() || x.is_infinite() {
                assert!(s_fast.is_nan() && c_fast.is_nan(), "x={x:?}");
            } else {
                assert_eq!(s_fast.to_bits(), s_ref.to_bits(), "sin mismatch at x={x:?}");
                assert_eq!(c_fast.to_bits(), c_ref.to_bits(), "cos mismatch at x={x:?}");
            }
        }
    }
}
