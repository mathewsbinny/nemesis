//! Deterministic transcendental functions: `sin`, `cos`, `tan`, `atan`, `atan2`, `asin`, `acos`, `exp`, `ln` and
//! `powf`, built from additions, multiplications, divisions and square roots only (each an exactly rounded IEEE
//! operation; no fused multiply-add), so the x86_64 and the 32-bit (i686) builds give bit-identical results.
//!
//! The standard library's `f32::sin` and friends call the platform's C runtime, and its 32-bit and 64-bit versions
//! round the last bit differently (sin, cos, exp, ln, powf and acos all differ on Windows between
//! `x86_64-pc-windows-msvc` and `i686-pc-windows-msvc`). The game host runs the 32-bit build while replays and
//! goldens are recorded on 64-bit machines, so one differing bit in a bot's heading changes the run. Simulation code
//! uses [`DetMath`] instead; clippy's `disallowed_methods` (the workspace's `clippy.toml`) refuses the platform
//! functions.
//!
//! The f32 functions evaluate in f64 and round once to f32. Accuracy: within a few f64 ulp of the true value over the
//! ranges a simulation uses (|x| < 1e5 rad for the trigonometry), so the f32 results are the correctly rounded value
//! except in rare ties; this is a determinism tool, not a correctly rounded library.

/// pi.
pub const PI: f64 = std::f64::consts::PI;
/// pi / 2.
pub const HALF_PI: f64 = 0.5 * PI;

// pi / 2 split in two (fdlibm's pio2_1 / pio2_1t): the first 33 bits and the rest, for an exact k * pi / 2.
const PIO2_HI: f64 = f64::from_bits(0x3FF9_21FB_5440_0000);
const PIO2_LO: f64 = f64::from_bits(0x3DD0_B461_1A62_6331);
// ln 2 split in two (fdlibm's ln2_hi / ln2_lo): k * LN2_HI is exact for |k| < 2^11.
const LN2_HI: f64 = f64::from_bits(0x3FE6_2E42_FEE0_0000);
const LN2_LO: f64 = f64::from_bits(0x3DEA_39EF_3579_3C76);

// 1 / n! for the Taylor series (sin / cos on |r| <= pi / 4, exp on |r| <= ln 2 / 2; error below 1e-17 there).
const INV_FACT: [f64; 20] = [
    1.0,
    1.0,
    1.0 / 2.0,
    1.0 / 6.0,
    1.0 / 24.0,
    1.0 / 120.0,
    1.0 / 720.0,
    1.0 / 5040.0,
    1.0 / 40320.0,
    1.0 / 362880.0,
    1.0 / 3628800.0,
    1.0 / 39916800.0,
    1.0 / 479001600.0,
    1.0 / 6227020800.0,
    1.0 / 87178291200.0,
    1.0 / 1307674368000.0,
    1.0 / 20922789888000.0,
    1.0 / 355687428096000.0,
    1.0 / 6402373705728000.0,
    1.0 / 121645100408832000.0,
];

fn sin_poly(r: f64) -> f64 {
    let r2 = r * r;
    let mut s = INV_FACT[17];
    for k in [15usize, 13, 11, 9, 7, 5, 3] {
        s = INV_FACT[k] - r2 * s;
    }
    r * (1.0 - r2 * s)
}

fn cos_poly(r: f64) -> f64 {
    let r2 = r * r;
    let mut s = INV_FACT[16];
    for k in [14usize, 12, 10, 8, 6, 4, 2] {
        s = INV_FACT[k] - r2 * s;
    }
    1.0 - r2 * s
}

/// `(sin x, cos x)` in f64.
pub fn sin_cos64(x: f64) -> (f64, f64) {
    if !x.is_finite() {
        return (f64::NAN, f64::NAN);
    }
    let k = (x * (2.0 / PI)).round();
    let r = (x - k * PIO2_HI) - k * PIO2_LO;
    let (s, c) = (sin_poly(r), cos_poly(r));
    match (k as i64).rem_euclid(4) {
        0 => (s, c),
        1 => (c, -s),
        2 => (-s, -c),
        _ => (-c, s),
    }
}

/// `atan x` in f64.
pub fn atan64(x: f64) -> f64 {
    if x.is_nan() {
        return x;
    }
    let neg = x < 0.0;
    let mut a = x.abs();
    let inv = a > 1.0;
    if inv {
        a = 1.0 / a;
    }
    // Two half-angle steps: atan a = 2 atan(a / (1 + sqrt(1 + a^2))); |a| <= tan(pi / 16) after them.
    a /= 1.0 + (1.0 + a * a).sqrt();
    a /= 1.0 + (1.0 + a * a).sqrt();
    let a2 = a * a;
    let mut s = 1.0 / 23.0;
    for n in [21.0f64, 19.0, 17.0, 15.0, 13.0, 11.0, 9.0, 7.0, 5.0, 3.0] {
        s = 1.0 / n - a2 * s;
    }
    let mut r = 4.0 * (a * (1.0 - a2 * s));
    if inv {
        r = HALF_PI - r;
    }
    if neg { -r } else { r }
}

/// `atan2(y, x)` in f64, the angle of (x, y) in [-pi, pi].
pub fn atan2_64(y: f64, x: f64) -> f64 {
    if x.is_nan() || y.is_nan() {
        f64::NAN
    } else if x > 0.0 {
        atan64(y / x)
    } else if x < 0.0 {
        if y.is_sign_negative() {
            atan64(y / x) - PI
        } else {
            atan64(y / x) + PI
        }
    } else if y > 0.0 {
        HALF_PI
    } else if y < 0.0 {
        -HALF_PI
    } else if x.is_sign_negative() {
        if y.is_sign_negative() { -PI } else { PI }
    } else {
        y
    }
}

/// `2^k` for an integer `k` in the normal range.
fn pow2(k: i64) -> f64 {
    f64::from_bits(((k + 1023) as u64) << 52)
}

/// `e^x` in f64.
pub fn exp64(x: f64) -> f64 {
    if x.is_nan() {
        return x;
    }
    if x > 709.7 {
        return f64::INFINITY;
    }
    if x < -745.2 {
        return 0.0;
    }
    let k = (x * std::f64::consts::LOG2_E).round();
    let r = (x - k * LN2_HI) - k * LN2_LO;
    let mut s = INV_FACT[19];
    for n in (0..19).rev() {
        s = INV_FACT[n] + r * s;
    }
    let k = k as i64;
    // Two steps so a result in the subnormal range (or 2^1024 * s just under the overflow) is scaled exactly once.
    let half = k / 2;
    s * pow2(half) * pow2(k - half)
}

/// `ln x` in f64.
pub fn ln64(x: f64) -> f64 {
    if x.is_nan() || x < 0.0 {
        return f64::NAN;
    }
    if x == 0.0 {
        return f64::NEG_INFINITY;
    }
    if x.is_infinite() {
        return x;
    }
    // x = m 2^e with m in [sqrt(1/2), sqrt(2)); subnormals are scaled up first.
    let (mut x, mut e) = (x, 0i64);
    if x < f64::MIN_POSITIVE {
        x *= pow2(54);
        e -= 54;
    }
    let bits = x.to_bits();
    e += ((bits >> 52) & 0x7FF) as i64 - 1023;
    let mut m = f64::from_bits((bits & 0x000F_FFFF_FFFF_FFFF) | 0x3FF0_0000_0000_0000);
    if m > std::f64::consts::SQRT_2 {
        m *= 0.5;
        e += 1;
    }
    // ln m = 2 atanh s, s = (m - 1) / (m + 1), |s| <= 0.1716.
    let s = (m - 1.0) / (m + 1.0);
    let s2 = s * s;
    let mut t = 1.0 / 23.0;
    for n in [21.0f64, 19.0, 17.0, 15.0, 13.0, 11.0, 9.0, 7.0, 5.0, 3.0] {
        t = 1.0 / n + s2 * t;
    }
    let lm = 2.0 * s * (1.0 + s2 * t);
    let e = e as f64;
    e * LN2_HI + (lm + e * LN2_LO)
}

/// `x^y` in f64 (the C `pow` special cases for zero, negative and non-finite bases).
pub fn pow64(x: f64, y: f64) -> f64 {
    if y == 0.0 || x == 1.0 {
        return 1.0;
    }
    if x.is_nan() || y.is_nan() {
        return f64::NAN;
    }
    if x == 0.0 {
        return if y > 0.0 { 0.0 } else { f64::INFINITY };
    }
    if x < 0.0 {
        if y.fract() != 0.0 {
            return f64::NAN;
        }
        let odd = (y * 0.5).fract() != 0.0;
        let m = exp64(y * ln64(-x));
        return if odd { -m } else { m };
    }
    exp64(y * ln64(x))
}

/// Deterministic replacements for the platform's transcendental functions, on `f32` and `f64`
/// (see the module documentation). Named `det_*` so the inherent methods stay visibly unused.
pub trait DetMath: Copy {
    /// `sin self`.
    fn det_sin(self) -> Self;
    /// `cos self`.
    fn det_cos(self) -> Self;
    /// `(sin self, cos self)`.
    fn det_sin_cos(self) -> (Self, Self);
    /// `tan self`.
    fn det_tan(self) -> Self;
    /// `atan self`.
    fn det_atan(self) -> Self;
    /// `atan2(self, x)`: the angle of (x, self).
    fn det_atan2(self, x: Self) -> Self;
    /// `asin self` (NaN outside [-1, 1]).
    fn det_asin(self) -> Self;
    /// `acos self` (NaN outside [-1, 1]).
    fn det_acos(self) -> Self;
    /// `e^self`.
    fn det_exp(self) -> Self;
    /// `ln self`.
    fn det_ln(self) -> Self;
    /// `self^y`.
    fn det_powf(self, y: Self) -> Self;
}

fn asin64(x: f64) -> f64 {
    if !(-1.0..=1.0).contains(&x) {
        return f64::NAN;
    }
    atan2_64(x, ((1.0 - x) * (1.0 + x)).sqrt())
}

fn acos64(x: f64) -> f64 {
    if !(-1.0..=1.0).contains(&x) {
        return f64::NAN;
    }
    atan2_64(((1.0 - x) * (1.0 + x)).sqrt(), x)
}

impl DetMath for f64 {
    fn det_sin(self) -> f64 {
        sin_cos64(self).0
    }
    fn det_cos(self) -> f64 {
        sin_cos64(self).1
    }
    fn det_sin_cos(self) -> (f64, f64) {
        sin_cos64(self)
    }
    fn det_tan(self) -> f64 {
        let (s, c) = sin_cos64(self);
        s / c
    }
    fn det_atan(self) -> f64 {
        atan64(self)
    }
    fn det_atan2(self, x: f64) -> f64 {
        atan2_64(self, x)
    }
    fn det_asin(self) -> f64 {
        asin64(self)
    }
    fn det_acos(self) -> f64 {
        acos64(self)
    }
    fn det_exp(self) -> f64 {
        exp64(self)
    }
    fn det_ln(self) -> f64 {
        ln64(self)
    }
    fn det_powf(self, y: f64) -> f64 {
        pow64(self, y)
    }
}

impl DetMath for f32 {
    fn det_sin(self) -> f32 {
        sin_cos64(f64::from(self)).0 as f32
    }
    fn det_cos(self) -> f32 {
        sin_cos64(f64::from(self)).1 as f32
    }
    fn det_sin_cos(self) -> (f32, f32) {
        let (s, c) = sin_cos64(f64::from(self));
        (s as f32, c as f32)
    }
    fn det_tan(self) -> f32 {
        let (s, c) = sin_cos64(f64::from(self));
        (s / c) as f32
    }
    fn det_atan(self) -> f32 {
        atan64(f64::from(self)) as f32
    }
    fn det_atan2(self, x: f32) -> f32 {
        atan2_64(f64::from(self), f64::from(x)) as f32
    }
    fn det_asin(self) -> f32 {
        asin64(f64::from(self)) as f32
    }
    fn det_acos(self) -> f32 {
        acos64(f64::from(self)) as f32
    }
    fn det_exp(self) -> f32 {
        exp64(f64::from(self)) as f32
    }
    fn det_ln(self) -> f32 {
        ln64(f64::from(self)) as f32
    }
    fn det_powf(self, y: f32) -> f32 {
        pow64(f64::from(self), f64::from(y)) as f32
    }
}

#[cfg(test)]
#[allow(
    clippy::disallowed_methods,
    reason = "the tests compare against the platform functions"
)]
mod tests {
    use super::*;

    fn close(a: f64, b: f64, tol: f64) -> bool {
        (a - b).abs() <= tol * b.abs().max(1.0)
    }

    #[test]
    fn close_to_the_platform_functions() {
        let mut x = -40.0f64;
        while x < 40.0 {
            assert!(close(x.det_sin(), x.sin(), 1e-14), "sin {x}");
            assert!(close(x.det_cos(), x.cos(), 1e-14), "cos {x}");
            assert!(close(x.det_atan(), x.atan(), 1e-14), "atan {x}");
            assert!(close(x.det_exp(), x.exp(), 1e-14), "exp {x}");
            assert!(close(x.abs().det_ln(), x.abs().ln(), 1e-14), "ln {x}");
            for y in [-3.0f64, -0.5, 0.0, 0.25, 7.0] {
                assert!(close(y.det_atan2(x), y.atan2(x), 1e-14), "atan2 {y} {x}");
                assert!(
                    close(x.abs().det_powf(y), x.abs().powf(y), 1e-13),
                    "powf {x} {y}"
                );
            }
            x += 0.0137;
        }
        let mut u = -1.0f64;
        while u <= 1.0 {
            assert!(close(u.det_asin(), u.asin(), 1e-13), "asin {u}");
            assert!(close(u.det_acos(), u.acos(), 1e-13), "acos {u}");
            u += 0.001;
        }
        for v in [1e-300f64, 4e-320, 1e300, 0.5, 2.0, std::f64::consts::E] {
            assert!(close(v.det_ln(), v.ln(), 1e-14), "ln {v}");
        }
        assert!(close(700.0f64.det_exp(), 700.0f64.exp(), 1e-13));
        assert!(close((-740.0f64).det_exp(), (-740.0f64).exp(), 1e-3));
    }

    #[test]
    fn f32_results_are_the_rounded_f64_results() {
        let mut x = -12.0f32;
        while x < 12.0 {
            assert!(
                (x.det_sin() - x.sin()).abs() <= 2.0 * f32::EPSILON,
                "sin {x}"
            );
            assert!(
                (x.det_cos() - x.cos()).abs() <= 2.0 * f32::EPSILON,
                "cos {x}"
            );
            assert!(
                (x.det_atan2(1.5) - x.atan2(1.5)).abs() <= 2.0 * f32::EPSILON,
                "atan2 {x}"
            );
            assert!(
                (0.5f32.det_powf(x.abs()) - 0.5f32.powf(x.abs())).abs() <= 2.0 * f32::EPSILON,
                "powf {x}"
            );
            x += 0.013;
        }
    }

    #[test]
    fn special_cases() {
        assert_eq!(0.0f64.det_atan2(-1.0), PI);
        assert_eq!((-0.0f64).det_atan2(-1.0), -PI);
        assert_eq!(0.0f64.det_atan2(1.0), 0.0);
        assert!(f64::NAN.det_sin().is_nan() && f64::INFINITY.det_cos().is_nan());
        assert_eq!(0.0f64.det_exp(), 1.0);
        assert_eq!(1.0f64.det_ln(), 0.0);
        assert_eq!(0.0f64.det_ln(), f64::NEG_INFINITY);
        assert!((-1.0f64).det_ln().is_nan());
        assert_eq!(2.0f64.det_powf(0.0), 1.0);
        assert_eq!(0.0f64.det_powf(2.0), 0.0);
        assert!(close((-2.0f64).det_powf(3.0), -8.0, 1e-15));
        assert!((-2.0f64).det_powf(0.5).is_nan());
        assert!(1.5f64.det_acos().is_nan() && 0.5f32.det_asin() > 0.5);
        assert_eq!(1000.0f64.det_exp(), f64::INFINITY);
        assert_eq!((-1000.0f64).det_exp(), 0.0);
    }
}
