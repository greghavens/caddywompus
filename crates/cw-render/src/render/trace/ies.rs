//! Polar intensity tables for local photometric lights. Angles are read
//! in degrees. The luminaire frame has its normal along the beam and the
//! tangent in the zero azimuth plane.
use super::vec::V3;
use crate::{ApiError, ApiResult};
use std::f64::consts::TAU;

#[derive(Debug, Clone, PartialEq)]
pub(crate) struct Web {
    polar: Vec<f64>,
    azimuth: Vec<f64>,
    levels: Vec<f64>,
    pub(crate) solid_angle: f64,
}

fn invalid() -> ApiError {
    ApiError::bad_call("invalid photometric table")
}
fn count(x: f64) -> ApiResult<usize> {
    if !(1. ..=65_536.).contains(&x) || x.fract() != 0. {
        return Err(invalid());
    }
    Ok(x as usize)
}
fn bracket(axis: &[f64], angle: f64) -> (usize, usize, f64) {
    let upper = axis.partition_point(|&v| v < angle);
    if upper == 0 {
        return (0, 0, 0.);
    }
    if upper == axis.len() {
        return (upper - 1, upper - 1, 0.);
    }
    let lower = upper - 1;
    (
        lower,
        upper,
        (angle - axis[lower]) / (axis[upper] - axis[lower]),
    )
}

impl Web {
    pub(crate) fn parse(bytes: &[u8]) -> ApiResult<Self> {
        // Keyword records may use a legacy encoding. The photometric
        // section uses only ASCII, regardless of the label's encoding.
        let text = String::from_utf8_lossy(bytes);
        let mut lines = text.lines();
        let tilt = lines
            .find_map(|l| l.trim().strip_prefix("TILT="))
            .ok_or_else(invalid)?;
        let mut fields = lines
            .flat_map(|line| line.split(|ch: char| ch.is_ascii_whitespace() || ch == ','))
            .filter(|s| !s.is_empty());
        let mut next = || {
            fields
                .next()
                .and_then(|s| s.parse::<f64>().ok())
                .filter(|v| v.is_finite())
                .ok_or_else(invalid)
        };
        match tilt.trim() {
            "NONE" => {}
            "INCLUDE" => {
                let geometry = next()?;
                if ![1., 2., 3.].contains(&geometry) {
                    return Err(invalid());
                }
                let n = count(next()?)?;
                // Lamp tilt changes the common multiplier of all directions.
                // The design supplies the actual intensity separately.
                for _ in 0..2 * n {
                    next()?;
                }
            }
            _ => return Err(ApiError::bad_call("the lamp needs embedded tilt data")),
        }
        let mut h = [0.; 13];
        for v in &mut h {
            *v = next()?;
        }
        let nv = count(h[3])?;
        let nh = count(h[4])?;
        if h[5] != 1. {
            return Err(ApiError::not_implemented("unsupported photometric axes"));
        }
        if nv < 2 || nv * nh > 4_000_000 || nv * nh > bytes.len() || h[2] <= 0. {
            return Err(invalid());
        }
        let polar = (0..nv).map(|_| next()).collect::<ApiResult<Vec<_>>>()?;
        let azimuth = (0..nh).map(|_| next()).collect::<ApiResult<Vec<_>>>()?;
        let increasing = |a: &[f64]| a.windows(2).all(|w| w[0] < w[1]);
        let range = (azimuth[0], azimuth[nh - 1]);
        if !increasing(&polar)
            || !increasing(&azimuth)
            || polar[0] < 0.
            || polar[nv - 1] > 180.
            || !matches!(range, (0., 0. | 90. | 180. | 360.) | (90., 270.))
        {
            return Err(invalid());
        }
        let mut levels = Vec::with_capacity(nv * nh);
        let mut peak = 0_f64;
        for _ in 0..nv * nh {
            let value = next()?;
            if value < 0. {
                return Err(invalid());
            }
            peak = peak.max(value);
            levels.push(value);
        }
        if peak <= 0. {
            return Err(invalid());
        }
        for x in &mut levels {
            *x /= peak;
        }
        // Integrate linearly interpolated candela against sin(theta). Average
        // adjacent azimuth planes, then extend all symmetries to a full turn.
        let meridian = |values: &[f64]| {
            polar
                .windows(2)
                .zip(values.windows(2))
                .map(|(angles, cd)| {
                    let [a, b] = [angles[0].to_radians(), angles[1].to_radians()];
                    let avg_sin = (b.sin() - a.sin()) / (b - a);
                    cd[0] * (a.cos() - avg_sin) + cd[1] * (avg_sin - b.cos())
                })
                .sum::<f64>()
        };
        let integrals = levels.chunks_exact(nv).map(meridian).collect::<Vec<_>>();
        let solid_angle = if nh == 1 {
            TAU * integrals[0]
        } else {
            azimuth
                .windows(2)
                .zip(integrals.windows(2))
                .map(|(a, e)| (a[1] - a[0]) * (e[0] + e[1]) * 0.5)
                .sum::<f64>()
                * TAU
                / (range.1 - range.0)
        };
        if !solid_angle.is_finite() || solid_angle <= 0. {
            return Err(invalid());
        }
        Ok(Self {
            polar,
            azimuth,
            levels,
            solid_angle,
        })
    }

    pub(crate) fn lookup(&self, d: V3) -> f32 {
        let vertical = f64::from(d.z).clamp(-1., 1.).acos().to_degrees();
        let last = |a: &[f64]| a[a.len() - 1];
        if vertical < self.polar[0] - 1e-5 || vertical > last(&self.polar) + 1e-5 {
            return 0.;
        }
        let mut az = f64::from(d.y)
            .atan2(f64::from(d.x))
            .to_degrees()
            .rem_euclid(360.);
        if self.azimuth[0] == 90. {
            az = 90. + (az - 90.).rem_euclid(360.).min((90. - az).rem_euclid(360.));
        } else if last(&self.azimuth) <= 180. {
            az = az.min(360. - az);
            if last(&self.azimuth) == 90. {
                az = az.min(180. - az);
            }
        }
        let (i, j, u) = bracket(&self.polar, vertical);
        let (k, l, v) = bracket(&self.azimuth, az);
        let row = |h: usize| {
            let start: usize = h * self.polar.len();
            self.levels[start + i] * (1. - u) + self.levels[start + j] * u
        };
        (row(k) * (1. - v) + row(l) * v) as f32
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn type_c_quadrants_reflect_and_angles_interpolate() {
        let data=b"IESNA:LM-63-2002\r\n[TEST] grid\r\nTILT=NONE\r\n1 500 1 3 2 1 2 .1 .1 0\n1 1 2\n0,45,90\n0 90\n10 8 4 10 4 0";
        let profile = Web::parse(data).unwrap();
        let at = |x, y| profile.lookup(V3::new(x, y, 1.).normalize());
        assert!((at(1., 0.) - 0.8).abs() < 1e-6);
        assert!((at(0., 1.) - 0.4).abs() < 1e-6);
        assert_eq!(at(0., -1.), at(0., 1.));
        assert!((at(-0.5_f32.sqrt(), 0.5_f32.sqrt()) - 0.6).abs() < 1e-6);
        assert_eq!(profile.lookup(V3::new(0., 0., -1.)), 0.);
    }
    #[test]
    fn axial_profiles_integrate_and_reject_corrupt_tables() {
        let prefix = "TILT=NONE\n1 -1 1 3 1 1 2 0 0 0 1 1 100\n";
        let web = Web::parse(format!("{prefix}0 90 180 0 2 2 2").as_bytes()).unwrap();
        assert!((web.solid_angle - 2. * TAU).abs() < 1e-10);
        for bad in [
            "0 90 90 0 1 1 1",
            "0 90 180 0 1",
            "0 90 180 0 0 0 0",
            "0 90 180 0 1 -1 1",
            "0 90 180 0 1 NaN 1",
        ] {
            assert!(Web::parse(format!("{prefix}{bad}").as_bytes()).is_err());
        }
        assert!(Web::parse(b"TILT=NONE\n1 -1 1 65536 65536 1").is_err());
    }
}
