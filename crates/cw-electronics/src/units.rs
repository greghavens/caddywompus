//! Units, the geometry value types and the angle rules (spec §§2.1, 2.2, 19).
//!
//! §2.1: geometric lengths and coordinates in the API are 32-bit signed integers in
//! internal units, 320 000 per millimetre (exceptions: `Grid.distance` is a double in
//! the grid's own unit, angles are double degrees, and the `Units` helpers take or
//! return double in the named unit). The eight static conversions of §19.1 are
//! reproduced with their exact rounding helper `R`; the reverse helpers multiply by
//! the reciprocal constant rather than dividing, which matters for bit-exact parity.
//!
//! §2.2: angles are degrees, counterclockwise, as double. Text and element angles are
//! stored in steps of 360/4096 degree and read back rounded to 0.1 degree. On a
//! schematic sheet only 0, 90, 180, 270 are allowed for texts, rectangles, instances,
//! module instances, labels and pins; free angles run 0.0 ≤ a < 360.0.

/// One millimetre in internal units (§2.1).
pub const MM_U: i32 = 320_000;
/// One micrometre in internal units (§2.1).
pub const MIC_U: i32 = 320;
/// One mil in internal units (§2.1).
pub const MIL_U: i32 = 8_128;
/// One inch in internal units (§2.1).
pub const INCH_U: i32 = 8_128_000;

/// Each of X and Y of a coordinate: ±640 000 000 (±2000 mm) (§2.1).
pub const COORD_LIMIT_U: i32 = 640_000_000;
/// Radii of circles: up to 320 000 000 (1000 mm) (§2.1).
pub const RADIUS_LIMIT_U: i32 = 320_000_000;
/// Widths, sizes, drills, diameters, clearances: up to 64 000 000 (200 mm) (§2.1).
pub const WIDTH_LIMIT_U: i32 = 64_000_000;

/// 6 mil = 48 768 (§2.1; a common default wire width).
pub const SIX_MIL_U: i32 = 48_768;
/// 40 mil = 325 120 (§2.1; the junction diameter of §9.4).
pub const FORTY_MIL_U: i32 = 325_120;
/// 50 mil = 406 400 (§2.1).
pub const FIFTY_MIL_U: i32 = 406_400;
/// 70 mil = 568 960 = 1.778 mm (§2.1; the label size of §9.5).
pub const SEVENTY_MIL_U: i32 = 568_960;
/// 0.13 mm = 41 600 (§2.1).
pub const MM_013_U: i32 = 41_600;
/// 0.1 inch = 812 800 (§2.1; the short pin length, the addByPins routing grid).
pub const INCH_01_U: i32 = 812_800;
/// 0.2 inch = 1 625 600 (§2.1; the middle pin length).
pub const INCH_02_U: i32 = 1_625_600;
/// 0.3 inch = 2 438 400 (§2.1; the long pin length).
pub const INCH_03_U: i32 = 2_438_400;
/// 1200 mil = 9 753 600 (§2.1; the default module dx).
pub const MIL_1200_U: i32 = 9_753_600;
/// 800 mil = 6 502 400 (§2.1; the default module dy).
pub const MIL_800_U: i32 = 6_502_400;
/// 2000 mil = 16 256 000 (§2.1).
pub const MIL_2000_U: i32 = 16_256_000;
/// 1700 mil = 13 817 600 (§2.1).
pub const MIL_1700_U: i32 = 13_817_600;
/// 200 mil = 1 625 600, the port line length (§2.1, §10.3: the port-instance tip).
pub const PORT_LINE_U: i32 = 1_625_600;

/// The rounding helper `R` of §19.1: NaN maps to 2 147 483 647; otherwise the value
/// is rounded half away from zero and clamped to the 32-bit signed range
/// (≥ 2 147 483 647.0 → 2 147 483 647; ≤ −2 147 483 648.0 → −2 147 483 648).
fn r(v: f64) -> i32 {
    if v.is_nan() {
        return i32::MAX;
    }
    let rounded = v.round();
    if rounded >= 2_147_483_647.0 {
        i32::MAX
    } else if rounded <= -2_147_483_648.0 {
        i32::MIN
    } else {
        rounded as i32
    }
}

/// `inch2u(x)` = R(x × 8 128 000) (§19.1).
pub fn inch2u(x: f64) -> i32 {
    r(x * 8_128_000.0)
}

/// `mil2u(x)` = R(x × 8 128) (§19.1).
pub fn mil2u(x: f64) -> i32 {
    r(x * 8_128.0)
}

/// `mm2u(x)` = R(x × 320 000) (§19.1).
pub fn mm2u(x: f64) -> i32 {
    r(x * 320_000.0)
}

/// `mic2u(x)` = R(x × 320) (§19.1).
pub fn mic2u(x: f64) -> i32 {
    r(x * 320.0)
}

/// `u2inch(n)` = n / 8 128 000.0 (§19.1).
pub fn u2inch(n: i32) -> f64 {
    n as f64 / 8_128_000.0
}

/// `u2mil(n)` = n / 8 128.0 (§19.1).
pub fn u2mil(n: i32) -> f64 {
    n as f64 / 8_128.0
}

/// `u2mm(n)` = n × 3.125e−6 (§19.1). Multiplies by the reciprocal constant, it does
/// not divide — the distinction matters for bit-exact parity.
pub fn u2mm(n: i32) -> f64 {
    n as f64 * 3.125e-6
}

/// `u2mic(n)` = n × 0.003125 (§19.1). Multiplies by the reciprocal constant, it does
/// not divide.
pub fn u2mic(n: i32) -> f64 {
    n as f64 * 0.003125
}

/// `EcadPoint2D` (§19.2): a point in internal units, created with `create` and
/// mutable through the `x`/`y` setter pair. Points are **values**: modifying a
/// returned point does not change the source object; assign it back.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub struct EcadPoint2D {
    x: i32,
    y: i32,
}

impl EcadPoint2D {
    /// Creates a new point; x and y are in internal units (§19.2).
    #[must_use]
    pub fn create(x: i32, y: i32) -> Self {
        Self { x, y }
    }

    /// X coordinate, in internal units (§19.2, rw).
    #[must_use]
    pub fn x(&self) -> i32 {
        self.x
    }

    /// Sets the X coordinate; true = applied (§19.2).
    pub fn set_x(&mut self, value: i32) -> bool {
        self.x = value;
        true
    }

    /// Y coordinate, in internal units (§19.2, rw).
    #[must_use]
    pub fn y(&self) -> i32 {
        self.y
    }

    /// Sets the Y coordinate; true = applied (§19.2).
    pub fn set_y(&mut self, value: i32) -> bool {
        self.y = value;
        true
    }
}

/// True when `v` is within the coordinate range ±640 000 000 used by almost every
/// setter/creator (§2.1).
#[must_use]
pub fn coord_ok(v: i32) -> bool {
    (-COORD_LIMIT_U..=COORD_LIMIT_U).contains(&v)
}

/// True when a width/size/drill/diameter/clearance value is within 0..64 000 000
/// (§2.1: a pad elongation of 64 000 001 is refused).
#[must_use]
pub fn size_ok(v: i32) -> bool {
    (0..=WIDTH_LIMIT_U).contains(&v)
}

/// The text-angle storage step: 360/4096 degree (§2.2).
pub const TEXT_ANGLE_STEP_DEG: f64 = 360.0 / 4096.0;

/// Quantises an angle to the storage step of 360/4096 degree (§2.2), rounded to the
/// nearest step; a value that rounds to a full turn is stored as 0. The read-back
/// rounds to 0.1 degree ([`read_back_angle_01`]).
#[must_use]
pub fn quantise_text_angle(a: f64) -> f64 {
    let steps = (a / TEXT_ANGLE_STEP_DEG).round().rem_euclid(4096.0);
    steps * TEXT_ANGLE_STEP_DEG
}

/// The read-back rounding of §2.2: stored angles read back rounded to 0.1 degree.
#[must_use]
pub fn read_back_angle_01(a: f64) -> f64 {
    (a * 10.0).round() / 10.0
}

/// True when `a` is a free angle: 0.0 ≤ a < 360.0 (§2.2). 360.0 and −1.0 are refused
/// (the element angle range of §7.1).
#[must_use]
pub fn is_free_angle(a: f64) -> bool {
    (0.0..360.0).contains(&a)
}

/// True when `a` is one of the four angles allowed on a schematic sheet: 0, 90, 180,
/// 270 (§2.2, §8.4, §9.5, §10.2).
#[must_use]
pub fn is_schematic_angle(a: f64) -> bool {
    a == 0.0 || a == 90.0 || a == 180.0 || a == 270.0
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn forward_conversions_use_the_documented_factors() {
        assert_eq!(mm2u(1.0), 320_000);
        assert_eq!(mil2u(6.0), 48_768);
        assert_eq!(inch2u(1.0), 8_128_000);
        assert_eq!(mic2u(1.0), 320);
        assert_eq!(mm2u(2.0), 640_000);
        assert_eq!(mil2u(-6.0), -48_768);
    }

    #[test]
    fn reverse_conversions_multiply_by_the_reciprocal() {
        assert_eq!(u2mm(320_000), 1.0);
        assert_eq!(u2mic(320), 1.0);
        assert_eq!(u2inch(8_128_000), 1.0);
        assert_eq!(u2mil(8_128), 1.0);
        assert_eq!(u2mm(1_600_000), 5.0);
        assert_eq!(u2mic(1_600), 5.0);
    }

    #[test]
    fn nan_maps_to_the_maximum() {
        assert_eq!(mm2u(f64::NAN), 2_147_483_647);
        assert_eq!(mil2u(f64::NAN), 2_147_483_647);
        assert_eq!(inch2u(f64::NAN), 2_147_483_647);
        assert_eq!(mic2u(f64::NAN), 2_147_483_647);
    }

    #[test]
    fn halves_round_away_from_zero() {
        // 0.5 unit: 1.5625e-6 mm × 320 000 = 0.5 exactly.
        assert_eq!(mm2u(1.5625e-6), 1);
        assert_eq!(mm2u(-1.5625e-6), -1);
        // Below the half, the value truncates toward zero.
        assert_eq!(mm2u(1.0e-6), 0);
        assert_eq!(mm2u(-1.0e-6), 0);
        // Just above the half still rounds away from zero.
        assert_eq!(mm2u(1.563e-6), 1);
    }

    #[test]
    fn saturation_clamps_to_the_i32_range() {
        assert_eq!(mm2u(1.0e6), i32::MAX);
        assert_eq!(mm2u(-1.0e6), i32::MIN);
        // Exactly at the clamp boundary: 2 147 483 647.0 → MAX.
        assert_eq!(mm2u(2_147_483_647.0 / 320_000.0), i32::MAX);
    }

    #[test]
    fn point_is_a_value_with_rw_coordinates() {
        let p = EcadPoint2D::create(10, 20);
        assert_eq!((p.x(), p.y()), (10, 20));
        let mut q = p;
        assert!(q.set_x(99));
        assert!(q.set_y(-5));
        // Copying a point out and modifying it leaves the source untouched (§19.2).
        assert_eq!((p.x(), p.y()), (10, 20));
        assert_eq!((q.x(), q.y()), (99, -5));
    }

    #[test]
    fn coordinate_and_size_limits() {
        assert!(coord_ok(640_000_000));
        assert!(coord_ok(-640_000_000));
        assert!(!coord_ok(640_000_001));
        assert!(!coord_ok(-640_000_001));
        assert!(size_ok(0));
        assert!(size_ok(64_000_000));
        // One past the limit is refused.
        assert!(!size_ok(64_000_001));
    }

    #[test]
    fn angle_rules() {
        assert!(is_free_angle(0.0));
        assert!(is_free_angle(359.999));
        assert!(!is_free_angle(360.0));
        assert!(!is_free_angle(-1.0));
        assert!(is_schematic_angle(90.0));
        assert!(!is_schematic_angle(45.0));
        assert!(!is_schematic_angle(360.0));
    }

    #[test]
    fn angle_quantisation() {
        // 45° sits exactly on a 360/4096 step (512 steps).
        assert_eq!(quantise_text_angle(45.0), 512.0 * TEXT_ANGLE_STEP_DEG);
        assert_eq!(quantise_text_angle(0.05), TEXT_ANGLE_STEP_DEG);
        assert_eq!(quantise_text_angle(0.04), 0.0);
        // 359.99 rounds to a full turn and wraps to 0.
        assert_eq!(quantise_text_angle(359.99), 0.0);
        assert_eq!(read_back_angle_01(44.94), 44.9);
        assert_eq!(read_back_angle_01(0.087890625), 0.1);
    }
}
