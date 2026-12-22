//! `atf_sketchup_extension_data` (§5.5): the geolocation payload, a Boost text archive
//! of latitude, longitude and the "has location" flag.

use crate::atf::extension::ExtensionData;
use crate::error::{Result, TranslatorError};

/// The extension type id.
pub const GEOLOCATION_TYPE_ID: &str = "CA795228-7B67-433D-81C7-E71B2936ECE0";

/// The Boost serialization library version written in the archive header (readers
/// accept any).
pub const BOOST_ARCHIVE_LIBRARY_VERSION: u32 = 20;

/// The Boost archive signature.
pub const BOOST_ARCHIVE_SIGNATURE: &str = "serialization::archive";

/// `GeolocationExtensionData`: (latitude, longitude, has-location).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GeolocationExtensionData {
    latitude: f64,
    longitude: f64,
    has_location: bool,
}

impl Default for GeolocationExtensionData {
    /// Both doubles 0.0 and the flag **true**.
    fn default() -> Self {
        Self {
            latitude: 0.0,
            longitude: 0.0,
            has_location: true,
        }
    }
}

impl GeolocationExtensionData {
    /// The constructor's state.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// `SetGeolocation(a, b)`: stores the two doubles and leaves the flag as it is.
    pub fn set_geolocation(&mut self, latitude: f64, longitude: f64) {
        self.latitude = latitude;
        self.longitude = longitude;
    }

    /// `NoGeolocation()`: clears the flag.
    pub fn no_geolocation(&mut self) {
        self.has_location = false;
    }

    /// `GeoLocation(a, b)`: the two doubles when the flag is set.
    #[must_use]
    pub fn geo_location(&self) -> Option<(f64, f64)> {
        self.has_location.then_some((self.latitude, self.longitude))
    }

    /// The SVF metadata `positionLL84` point the viewer writer builds: (longitude,
    /// latitude, 0), when the flag is set.
    #[must_use]
    pub fn position_ll84(&self) -> Option<[f64; 3]> {
        self.geo_location().map(|(a, b)| [b, a, 0.0])
    }
}

/// A double as the archive prints it: scientific notation with 17 digits after the
/// point and an exponent of at least two digits (`4.00000000000000000e+01`).
fn boost_double(v: f64) -> String {
    if !v.is_finite() {
        return if v.is_nan() {
            "nan".into()
        } else if v > 0.0 {
            "inf".into()
        } else {
            "-inf".into()
        };
    }
    let s = format!("{v:.17e}");
    let (m, e) = s.split_once('e').unwrap_or((&s, "0"));
    let e: i32 = e.parse().unwrap_or(0);
    format!("{m}e{}{:02}", if e < 0 { '-' } else { '+' }, e.abs())
}

impl ExtensionData for GeolocationExtensionData {
    const TYPE_ID: &'static str = GEOLOCATION_TYPE_ID;

    /// `22 serialization::archive 20 0 1 0`, a line break, then `0 <latitude>
    /// <longitude> <flag>`: the archive header, the pointer's class information (class
    /// id 0, tracking 1, version 0), the object id 0 and the three members; the flag is
    /// written 0/1 and nothing follows the last member.
    fn to_bytes(&self) -> Vec<u8> {
        format!(
            "{} {} {} 0 1 0\n0 {} {} {}",
            BOOST_ARCHIVE_SIGNATURE.len(),
            BOOST_ARCHIVE_SIGNATURE,
            BOOST_ARCHIVE_LIBRARY_VERSION,
            boost_double(self.latitude),
            boost_double(self.longitude),
            u8::from(self.has_location)
        )
        .into_bytes()
    }

    fn from_bytes(bytes: &[u8]) -> Result<Self> {
        let text = std::str::from_utf8(bytes)
            .map_err(|_| TranslatorError::parse("geolocation archive is not text"))?;
        let tokens: Vec<&str> = text.split_whitespace().collect();
        if tokens.len() < 6 || tokens[1] != BOOST_ARCHIVE_SIGNATURE {
            return Err(TranslatorError::parse("not a Boost text archive"));
        }
        // The members are the last three tokens (the class-information prefix varies with
        // the tracking level).
        let n = tokens.len();
        let num = |s: &str| {
            s.parse::<f64>()
                .map_err(|_| TranslatorError::parse(format!("bad archive number '{s}'")))
        };
        Ok(Self {
            latitude: num(tokens[n - 3])?,
            longitude: num(tokens[n - 2])?,
            has_location: match tokens[n - 1] {
                "0" => false,
                "1" => true,
                t => return Err(TranslatorError::parse(format!("bad archive flag '{t}'"))),
            },
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn constructor_setter_and_flag() {
        let mut g = GeolocationExtensionData::new();
        assert_eq!(g.geo_location(), Some((0.0, 0.0)));
        g.no_geolocation();
        g.set_geolocation(47.5, -122.25);
        // SetGeolocation does not restore the flag.
        assert_eq!(g.geo_location(), None);
        let mut h = GeolocationExtensionData::new();
        h.set_geolocation(47.5, -122.25);
        assert_eq!(h.position_ll84(), Some([-122.25, 47.5, 0.0]));
    }

    #[test]
    fn archive_text_and_round_trip() {
        let mut g = GeolocationExtensionData::new();
        g.set_geolocation(0.1, -122.25);
        let text = String::from_utf8(g.to_bytes()).unwrap();
        assert_eq!(
            text,
            "22 serialization::archive 20 0 1 0\n0 1.00000000000000006e-01 -1.22250000000000000e+02 1"
        );
        assert_eq!(
            GeolocationExtensionData::from_bytes(text.as_bytes()).unwrap(),
            g
        );
        assert_eq!(boost_double(40.0), "4.00000000000000000e+01");
        assert_eq!(boost_double(0.0), "0.00000000000000000e+00");
        assert_eq!(boost_double(1.5e-107), "1.49999999999999985e-107");
        assert!(GeolocationExtensionData::from_bytes(b"garbage").is_err());
    }
}
