//! `atf_sketchup_extension_data` (§5.5): the geolocation payload, a Boost text archive
//! of latitude, longitude and the "has location" flag.

use crate::atf::extension::ExtensionData;
use crate::error::{Result, TranslatorError};

/// The extension type id. The recorded id string is not known; this crate uses the class
/// name (`UNCERTAIN.md`).
pub const GEOLOCATION_TYPE_ID: &str = "SketchUpExtensionData::GeolocationExtensionData";

/// The Boost serialization library version written in the archive header. The version of
/// the reference build is not recorded (`UNCERTAIN.md`); readers accept any.
pub const BOOST_ARCHIVE_LIBRARY_VERSION: u32 = 19;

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

/// A double as Boost text archives print it: 17 significant digits.
fn boost_double(v: f64) -> String {
    if v == 0.0 {
        return "0".to_string();
    }
    if !v.is_finite() {
        return if v.is_nan() {
            "nan".into()
        } else if v > 0.0 {
            "inf".into()
        } else {
            "-inf".into()
        };
    }
    // %.17g: shortest of fixed/scientific with 17 significant digits, trailing zeros cut.
    let exp = v.abs().log10().floor() as i32;
    if (-5..17).contains(&exp) {
        let decimals = usize::try_from((16 - exp).max(0)).unwrap_or(0);
        let mut s = format!("{v:.decimals$}");
        if s.contains('.') {
            while s.ends_with('0') {
                s.pop();
            }
            if s.ends_with('.') {
                s.pop();
            }
        }
        s
    } else {
        let s = format!("{v:.16e}");
        let (m, e) = s.split_once('e').unwrap_or((&s, "0"));
        let mut m = m.to_string();
        if m.contains('.') {
            while m.ends_with('0') {
                m.pop();
            }
            if m.ends_with('.') {
                m.pop();
            }
        }
        let e: i32 = e.parse().unwrap_or(0);
        format!("{m}e{}{:02}", if e < 0 { '-' } else { '+' }, e.abs())
    }
}

impl ExtensionData for GeolocationExtensionData {
    const TYPE_ID: &'static str = GEOLOCATION_TYPE_ID;

    /// `22 serialization::archive <version> 0 0 <latitude> <longitude> <flag>`: the
    /// archive header, the class information of the top-level object (tracking level and
    /// class version 0), then the three members in order.
    fn to_bytes(&self) -> Vec<u8> {
        format!(
            "{} {} {} 0 0 {} {} {}",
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
            "22 serialization::archive 19 0 0 0.10000000000000001 -122.25 1"
        );
        assert_eq!(
            GeolocationExtensionData::from_bytes(text.as_bytes()).unwrap(),
            g
        );
        assert_eq!(boost_double(1e20), "1e+20");
        assert_eq!(boost_double(1.5e-7), "1.4999999999999999e-07");
        assert!(GeolocationExtensionData::from_bytes(b"garbage").is_err());
    }
}
