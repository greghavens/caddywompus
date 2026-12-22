//! `atf_sketchup_extension_data` (§5.5): the geolocation payload, a Boost text archive
//! of latitude, longitude and the "has location" flag.

use super::boost::{ArchiveReader, ArchiveWriter};
use crate::atf::extension::ExtensionData;
use crate::error::Result;

/// The extension type id.
pub const GEOLOCATION_TYPE_ID: &str = "CA795228-7B67-433D-81C7-E71B2936ECE0";

/// The class key the payload's pointer is saved under.
const CLASS_KEY: &str = "GeolocationExtensionData";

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

impl ExtensionData for GeolocationExtensionData {
    const TYPE_ID: &'static str = GEOLOCATION_TYPE_ID;

    /// `22 serialization::archive 20 0 1 0`, a line break, then `0 <latitude>
    /// <longitude> <flag>`: the archive header, the pointer's class information (class
    /// id 0, tracking 1, version 0), the object id 0 and the three members; the flag is
    /// written 0/1 and nothing follows the last member.
    fn to_bytes(&self) -> Vec<u8> {
        let mut w = ArchiveWriter::new();
        w.pointer(CLASS_KEY, false, true);
        w.double(self.latitude);
        w.double(self.longitude);
        w.boolean(self.has_location);
        w.finish()
    }

    fn from_bytes(bytes: &[u8]) -> Result<Self> {
        let mut r = ArchiveReader::new(bytes)?;
        r.pointer(Some(CLASS_KEY))?;
        Ok(Self {
            latitude: r.double()?,
            longitude: r.double()?,
            has_location: r.boolean()?,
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
        assert!(GeolocationExtensionData::from_bytes(b"garbage").is_err());
    }
}
