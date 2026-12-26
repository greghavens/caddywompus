//! `atf_usd_extension_data` (§5.8): the USD light shaping payload.

use super::proto::{Reader, Writer};
use crate::atf::extension::ExtensionData;
use crate::error::Result;

/// `USDLuxShapingAPI`: two optional doubles.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct UsdLuxShapingApi {
    /// `shapingConeAngle` (field 1, optional).
    pub shaping_cone_angle: Option<f64>,
    /// `shapingConeSoftness` (field 2, optional).
    pub shaping_cone_softness: Option<f64>,
}

impl UsdLuxShapingApi {
    fn encode(&self) -> Vec<u8> {
        let mut w = Writer::new();
        if let Some(a) = self.shaping_cone_angle {
            w.double_always(1, a);
        }
        if let Some(s) = self.shaping_cone_softness {
            w.double_always(2, s);
        }
        w.finish()
    }
}

/// `USDLightData` (`luxShapingAPI`, field 1).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct UsdLightData {
    /// The shaping sub-message, when present.
    pub lux_shaping_api: Option<UsdLuxShapingApi>,
}

impl UsdLightData {
    /// `SetLuxShapingAPI`: copies only the values that are set and marks the sub-message
    /// present.
    pub fn set_lux_shaping_api(&mut self, api: &UsdLuxShapingApi) {
        let target = self
            .lux_shaping_api
            .get_or_insert_with(UsdLuxShapingApi::default);
        if let Some(a) = api.shaping_cone_angle {
            target.shaping_cone_angle = Some(a);
        }
        if let Some(s) = api.shaping_cone_softness {
            target.shaping_cone_softness = Some(s);
        }
    }

    /// The shaping attributes the USD writer creates: one per supplied value, each passed
    /// through as a 32-bit float with no angle conversion or rescaling.
    #[must_use]
    pub fn shaping_attributes(&self) -> Vec<(&'static str, f32)> {
        let mut out = Vec::new();
        if let Some(api) = self.lux_shaping_api {
            if let Some(a) = api.shaping_cone_angle {
                out.push(("shaping:cone:angle", a as f32));
            }
            if let Some(s) = api.shaping_cone_softness {
                out.push(("shaping:cone:softness", s as f32));
            }
        }
        out
    }
}

impl ExtensionData for UsdLightData {
    const TYPE_ID: &'static str = "176B8DE9-BD50-4DE2-8C9F-ECD094D179B0";

    fn to_bytes(&self) -> Vec<u8> {
        let mut w = Writer::new();
        if let Some(api) = &self.lux_shaping_api {
            w.message(1, &api.encode());
        }
        w.finish()
    }

    fn from_bytes(bytes: &[u8]) -> Result<Self> {
        let mut out = Self::default();
        for (f, v) in Reader::new(bytes).fields()? {
            if f != 1 {
                continue;
            }
            let mut api = UsdLuxShapingApi::default();
            for (g, x) in Reader::new(v.as_bytes()?).fields()? {
                match g {
                    1 => api.shaping_cone_angle = Some(x.as_f64()?),
                    2 => api.shaping_cone_softness = Some(x.as_f64()?),
                    _ => {}
                }
            }
            out.lux_shaping_api = Some(api);
        }
        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn shaping_presence_and_merge() {
        let mut d = UsdLightData::default();
        assert!(d.to_bytes().is_empty());
        d.set_lux_shaping_api(&UsdLuxShapingApi {
            shaping_cone_angle: Some(0.0),
            shaping_cone_softness: None,
        });
        // A present zero is still written (explicit presence).
        assert_eq!(d.to_bytes().len(), 2 + 9);
        d.set_lux_shaping_api(&UsdLuxShapingApi {
            shaping_cone_angle: None,
            shaping_cone_softness: Some(0.5),
        });
        let back = UsdLightData::from_bytes(&d.to_bytes()).unwrap();
        assert_eq!(back, d);
        assert_eq!(
            back.shaping_attributes(),
            vec![("shaping:cone:angle", 0.0), ("shaping:cone:softness", 0.5)]
        );
    }
}
