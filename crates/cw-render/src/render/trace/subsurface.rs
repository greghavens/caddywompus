//! Translucency: the opaque appearance's subsurface scattering.
//!
//! A translucent surface lets light into the body through a rough Fresnel interface; inside,
//! light walks through a scattering medium whose mean free path is the appearance's, until it
//! leaves through the surface again, diffusely. The medium's single-scattering albedo is
//! chosen from the diffuse albedo so that a semi-infinite slab reflects that albedo in total
//! (van de Hulst's inversion), which keeps the overall colour of the surface.

use super::bsdf::{Bsdf, Closure, Ndf};
use super::vec::V3;

/// A participating medium inside a closed body.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Medium {
    /// Clear absorbing medium (glass): absorption per cm and the index of refraction.
    Absorbing {
        /// Absorption coefficient (per cm).
        sigma_a: V3,
        /// Index of refraction.
        ior: f32,
    },
    /// Scattering medium (translucency): scattering and absorption per cm.
    Scattering {
        /// Scattering coefficient (per cm).
        sigma_s: V3,
        /// Absorption coefficient (per cm).
        sigma_a: V3,
    },
}

impl Medium {
    /// The extinction coefficient.
    #[must_use]
    pub fn sigma_t(&self) -> V3 {
        match *self {
            Self::Absorbing { sigma_a, .. } => sigma_a,
            Self::Scattering { sigma_s, sigma_a } => sigma_s + sigma_a,
        }
    }
}

/// The single-scattering albedo that gives total diffuse reflectance `a` (van de Hulst).
#[must_use]
pub fn single_scattering_albedo(a: f32) -> f32 {
    let a = a.clamp(0.0, 0.999);
    let s = 4.097_12 + 4.208_63 * a - (9.592_17 + 41.680_8 * a + 17.712_6 * a * a).sqrt();
    (1.0 - s * s).clamp(0.0, 0.999_999)
}

/// The closures and the medium of a translucent surface with diffuse albedo `albedo` and mean
/// free path `mfp` (cm, per channel).
#[must_use]
pub fn translucent(albedo: V3, n: V3, f0: V3, alpha: f32, ndf: Ndf, mfp: V3) -> (Bsdf, Medium) {
    let bsdf = Bsdf::single(V3::ONE, Closure::SubsurfaceEntry { n, f0, alpha, ndf });
    let alb = albedo.map(single_scattering_albedo);
    let sigma_t = mfp.map(|d| 1.0 / d.max(1.0e-7));
    let medium = Medium::Scattering {
        sigma_s: sigma_t * alb,
        sigma_a: sigma_t * (V3::ONE - alb),
    };
    (bsdf, medium)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn albedo_inversion_is_monotone() {
        let mut last = -1.0;
        for i in 0..=10 {
            #[allow(clippy::cast_precision_loss)]
            let a = i as f32 / 10.0;
            let s = single_scattering_albedo(a);
            assert!(s >= last && (0.0..1.0).contains(&s));
            last = s;
        }
        assert!(single_scattering_albedo(0.0) < 0.01);
    }
}
