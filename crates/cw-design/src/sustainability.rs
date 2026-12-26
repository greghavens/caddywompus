//! Local stock and manufacturing impact calculations. Process impacts are
//! supplied measurements, never guessed from the geometry.
use crate::{DesignError, DesignResult};
use serde::{Deserialize, Serialize};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Material {
    ABS,
    ASA,
    Aluminum,
    Copper,
    Nylon,
    PFTE,
    PVC,
    Polycarbonate,
    Polyethylene,
    Polypropylene,
    #[serde(rename = "Stainless Steel", alias = "StainlessSteel")]
    StainlessSteel,
    Steel,
    Titanium,
    Custom,
    Unknown,
}
impl Material {
    pub const ALL: [Self; 15] = [
        Self::ABS,
        Self::ASA,
        Self::Aluminum,
        Self::Copper,
        Self::Nylon,
        Self::PFTE,
        Self::PVC,
        Self::Polycarbonate,
        Self::Polyethylene,
        Self::Polypropylene,
        Self::StainlessSteel,
        Self::Steel,
        Self::Titanium,
        Self::Custom,
        Self::Unknown,
    ];
    pub fn identify(name: &str) -> Self {
        let lower = name.to_lowercase();
        Self::ALL
            .into_iter()
            .find(|m| lower.contains(&format!("{m:?}").to_lowercase()))
            .unwrap_or(Self::Unknown)
    }
    /// Density in grams per cubic centimetre and recycled fraction.
    pub fn factors(self) -> Option<(f64, f64)> {
        Some(match self {
            Self::ABS => (1.04, 0.78),
            Self::ASA => (1.07, 0.75),
            Self::Aluminum => (2.7, 0.95),
            Self::Copper => (8.96, 0.85),
            Self::Nylon => (1.15, 0.7),
            Self::PFTE => (2.2, 0.7),
            Self::PVC => (1.38, 0.75),
            Self::Polycarbonate => (1.2, 0.82),
            Self::Polyethylene => (0.94, 0.88),
            Self::Polypropylene => (0.91, 0.88),
            Self::StainlessSteel => (8., 0.7),
            Self::Steel => (7.85, 0.7),
            Self::Titanium => (4.5, 0.9),
            _ => return None,
        })
    }
    pub fn mass(self, volume: f64, physical: f64, custom: Option<&CustomMaterial>) -> f64 {
        match self {
            Self::Custom => custom.map(|c| c.density),
            _ => self.factors().map(|v| v.0),
        }
        .map_or(physical, |density| volume * density / 1000.)
    }
    pub fn supports(self, p: Process) -> bool {
        if self == Self::Unknown {
            return false;
        }
        let polymer = matches!(
            self,
            Self::ABS
                | Self::ASA
                | Self::Nylon
                | Self::PFTE
                | Self::PVC
                | Self::Polycarbonate
                | Self::Polyethylene
                | Self::Polypropylene
        );
        match p {
            Process::CNCMilling | Process::CNCTurning => true,
            Process::FFF | Process::PolymerInjectionMolding | Process::SLA | Process::SLS => {
                polymer
            }
            _ => !polymer,
        }
    }
}
#[derive(Debug, Clone, Serialize, Deserialize, PartialEq)]
pub struct CustomMaterial {
    pub id: u64,
    pub name: String,
    pub co2e_per_kg: f64,
    pub most_resembling_material: Material,
    pub density: f64,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum Process {
    CNCMilling,
    CNCTurning,
    #[serde(rename = "DirectedEnergyDeposition")]
    DED,
    #[serde(rename = "FDM")]
    FFF,
    LPBF,
    MetalBinderJetting,
    PolymerInjectionMolding,
    #[serde(rename = "StereoLithography")]
    SLA,
    #[serde(rename = "SelectiveLaserSintering")]
    SLS,
    SheetMetalFabrication,
}
impl Process {
    pub fn category(self) -> &'static str {
        match self {
            Self::CNCMilling | Self::CNCTurning | Self::SheetMetalFabrication => "Subtractive",
            Self::PolymerInjectionMolding => "Injection",
            _ => "Additive",
        }
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct Stock {
    pub x: f64,
    pub y: f64,
    pub z: f64,
    pub radius: f64,
    pub length: f64,
    pub billet_adjustment: f64,
}
impl Stock {
    pub fn from_body(body: &cw_brep::BRepBody) -> Self {
        let bounds = body.bounding_box();
        Self::new([
            bounds.max.x - bounds.min.x,
            bounds.max.y - bounds.min.y,
            bounds.max.z - bounds.min.z,
        ])
    }
    pub fn new(dimensions: [f64; 3]) -> Self {
        let [x, y, z] = dimensions.map(|n| format!("{n:.2}").parse().unwrap_or(n));
        Self {
            x,
            y,
            z,
            radius: 0.,
            length: 0.,
            billet_adjustment: 1.,
        }
    }
    pub fn turning(mut self, axis: char) -> Self {
        let (length, diameter) = match axis.to_ascii_lowercase() {
            'x' => (self.x, self.y.max(self.z)),
            'y' => (self.y, self.x.max(self.z)),
            _ => (self.z, self.x.max(self.y)),
        };
        self.length = length;
        self.radius = diameter / 2.;
        self
    }
    pub fn manual(
        mut self,
        dimensions: [f64; 3],
        radius: Option<f64>,
        length: Option<f64>,
    ) -> Self {
        for (old, new) in [&mut self.x, &mut self.y, &mut self.z]
            .into_iter()
            .zip(dimensions)
        {
            if new > *old {
                *old = new;
                self.billet_adjustment = 0.;
            }
        }
        if let Some(r) = radius {
            self.radius = r;
            self.billet_adjustment = 0.;
        }
        if let Some(l) = length {
            self.length = l;
            self.billet_adjustment = 0.;
        }
        self
    }
    pub fn volume(self) -> f64 {
        let a = self.billet_adjustment;
        if self.radius > 0. && self.length > 0. {
            std::f64::consts::PI * (self.radius + a / 2.).powi(2) * (self.length + a)
        } else {
            (self.x + a) * (self.y + a) * (self.z + a)
        }
    }
    pub fn billet_mass(
        self,
        mass: f64,
        volume: f64,
        override_volume: Option<f64>,
    ) -> DesignResult<f64> {
        if mass < 0. || volume < 0. {
            return Err(DesignError::bad_call("mass must be nonnegative"));
        }
        if mass == 0. || volume == 0. {
            return Ok(0.);
        }
        Ok(mass * override_volume.unwrap_or_else(|| self.volume()).max(volume) / volume)
    }
}

#[derive(Debug, Clone, Copy)]
pub struct Waste {
    pub buy_to_fly: f64,
    pub excess_kg: f64,
    pub percent: f64,
}
impl Waste {
    pub fn new(mass: f64, stock: f64) -> DesignResult<Self> {
        if mass <= 0. || stock < mass {
            return Err(DesignError::bad_call("invalid stock or final mass"));
        }
        Ok(Self {
            buy_to_fly: stock / mass,
            excess_kg: stock - mass,
            percent: (stock - mass) / stock * 100.,
        })
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Breakdown {
    pub manufacturing_process: Process,
    pub material_emissions: f64,
    pub processing_emissions: Option<f64>,
    pub transportation_emissions: Option<f64>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct Emissions {
    pub min_co2e_in_kgs: f64,
    pub max_co2e_in_kgs: f64,
    pub process_breakdowns: Vec<Breakdown>,
}
impl Emissions {
    pub fn recycle(&mut self, material: Material, process: Process, waste: Waste) -> Option<f64> {
        let (_, k) = material.factors()?;
        let row = self
            .process_breakdowns
            .iter_mut()
            .find(|row| row.manufacturing_process == process)?;
        let other = row.processing_emissions? + row.transportation_emissions?;
        row.material_emissions *= 1. - k * waste.percent / 100.;
        let total = other + row.material_emissions;
        self.min_co2e_in_kgs = total;
        self.max_co2e_in_kgs = total;
        Some(total)
    }
    pub fn custom_material(&mut self, custom: &CustomMaterial, volume: f64) {
        let amount = volume * custom.density / 1000. * custom.co2e_per_kg;
        if self.process_breakdowns.is_empty() {
            return;
        }
        let mut min = f64::INFINITY;
        let mut max = f64::NEG_INFINITY;
        for row in &mut self.process_breakdowns {
            min = min.min(row.material_emissions);
            max = max.max(row.material_emissions);
            row.material_emissions = amount;
        }
        self.min_co2e_in_kgs += amount - min;
        self.max_co2e_in_kgs += amount - max;
    }
    pub fn add_stock_milling(&mut self, stock: &Self) -> Option<f64> {
        let amount = stock
            .process_breakdowns
            .iter()
            .find(|row| row.manufacturing_process == Process::CNCMilling)?
            .processing_emissions?;
        for row in &mut self.process_breakdowns {
            *row.processing_emissions.get_or_insert(0.) += amount;
        }
        self.min_co2e_in_kgs += amount;
        self.max_co2e_in_kgs += amount;
        Some(amount)
    }
}

pub mod exchange;
pub mod history;

#[cfg(test)]
mod tests {
    use super::{history::*, *};
    use crate::Design;
    use cw_brep::{OrientedBoundingBox3D, TemporaryBRepManager};
    use cw_math::{Point3, Vector3};

    fn sample(mass: f64, time: &str) -> Lookup {
        Lookup {
            quantity: Quantity {
                mass_in_kgs: mass,
                material: Material::Steel,
                manufacturing_type: Some("Subtractive".into()),
                manufacturing_region: Some("Europe".into()),
                manufacturing_process: Some(Process::CNCMilling),
                bounding_box: Some(Stock::new([2., 3., 4.])),
                final_volume_in_cm3: Some(24.),
                custom_material: None,
                billet_volume_ovr: None,
                is_energy_recycled: false,
            },
            computed_fields: Computed {
                billet_mass_in_kgs: Some(2.),
            },
            emissions: Emissions {
                min_co2e_in_kgs: 13.,
                max_co2e_in_kgs: 13.,
                process_breakdowns: vec![Breakdown {
                    manufacturing_process: Process::CNCMilling,
                    material_emissions: 10.,
                    processing_emissions: Some(2.),
                    transportation_emissions: Some(1.),
                }],
            },
            timestamp: time.into(),
            was_overriden: "[]".into(),
            body_fingerprint: None,
        }
    }
    #[test]
    fn measurements_follow_native_body_through_archive() {
        let mut d = Design::new_parametric();
        let bounds =
            OrientedBoundingBox3D::create(Point3::ORIGIN, Vector3::X, Vector3::Y, 2., 3., 4.)
                .unwrap();
        let body = TemporaryBRepManager::get().create_box(&bounds).unwrap();
        let feature = d.add_imported_body(&body).unwrap();
        let key = d.feature_bodies(feature).unwrap()[0];
        let sample1 = sample(1., "1970-01-01T00:00:01Z");
        append(&mut d, key, &vec![sample1.clone(); 499], 2.).unwrap();
        let n = migrate(
            &mut d,
            [
                (key, sample(3., "1970-01-01T00:00:04Z")),
                (key, sample1),
                (key, sample(2., "1970-01-01T00:00:03Z")),
            ],
            5.,
        )
        .unwrap();
        assert_eq!(n, 2);
        let archive = crate::document::export_f3d_bytes(&d).unwrap();
        let d = crate::document::import_f3d_bytes(&archive).unwrap();
        let key = d.component_bodies(d.root_component_key()).unwrap()[0];
        let rows = history(&d, key).unwrap();
        assert_eq!(rows.len(), 501);
        assert_eq!(rows[499].quantity.mass_in_kgs, 2.);
        assert_eq!(rows[500].quantity.mass_in_kgs, 3.);
        assert_eq!(
            d.attributes(&crate::attributes::AttributeTarget::Body(key))
                .unwrap()
                .len(),
            2
        );
    }
    #[test]
    fn stock_and_emissions() {
        let stock = Stock::new([2.001, 3., 4.]);
        assert_eq!(stock.volume(), 60.);
        assert_eq!(stock.billet_mass(2., 24., None).unwrap(), 5.);
        assert_eq!(stock.billet_mass(2., 24., Some(1.)).unwrap(), 2.);
        assert!(stock.billet_mass(0., -1., None).is_err());
        assert_eq!(
            stock.turning('x').volume(),
            std::f64::consts::PI * 6.25 * 3.
        );
        assert_eq!(stock.manual([3., 1., 1.], None, None).volume(), 36.);
        assert_eq!(Material::identify("Steel, Stainless 304"), Material::Steel);
        assert!(!Material::Steel.supports(Process::FFF));
        assert!(Material::ABS.supports(Process::FFF));
        let mut row = sample(1., "").emissions;
        assert_eq!(
            row.recycle(
                Material::Steel,
                Process::CNCMilling,
                Waste::new(1., 2.).unwrap()
            ),
            Some(9.5)
        );
        row.custom_material(
            &CustomMaterial {
                id: 1,
                name: "a".into(),
                density: 2.,
                co2e_per_kg: 1.,
                most_resembling_material: Material::Steel,
            },
            500.,
        );
        assert_eq!(row.max_co2e_in_kgs, 4.);
        assert_eq!(row.min_co2e_in_kgs, 4.);
    }
}
