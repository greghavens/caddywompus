//! Local B-Rep handoff to a desktop simulation receiver.
use crate::{
    formats::acis,
    neutron::{BodyGeometry, LocalDesign},
};
use std::{
    collections::BTreeSet,
    fs,
    io::Write,
    path::{Path, PathBuf},
};

/// Local simulation target.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Product {
    /// Flow analysis.
    Cfd,
    /// Flow model assessment.
    Assessment,
    /// Molding insight.
    Insight,
    /// Molding adviser.
    Adviser,
}
impl Product {
    /// Product selector passed to the molding receiver.
    pub fn selector(self) -> Option<u32> {
        match self {
            Self::Insight => Some(0),
            Self::Adviser => Some(1),
            _ => None,
        }
    }
}

/// An installation reported by the local host.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Installation {
    /// Registry version key.
    pub key: String,
    /// Product year from the file version.
    pub year: u32,
    /// Installation directory.
    pub directory: PathBuf,
}

/// Select a CFD installation by versioned command key, accepting both key styles.
pub fn cfd_installation(installed: &[Installation], key: &str) -> Option<Installation> {
    let suffix = key.strip_prefix("CFD")?;
    let digits = if let Some(v) = suffix.strip_prefix('v') {
        if v.len() != 2 {
            return None;
        }
        v
    } else {
        if suffix.len() != 4 {
            return None;
        }
        suffix
    };
    if !digits.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    installed.iter().find(|i| i.key == key).cloned()
}

/// Latest supported molding installation, keeping the first key on a year tie.
pub fn latest_molding(installed: &[Installation], minimum: u32) -> Option<&Installation> {
    installed
        .iter()
        .filter(|i| i.year >= minimum)
        .min_by_key(|i| (std::cmp::Reverse(i.year), &i.key))
}

/// The stage that failed during handoff.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Failure {
    /// No B-Rep geometry.
    NoGeometry,
    /// The receiver is not installed.
    Unavailable,
    /// A required entry point is absent.
    MissingExport,
    /// Receiver busy before export.
    Busy,
    /// Application path refused.
    ApplicationPath,
    /// Could not prepare or write the geometry.
    Save,
    /// The receiver became busy during export.
    BusyAfterSave,
    /// The receiver refused the import.
    Import,
}

/// A host-provided local receiver. All calls are synchronous.
pub trait Receiver {
    /// Test whether the appropriate plug-in is available.
    fn available(&self, product: Product) -> bool;
    /// Readiness check, called before export and again before import.
    fn ready(&mut self, selector: Option<u32>) -> Result<bool, Failure>;
    /// Supply the molding application's executable.
    fn set_application_path(&mut self, path: &Path) -> Result<bool, Failure>;
    /// Producer, product and version. The return flag is advisory.
    fn product_information(
        &mut self,
        fields: [&str; 3],
        selector: Option<u32>,
    ) -> Result<bool, Failure>;
    /// Import the geometry while the temporary file exists. CFD receives a material XML document.
    fn import(
        &mut self,
        product: Product,
        document: &Path,
        geometry: &Path,
        materials: Option<&str>,
    ) -> Result<bool, Failure>;
}

fn snapshot(design: &LocalDesign) -> Result<(String, String), Failure> {
    if design.components.is_empty() {
        return Err(Failure::NoGeometry);
    }
    let mut bodies = Vec::new();
    let mut paths = Vec::new();
    let mut seen = BTreeSet::new();
    let mut xml = String::from("<Styles>");
    for occurrence in design.body_occurrences(true) {
        let component = &design.components[occurrence.component];
        let body = &component.bodies[occurrence.body];
        let BodyGeometry::Brep(geometry) = &body.geometry else {
            continue;
        };
        if geometry.faces().is_empty() {
            continue;
        }
        let mut b = geometry.as_ref().clone();
        if occurrence.world != cw_math::Matrix4::IDENTITY {
            cw_brep::TemporaryBRepManager::get()
                .transform(Some(&mut b), Some(occurrence.world))
                .map_err(|_| Failure::Save)?;
        }
        let mut owner = 0;
        let mut path = Vec::new();
        for index in occurrence.path {
            let instance = &design.components[owner].occurrences[index];
            path.push(instance.name.as_str());
            owner = instance.component;
        }
        paths.push(path.join("+"));
        bodies.push(b);
        if let Some(m) = body
            .physical_material
            .as_ref()
            .or(component.physical_material.as_ref())
        {
            let id = if m.id.is_empty() { &m.name } else { &m.id };
            if seen.insert(id) {
                let name = xml::escape::escape_str_attribute(id);
                xml.push_str(&format!(r#"<Style InternalName="{name}" EditFlag="0" Density="{}" YoungsModulus="{}" PoissonsRatio="{}" YieldStrength="{}" UltimateTensileStrength="{}" ThermalConductivity="{}" LinearExpansion="{}" SpecificHeat="{}" WeldmentMaterial="0"/>"#,m.density,m.youngs_modulus,m.poissons_ratio,m.yield_strength,m.ultimate_tensile_strength,m.thermal_conductivity,m.linear_expansion,m.specific_heat));
            }
        }
    }
    if bodies.is_empty() {
        return Err(Failure::NoGeometry);
    }
    xml.push_str("</Styles>");
    Ok((
        acis::simulation_smt(&bodies, &paths).map_err(|_| Failure::Save)?,
        xml,
    ))
}

#[derive(Default)]
struct Temporary {
    directory: Option<PathBuf>,
    geometry: Option<PathBuf>,
}
impl Drop for Temporary {
    fn drop(&mut self) {
        if let Some(p) = &self.geometry {
            let _ = fs::remove_file(p);
        }
        if let Some(d) = &self.directory {
            let _ = fs::remove_dir(d);
        }
    }
}

/// Transfer a design to an installed receiver. A saved design uses its sibling SMT path.
/// Existing files are never replaced. The host adapts native paths to the receiver ABI.
pub fn transfer(
    design: &LocalDesign,
    document: &Path,
    product: Product,
    application: Option<&Path>,
    information: [&str; 3],
    receiver: &mut dyn Receiver,
) -> Result<(), Failure> {
    if !receiver.available(product) {
        return Err(Failure::Unavailable);
    }
    let selector = product.selector();
    if !receiver.ready(selector)? {
        return Err(Failure::Busy);
    }
    if selector.is_some()
        && !receiver.set_application_path(application.ok_or(Failure::ApplicationPath)?)?
    {
        return Err(Failure::ApplicationPath);
    }
    let (data, xml) = snapshot(design)?;
    let mut temp = Temporary::default();
    let doc = if document.as_os_str().is_empty() {
        let dir = std::env::temp_dir().join(uuid::Uuid::new_v4().to_string());
        fs::create_dir(&dir).map_err(|_| Failure::Save)?;
        let path = dir.join("model.f3d");
        temp.directory = Some(dir);
        path
    } else {
        document.to_owned()
    };
    let path = doc.with_extension("smt");
    let mut file = fs::File::create_new(&path).map_err(|_| Failure::Save)?;
    temp.geometry = Some(path.clone());
    file.write_all(data.as_bytes()).map_err(|_| Failure::Save)?;
    drop(file);
    receiver.product_information(information, selector)?;
    if !receiver.ready(selector)? {
        return Err(Failure::BusyAfterSave);
    }
    if !receiver.import(
        product,
        &doc,
        &path,
        selector.is_none().then_some(xml.as_str()),
    )? {
        return Err(Failure::Import);
    }
    Ok(())
}
