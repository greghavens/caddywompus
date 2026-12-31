//! The process material library: the document's materials and their packagings, edited as a
//! draft and put back into the nesting asset in one undoable step.
//!
//! A material's id follows its thickness (`<name> - <thickness>mm`) until it is entered by
//! hand. A material or packaging that a source, a study or a nest uses cannot be deleted.
//! Putting the draft back carries a changed id, name or size to everything that uses it, and
//! the nests whose material or packaging changed are out of date.

use super::model::{
    DocumentPackaging, MaterialNesting, NestMaterial, NestingAsset, PackagingEntry, StudyRecord,
    random_color,
};
use std::f64::consts::PI;

/// The material types the library offers beside those in use.
pub const MATERIAL_TYPES: [&str; 3] = ["Generic", "Kevlar", "Glassfiber"];
/// The categories the library offers beside those in use.
pub const CATEGORIES: [&str; 4] = ["Misc", "Metal", "Wood", "Composite"];
/// The least length, width and thickness (mm), and the least density.
const LEAST: f64 = 0.001;
/// The least cost of a sheet.
pub const LEAST_COST: f64 = 0.01;

/// A material of the draft with its packagings.
#[derive(Clone, Debug, PartialEq)]
pub struct LibraryMaterial {
    /// The id it has in the document (`None`: added in the library).
    original: Option<String>,
    /// The material, as edited.
    pub material: NestMaterial,
    /// Its packagings, as edited.
    pub packagings: Vec<LibraryPackaging>,
}

/// A packaging of the draft.
#[derive(Clone, Debug, PartialEq)]
pub struct LibraryPackaging {
    /// Its place among the document's packagings (`None`: added in the library).
    original: Option<usize>,
    /// The packaging, as edited; its material is the one it is listed under.
    pub packaging: DocumentPackaging,
}

/// The materials and packagings of a document, being edited.
#[derive(Clone, Debug)]
pub struct MaterialLibrary {
    /// The materials in document order.
    pub materials: Vec<LibraryMaterial>,
    /// The document the draft was taken from.
    base: NestingAsset,
    /// That document, set up for nesting; its label counters run on in the draft.
    asset: NestingAsset,
}

impl MaterialLibrary {
    /// The library of a document. A document not yet set up for nesting shows its default
    /// stock, and a material without the nesting extension is given one.
    #[must_use]
    pub fn new(base: &NestingAsset) -> Self {
        let mut asset = base.clone();
        asset.initialize();
        let materials = asset
            .materials
            .iter()
            .map(|m| LibraryMaterial {
                original: Some(m.id.clone()),
                material: NestMaterial {
                    nesting: Some(m.nesting.unwrap_or_default()),
                    ..m.clone()
                },
                packagings: asset
                    .packagings
                    .iter()
                    .enumerate()
                    .filter(|(_, p)| p.material_id == m.id)
                    .map(|(i, p)| LibraryPackaging {
                        original: Some(i),
                        packaging: p.clone(),
                    })
                    .collect(),
            })
            .collect();
        Self {
            materials,
            base: base.clone(),
            asset,
        }
    }

    /// Adds a material of the default type and thickness, named `Material.<n>`, with a
    /// default packaging; returns its place.
    pub fn add_material(&mut self) -> usize {
        let mut material = NestMaterial::new_default();
        material.details.label = self.asset.next_label("MAGMatMaterial", "Material");
        material.details.color = Some(random_color());
        material.update_id();
        self.materials.push(LibraryMaterial {
            original: None,
            material,
            packagings: Vec::new(),
        });
        let index = self.materials.len() - 1;
        self.add_packaging(index);
        self.materials[index].packagings[0].packaging.is_active = true;
        index
    }

    /// Adds a packaging of the default size, not active, to a material; returns its place.
    pub fn add_packaging(&mut self, material: usize) -> usize {
        let packaging = DocumentPackaging {
            name: self.asset.next_label("MAGMatPackaging", "Packaging"),
            material_id: String::new(),
            length: super::model::DEFAULT_PACKAGING.0,
            width: super::model::DEFAULT_PACKAGING.1,
            is_active: false,
            cost: super::model::DEFAULT_PACKAGING_COST,
            remnant_value: 0.0,
            details: Default::default(),
        };
        let list = &mut self.materials[material].packagings;
        list.push(LibraryPackaging {
            original: None,
            packaging,
        });
        list.len() - 1
    }

    /// Adds a copy of a material with its packagings at the end of the library; returns its
    /// place. The copy's id is the material's with `(Copy)`, or `(Copy 2)` and so on, and its
    /// colour a new one.
    pub fn copy_material(&mut self, material: &LibraryMaterial) -> usize {
        let mut copy = material.clone();
        copy.original = None;
        let id = &material.material.id;
        let taken = |id: &str| self.materials.iter().any(|m| m.material.id == *id);
        let mut name = format!("{id} (Copy)");
        let mut n = 2;
        while taken(&name) {
            name = format!("{id} (Copy {n})");
            n += 1;
        }
        copy.material.id = name;
        copy.material.details.color = Some(random_color());
        for p in &mut copy.packagings {
            p.original = None;
            p.packaging.name = self.asset.next_label("MAGMatPackaging", "Packaging");
        }
        self.materials.push(copy);
        self.materials.len() - 1
    }

    /// Copies a packaging to the end of a material's packagings; returns its place.
    pub fn copy_packaging(&mut self, packaging: &DocumentPackaging, material: usize) -> usize {
        let mut copy = packaging.clone();
        copy.name = self.asset.next_label("MAGMatPackaging", "Packaging");
        let list = &mut self.materials[material].packagings;
        list.push(LibraryPackaging {
            original: None,
            packaging: copy,
        });
        list.len() - 1
    }

    /// Whether nothing uses the material: no source or nest is of it, and none of its
    /// packagings is in use.
    #[must_use]
    pub fn material_deletable(&self, material: usize) -> bool {
        let m = &self.materials[material];
        let Some(id) = &m.original else {
            return true;
        };
        !self.asset.sources.iter().any(|s| s.material_id == *id)
            && !nests(&self.asset.studies).any(|n| n.material_id == *id)
            && (0..m.packagings.len()).all(|p| self.packaging_deletable(material, p))
    }

    /// Whether no study or nest uses the packaging.
    #[must_use]
    pub fn packaging_deletable(&self, material: usize, packaging: usize) -> bool {
        let Some(i) = self.materials[material].packagings[packaging].original else {
            return true;
        };
        let p = &self.asset.packagings[i];
        let is_it = |e: &PackagingEntry| e.name == p.name && e.material_id == p.material_id;
        !self.asset.studies.iter().any(|s| {
            s.packagings.iter().any(is_it) || s.nests.iter().any(|n| n.packagings.iter().any(is_it))
        })
    }

    /// Deletes a material with its packagings; false when it is in use.
    pub fn delete_material(&mut self, material: usize) -> bool {
        let free = self.material_deletable(material);
        if free {
            self.materials.remove(material);
        }
        free
    }

    /// Deletes a packaging; false when it is in use.
    pub fn delete_packaging(&mut self, material: usize, packaging: usize) -> bool {
        let free = self.packaging_deletable(material, packaging);
        if free {
            self.materials[material].packagings.remove(packaging);
        }
        free
    }

    /// Why the library cannot be put back (`None`: it can).
    #[must_use]
    pub fn invalid(&self) -> Option<String> {
        for (i, m) in self.materials.iter().enumerate() {
            let id = &m.material.id;
            if id.is_empty() {
                return Some("every material needs an id".into());
            }
            if m.material.material_type.is_empty() {
                return Some(format!("{id}: enter a material"));
            }
            if self.materials[..i].iter().any(|o| o.material.id == *id) {
                return Some(format!("{id}: another material has this id"));
            }
            if !at_least(m.material.thickness, LEAST) {
                return Some(format!("{id}: the thickness must be above zero"));
            }
            if !at_least(m.material.details.density, LEAST) {
                return Some(format!("{id}: the density must be above zero"));
            }
            if let Some(reason) = m.material.nesting.and_then(|n| nesting_error(&n)) {
                return Some(format!("{id}: {reason}"));
            }
            for (j, p) in m.packagings.iter().enumerate() {
                let p = &p.packaging;
                let name = &p.name;
                if name.is_empty() {
                    return Some(format!("{id}: every packaging needs a name"));
                }
                if m.packagings[..j].iter().any(|o| o.packaging.name == *name) {
                    return Some(format!("{id}: two packagings are named {name}"));
                }
                if !at_least(p.length, LEAST) || !at_least(p.width, LEAST) {
                    return Some(format!("{name}: the length and width must be above zero"));
                }
                if !at_least(p.cost, LEAST) {
                    return Some(format!("{name}: the cost must be above zero"));
                }
                let d = &p.details;
                if [d.left_trim, d.right_trim, d.top_trim, d.bottom_trim]
                    .iter()
                    .any(|t| !at_least(*t, 0.0))
                {
                    return Some(format!("{name}: a trim cannot be below zero"));
                }
            }
        }
        None
    }
}

fn at_least(v: f64, least: f64) -> bool {
    v.is_finite() && v >= least
}

fn nests(studies: &[StudyRecord]) -> impl Iterator<Item = &super::model::NestRecord> {
    studies.iter().flat_map(|s| &s.nests)
}

/// What is wrong with a material's nesting parameters (`None`: nothing).
fn nesting_error(n: &MaterialNesting) -> Option<&'static str> {
    if !at_least(n.frame_width, 0.0) || !at_least(n.item_separation, 0.0) {
        return Some("the frame width and item separation cannot be below zero");
    }
    if !at_least(n.max_deviation, -LEAST) || n.max_deviation > PI + LEAST {
        return Some("the deviation must be between 0 and 180 degrees");
    }
    if n.deviation_increment > n.max_deviation + LEAST {
        return Some("the increment cannot be more than the deviation");
    }
    if n.max_deviation > LEAST && n.deviation_increment < LEAST {
        return Some("a deviation needs an increment above 0");
    }
    None
}

/// Whether two packagings give a nest the same stock.
fn same_stock(a: &DocumentPackaging, b: &DocumentPackaging) -> bool {
    let of = |p: &DocumentPackaging| {
        let d = &p.details;
        (
            [p.length, p.width, p.cost, p.remnant_value],
            [d.left_trim, d.right_trim, d.top_trim, d.bottom_trim],
            d.form,
        )
    };
    of(a) == of(b)
}

impl NestingAsset {
    /// Puts an edited material library back in one undoable step: the materials and
    /// packagings become the library's, sources, studies and nests follow the ids, names and
    /// sizes that changed, and the nests whose material or packaging changed are out of date.
    ///
    /// # Errors
    /// The library is invalid (see [`MaterialLibrary::invalid`]), or the document's nesting
    /// changed since the library was taken from it.
    pub fn set_library(&mut self, library: &MaterialLibrary) -> Result<(), String> {
        if let Some(reason) = library.invalid() {
            return Err(reason);
        }
        if library.base != *self {
            return Err("the document's nesting changed while the library was open".into());
        }
        if !self.manufacture_ready {
            // the default stock the library shows, not another
            self.materials.clone_from(&library.asset.materials);
            self.packagings.clone_from(&library.asset.packagings);
            self.manufacture_ready = true;
        }
        self.transact_materials("Process Material Library", |asset| {
            asset.put_library(library);
            Some(())
        })
        .ok_or_else(|| "the material library could not be changed".into())
    }

    fn put_library(&mut self, library: &MaterialLibrary) {
        self.label_counters
            .clone_from(&library.asset.label_counters);
        // each packaging that was there, with what it became; added ones go last
        let mut kept: Vec<(usize, DocumentPackaging)> = Vec::new();
        let mut added = Vec::new();
        for m in &library.materials {
            for p in &m.packagings {
                let packaging = DocumentPackaging {
                    material_id: m.material.id.clone(),
                    ..p.packaging.clone()
                };
                match p.original {
                    Some(i) => kept.push((i, packaging)),
                    None => added.push(packaging),
                }
            }
        }
        kept.sort_by_key(|(i, _)| *i);
        let old_materials = &library.asset.materials;
        let old_packagings = &library.asset.packagings;
        let material_of = |id: &str| {
            library
                .materials
                .iter()
                .find(|m| m.original.as_deref() == Some(id))
                .map(|m| &m.material)
        };
        let packaging_of = |name: &str, material: &str| {
            let i = old_packagings
                .iter()
                .position(|p| p.name == name && p.material_id == material)?;
            let (_, new) = kept.iter().find(|(k, _)| *k == i)?;
            Some((&old_packagings[i], new))
        };
        for source in &mut self.sources {
            if let Some(m) = material_of(&source.material_id) {
                source.material_id.clone_from(&m.id);
            }
        }
        // whether an entry's stock changed
        let follow = |entry: &mut PackagingEntry| {
            let Some((old, new)) = packaging_of(&entry.name, &entry.material_id) else {
                return false;
            };
            entry.name.clone_from(&new.name);
            entry.material_id.clone_from(&new.material_id);
            entry.length = new.length;
            entry.width = new.width;
            !same_stock(old, new)
        };
        for study in &mut self.studies {
            study.packagings.iter_mut().for_each(|p| {
                follow(p);
            });
            for (name, material) in &mut study.ignored_packagings {
                if let Some((_, new)) = packaging_of(name, material) {
                    name.clone_from(&new.name);
                    material.clone_from(&new.material_id);
                }
            }
            for nest in &mut study.nests {
                for p in &mut nest.packagings {
                    nest.out_of_date |= follow(p);
                }
                if let Some(new) = material_of(&nest.material_id) {
                    let old = old_materials.iter().find(|m| m.id == nest.material_id);
                    nest.out_of_date |= old.is_none_or(|old| {
                        old.thickness != new.thickness || old.nesting != new.nesting
                    });
                    nest.material_id.clone_from(&new.id);
                }
            }
        }
        self.materials = library
            .materials
            .iter()
            .map(|m| m.material.clone())
            .collect();
        self.packagings = kept.into_iter().map(|(_, p)| p).chain(added).collect();
    }
}

#[cfg(test)]
mod tests {
    use super::super::model::{NestSource, SourceKind};
    use super::*;

    /// Two 1200 × 400 mm parts of a 2 mm steel in a study, not calculated.
    fn asset() -> NestingAsset {
        let mut a = NestingAsset::default();
        a.initialize();
        let mut steel = NestMaterial {
            material_type: "Steel".into(),
            thickness: 2.0,
            ..NestMaterial::new_default()
        };
        steel.update_id();
        a.add_material(steel);
        a.sources.push(NestSource {
            label: String::new(),
            url: "p".into(),
            occurrence: None,
            data_file: None,
            material_id: "Steel - 2mm".into(),
            kind: SourceKind::Body,
            outline: vec![(0., 0.), (1200., 0.), (1200., 400.), (0., 400.)],
            segments: Vec::new(),
            quantity: 2,
            grain: 0.0,
        });
        a.create_study_with(true, |s| {
            s.props.insert("jobQuantity".into(), 1.);
        })
        .unwrap();
        a
    }

    fn steel(l: &mut MaterialLibrary) -> &mut LibraryMaterial {
        l.materials
            .iter_mut()
            .find(|m| m.material.material_type == "Steel")
            .unwrap()
    }

    #[test]
    fn a_new_document_has_a_default_stock() {
        let l = MaterialLibrary::new(&NestingAsset::default());
        assert_eq!(l.materials.len(), 1);
        let m = &l.materials[0];
        assert_eq!(m.material.id, "Generic - 0.5mm");
        assert_eq!(m.material.details.category, "Metal");
        let n = m.material.nesting.unwrap();
        assert_eq!((n.frame_width, n.item_separation), (10., 5.));
        assert!(n.double_sided && n.grain_90 && n.grain_180 && n.grain_270);
        let p = &m.packagings[0].packaging;
        assert_eq!(p.name, "Packaging.1");
        assert_eq!((p.length, p.width, p.cost), (1000., 500., 1.));
        assert!(p.is_active);
        // put back as it was shown, colour included
        let mut a = NestingAsset::default();
        let l = MaterialLibrary::new(&a);
        a.set_library(&l).unwrap();
        assert!(a.manufacture_ready);
        assert_eq!(a.materials[0], l.materials[0].material);
        assert_eq!(a.packagings.len(), 1);
        // a library of the document as it was before cannot be put back
        assert!(a.set_library(&l).is_err());
    }

    #[test]
    fn a_larger_sheet_defined_in_the_library_takes_the_part() {
        let mut a = asset();
        // the default 1000 × 500 mm sheet is too small
        assert_ne!(a.generate_study(0).error, "");
        let mut l = MaterialLibrary::new(&a);
        let sheet = &mut steel(&mut l).packagings[0].packaging;
        sheet.length = 2500.;
        sheet.width = 1250.;
        sheet.cost = 90.;
        a.set_library(&l).unwrap();
        let nest = &a.studies[0].nests[0];
        assert!(nest.out_of_date);
        assert_eq!(nest.packagings[0].length, 2500.);
        assert_eq!(a.studies[0].packagings[0].width, 1250.);
        assert_eq!(a.generate_study(0).error, "");
        let sheets = &a.studies[0].nests[0].sheets;
        assert_eq!((sheets.len(), sheets[0].quantity), (1, 1));
        assert_eq!(sheets[0].items.len(), 2);
        assert_eq!(sheets[0].upper, (2500., 1250., 2.));
        assert_eq!(sheets[0].total_cost(), 90.);
        // undoing puts the sheet it was back
        assert!(a.undo() && a.undo());
        assert_eq!(a.packagings[1].length, 1000.);
        assert_eq!(a.studies[0].nests[0].packagings[0].length, 1000.);
    }

    #[test]
    fn parts_keep_the_trim_or_the_frame_whichever_is_more() {
        let mut a = asset();
        let mut l = MaterialLibrary::new(&a);
        let m = steel(&mut l);
        m.material.nesting.as_mut().unwrap().frame_width = 10.;
        let p = &mut m.packagings[0].packaging;
        (p.length, p.width) = (1300., 1000.);
        // 25 beyond the edge on the left; the 4 at the bottom is within the frame
        p.details.left_trim = 25.;
        p.details.bottom_trim = 4.;
        a.set_library(&l).unwrap();
        assert_eq!(a.generate_study(0).error, "");
        let items = &a.studies[0].nests[0].sheets[0].items;
        let least = |f: fn(&super::super::model::PlacedItem) -> f64| {
            items.iter().map(f).fold(f64::MAX, f64::min)
        };
        assert!((least(|i| i.position.0) - 25.).abs() < 0.01, "{items:?}");
        assert!((least(|i| i.position.1) - 10.).abs() < 0.01, "{items:?}");
        // a trim that leaves too little room: 1300 - 25 - 80 < 1200
        let mut l = MaterialLibrary::new(&a);
        steel(&mut l).packagings[0].packaging.details.right_trim = 80.;
        a.set_library(&l).unwrap();
        assert!(a.studies[0].nests[0].out_of_date);
        assert_ne!(a.generate_study(0).error, "");
    }

    #[test]
    fn what_uses_a_material_or_packaging_follows_its_new_name() {
        let mut a = asset();
        a.studies[0].nests[0].out_of_date = false;
        let mut l = MaterialLibrary::new(&a);
        let m = steel(&mut l);
        m.material.id = "Plate stock".into();
        m.material.details.id_customized = true;
        m.packagings[0].packaging.name = "Big".into();
        // an id entered by hand no longer follows the material
        m.material.update_id();
        assert_eq!(m.material.id, "Plate stock");
        a.set_library(&l).unwrap();
        assert_eq!(a.sources[0].material_id, "Plate stock");
        let study = &a.studies[0];
        let nest = &study.nests[0];
        assert_eq!(nest.material_id, "Plate stock");
        // a name alone does not put a nest out of date
        assert!(!nest.out_of_date);
        for p in [&study.packagings[0], &nest.packagings[0]] {
            assert_eq!(
                (p.name.as_str(), p.material_id.as_str()),
                ("Big", "Plate stock")
            );
        }
        let mut l = MaterialLibrary::new(&a);
        steel(&mut l)
            .material
            .nesting
            .as_mut()
            .unwrap()
            .item_separation = 8.;
        a.set_library(&l).unwrap();
        assert!(a.studies[0].nests[0].out_of_date);
        assert!(a.undo() && a.undo());
        assert_eq!(a.sources[0].material_id, "Steel - 2mm");
        assert!(a.material("Steel - 2mm").is_some() && a.material("Plate stock").is_none());
    }

    #[test]
    fn materials_and_packagings_are_added_copied_and_deleted_unless_used() {
        let mut a = asset();
        let mut l = MaterialLibrary::new(&a);
        // the default stock and the steel took two numbers of each
        let new = l.add_material();
        assert_eq!(l.materials[new].material.id, "Material.3 - 0.5mm");
        assert_eq!(l.materials[new].packagings[0].packaging.name, "Packaging.3");
        assert!(l.materials[new].packagings[0].packaging.is_active);
        l.materials[new].material.thickness = 3.0;
        l.materials[new].material.update_id();
        assert_eq!(l.materials[new].material.id, "Material.3 - 3mm");
        let p = l.add_packaging(new);
        assert_eq!(l.materials[new].packagings[p].packaging.name, "Packaging.4");
        assert!(!l.materials[new].packagings[p].packaging.is_active);
        let original = l.materials[new].clone();
        let copy = l.copy_material(&original);
        assert_eq!(l.materials[copy].material.id, "Material.3 - 3mm (Copy)");
        assert_eq!(l.materials[copy].packagings.len(), 2);
        let again = l.copy_material(&original);
        assert_eq!(l.materials[again].material.id, "Material.3 - 3mm (Copy 2)");
        let sheet = l.materials[1].packagings[0].packaging.clone();
        l.copy_packaging(&sheet, new);
        assert_eq!(l.materials[new].packagings.len(), 3);
        // the study uses the steel and its sheet, nothing the rest
        assert!(!l.delete_material(1) && !l.delete_packaging(1, 0));
        assert!(l.delete_packaging(new, p));
        assert!(l.delete_material(again) && l.delete_material(0));
        assert_eq!(l.invalid(), None);
        a.set_library(&l).unwrap();
        let ids: Vec<&str> = a.materials.iter().map(|m| m.id.as_str()).collect();
        assert_eq!(
            ids,
            ["Steel - 2mm", "Material.3 - 3mm", "Material.3 - 3mm (Copy)"]
        );
        assert!(
            a.packagings
                .iter()
                .all(|p| ids.contains(&p.material_id.as_str()))
        );
        // the numbers given in the library are spent
        assert_eq!(MaterialLibrary::new(&a).add_material(), 3);
        assert_eq!(a.next_label("MAGMatPackaging", "Packaging"), "Packaging.10");
    }

    #[test]
    fn a_library_with_a_wrong_value_is_not_put_back() {
        let a = asset();
        let wrong = |edit: fn(&mut LibraryMaterial)| {
            let mut l = MaterialLibrary::new(&a);
            edit(steel(&mut l));
            let mut b = a.clone();
            let refused = b.set_library(&l).is_err();
            assert_eq!(b, a);
            refused
        };
        assert!(!MaterialLibrary::new(&a).invalid().is_some());
        assert!(wrong(|m| m.material.id.clear()));
        assert!(wrong(|m| m.material.id = "Generic - 0.5mm".into()));
        assert!(wrong(|m| m.material.material_type.clear()));
        assert!(wrong(|m| m.material.thickness = 0.));
        assert!(wrong(|m| m.material.details.density = 0.));
        assert!(wrong(|m| m.packagings[0].packaging.name.clear()));
        assert!(wrong(|m| m.packagings[0].packaging.length = 0.));
        assert!(wrong(|m| m.packagings[0].packaging.width = f64::NAN));
        assert!(wrong(|m| m.packagings[0].packaging.cost = 0.));
        assert!(wrong(|m| m.packagings[0].packaging.details.top_trim = -1.));
        let nesting = |deviation: f64, increment: f64| {
            nesting_error(&MaterialNesting {
                max_deviation: deviation.to_radians(),
                deviation_increment: increment.to_radians(),
                ..Default::default()
            })
            .is_some()
        };
        assert!(!nesting(0., 0.) && !nesting(10., 2.) && !nesting(180., 180.));
        assert!(nesting(190., 2.) && nesting(10., 20.) && nesting(10., 0.));
    }
}
