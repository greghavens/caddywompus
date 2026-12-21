//! The small XML data files of spec section 8: the name-to-id side-cars
//! (`VisualMaterials.xml`, `PhysicalMaterials.xml`, `SimFatigueMaterials.xml`), the local
//! material records (`LocalMaterialRecords.xml`), the library-version history
//! (`MaterialLibraryHistory.xml`, read by the migrator in section 9) and the material-dump
//! fixture format (`v1.fusionmaterial.xml`, section 8.5).
//!
//! Encoding variants in the wild (§8.1–§8.6): UTF-16LE with BOM and an XML declaration
//! (visual), UTF-16LE with BOM and no declaration (physical), ASCII with CRLF (history,
//! simulation fatigue), UTF-8 with BOM (local records), UTF-8 (material dump). [`decode_input`]
//! normalises all of them to UTF-8 before [`crate::xmlmini::parse_document`].
//!
//! Name lookup in the native code compares wide code units and then length, preserving case
//! and spaces; the Rust maps here are exact-match and keep document order, which is the
//! observable part of that ordering for these files.

use crate::error::{MaterialsError, Result};
use crate::xmlmini::{self, Node};

/// Normalise the section 8 encodings to UTF-8: a UTF-16LE/BE BOM (`FF FE` / `FE FF`) makes
/// the whole file decode from UTF-16; anything else is passed through (UTF-8 with or without
/// BOM, or ASCII). An odd-length or malformed UTF-16 body is an error.
pub fn decode_input(data: &[u8]) -> Result<Vec<u8>> {
    let (big_endian, body) = if data.starts_with(&[0xff, 0xfe]) {
        (false, &data[2..])
    } else if data.starts_with(&[0xfe, 0xff]) {
        (true, &data[2..])
    } else {
        return Ok(data.to_vec());
    };
    if body.len() % 2 != 0 {
        return Err(MaterialsError::XmlCar(
            "UTF-16 side-car has an odd number of bytes after the BOM".into(),
        ));
    }
    let units: Vec<u16> = body
        .chunks(2)
        .map(|pair| {
            if big_endian {
                u16::from_be_bytes([pair[0], pair[1]])
            } else {
                u16::from_le_bytes([pair[0], pair[1]])
            }
        })
        .collect();
    let mut out = String::with_capacity(units.len());
    let mut unit_pos = 0usize;
    for r in char::decode_utf16(units) {
        match r {
            Ok(c) => {
                out.push(c);
                // A non-BMP character came from a surrogate pair (two code units); a BMP
                // character came from a single unit.
                unit_pos += if c as u32 > 0xFFFF { 2 } else { 1 };
            }
            Err(_) => {
                return Err(MaterialsError::XmlCar(format!(
                    "UTF-16 side-car has an unpaired surrogate at code unit {unit_pos}"
                )));
            }
        }
    }
    Ok(out.into_bytes())
}

/// Parse a whole side-car into its root element, decoding the encoding first.
fn parse_car(data: &[u8], expected_root: &str) -> Result<Node> {
    let decoded = decode_input(data)?;
    let root = xmlmini::parse_document(&decoded)?;
    if root.name != expected_root {
        return Err(MaterialsError::XmlCar(format!(
            "expected root <{expected_root}>, found <{}>",
            root.name
        )));
    }
    Ok(root)
}

/// A name-to-`ProteinMaterialId` table in document order (§8.1, §8.2, §8.6). Several names
/// may share one id; an id may be empty (the `-none-` entry of §8.1). Lookup is exact and
/// case-sensitive; the first entry with the name wins (duplicate names do not occur in the
/// shipped files).
#[derive(Debug, Clone, PartialEq, Default)]
pub struct NameIdMap {
    entries: Vec<(String, String)>,
}

impl NameIdMap {
    /// Build a map directly from name/ID pairs, in the given order (the order `parse` keeps
    /// for document order). Lookup is exact and case-sensitive, and the first entry with a
    /// given name wins, as it does for parsed documents.
    #[must_use]
    pub fn from_entries(entries: impl IntoIterator<Item = (String, String)>) -> Self {
        Self {
            entries: entries.into_iter().collect(),
        }
    }

    /// Parse `<root><child Name="…" ProteinMaterialId="…" />…</root>` in any section 8
    /// encoding.
    pub fn parse(data: &[u8], root_name: &str, child_name: &str) -> Result<Self> {
        let root = parse_car(data, root_name)?;
        let mut entries = Vec::new();
        for child in root.children_named(child_name) {
            let name = child
                .attr("Name")
                .ok_or_else(|| missing_attr(child_name, "Name"))?;
            let id = child
                .attr("ProteinMaterialId")
                .ok_or_else(|| missing_attr(child_name, "ProteinMaterialId"))?;
            entries.push((name.to_string(), id.to_string()));
        }
        Ok(Self { entries })
    }

    /// The id for `name`, or `None` when the name is absent. An entry with an empty id is
    /// still a hit and returns `Some("")`.
    #[must_use]
    pub fn get(&self, name: &str) -> Option<&str> {
        self.entries
            .iter()
            .find(|(n, _)| n == name)
            .map(|(_, id)| id.as_str())
    }

    /// Number of entries (including empty-id entries).
    #[must_use]
    pub fn len(&self) -> usize {
        self.entries.len()
    }

    /// Whether the map holds no entries.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    /// The entries in document order.
    pub fn iter(&self) -> impl Iterator<Item = &(String, String)> {
        self.entries.iter()
    }
}

fn missing_attr(child: &str, attr: &str) -> MaterialsError {
    MaterialsError::XmlCar(format!("<{child}> is missing the {attr} attribute"))
}

/// §8.1 `VisualMaterials.xml`: `<VisualMaterials><VisualMaterial Name ProteinMaterialId />…`
pub fn parse_visual_materials(data: &[u8]) -> Result<NameIdMap> {
    NameIdMap::parse(data, "VisualMaterials", "VisualMaterial")
}

/// §8.2 `PhysicalMaterials.xml` and §8.6 `SimFatigueMaterials.xml`: the same schema
/// (`<PhysicalMaterials><PhysicalMaterial Name ProteinMaterialId />…`) in the UTF-16 and the
/// ASCII variant.
pub fn parse_physical_materials(data: &[u8]) -> Result<NameIdMap> {
    NameIdMap::parse(data, "PhysicalMaterials", "PhysicalMaterial")
}

/// One `<Material ID UUID Updated />` record of §8.3.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LocalMaterialRecord {
    /// The asset id (`ACADGen-…`, `Material-…`, `MaterialSim-…`, class-template names, …).
    pub id: String,
    /// Lowercase 8-4-4-4-12 GUID.
    pub uuid: String,
    /// The `Updated` flag; every shipped record carries `0`.
    pub updated: String,
}

/// §8.3 `LocalMaterialRecords.xml`: the ordered ID/UUID pairs of the local material records.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct LocalMaterialRecords {
    /// The root's `Updated` attribute.
    pub updated: String,
    /// The records in document order (the same order as `ReducedLibraryContent.xml`).
    pub records: Vec<LocalMaterialRecord>,
}

impl LocalMaterialRecords {
    /// Parse the file in any section 8 encoding.
    pub fn parse(data: &[u8]) -> Result<Self> {
        let root = parse_car(data, "LocalMaterials")?;
        let mut records = Vec::new();
        for child in root.children_named("Material") {
            let id = child
                .attr("ID")
                .ok_or_else(|| missing_attr("Material", "ID"))?;
            let uuid = child
                .attr("UUID")
                .ok_or_else(|| missing_attr("Material", "UUID"))?;
            let updated = child
                .attr("Updated")
                .ok_or_else(|| missing_attr("Material", "Updated"))?;
            records.push(LocalMaterialRecord {
                id: id.to_string(),
                uuid: uuid.to_string(),
                updated: updated.to_string(),
            });
        }
        Ok(Self {
            updated: root.attr("Updated").unwrap_or_default().to_string(),
            records,
        })
    }
}

/// §8.4 `MaterialLibraryHistory.xml`: the current version tag and the ordered legacy tags
/// that name the per-version material-library folders the migrator (§9) walks.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct MaterialLibraryHistory {
    /// The `Current` GUID (the version tag of the installed library, `5.0.0` in shipped
    /// content).
    pub current: String,
    /// The `Legacy` entries as `(ID, GUID)` in document order; IDs are 0-based.
    pub legacy: Vec<(String, String)>,
}

impl MaterialLibraryHistory {
    /// Parse the file. One legacy element in the shipped content uses single-quoted
    /// attributes; the reader is quote-agnostic.
    pub fn parse(data: &[u8]) -> Result<Self> {
        let root = parse_car(data, "MaterialLibraryHistory")?;
        let current = root
            .children_named("Current")
            .next()
            .and_then(|c| c.attr("GUID"))
            .ok_or_else(|| missing_attr("Current", "GUID"))?
            .to_string();
        let mut legacy = Vec::new();
        for child in root.children_named("Legacy") {
            let id = child
                .attr("ID")
                .ok_or_else(|| missing_attr("Legacy", "ID"))?;
            let guid = child
                .attr("GUID")
                .ok_or_else(|| missing_attr("Legacy", "GUID"))?;
            legacy.push((id.to_string(), guid.to_string()));
        }
        Ok(Self { current, legacy })
    }
}

/// §8.5 material dump: one `<PhysicalMaterial>` node with the ten settled attributes.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct DumpPhysicalMaterial {
    /// `Density` (Fusion internal units, kg/cm³).
    pub density: String,
    /// `LinearExpansion`.
    pub linear_expansion: String,
    /// `PhysicalMaterialName`.
    pub name: String,
    /// `PoissonsRatio`.
    pub poissons_ratio: String,
    /// `ProteinMaterialID` (`PrismMaterial-…` family).
    pub protein_material_id: String,
    /// `SpecificHeat`.
    pub specific_heat: String,
    /// `ThermalConductivity`.
    pub thermal_conductivity: String,
    /// `UltimateTensileStrength`.
    pub ultimate_tensile_strength: String,
    /// `YieldStrength`.
    pub yield_strength: String,
    /// `YoungsModulus`.
    pub youngs_modulus: String,
}

/// §8.5 material dump: one `<VisualMaterial>` node.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct DumpVisualMaterial {
    /// `ProteinMaterialID` (`Prism-…` family).
    pub protein_material_id: String,
    /// `ProteinMaterialScale`.
    pub scale: String,
    /// `Reflectance`.
    pub reflectance: String,
    /// `Roughness`.
    pub roughness: String,
    /// `VisualMaterialName`.
    pub name: String,
    /// `proteinMaterialRotation` (lower-case `p` in the file).
    pub rotation: String,
}

/// §8.5 material dump: one `<TextureMap>` node.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct DumpTextureMap {
    /// `ProjectionType` (`Automatic_ASM`, `Box`, `Planar`, `Spherical`, `Cylinderical`, …).
    pub projection_type: String,
}

/// §8.5 material dump: one `<BrepBody>` node.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct DumpBrepBody {
    /// `BodyName`.
    pub name: String,
    /// The physical-material node, when the body carries one.
    pub physical: Option<DumpPhysicalMaterial>,
    /// The visual-material node, when the body carries one.
    pub visual: Option<DumpVisualMaterial>,
    /// The texture-mapping node, when the body carries one.
    pub texture: Option<DumpTextureMap>,
}

/// §8.5 material dump: one `<Component>` node.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct DumpComponent {
    /// `ComponentName`.
    pub name: String,
    /// The brep bodies in document order.
    pub bodies: Vec<DumpBrepBody>,
}

/// §8.5 material dump: the whole `v1.fusionmaterial.xml` document.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct MaterialDump {
    /// The components in document order.
    pub components: Vec<DumpComponent>,
}

impl MaterialDump {
    /// Parse a material-dump document (`materialDumpRoot`). Exact element casing matters
    /// (§8.5): `PhysicalMaterial`, `VisualMaterial`, `TextureMap`, `proteinMaterialRotation`.
    pub fn parse(data: &[u8]) -> Result<Self> {
        let root = parse_car(data, "materialDumpRoot")?;
        let mut components = Vec::new();
        for component in root.children_named("Component") {
            let mut bodies = Vec::new();
            for body in component.children_named("BrepBody") {
                let physical =
                    body.children_named("PhysicalMaterial")
                        .next()
                        .map(|p| DumpPhysicalMaterial {
                            density: attr_or(p, "Density"),
                            linear_expansion: attr_or(p, "LinearExpansion"),
                            name: attr_or(p, "PhysicalMaterialName"),
                            poissons_ratio: attr_or(p, "PoissonsRatio"),
                            protein_material_id: attr_or(p, "ProteinMaterialID"),
                            specific_heat: attr_or(p, "SpecificHeat"),
                            thermal_conductivity: attr_or(p, "ThermalConductivity"),
                            ultimate_tensile_strength: attr_or(p, "UltimateTensileStrength"),
                            yield_strength: attr_or(p, "YieldStrength"),
                            youngs_modulus: attr_or(p, "YoungsModulus"),
                        });
                let visual =
                    body.children_named("VisualMaterial")
                        .next()
                        .map(|v| DumpVisualMaterial {
                            protein_material_id: attr_or(v, "ProteinMaterialID"),
                            scale: attr_or(v, "ProteinMaterialScale"),
                            reflectance: attr_or(v, "Reflectance"),
                            roughness: attr_or(v, "Roughness"),
                            name: attr_or(v, "VisualMaterialName"),
                            rotation: attr_or(v, "proteinMaterialRotation"),
                        });
                let texture = body
                    .children_named("TextureMap")
                    .next()
                    .map(|t| DumpTextureMap {
                        projection_type: attr_or(t, "ProjectionType"),
                    });
                bodies.push(DumpBrepBody {
                    name: attr_or(body, "BodyName"),
                    physical,
                    visual,
                    texture,
                });
            }
            components.push(DumpComponent {
                name: attr_or(component, "ComponentName"),
                bodies,
            });
        }
        Ok(Self { components })
    }
}

fn attr_or(node: &Node, key: &str) -> String {
    node.attr(key).unwrap_or_default().to_string()
}

/// The `GetVisualMaterialIDFromName` precedence (§8): the XML map is checked first; only a
/// miss populates the visual library and searches its map. An explicit empty id is still a
/// hit. A total miss yields the empty string, like the native getter.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct VisualNameLookup {
    /// The `VisualMaterials.xml` map (checked first).
    pub xml: NameIdMap,
    /// The visual-library map (checked second; populated on demand natively).
    pub library: NameIdMap,
}

impl VisualNameLookup {
    /// Resolve `name` to an appearance asset id: XML map first, then the library map; the
    /// empty string when neither holds the name.
    #[must_use]
    pub fn get(&self, name: &str) -> &str {
        if let Some(id) = self.xml.get(name) {
            return id;
        }
        self.library.get(name).unwrap_or("")
    }
}

/// The `GetPhysicalMaterialIDFromName` precedence (§8): the library map is checked first
/// (it is populated on the UI thread natively), then the XML map. A total miss yields the
/// empty string.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct PhysicalNameLookup {
    /// The physical-library map (checked first).
    pub library: NameIdMap,
    /// The `PhysicalMaterials.xml` map (checked second).
    pub xml: NameIdMap,
}

impl PhysicalNameLookup {
    /// Resolve `name` to a physical-material id: library map first, then the XML map; the
    /// empty string when neither holds the name.
    #[must_use]
    pub fn get(&self, name: &str) -> &str {
        if let Some(id) = self.library.get(name) {
            return id;
        }
        self.xml.get(name).unwrap_or("")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn map_from(xml: &str) -> NameIdMap {
        NameIdMap::parse(xml.as_bytes(), "VisualMaterials", "VisualMaterial").unwrap()
    }

    #[test]
    fn decodes_utf16_with_and_without_bom() {
        let mut le = vec![0xff, 0xfe];
        for u in "<a x='1'/>".encode_utf16() {
            le.extend_from_slice(&u.to_le_bytes());
        }
        assert_eq!(decode_input(&le).unwrap(), b"<a x='1'/>");
        let mut be = vec![0xfe, 0xff];
        for u in "<a/>".encode_utf16() {
            be.extend_from_slice(&u.to_be_bytes());
        }
        assert_eq!(decode_input(&be).unwrap(), b"<a/>");
        // Passthrough for UTF-8/ASCII.
        assert_eq!(decode_input(b"<a/>").unwrap(), b"<a/>");
        // Odd UTF-16 body is an error.
        let odd = vec![0xff, 0xfe, b'<'];
        assert!(decode_input(&odd).is_err());
    }

    #[test]
    fn unpaired_surrogates_are_a_decode_error() {
        // A lone high surrogate (U+D83D) followed by a BMP unit, with no low surrogate to
        // pair with. The body is an even number of bytes so it passes the length check.
        let lone_high = vec![0xff, 0xfe, 0x3d, 0xd8, 0x3e, 0x3e];
        assert!(matches!(
            decode_input(&lone_high),
            Err(MaterialsError::XmlCar(_))
        ));
        // A lone low surrogate (U+DC00) with no high surrogate before it.
        let lone_low = vec![0xff, 0xfe, 0x00, 0xdc, 0x3e, 0x3e];
        assert!(decode_input(&lone_low).is_err());
        // A well-formed surrogate pair (U+1F600) still decodes.
        let mut pair = vec![0xff, 0xfe];
        for u in "\u{1F600}".encode_utf16() {
            pair.extend_from_slice(&u.to_le_bytes());
        }
        assert_eq!(decode_input(&pair).unwrap(), "\u{1F600}".as_bytes());
    }

    #[test]
    fn name_id_map_keeps_order_case_and_spaces() {
        let xml = r#"<VisualMaterials>
  <VisualMaterial Name="Mixed Case Name" ProteinMaterialId="Paint-001" />
  <VisualMaterial Name="lowercase" ProteinMaterialId="Generic" />
  <VisualMaterial Name="-none-" ProteinMaterialId="" />
</VisualMaterials>"#;
        let map = map_from(xml);
        assert_eq!(map.len(), 3);
        assert_eq!(map.get("Mixed Case Name"), Some("Paint-001"));
        assert_eq!(map.get("lowercase"), Some("Generic"));
        // An explicit empty id is still a hit.
        assert_eq!(map.get("-none-"), Some(""));
        assert_eq!(map.get("MISSING"), None);
        // Case matters.
        assert_eq!(map.get("Mixed case name"), None);
    }

    #[test]
    fn name_id_map_builds_directly_from_pairs() {
        // Populating a live map without going through XML keeps the same lookup semantics.
        let map = NameIdMap::from_entries([
            ("Mixed Case Name".to_string(), "Paint-001".to_string()),
            ("Mixed Case Name".to_string(), "Duplicate".to_string()),
            ("-none-".to_string(), String::new()),
        ]);
        assert_eq!(map.len(), 3);
        // The first entry with a name wins, as for parsed documents.
        assert_eq!(map.get("Mixed Case Name"), Some("Paint-001"));
        // An explicit empty id is still a hit.
        assert_eq!(map.get("-none-"), Some(""));
        assert_eq!(map.get("MISSING"), None);
        // Iteration keeps construction order.
        let pairs: Vec<&(String, String)> = map.iter().collect();
        assert_eq!(pairs[2].0, "-none-");
    }

    #[test]
    fn visual_lookup_prefers_the_xml_map() {
        let xml = NameIdMap::parse(
            br#"<VisualMaterials><VisualMaterial Name="Shared" ProteinMaterialId="XmlId" /></VisualMaterials>"#,
            "VisualMaterials",
            "VisualMaterial",
        )
        .unwrap();
        let library = NameIdMap::parse(
            br#"<VisualMaterials><VisualMaterial Name="Shared" ProteinMaterialId="LibId" /><VisualMaterial Name="OnlyInLibrary" ProteinMaterialId="LibOnly" /></VisualMaterials>"#,
            "VisualMaterials",
            "VisualMaterial",
        )
        .unwrap();
        let lookup = VisualNameLookup { xml, library };
        // Name present in both: the XML map wins.
        assert_eq!(lookup.get("Shared"), "XmlId");
        // Name only in the library map: the fallback finds it.
        assert_eq!(lookup.get("OnlyInLibrary"), "LibOnly");
        // Total miss: empty string.
        assert_eq!(lookup.get("Nowhere"), "");
    }

    #[test]
    fn physical_lookup_prefers_the_library_map() {
        let library = NameIdMap::parse(
            br#"<PhysicalMaterials><PhysicalMaterial Name="Shared" ProteinMaterialId="LibId" /></PhysicalMaterials>"#,
            "PhysicalMaterials",
            "PhysicalMaterial",
        )
        .unwrap();
        let xml = NameIdMap::parse(
            br#"<PhysicalMaterials><PhysicalMaterial Name="Shared" ProteinMaterialId="XmlId" /></PhysicalMaterials>"#,
            "PhysicalMaterials",
            "PhysicalMaterial",
        )
        .unwrap();
        let lookup = PhysicalNameLookup { library, xml };
        // Name present in both: the library map wins (opposite precedence to visual).
        assert_eq!(lookup.get("Shared"), "LibId");
        assert_eq!(lookup.get("Nowhere"), "");
    }

    #[test]
    fn empty_xml_id_is_a_hit_and_shadows_the_library() {
        let xml = NameIdMap::parse(
            br#"<VisualMaterials><VisualMaterial Name="None" ProteinMaterialId="" /></VisualMaterials>"#,
            "VisualMaterials",
            "VisualMaterial",
        )
        .unwrap();
        let library = NameIdMap::parse(
            br#"<VisualMaterials><VisualMaterial Name="None" ProteinMaterialId="LibId" /></VisualMaterials>"#,
            "VisualMaterials",
            "VisualMaterial",
        )
        .unwrap();
        let lookup = VisualNameLookup { xml, library };
        // The empty id in the first map is still a hit: no fall-through.
        assert_eq!(lookup.get("None"), "");
    }

    #[test]
    fn local_records_and_history_parse() {
        let records = LocalMaterialRecords::parse(
            br#"<LocalMaterials Updated="0">
  <Material ID="ACADGen-082" UUID="a75ebeda-6075-41fa-8337-48999b076724" Updated="0" />
</LocalMaterials>"#,
        )
        .unwrap();
        assert_eq!(records.updated, "0");
        assert_eq!(records.records.len(), 1);
        assert_eq!(records.records[0].id, "ACADGen-082");

        // One element with single-quoted attributes (§8.4).
        let history = MaterialLibraryHistory::parse(
            br#"<MaterialLibraryHistory>
  <Current GUID="5.0.0"/>
  <Legacy ID='0' GUID="16021701"/>
  <Legacy ID="1" GUID="231204-fy26-1.2.3"/>
</MaterialLibraryHistory>"#,
        )
        .unwrap();
        assert_eq!(history.current, "5.0.0");
        assert_eq!(history.legacy.len(), 2);
        assert_eq!(history.legacy[0], ("0".into(), "16021701".into()));
    }

    #[test]
    fn material_dump_parses_the_fixture_shape() {
        let xml = br#"<?xml version="1.0" encoding="UTF-8" standalone="no" ?>
<materialDumpRoot>
  <Component ComponentName="C1">
    <BrepBody BodyName="Body1">
      <PhysicalMaterial Density="0.007866" LinearExpansion="0.0000205" PhysicalMaterialName="M" PoissonsRatio="0.31" ProteinMaterialID="PrismMaterial-003" SpecificHeat="3800000" ThermalConductivity="11500" UltimateTensileStrength="3400000" YieldStrength="1250000" YoungsModulus="970000000"/>
      <VisualMaterial ProteinMaterialID="Prism-003" ProteinMaterialScale="1" Reflectance="0.06027" Roughness="0.547723" VisualMaterialName="V" proteinMaterialRotation="0"/>
      <TextureMap ProjectionType="Automatic_ASM"/>
    </BrepBody>
  </Component>
</materialDumpRoot>"#;
        let dump = MaterialDump::parse(xml).unwrap();
        assert_eq!(dump.components.len(), 1);
        let body = &dump.components[0].bodies[0];
        assert_eq!(body.name, "Body1");
        let physical = body.physical.as_ref().unwrap();
        assert_eq!(physical.density, "0.007866");
        assert_eq!(physical.protein_material_id, "PrismMaterial-003");
        let visual = body.visual.as_ref().unwrap();
        assert_eq!(visual.protein_material_id, "Prism-003");
        assert_eq!(visual.rotation, "0");
        assert_eq!(
            body.texture.as_ref().unwrap().projection_type,
            "Automatic_ASM"
        );
    }

    #[test]
    fn wrong_root_is_rejected() {
        assert!(
            NameIdMap::parse(b"<PhysicalMaterials/>", "VisualMaterials", "VisualMaterial").is_err()
        );
        assert!(parse_car(b"<MaterialLibraryHistory/>", "MaterialLibraryHistory").is_ok());
    }
}
