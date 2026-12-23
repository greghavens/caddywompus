//! `atf_processor_extension_data` (§5.2): the processor's extension type ids and the
//! proto3 payloads of face-segment boundaries, AEC source types and material set usages.

use cw_math::Matrix4;

use super::proto::{Reader, Writer};
use crate::atf::extension::ExtensionData;
use crate::error::{Result, TranslatorError};

/// `FlattenedAECDomainInfoExtensionData::kExtensionData_AECDomainSourceType` (mixed case
/// as stored).
pub const AEC_DOMAIN_SOURCE_TYPE: &str = "620AE48A-82C0-4924-A7b4-D228A708F551";
/// `ProcessorExtensionDataTypeIds::kExtensionData_EnableASMDeepCopy`.
pub const ENABLE_ASM_DEEP_COPY: &str = "1B6368C8-95C0-488F-B2B9-F43D1AB212C2";
/// `ProcessorExtensionDataTypeIds::kExtensionData_GeometricSetChild`.
pub const GEOMETRIC_SET_CHILD: &str = "2D7832C4-F5C2-45A0-9DAE-584034995F15";
/// `ProcessorExtensionDataTypeIds::kExtensionData_ObjectIsModified`.
pub const OBJECT_IS_MODIFIED: &str = "D9AB161A-FB49-4BB8-9959-135D3517FF7A";
/// `TighterToleranceLowerBoundExtensionData::kExtensionData_TighterToleranceLowerBoundSupport`.
pub const TIGHTER_TOLERANCE_LOWER_BOUND_SUPPORT: &str = "F9C0335A-F687-44DE-8966-C4B6A9136D56";
/// `FaceSegmentBoundaryExtensionDataTypeIdDefinition::PlaneFaceSegmentBoundaryTypeId`.
pub const PLANE_FACE_SEGMENT_BOUNDARY: &str = "C5CF904D-D9EE-4B17-9FFD-189E196C0945";
/// `MaterialSetUsageExtensionData::MaterialLayerSetUsage::TypeId`.
pub const MATERIAL_LAYER_SET_USAGE: &str = "28993057-A441-42C4-B9A6-66DB83BA9DAB";
/// `MaterialSetUsageExtensionData::MaterialProfileSetUsage::TypeId`.
pub const MATERIAL_PROFILE_SET_USAGE: &str = "28245822-F7C5-47F6-82CE-0C2EF09CD002";
/// The phantom-object extension data (version 2).
pub const PHANTOM_OBJECT: &str = "26C45EC8-C6DA-4836-90A9-C50421B25686";
/// The face-delta map from data ids to persistent ids.
pub const FACE_DELTA_PERSISTENT_ID_MAP: &str = "DF592103-ECD0-4312-A2CC-2E527358641E";

/// `FaceSegmentBoundaryData`: a boundary kind and its vertex indices.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct FaceSegmentBoundaryData {
    /// `faceSegmentBoundaryType` (`FaceSegmentBoundaryTypeEnum`).
    pub boundary_type: i32,
    /// `vertexIndexVector.vertexIndex`.
    pub vertex_indices: Vec<u32>,
}

impl FaceSegmentBoundaryData {
    /// `AddVertexIndex`.
    pub fn add_vertex_index(&mut self, index: u32) {
        self.vertex_indices.push(index);
    }

    fn encode(&self) -> Vec<u8> {
        let mut w = Writer::new();
        w.int32(1, self.boundary_type);
        let mut v = Writer::new();
        v.packed_uint(
            1,
            &self
                .vertex_indices
                .iter()
                .map(|&i| u64::from(i))
                .collect::<Vec<_>>(),
        );
        w.message(2, &v.finish());
        w.finish()
    }

    fn decode(b: &[u8]) -> Result<Self> {
        let mut out = Self::default();
        for (f, v) in Reader::new(b).fields()? {
            match f {
                1 => out.boundary_type = v.as_i32()?,
                2 => {
                    for (g, x) in Reader::new(v.as_bytes()?).fields()? {
                        if g == 1 {
                            for i in x.as_packed_u64()? {
                                out.vertex_indices.push(
                                    u32::try_from(i)
                                        .map_err(|_| TranslatorError::parse("vertex index"))?,
                                );
                            }
                        }
                    }
                }
                _ => {}
            }
        }
        Ok(out)
    }
}

/// `FaceSegmentBoundaryDataSet`.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct FaceSegmentBoundaryDataSet {
    /// The boundaries.
    pub boundaries: Vec<FaceSegmentBoundaryData>,
}

impl FaceSegmentBoundaryDataSet {
    /// `Add`.
    pub fn add(&mut self, b: FaceSegmentBoundaryData) {
        self.boundaries.push(b);
    }

    /// `At`.
    #[must_use]
    pub fn at(&self, i: usize) -> Option<&FaceSegmentBoundaryData> {
        self.boundaries.get(i)
    }

    fn encode(&self) -> Vec<u8> {
        let mut w = Writer::new();
        for b in &self.boundaries {
            w.message(1, &b.encode());
        }
        w.finish()
    }

    fn decode(b: &[u8]) -> Result<Self> {
        let mut out = Self::default();
        for (f, v) in Reader::new(b).fields()? {
            if f == 1 {
                out.boundaries
                    .push(FaceSegmentBoundaryData::decode(v.as_bytes()?)?);
            }
        }
        Ok(out)
    }
}

/// `FaceSegmentIndexToBoundariesMap`: face-segment index → boundary set (the plane
/// face-segment boundary extension).
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct FaceSegmentIndexToBoundariesMap {
    /// Entries in key order.
    pub entries: std::collections::BTreeMap<u32, FaceSegmentBoundaryDataSet>,
}

impl ExtensionData for FaceSegmentIndexToBoundariesMap {
    const TYPE_ID: &'static str = PLANE_FACE_SEGMENT_BOUNDARY;

    fn to_bytes(&self) -> Vec<u8> {
        let mut w = Writer::new();
        for (k, set) in &self.entries {
            let mut e = Writer::new();
            e.uint(1, u64::from(*k));
            e.message(2, &set.encode());
            w.message(1, &e.finish());
        }
        w.finish()
    }

    fn from_bytes(bytes: &[u8]) -> Result<Self> {
        let mut out = Self::default();
        for (f, v) in Reader::new(bytes).fields()? {
            if f != 1 {
                continue;
            }
            let mut key = 0u32;
            let mut set = FaceSegmentBoundaryDataSet::default();
            for (g, x) in Reader::new(v.as_bytes()?).fields()? {
                match g {
                    1 => {
                        key = u32::try_from(x.as_u64()?)
                            .map_err(|_| TranslatorError::parse("map key"))?
                    }
                    2 => set = FaceSegmentBoundaryDataSet::decode(x.as_bytes()?)?,
                    _ => {}
                }
            }
            out.entries.insert(key, set);
        }
        Ok(out)
    }
}

/// `AECSourceTypeExtensionData`: a list of (first, second) string pairs.
#[derive(Clone, Debug, Default, PartialEq, Eq)]
pub struct AecSourceTypeExtensionData {
    /// `sourceTypeList`.
    pub source_types: Vec<(String, String)>,
}

impl AecSourceTypeExtensionData {
    /// `AddSourceType`.
    pub fn add_source_type(&mut self, first: impl Into<String>, second: impl Into<String>) {
        self.source_types.push((first.into(), second.into()));
    }
}

impl ExtensionData for AecSourceTypeExtensionData {
    const TYPE_ID: &'static str = AEC_DOMAIN_SOURCE_TYPE;

    fn to_bytes(&self) -> Vec<u8> {
        let mut w = Writer::new();
        for (a, b) in &self.source_types {
            let mut p = Writer::new();
            p.string(1, a);
            p.string(2, b);
            w.message(1, &p.finish());
        }
        w.finish()
    }

    fn from_bytes(bytes: &[u8]) -> Result<Self> {
        let mut out = Self::default();
        for (f, v) in Reader::new(bytes).fields()? {
            if f != 1 {
                continue;
            }
            let (mut a, mut b) = (String::new(), String::new());
            for (g, x) in Reader::new(v.as_bytes()?).fields()? {
                match g {
                    1 => a = x.as_str()?.to_string(),
                    2 => b = x.as_str()?.to_string(),
                    _ => {}
                }
            }
            out.source_types.push((a, b));
        }
        Ok(out)
    }
}

/// `MaterialLayerSetUsage` (fields 1–7).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MaterialLayerSetUsage {
    /// `materialId`.
    pub material_id: String,
    /// `layerSetDirection`.
    pub layer_set_direction: u32,
    /// `positiveDirectionSense`.
    pub positive_direction_sense: bool,
    /// `offsetFromReferenceLine`.
    pub offset_from_reference_line: f64,
    /// `layerSetBaseTransform`: 16 doubles, row-major.
    pub layer_set_base_transform: Vec<f64>,
    /// `referenceExtent` (optional).
    pub reference_extent: Option<f64>,
    /// `materialUsageId`.
    pub material_usage_id: String,
}

impl ExtensionData for MaterialLayerSetUsage {
    const TYPE_ID: &'static str = MATERIAL_LAYER_SET_USAGE;

    fn to_bytes(&self) -> Vec<u8> {
        let mut w = Writer::new();
        w.string(1, &self.material_id);
        w.uint(2, u64::from(self.layer_set_direction));
        w.boolean(3, self.positive_direction_sense);
        w.double(4, self.offset_from_reference_line);
        w.packed_double(5, &self.layer_set_base_transform);
        if let Some(e) = self.reference_extent {
            w.double_always(6, e);
        }
        w.string(7, &self.material_usage_id);
        w.finish()
    }

    fn from_bytes(bytes: &[u8]) -> Result<Self> {
        let mut out = Self::default();
        for (f, v) in Reader::new(bytes).fields()? {
            match f {
                1 => out.material_id = v.as_str()?.to_string(),
                2 => out.layer_set_direction = v.as_u64()? as u32,
                3 => out.positive_direction_sense = v.as_bool()?,
                4 => out.offset_from_reference_line = v.as_f64()?,
                5 => out.layer_set_base_transform.extend(v.as_packed_f64()?),
                6 => out.reference_extent = Some(v.as_f64()?),
                7 => out.material_usage_id = v.as_str()?.to_string(),
                _ => {}
            }
        }
        Ok(out)
    }

    fn transform_by(&mut self, m: &Matrix4) {
        if self.layer_set_base_transform.len() == 16 {
            let mut rows = [[0.0; 4]; 4];
            for (i, v) in self.layer_set_base_transform.iter().enumerate() {
                rows[i / 4][i % 4] = *v;
            }
            let t = crate::atf::model::mul(m, &Matrix4::from_rows(rows));
            self.layer_set_base_transform = t.m.iter().flatten().copied().collect();
        }
    }
}

/// `MaterialProfileSetUsage` (fields 1–4).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct MaterialProfileSetUsage {
    /// `materialId`.
    pub material_id: String,
    /// `cardinalPoint` (optional).
    pub cardinal_point: Option<i32>,
    /// `referenceExtent` (optional).
    pub reference_extent: Option<f64>,
    /// `materialUsageId`.
    pub material_usage_id: String,
}

impl ExtensionData for MaterialProfileSetUsage {
    const TYPE_ID: &'static str = MATERIAL_PROFILE_SET_USAGE;

    fn to_bytes(&self) -> Vec<u8> {
        let mut w = Writer::new();
        w.string(1, &self.material_id);
        if let Some(c) = self.cardinal_point {
            w.int32_always(2, c);
        }
        if let Some(e) = self.reference_extent {
            w.double_always(3, e);
        }
        w.string(4, &self.material_usage_id);
        w.finish()
    }

    fn from_bytes(bytes: &[u8]) -> Result<Self> {
        let mut out = Self::default();
        for (f, v) in Reader::new(bytes).fields()? {
            match f {
                1 => out.material_id = v.as_str()?.to_string(),
                2 => out.cardinal_point = Some(v.as_i32()?),
                3 => out.reference_extent = Some(v.as_f64()?),
                4 => out.material_usage_id = v.as_str()?.to_string(),
                _ => {}
            }
        }
        Ok(out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn face_segment_map_round_trip_and_bytes() {
        let mut set = FaceSegmentBoundaryDataSet::default();
        let mut b = FaceSegmentBoundaryData {
            boundary_type: 1,
            ..Default::default()
        };
        b.add_vertex_index(0);
        b.add_vertex_index(2);
        set.add(b);
        let mut m = FaceSegmentIndexToBoundariesMap::default();
        m.entries.insert(3, set);
        let bytes = m.to_bytes();
        // entry{key=3, set{boundary{type=1, vec{packed [0,2]}}}}
        assert_eq!(
            bytes,
            vec![
                0x0a, 0x0e, 0x08, 0x03, 0x12, 0x0a, 0x0a, 0x08, 0x08, 0x01, 0x12, 0x04, 0x0a, 0x02,
                0x00, 0x02
            ]
        );
        let back = FaceSegmentIndexToBoundariesMap::from_bytes(&bytes).unwrap();
        assert_eq!(back, m);
        let c = m.to_content();
        assert!(c.is(PLANE_FACE_SEGMENT_BOUNDARY));
        assert_eq!(
            FaceSegmentIndexToBoundariesMap::from_content(&c).unwrap(),
            m
        );
    }

    #[test]
    fn material_usages_keep_optional_presence() {
        let u = MaterialProfileSetUsage {
            material_id: "steel".into(),
            cardinal_point: Some(0),
            reference_extent: None,
            material_usage_id: "u1".into(),
        };
        let back = MaterialProfileSetUsage::from_bytes(&u.to_bytes()).unwrap();
        assert_eq!(back.cardinal_point, Some(0));
        assert_eq!(back.reference_extent, None);
        let mut l = MaterialLayerSetUsage {
            layer_set_base_transform: Matrix4::IDENTITY.m.iter().flatten().copied().collect(),
            reference_extent: Some(0.0),
            ..Default::default()
        };
        l.transform_by(&Matrix4::from_translation(cw_math::Vector3::new(
            1.0, 2.0, 3.0,
        )));
        assert_eq!(l.layer_set_base_transform[3], 1.0);
        let back = MaterialLayerSetUsage::from_bytes(&l.to_bytes()).unwrap();
        assert_eq!(back, l);
        let mut a = AecSourceTypeExtensionData::default();
        a.add_source_type("IfcWall", "Revit");
        assert_eq!(
            AecSourceTypeExtensionData::from_bytes(&a.to_bytes()).unwrap(),
            a
        );
    }
}
