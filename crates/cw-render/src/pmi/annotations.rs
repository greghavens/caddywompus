//! `PMIAnnotation`, the imported PMI classes and the `PMIAnnotations` collections.

use super::notes::{HoleNoteData, HoleThreadNoteInput, LeaderNoteData, PmiGeometryHost};
use super::values::{
    GeometricValue, GeometricValueTolerance, PmiSettings, automatic_annotation_size,
};
use crate::enums::{
    FeatureHealthState, HoleType, PmiAngleRelatorType, PmiDatumModifierType, PmiDatumTargetType,
    PmiLaySymbolType, PmiSurfaceTextureParameterType, PmiSurfaceTextureStandardType,
    PmiSurfaceTextureType, PmiType,
};
use crate::error::{ApiError, ApiResult};
use crate::host::EntityRef;

/// Id of a PMI annotation.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct PmiId(pub u64);

/// `PMIRoughness`.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct PmiRoughness {
    /// `hasValue`.
    pub has_value: bool,
    length: f64,
    value: f64,
    parameter_type: i32,
    is_maximum: bool,
}

impl PmiRoughness {
    /// A roughness with a value.
    #[must_use]
    pub const fn new(
        length: f64,
        value: f64,
        parameter_type: PmiSurfaceTextureParameterType,
        is_maximum: bool,
    ) -> Self {
        Self {
            has_value: true,
            length,
            value,
            parameter_type: parameter_type as i32,
            is_maximum,
        }
    }

    /// `length` (cm), 0 without a value.
    #[must_use]
    pub fn length(&self) -> f64 {
        if self.has_value { self.length } else { 0.0 }
    }

    /// `value`, 0 without a value.
    #[must_use]
    pub fn value(&self) -> f64 {
        if self.has_value { self.value } else { 0.0 }
    }

    /// `parameterType`, the first type without a value.
    #[must_use]
    pub fn parameter_type(&self) -> PmiSurfaceTextureParameterType {
        let v = if self.has_value {
            self.parameter_type
        } else {
            0
        };
        PmiSurfaceTextureParameterType::from_value(v)
            .unwrap_or(PmiSurfaceTextureParameterType::ALL[0])
    }

    /// `isMaximum`, false without a value.
    #[must_use]
    pub const fn is_maximum(&self) -> bool {
        self.has_value && self.is_maximum
    }
}

/// `PMIImportedSurfaceTexture` data.
#[derive(Clone, Debug, PartialEq)]
#[allow(clippy::struct_excessive_bools)]
pub struct SurfaceTexture {
    /// `surfaceTextureType`.
    pub surface_texture_type: PmiSurfaceTextureType,
    /// `standard`.
    pub standard: PmiSurfaceTextureStandardType,
    /// `hasRoughness`.
    pub has_roughness: bool,
    /// Roughness (µm).
    pub roughness: f64,
    /// `hasRoughnessLimits`.
    pub has_roughness_limits: bool,
    /// Minimum roughness (µm).
    pub minimum_roughness: f64,
    /// Maximum roughness (µm).
    pub maximum_roughness: f64,
    /// `laySymbolType`.
    pub lay_symbol_type: PmiLaySymbolType,
    /// `hasProcessingAllowance`.
    pub has_processing_allowance: bool,
    /// Processing allowance (cm).
    pub processing_allowance: f64,
    /// `hasProcessingAllowanceTolerances`.
    pub has_processing_allowance_tolerances: bool,
    /// Lower processing allowance tolerance (cm).
    pub processing_allowance_lower_tolerance: f64,
    /// Upper processing allowance tolerance (cm).
    pub processing_allowance_upper_tolerance: f64,
    /// `machineMethod`.
    pub machine_method: String,
    /// `isModifier`.
    pub is_modifier: bool,
    /// `cutoff`.
    pub cutoff: PmiRoughness,
    /// `secondaryRoughness`.
    pub secondary_roughness: PmiRoughness,
    /// `tertiaryRoughness`.
    pub tertiary_roughness: PmiRoughness,
    /// `waviness`.
    pub waviness: PmiRoughness,
}

fn guarded(flag: bool, v: f64, what: &'static str) -> ApiResult<f64> {
    if flag {
        Ok(v)
    } else {
        Err(ApiError::bad_call(what))
    }
}

impl SurfaceTexture {
    /// `roughness` (µm).
    ///
    /// # Errors
    /// Code 3 without `hasRoughness`.
    pub fn roughness(&self) -> ApiResult<f64> {
        guarded(
            self.has_roughness,
            self.roughness,
            "the surface texture has no roughness",
        )
    }

    /// `minimumRoughness` (µm).
    ///
    /// # Errors
    /// Code 3 without `hasRoughnessLimits`.
    pub fn minimum_roughness(&self) -> ApiResult<f64> {
        guarded(
            self.has_roughness_limits,
            self.minimum_roughness,
            "the surface texture has no roughness limits",
        )
    }

    /// `maximumRoughness` (µm).
    ///
    /// # Errors
    /// Code 3 without `hasRoughnessLimits`.
    pub fn maximum_roughness(&self) -> ApiResult<f64> {
        guarded(
            self.has_roughness_limits,
            self.maximum_roughness,
            "the surface texture has no roughness limits",
        )
    }

    /// `processingAllowance`.
    ///
    /// # Errors
    /// Code 3 without `hasProcessingAllowance`.
    pub fn processing_allowance(&self) -> ApiResult<f64> {
        guarded(
            self.has_processing_allowance,
            self.processing_allowance,
            "the surface texture has no processing allowance",
        )
    }

    /// `processingAllowanceLowerTolerance`.
    ///
    /// # Errors
    /// Code 3 without `hasProcessingAllowanceTolerances`.
    pub fn processing_allowance_lower_tolerance(&self) -> ApiResult<f64> {
        guarded(
            self.has_processing_allowance_tolerances,
            self.processing_allowance_lower_tolerance,
            "the surface texture has no processing allowance tolerances",
        )
    }

    /// `processingAllowanceUpperTolerance`.
    ///
    /// # Errors
    /// Code 3 without `hasProcessingAllowanceTolerances`.
    pub fn processing_allowance_upper_tolerance(&self) -> ApiResult<f64> {
        guarded(
            self.has_processing_allowance_tolerances,
            self.processing_allowance_upper_tolerance,
            "the surface texture has no processing allowance tolerances",
        )
    }
}

/// `PMIDatumModifier`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DatumModifier {
    /// `type`.
    pub modifier_type: PmiDatumModifierType,
    /// `hasValue`.
    pub has_value: bool,
    value: f64,
}

impl DatumModifier {
    /// A modifier.
    #[must_use]
    pub const fn new(modifier_type: PmiDatumModifierType, value: Option<f64>) -> Self {
        match value {
            Some(v) => Self {
                modifier_type,
                has_value: true,
                value: v,
            },
            None => Self {
                modifier_type,
                has_value: false,
                value: 0.0,
            },
        }
    }

    /// `value`, 0 without a value.
    #[must_use]
    pub fn value(&self) -> f64 {
        if self.has_value { self.value } else { 0.0 }
    }
}

/// `PMIDatumReference`.
#[derive(Clone, Debug, PartialEq)]
pub struct DatumReference {
    /// `referenceDatum`.
    pub reference_datum: Option<PmiId>,
    /// `modifiers`.
    pub modifiers: Vec<DatumModifier>,
}

/// `PMIDatumTarget`.
#[derive(Clone, Debug, PartialEq)]
pub struct DatumTarget {
    /// `targetId`.
    pub target_id: String,
    /// `type`.
    pub target_type: PmiDatumTargetType,
    /// `lengths` (cm).
    pub lengths: Vec<f64>,
    /// `orientation`.
    pub orientation: cw_math::Matrix4,
    /// `pointTarget`, when present.
    pub point_target: Option<cw_math::Point3>,
}

impl DatumTarget {
    /// `hasPointTarget`.
    #[must_use]
    pub const fn has_point_target(&self) -> bool {
        self.point_target.is_some()
    }
}

/// `PMIImportedDimension` data.
#[derive(Clone, Debug, PartialEq)]
pub struct ImportedDimension {
    /// `nominalDistance` (cm).
    pub nominal_distance: GeometricValue,
    /// `shaftTolerance`, when present.
    pub shaft_tolerance: Option<GeometricValueTolerance>,
    /// `angleRelatorType`.
    pub angle_relator_type: PmiAngleRelatorType,
    /// `isHoleAnnotation`.
    pub is_hole_annotation: bool,
    /// `holeType` (needs a hole association).
    pub hole_type: Option<HoleType>,
    /// Faces of a valid hole the dimension measures, when the design can resolve them.
    pub hole_faces: Vec<EntityRef>,
}

impl ImportedDimension {
    /// `shaftTolerance`.
    ///
    /// # Errors
    /// Code 3 without a shaft tolerance.
    pub fn shaft_tolerance(&self) -> ApiResult<&GeometricValueTolerance> {
        self.shaft_tolerance
            .as_ref()
            .ok_or_else(|| ApiError::bad_call("the dimension has no shaft tolerance"))
    }

    /// `holeType`.
    ///
    /// # Errors
    /// Code 3 without a hole association.
    pub fn hole_type(&self) -> ApiResult<HoleType> {
        self.hole_type
            .ok_or_else(|| ApiError::bad_call("the dimension is not on a hole"))
    }
}

/// Imported (translator) PMI kinds.
#[derive(Clone, Debug, PartialEq)]
pub enum ImportedPmi {
    /// `PMIImportedFolder`.
    Folder {
        /// Direct children.
        children: Vec<PmiId>,
        /// Whether the folder is an imported hole note.
        is_hole_note: bool,
        /// Faces of the hole the note describes, when resolvable.
        hole_faces: Vec<EntityRef>,
    },
    /// `PMIImportedDimension`.
    Dimension(Box<ImportedDimension>),
    /// `PMIImportedNote`.
    Note {
        /// `note`.
        note: String,
        /// `reference`.
        reference: Option<PmiId>,
    },
    /// `PMIImportedGeometricTolerance`.
    GeometricTolerance {
        /// `tolerance` (cm).
        tolerance: f64,
        /// `datumReferences`.
        datum_references: Vec<DatumReference>,
    },
    /// `PMIImportedGDTDatum`.
    GdtDatum {
        /// `label`.
        label: String,
        /// `datumTargets`.
        datum_targets: Vec<DatumTarget>,
    },
    /// `PMIImportedSurfaceTexture`.
    SurfaceTexture(Box<SurfaceTexture>),
    /// `PMIImportedGraphical`.
    Graphical,
    /// An annotation of no more specific class (`PMIGenericAnnotation`).
    Generic,
}

/// What an annotation is.
#[derive(Clone, Debug, PartialEq)]
pub enum PmiKind {
    /// Imported PMI.
    Imported(ImportedPmi),
    /// `PMIHoleThreadNote`.
    HoleThreadNote(Box<HoleNoteData>),
    /// `PMILeaderLineNote`.
    LeaderLineNote(Box<LeaderNoteData>),
}

/// `PMIAnnotation`.
#[derive(Clone, Debug, PartialEq)]
pub struct PmiAnnotation {
    id: PmiId,
    /// `name`.
    name: String,
    pmi_type: PmiType,
    /// `isLightBulbOn`.
    pub is_light_bulb_on: bool,
    /// `isDeletable`.
    pub is_deletable: bool,
    /// Whether the annotation has an annotation feature (created PMI does).
    has_feature: bool,
    /// Whether the annotation comes from a derived design.
    pub is_derived: bool,
    /// `healthState`.
    pub health_state: FeatureHealthState,
    /// `errorOrWarningMessage`.
    pub error_or_warning_message: String,
    is_suppressed: bool,
    /// `isOutOfDate`.
    pub is_out_of_date: bool,
    /// `referencedEntities`.
    pub referenced_entities: Vec<EntityRef>,
    parent: Option<PmiId>,
    /// Whether an imported folder groups annotations by their geometry; the contents of
    /// such a folder stay in the collection's listing.
    pub is_geometry_group: bool,
    /// The kind-specific data.
    pub kind: PmiKind,
}

impl PmiAnnotation {
    /// An imported annotation.
    #[must_use]
    pub fn imported(
        name: &str,
        pmi_type: PmiType,
        data: ImportedPmi,
        referenced: Vec<EntityRef>,
    ) -> Self {
        Self {
            id: PmiId(0),
            name: name.to_owned(),
            pmi_type,
            is_light_bulb_on: true,
            is_deletable: true,
            has_feature: false,
            is_derived: false,
            health_state: FeatureHealthState::UnknownFeatureHealthState,
            error_or_warning_message: String::new(),
            is_suppressed: false,
            is_out_of_date: false,
            referenced_entities: referenced,
            parent: None,
            is_geometry_group: false,
            kind: PmiKind::Imported(data),
        }
    }

    fn created(name: String, pmi_type: PmiType, kind: PmiKind, referenced: Vec<EntityRef>) -> Self {
        Self {
            id: PmiId(0),
            name,
            pmi_type,
            is_light_bulb_on: true,
            is_deletable: true,
            has_feature: true,
            is_derived: false,
            health_state: FeatureHealthState::HealthyFeatureHealthState,
            error_or_warning_message: String::new(),
            is_suppressed: false,
            is_out_of_date: false,
            referenced_entities: referenced,
            parent: None,
            is_geometry_group: false,
            kind,
        }
    }

    /// The id.
    #[must_use]
    pub const fn id(&self) -> PmiId {
        self.id
    }

    /// `name`.
    #[must_use]
    pub fn name(&self) -> &str {
        &self.name
    }

    /// `type`.
    #[must_use]
    pub const fn pmi_type(&self) -> PmiType {
        self.pmi_type
    }

    /// `isParametric`: false for an annotation from a derived design and for every
    /// annotation of a direct-modelling design.
    #[must_use]
    pub const fn is_parametric(&self, direct_modeling_design: bool) -> bool {
        !self.is_derived && !direct_modeling_design
    }

    /// `isSuppressed`: false for PMI without an annotation feature.
    #[must_use]
    pub const fn is_suppressed(&self) -> bool {
        self.has_feature && self.is_suppressed
    }

    /// `isSuppressed` (set): ignored (false returned) on PMI without an annotation feature.
    pub fn set_suppressed(&mut self, v: bool) -> bool {
        if !self.has_feature {
            return false;
        }
        self.is_suppressed = v;
        self.health_state = if v {
            FeatureHealthState::SuppressedFeatureHealthState
        } else {
            FeatureHealthState::HealthyFeatureHealthState
        };
        true
    }

    /// `markUpToDate()`.
    pub fn mark_up_to_date(&mut self) -> bool {
        self.is_out_of_date = false;
        true
    }

    /// `isVisible`: own bulb, every enclosing folder's bulb, the PMI folder and component
    /// bulbs.
    #[must_use]
    pub fn is_visible(
        &self,
        all: &PmiAnnotations,
        pmi_folder_bulb: bool,
        component_visible: bool,
    ) -> bool {
        let mut on = self.is_light_bulb_on && pmi_folder_bulb && component_visible;
        let mut p = self.parent;
        while let Some(id) = p {
            match all.get(id) {
                Ok(a) => {
                    on &= a.is_light_bulb_on;
                    p = a.parent;
                }
                Err(_) => break,
            }
        }
        on
    }

    /// Whether the annotation is imported.
    #[must_use]
    pub const fn is_imported(&self) -> bool {
        matches!(self.kind, PmiKind::Imported(_))
    }
}

/// Typed views of [`PmiAnnotations`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PmiClass {
    /// `importedFolders`.
    ImportedFolders,
    /// `importedDimensions`.
    ImportedDimensions,
    /// `importedNotes`.
    ImportedNotes,
    /// `importedSurfaceTextures`.
    ImportedSurfaceTextures,
    /// `importedGeometricTolerances`.
    ImportedGeometricTolerances,
    /// `importedGraphicals`.
    ImportedGraphicals,
    /// `importedGDTDatums`.
    ImportedGdtDatums,
    /// `holeThreadNotes`.
    HoleThreadNotes,
    /// `leaderLineNotes`.
    LeaderLineNotes,
}

impl PmiClass {
    fn holds(self, k: &PmiKind) -> bool {
        matches!(
            (self, k),
            (
                Self::ImportedFolders,
                PmiKind::Imported(ImportedPmi::Folder { .. })
            ) | (
                Self::ImportedDimensions,
                PmiKind::Imported(ImportedPmi::Dimension(_))
            ) | (
                Self::ImportedNotes,
                PmiKind::Imported(ImportedPmi::Note { .. })
            ) | (
                Self::ImportedSurfaceTextures,
                PmiKind::Imported(ImportedPmi::SurfaceTexture(_))
            ) | (
                Self::ImportedGeometricTolerances,
                PmiKind::Imported(ImportedPmi::GeometricTolerance { .. }),
            ) | (
                Self::ImportedGraphicals,
                PmiKind::Imported(ImportedPmi::Graphical)
            ) | (
                Self::ImportedGdtDatums,
                PmiKind::Imported(ImportedPmi::GdtDatum { .. })
            ) | (Self::HoleThreadNotes, PmiKind::HoleThreadNote(_))
                | (Self::LeaderLineNotes, PmiKind::LeaderLineNote(_))
        )
    }
}

/// `BaseComponent.pmiAnnotations`: the PMI of a component; top-level annotations in creation
/// order, each folder followed by its contents.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PmiAnnotations {
    items: Vec<PmiAnnotation>,
    next: u64,
    hole_note_counter: u64,
    leader_note_counter: u64,
}

fn type_list(types: &[i32]) -> ApiResult<Vec<PmiType>> {
    if types.is_empty() {
        return Err(ApiError::bad_call("no types were given"));
    }
    types
        .iter()
        .map(|t| PmiType::from_value(*t).ok_or_else(|| ApiError::bad_call("invalid PMI type")))
        .collect()
}

impl PmiAnnotations {
    /// Adds an annotation (as a translator would) under an optional folder.
    ///
    /// # Errors
    /// Code 3 when the parent is not a folder.
    pub fn insert(&mut self, mut a: PmiAnnotation, parent: Option<PmiId>) -> ApiResult<PmiId> {
        // Check the parent before touching any state, so a refused insert changes nothing
        // (not even the id counter).
        if let Some(p) = parent
            && !matches!(
                self.get(p)?.kind,
                PmiKind::Imported(ImportedPmi::Folder { .. })
            )
        {
            return Err(ApiError::bad_call("the parent is not a folder"));
        }
        self.next += 1;
        let id = PmiId(self.next);
        if let Some(p) = parent
            && let PmiKind::Imported(ImportedPmi::Folder { children, .. }) =
                &mut self.get_mut(p)?.kind
        {
            children.push(id);
        }
        a.id = id;
        a.parent = parent;
        self.items.push(a);
        Ok(id)
    }

    /// `count`: every annotation of the listing; a folder's contents are listed only when
    /// it groups by geometry.
    #[must_use]
    pub fn count(&self) -> usize {
        self.view(None).count()
    }

    /// One annotation.
    ///
    /// # Errors
    /// Code 4 for a deleted annotation.
    pub fn get(&self, id: PmiId) -> ApiResult<&PmiAnnotation> {
        self.items
            .iter()
            .find(|a| a.id == id)
            .ok_or_else(|| ApiError::deleted("the annotation no longer exists"))
    }

    /// One annotation, mutable.
    ///
    /// # Errors
    /// Code 4 for a deleted annotation.
    pub fn get_mut(&mut self, id: PmiId) -> ApiResult<&mut PmiAnnotation> {
        self.items
            .iter_mut()
            .find(|a| a.id == id)
            .ok_or_else(|| ApiError::deleted("the annotation no longer exists"))
    }

    /// The annotations depth first, each followed by its contents; with `skip_hidden`, the
    /// contents of a folder that does not group by geometry are left out.
    fn walk(&self, skip_hidden: bool) -> Vec<&PmiAnnotation> {
        fn visit<'a>(
            all: &'a PmiAnnotations,
            a: &'a PmiAnnotation,
            skip_hidden: bool,
            out: &mut Vec<&'a PmiAnnotation>,
        ) {
            out.push(a);
            if let PmiKind::Imported(ImportedPmi::Folder { children, .. }) = &a.kind
                && (!skip_hidden || a.is_geometry_group)
            {
                for c in children {
                    if let Ok(c) = all.get(*c) {
                        visit(all, c, skip_hidden, out);
                    }
                }
            }
        }
        let mut out = Vec::with_capacity(self.items.len());
        for a in self.items.iter().filter(|a| a.parent.is_none()) {
            visit(self, a, skip_hidden, &mut out);
        }
        out
    }

    /// The listing behind `count`, `item` and `itemByName` of a view.
    fn view(&self, class: Option<PmiClass>) -> impl Iterator<Item = &PmiAnnotation> {
        self.walk(true)
            .into_iter()
            .filter(move |a| class.is_none_or(|c| c.holds(&a.kind)))
    }

    /// The whole tree of a view, behind `itemsByTypes` and `itemsByEntities`.
    fn tree(&self, class: Option<PmiClass>) -> impl Iterator<Item = &PmiAnnotation> {
        self.walk(false)
            .into_iter()
            .filter(move |a| class.is_none_or(|c| c.holds(&a.kind)))
    }

    /// `item(index)` of the whole collection or a typed view.
    ///
    /// # Errors
    /// Code 3 for a bad index.
    pub fn item(&self, class: Option<PmiClass>, index: i32) -> ApiResult<PmiId> {
        usize::try_from(index)
            .ok()
            .and_then(|i| self.view(class).nth(i))
            .map(PmiAnnotation::id)
            .ok_or_else(|| ApiError::bad_call("annotation index out of range"))
    }

    /// `count` of a typed view.
    #[must_use]
    pub fn view_count(&self, class: Option<PmiClass>) -> usize {
        self.view(class).count()
    }

    /// `itemByName(name)`.
    ///
    /// # Errors
    /// Code 3 for an empty name or no match.
    pub fn item_by_name(&self, class: Option<PmiClass>, name: &str) -> ApiResult<PmiId> {
        if name.is_empty() {
            return Err(ApiError::bad_call("the name is empty"));
        }
        self.view(class)
            .find(|a| a.name == name)
            .map(PmiAnnotation::id)
            .ok_or_else(|| ApiError::bad_call("no annotation has this name"))
    }

    /// `itemsByTypes(types)`.
    ///
    /// # Errors
    /// Code 3 for an empty list or a value outside the PMI types.
    pub fn items_by_types(&self, class: Option<PmiClass>, types: &[i32]) -> ApiResult<Vec<PmiId>> {
        let types = type_list(types)?;
        Ok(self
            .tree(class)
            .filter(|a| types.contains(&a.pmi_type))
            .map(PmiAnnotation::id)
            .collect())
    }

    /// `itemsByEntities(entities, types)`: annotations referencing any of the entities,
    /// optionally filtered by type (an empty type list means all types).
    ///
    /// # Errors
    /// Code 3 for an empty entity list or an invalid type value.
    pub fn items_by_entities(
        &self,
        class: Option<PmiClass>,
        entities: &[EntityRef],
        types: &[i32],
    ) -> ApiResult<Vec<PmiId>> {
        if entities.is_empty() {
            return Err(ApiError::bad_call("no entities were given"));
        }
        if class == Some(PmiClass::HoleThreadNotes)
            && entities
                .iter()
                .any(|e| !matches!(e, EntityRef::Face(_) | EntityRef::Body(_)))
        {
            return Err(ApiError::bad_call("only faces and bodies can be searched"));
        }
        let types = if types.is_empty() {
            Vec::new()
        } else {
            type_list(types)?
        };
        Ok(self
            .tree(class)
            .filter(|a| types.is_empty() || types.contains(&a.pmi_type))
            .filter(|a| a.referenced_entities.iter().any(|r| entities.contains(r)))
            .map(PmiAnnotation::id)
            .collect())
    }

    /// `containedPMI` of a folder: its direct children.
    ///
    /// # Errors
    /// Code 3 for a non-folder.
    pub fn contained_pmi(&self, folder: PmiId) -> ApiResult<Vec<PmiId>> {
        match &self.get(folder)?.kind {
            PmiKind::Imported(ImportedPmi::Folder { children, .. }) => Ok(children.clone()),
            _ => Err(ApiError::bad_call("not a folder")),
        }
    }

    /// `name` (set).
    ///
    /// # Errors
    /// Code 3 for an empty name.
    pub fn set_name(&mut self, id: PmiId, name: &str) -> ApiResult<bool> {
        if name.is_empty() {
            return Err(ApiError::bad_call("the name is empty"));
        }
        name.clone_into(&mut self.get_mut(id)?.name);
        Ok(true)
    }

    /// `deleteMe()`: a folder takes its contents along.
    ///
    /// # Errors
    /// Code 3 when not deletable; code 4 for a deleted annotation.
    pub fn delete(&mut self, id: PmiId) -> ApiResult<bool> {
        let a = self.get(id)?;
        if !a.is_deletable {
            return Err(ApiError::bad_call("the annotation cannot be deleted"));
        }
        self.remove_tree(id);
        Ok(true)
    }

    fn remove_tree(&mut self, id: PmiId) {
        let parent = self.get(id).ok().and_then(|a| a.parent);
        if let Some(p) = parent
            && let Ok(PmiAnnotation {
                kind: PmiKind::Imported(ImportedPmi::Folder { children, .. }),
                ..
            }) = self.get_mut(p)
        {
            children.retain(|c| *c != id);
        }
        let mut stack = vec![id];
        while let Some(n) = stack.pop() {
            if let Some(i) = self.items.iter().position(|a| a.id == n) {
                let a = self.items.remove(i);
                if let PmiKind::Imported(ImportedPmi::Folder { children, .. }) = a.kind {
                    stack.extend(children);
                }
            }
        }
    }

    /// `PMIHoleThreadNotes.add(input)`: the note is named `HoleThreadNote <n>`. The design's
    /// first annotation seeds `settings` from the application's preferences.
    ///
    /// # Errors
    /// Code 3 when the input is not complete.
    pub fn add_hole_thread_note(
        &mut self,
        host: &dyn PmiGeometryHost,
        settings: &mut PmiSettings,
        input: &HoleThreadNoteInput,
    ) -> ApiResult<PmiId> {
        let note = self.prepare_hole_thread_note(input)?;
        self.seed_settings(host, settings);
        Ok(self.commit_note(note))
    }

    /// `PMILeaderLineNotes.add(input)`: the note is named `LeaderLineNote <n>`. The design's
    /// first annotation seeds `settings` from the application's preferences.
    ///
    /// # Errors
    /// Code 3 when the input has no geometry.
    pub fn add_leader_line_note(
        &mut self,
        host: &dyn PmiGeometryHost,
        settings: &mut PmiSettings,
        input: &LeaderNoteData,
    ) -> ApiResult<PmiId> {
        let note = self.prepare_leader_line_note(input)?;
        self.seed_settings(host, settings);
        Ok(self.commit_note(note))
    }

    /// Seeds the settings when the design has no annotation yet.
    fn seed_settings(&self, host: &dyn PmiGeometryHost, settings: &mut PmiSettings) {
        if self.items.is_empty() {
            settings.initialize_for_first_annotation(
                host.pmi_preferences(),
                automatic_annotation_size(
                    host.bodies_box_diameter(),
                    host.document_length_unit_cm(),
                ),
            );
        }
    }

    /// Validates a hole/thread note input and builds the note under the name it would get,
    /// without changing the collection.
    fn prepare_hole_thread_note(&self, input: &HoleThreadNoteInput) -> ApiResult<PmiAnnotation> {
        let data = input.into_note_data()?;
        Ok(PmiAnnotation::created(
            format!("HoleThreadNote {}", self.hole_note_counter + 1),
            PmiType::HoleNote,
            PmiKind::HoleThreadNote(Box::new(data)),
            input.data.faces().to_vec(),
        ))
    }

    /// Validates a leader line note input and builds the note under the name it would get,
    /// without changing the collection.
    fn prepare_leader_line_note(&self, input: &LeaderNoteData) -> ApiResult<PmiAnnotation> {
        if input.geometries().is_empty() {
            return Err(ApiError::bad_call("the note has no geometry"));
        }
        Ok(PmiAnnotation::created(
            format!("LeaderLineNote {}", self.leader_note_counter + 1),
            PmiType::Note,
            PmiKind::LeaderLineNote(Box::new(input.clone())),
            input.geometries().to_vec(),
        ))
    }

    /// Adds a prepared top-level note: advances its name counter and allocates its id.
    /// Cannot fail.
    fn commit_note(&mut self, mut note: PmiAnnotation) -> PmiId {
        match note.kind {
            PmiKind::HoleThreadNote(_) => self.hole_note_counter += 1,
            _ => self.leader_note_counter += 1,
        }
        self.next += 1;
        let id = PmiId(self.next);
        note.id = id;
        note.parent = None;
        self.items.push(note);
        id
    }

    /// `convertImportedToFusionPMI()`: an imported dimension on a valid hole or an imported
    /// hole-note folder becomes a hole/thread note; an imported note with a valid reference
    /// becomes a leader line note pointing at the reference's first entity. Every check runs
    /// before anything changes; on success the original is removed and the new note (with
    /// imported geometry) added in one step.
    ///
    /// # Errors
    /// Code 3 for created PMI, for a member of a hole-note folder, or when the imported
    /// annotation cannot be converted; code 5 for a generic annotation; code 4 for a
    /// deleted one.
    pub fn convert_imported(
        &mut self,
        host: &dyn PmiGeometryHost,
        settings: &PmiSettings,
        id: PmiId,
    ) -> ApiResult<PmiId> {
        let a = self.get(id)?.clone();
        let PmiKind::Imported(imp) = &a.kind else {
            return Err(ApiError::bad_call("only imported PMI can be converted"));
        };
        if let Some(p) = a.parent
            && let Ok(PmiAnnotation {
                kind:
                    PmiKind::Imported(ImportedPmi::Folder {
                        is_hole_note: true, ..
                    }),
                ..
            }) = self.get(p)
        {
            return Err(ApiError::bad_call(
                "convert the hole note folder as a whole",
            ));
        }
        let cannot = || ApiError::bad_call("this annotation cannot be converted");
        let note = match imp {
            ImportedPmi::Generic => {
                return Err(ApiError::not_implemented(
                    "not available for this annotation",
                ));
            }
            ImportedPmi::Dimension(_)
            | ImportedPmi::Folder {
                is_hole_note: true, ..
            } => {
                let hole_faces = match imp {
                    ImportedPmi::Dimension(d) => &d.hole_faces,
                    ImportedPmi::Folder { hole_faces, .. } => hole_faces,
                    _ => return Err(cannot()),
                };
                if hole_faces.is_empty() {
                    return Err(cannot());
                }
                let mut input =
                    HoleThreadNoteInput::new(host, settings, hole_faces).map_err(|_| cannot())?;
                input.data.layout.mark_converted();
                self.prepare_hole_thread_note(&input)?
            }
            ImportedPmi::Note {
                reference: Some(r), ..
            } => {
                let target = self
                    .get(*r)
                    .ok()
                    .and_then(|t| t.referenced_entities.first().cloned())
                    .ok_or_else(cannot)?;
                let mut input = LeaderNoteData::new(host, &target).map_err(|_| cannot())?;
                input.layout.mark_converted();
                self.prepare_leader_line_note(&input)?
            }
            _ => return Err(cannot()),
        };
        // Every check has passed and nothing has changed yet: replace the original in one
        // step that cannot fail.
        self.remove_tree(id);
        Ok(self.commit_note(note))
    }
}
