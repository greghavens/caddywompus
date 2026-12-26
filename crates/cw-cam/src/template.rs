//! CAM templates (`CAMTemplate`): operations bundled with their parameters, tool and preset,
//! saved as template XML (`.f3dhsm-template`) and instantiated into a setup or folder.
//!
//! The document root is `template-document` in the template namespace, version 1.0, with the
//! name, description, notes, icon, attributes, colour, priority and double-sided flag, then
//! one `template` element per operation. A `template` element carries the strategy (internal
//! name), the preset id, unit and display texts as attributes, then its parameters
//! (`parameter` with name and expression; geometry parameters list their `cadobject` names),
//! the tool and reference tool (tool XML 1.5 with the tool library format number), and the
//! hole data of hole templates.

use crate::document::{CamDocument, ObjectId, ObjectKind};
use crate::enums::{AutomaticGenerationModes, NoteIconColors, OperationTypes};
use crate::error::{CamError, CamResult};
use crate::holes::operation::{
    GeometryType, HoleGeometryIndex, HoleOperationData, ToolSelectionMethod,
};
use crate::model::DesignModel;
use crate::params::EditContext;
use crate::strategy::Strategy;
use crate::tool::Tool;
use crate::xml::{self, Element};

/// Template namespace.
pub const NAMESPACE: &str = "http://www.hsmworks.com/namespace/hsmworks/document/template";
/// Template file extension.
pub const EXTENSION: &str = "f3dhsm-template";

/// One parameter of a template operation.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct TemplateParameter {
    /// Name.
    pub name: String,
    /// Expression.
    pub expression: String,
    /// Names of the referenced geometry (geometry parameters only).
    pub cad_objects: Vec<String>,
}

/// One operation of a template (`CAMTemplateOperationInput`).
#[derive(Clone, Debug, PartialEq)]
pub struct TemplateOperation {
    /// Strategy.
    pub strategy: Strategy,
    /// Display name (empty: the default name when instantiated).
    pub display_name: String,
    /// Notes.
    pub notes: String,
    /// Note icon colour.
    pub note_icon_color: NoteIconColors,
    /// Tool preset id.
    pub tool_preset_id: String,
    /// Unit (`millimeters` or `inches`).
    pub unit: String,
    /// Fallback operation of a hole template.
    pub is_fallback: bool,
    /// Parameters (changed from their defaults or geometry).
    pub parameters: Vec<TemplateParameter>,
    /// Tool.
    pub tool: Option<Tool>,
    /// Reference tool.
    pub reference_tool: Option<Tool>,
    /// Hole data.
    pub hole_data: HoleOperationData,
}

impl TemplateOperation {
    /// A new operation input for a strategy (`CAMTemplateOperations.makeInput`).
    ///
    /// # Errors
    /// Code 3 for an unknown strategy or a folder.
    pub fn new(strategy: &str) -> CamResult<Self> {
        let s = Strategy::from_name(strategy)?;
        if s.is_container() {
            return Err(CamError::bad_call("a folder is not a template operation"));
        }
        Ok(TemplateOperation {
            strategy: s,
            display_name: String::new(),
            notes: String::new(),
            note_icon_color: NoteIconColors::Gray,
            tool_preset_id: String::new(),
            unit: "millimeters".into(),
            is_fallback: false,
            parameters: Vec::new(),
            tool: None,
            reference_tool: None,
            hole_data: HoleOperationData::default(),
        })
    }

    /// Number of geometry indices (parameters carrying geometry).
    #[must_use]
    pub fn geometry_index_count(&self) -> usize {
        self.parameters
            .iter()
            .filter(|p| !p.cad_objects.is_empty())
            .count()
    }
}

/// A CAM template.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct CamTemplate {
    /// Name.
    pub name: String,
    /// Description.
    pub description: String,
    /// Notes.
    pub notes: String,
    /// Icon id.
    pub icon_id: String,
    /// Attributes (group, name, value).
    pub attributes: Vec<(String, String, String)>,
    /// Display colour.
    pub display_color: String,
    /// Priority (hole templates are ordered by it during hole recognition).
    pub priority: Option<f64>,
    /// Double-sided (hole templates only).
    pub is_double_sided: bool,
    /// Hole template.
    pub is_hole_template: bool,
    /// Hole signature snippet (hole templates only).
    pub hole_signature: Option<Element>,
    /// Operations.
    pub operations: Vec<TemplateOperation>,
}

fn fmt_num(v: f64) -> String {
    crate::sim::format::format_g17(v)
}

impl CamTemplate {
    /// An empty hole template (`createEmptyHoleTemplate`).
    #[must_use]
    pub fn empty_hole_template() -> Self {
        CamTemplate {
            is_hole_template: true,
            ..CamTemplate::default()
        }
    }

    /// Has operations and, for a hole template, a hole signature (`isValidTemplate`).
    #[must_use]
    pub fn is_valid(&self) -> bool {
        !self.operations.is_empty() && (!self.is_hole_template || self.hole_signature.is_some())
    }

    /// Sets the hole signature from an XML snippet; false for an invalid snippet, no effect on
    /// a template that is not a hole template.
    pub fn set_hole_signature_xml(&mut self, snippet: &str) -> bool {
        if !self.is_hole_template {
            return false;
        }
        match xml::parse(snippet) {
            Ok(e) => {
                self.hole_signature = Some(e);
                true
            }
            Err(_) => false,
        }
    }

    /// The hole signature snippet (empty when none).
    #[must_use]
    pub fn hole_signature_xml(&self) -> String {
        match (&self.hole_signature, self.is_hole_template) {
            (Some(e), true) => e.to_document(),
            _ => String::new(),
        }
    }

    /// Bundles operations (`createFromOperations`); folders and patterns given here are
    /// expanded into their operations.
    ///
    /// # Errors
    /// Code 3 for no operations, an object that is neither an operation nor a folder or
    /// pattern, or an operation of an additive setup.
    pub fn from_operations(doc: &CamDocument, ids: &[ObjectId]) -> CamResult<Self> {
        let mut ops = Vec::new();
        for &id in ids {
            match doc.object(id)?.kind {
                ObjectKind::Operation | ObjectKind::Folder | ObjectKind::Pattern => {}
                _ => {
                    return Err(CamError::bad_call(
                        "templates hold operations, folders and patterns",
                    ));
                }
            }
            for op in doc.expand(&[id]) {
                if !ops.contains(&op) {
                    ops.push(op);
                }
            }
        }
        if ops.is_empty() {
            return Err(CamError::bad_call(
                "there are no operations for the template",
            ));
        }
        let mut t = CamTemplate::default();
        for op in ops {
            let setup = doc.parent_setup(op)?;
            if let Some(s) = setup
                && doc.object(s)?.kind == ObjectKind::Setup(OperationTypes::AdditiveOperation)
            {
                return Err(CamError::bad_call(
                    "operations of additive setups cannot go into a template",
                ));
            }
            let o = doc.object(op)?;
            let strategy = Strategy::from_name(&o.strategy)?;
            let parameters = o
                .parameters
                .iter()
                .filter_map(|p| {
                    if p.def().kind.is_geometry() {
                        let names = p.geometry().map(|g| g.entity_names()).unwrap_or_default();
                        (!names.is_empty()).then(|| TemplateParameter {
                            name: p.name().to_string(),
                            expression: String::new(),
                            cad_objects: names,
                        })
                    } else {
                        (p.expression() != p.system_default_expression()).then(|| {
                            TemplateParameter {
                                name: p.name().to_string(),
                                expression: p.expression().to_string(),
                                cad_objects: Vec::new(),
                            }
                        })
                    }
                })
                .collect();
            t.operations.push(TemplateOperation {
                strategy,
                display_name: o.name.clone(),
                notes: o.notes.clone(),
                note_icon_color: o.note_icon_color,
                tool_preset_id: o.tool_preset_id.clone().unwrap_or_default(),
                unit: o
                    .tool
                    .as_ref()
                    .map_or("millimeters", |tool| tool.unit.name())
                    .to_string(),
                is_fallback: false,
                parameters,
                tool: o.tool.clone(),
                reference_tool: o.reference_tool.clone(),
                hole_data: HoleOperationData::default(),
            });
        }
        Ok(t)
    }

    /// A hole template from operations (`createHoleTemplateFromOperations`).
    ///
    /// # Errors
    /// Code 3 when an operation's strategy is not allowed in hole templates, or as
    /// [`CamTemplate::from_operations`].
    pub fn hole_template_from_operations(doc: &CamDocument, ids: &[ObjectId]) -> CamResult<Self> {
        let mut t = Self::from_operations(doc, ids)?;
        if let Some(bad) = t
            .operations
            .iter()
            .find(|o| !o.strategy.is_hole_template_strategy())
        {
            return Err(CamError::bad_call(format!(
                "strategy '{}' is not allowed in a hole template",
                bad.strategy.name
            )));
        }
        t.is_hole_template = true;
        Ok(t)
    }

    /// The template XML element tree.
    #[must_use]
    pub fn to_element(&self) -> Element {
        let mut root = Element::new("template-document").attr("version", "1.0");
        root.namespace = Some(NAMESPACE.to_string());
        let text = |n: &str, v: &str| Element::new(n).with_text(v);
        root = root
            .child(text("user-name", &self.name))
            .child(text("user-description", &self.description))
            .child(text("user-notes", &self.notes));
        if !self.icon_id.is_empty() {
            root = root.child(text("iconID", &self.icon_id));
        }
        if !self.attributes.is_empty() {
            let mut a = Element::new("attributes");
            for (g, n, v) in &self.attributes {
                a = a.child(
                    Element::new("attribute")
                        .attr("group", g)
                        .attr("name", n)
                        .attr("value", v),
                );
            }
            root = root.child(a);
        }
        if !self.display_color.is_empty() {
            root = root.child(text("displayColor", &self.display_color));
        }
        if let Some(p) = self.priority {
            root = root.child(Element::new("priority").attr("value", fmt_num(p)));
        }
        if self.is_hole_template {
            root = root.child(Element::new("doubleSided").attr(
                "value",
                if self.is_double_sided {
                    "true"
                } else {
                    "false"
                },
            ));
            if let Some(sig) = &self.hole_signature {
                root = root.child(Element::new("holeSignature").child(sig.clone()));
            }
        }
        for op in &self.operations {
            root = root.child(operation_element(op));
        }
        root
    }

    /// The template XML text.
    #[must_use]
    pub fn to_xml(&self) -> String {
        self.to_element().to_document()
    }

    /// Reads template XML (`createFromXML`).
    ///
    /// # Errors
    /// Code 3 for invalid XML, another root element or namespace, an unknown strategy or an
    /// invalid tool.
    pub fn from_xml(text: &str) -> CamResult<Self> {
        let root = xml::parse(text)
            .map_err(|e| CamError::bad_call(format!("the template XML does not parse: {e}")))?;
        if root.name != "template-document" || root.namespace.as_deref() != Some(NAMESPACE) {
            return Err(CamError::bad_call("the XML is not a CAM template"));
        }
        let text_of = |n: &str| root.find(n).map(|e| e.text.clone()).unwrap_or_default();
        let mut t = CamTemplate {
            name: text_of("user-name"),
            description: text_of("user-description"),
            notes: text_of("user-notes"),
            icon_id: text_of("iconID"),
            display_color: text_of("displayColor"),
            priority: root
                .find("priority")
                .and_then(|p| p.get("value"))
                .and_then(|v| v.parse().ok()),
            ..CamTemplate::default()
        };
        if let Some(a) = root.find("attributes") {
            for at in a.find_all("attribute") {
                t.attributes.push((
                    at.get("group").unwrap_or_default().to_string(),
                    at.get("name").unwrap_or_default().to_string(),
                    at.get("value").unwrap_or_default().to_string(),
                ));
            }
        }
        if let Some(d) = root.find("doubleSided") {
            t.is_hole_template = true;
            t.is_double_sided = d.get("value") == Some("true");
        }
        if let Some(sig) = root.find("holeSignature") {
            t.is_hole_template = true;
            t.hole_signature = sig.children.first().cloned();
        }
        for e in root.find_all("template") {
            t.operations.push(read_operation(e)?);
        }
        Ok(t)
    }

    /// Writes the template file (`save`).
    ///
    /// # Errors
    /// The file system error.
    pub fn save(&self, path: &std::path::Path) -> std::io::Result<()> {
        std::fs::write(path, self.to_xml())
    }

    /// Reads a template file (`createFromFile`).
    ///
    /// # Errors
    /// Code 3 for an unreadable or invalid file.
    pub fn from_file(path: &std::path::Path) -> CamResult<Self> {
        let text = std::fs::read_to_string(path)
            .map_err(|e| CamError::bad_call(format!("the template file cannot be read: {e}")))?;
        Self::from_xml(&text)
    }
}

fn operation_element(op: &TemplateOperation) -> Element {
    let mut e = Element::new("template")
        .attr("strategy", op.strategy.internal)
        .attr("toolPresetId", &op.tool_preset_id)
        .attr("unit", &op.unit)
        .attr("version", "1")
        .attr("description", &op.display_name)
        .attr("notes", &op.notes)
        .attr("noteIconColor", op.note_icon_color.value().to_string())
        .attr("isFallback", if op.is_fallback { "true" } else { "false" });
    for p in &op.parameters {
        let mut pe = Element::new("parameter").attr("name", &p.name);
        if p.cad_objects.is_empty() {
            pe.set_attr("expression", &p.expression);
        }
        for c in &p.cad_objects {
            pe = pe.child(Element::new("cadobject").attr("name", c));
        }
        e = e.child(pe);
    }
    if let Some(t) = &op.tool {
        e = e.child(template_tool(t, "tool"));
    }
    if let Some(t) = &op.reference_tool {
        e = e.child(template_tool(t, "referenceTool"));
    }
    if op.hole_data.valid
        && let Ok(he) = op.hole_data.to_xml()
    {
        e = e.child(he);
    }
    e
}

/// A template tool: the tool XML element with the tool library format number.
fn template_tool(t: &Tool, name: &str) -> Element {
    let mut e = crate::tool_xml::tool_to_element(t, name);
    e.set_attr(
        "tool-library-version",
        crate::tool_xml::TOOL_LIBRARY_VERSION.to_string(),
    );
    e
}

fn read_tool(e: Option<&Element>) -> CamResult<Option<Tool>> {
    e.map(crate::tool_xml::tool_from_element).transpose()
}

/// The strategies whose hole geometry is contours, not circular faces
/// (`HoleGeometryIndex::strategyUsesContours`).
fn strategy_uses_contours(s: Strategy) -> bool {
    matches!(
        s.internal,
        "adaptive2d" | "chamfer2d" | "contour2d" | "pocket2d"
    )
}

/// The hole data of a template operation: each `holeMapping` or `holeData` child in turn
/// replaces it. For a strategy that machines contours, circular-face indices become pocket
/// indices. An operation that must use a specific tool but has no `tool` before its hole
/// data is invalidated.
fn read_hole_data(e: &Element, strategy: Strategy) -> CamResult<HoleOperationData> {
    let mut d = HoleOperationData::default();
    let mut has_tool = false;
    for c in &e.children {
        match c.name.as_str() {
            "tool" => has_tool = true,
            "holeMapping" | "holeData" => {
                d = HoleOperationData::from_xml(c)
                    .map_err(|err| CamError::bad_call(err.to_string()))?;
                if strategy_uses_contours(strategy)
                    && d.mapping
                        .iter()
                        .next()
                        .is_some_and(|g| g.kind == GeometryType::CircularFace)
                {
                    d.mapping = d
                        .mapping
                        .iter()
                        .map(|g| {
                            HoleGeometryIndex::new(g.index, g.segment_id, GeometryType::Pocket)
                        })
                        .collect();
                }
                if d.tool_selection.method == ToolSelectionMethod::SpecificTool && !has_tool {
                    d.valid = false;
                }
            }
            _ => {}
        }
    }
    Ok(d)
}

fn read_operation(e: &Element) -> CamResult<TemplateOperation> {
    let internal = e.get("strategy").unwrap_or_default();
    let strategy = Strategy::from_internal(internal).ok_or_else(|| {
        CamError::bad_call(format!(
            "the template names an unknown strategy '{internal}'"
        ))
    })?;
    let parameters = e
        .find_all("parameter")
        .map(|p| TemplateParameter {
            name: p.get("name").unwrap_or_default().to_string(),
            expression: p.get("expression").unwrap_or_default().to_string(),
            cad_objects: p
                .find_all("cadobject")
                .filter_map(|c| c.get("name").map(str::to_string))
                .collect(),
        })
        .collect();
    let hole_data = read_hole_data(e, strategy)?;
    Ok(TemplateOperation {
        strategy,
        display_name: e.get("description").unwrap_or_default().to_string(),
        notes: e.get("notes").unwrap_or_default().to_string(),
        note_icon_color: e
            .get("noteIconColor")
            .and_then(|v| v.parse().ok())
            .and_then(NoteIconColors::from_value)
            .unwrap_or(NoteIconColors::Gray),
        tool_preset_id: e.get("toolPresetId").unwrap_or_default().to_string(),
        unit: e.get("unit").unwrap_or("millimeters").to_string(),
        is_fallback: e.get("isFallback") == Some("true"),
        parameters,
        tool: read_tool(e.find("tool"))?,
        reference_tool: read_tool(e.find("referenceTool"))?,
        hole_data,
    })
}

impl CamDocument {
    /// Creates the template's operations at the end of a setup or folder
    /// (`createFromCAMTemplate2`); geometry is not carried over. Returns the new operations.
    ///
    /// # Errors
    /// Code 3 for an empty template, a target that is not a setup or folder, a strategy the
    /// setup does not allow, a preset id that is not one of the tool's presets, or a
    /// parameter the operation does not have.
    pub fn create_from_template(
        &mut self,
        container: ObjectId,
        template: &CamTemplate,
        mode: AutomaticGenerationModes,
        model: &dyn DesignModel,
    ) -> CamResult<Vec<ObjectId>> {
        if template.operations.is_empty() {
            return Err(CamError::bad_call("the template has no operations"));
        }
        if !matches!(
            self.object(container)?.kind,
            ObjectKind::Setup(_) | ObjectKind::Folder
        ) {
            return Err(CamError::bad_call(
                "templates are created in a setup or folder",
            ));
        }
        let mut created = Vec::new();
        for op in &template.operations {
            let mut input = self.create_operation_input(op.strategy.name)?;
            for p in op.parameters.iter().filter(|p| p.cad_objects.is_empty()) {
                if input.parameters.item_by_name(&p.name).is_some() {
                    input.parameters.set_expression(
                        &p.name,
                        &p.expression,
                        EditContext::default(),
                    )?;
                }
            }
            if let Some(t) = &op.tool {
                input.set_tool(t.clone());
                if !op.tool_preset_id.is_empty() {
                    input.set_tool_preset_id(&op.tool_preset_id);
                }
            }
            if let Some(t) = &op.reference_tool {
                input.set_reference_tool(t.clone())?;
            }
            input.display_name = op.display_name.clone();
            input.generation_mode = mode;
            let id = self.add_operation(container, input, model)?;
            let notes = op.notes.clone();
            self.set_notes(id, &notes, op.note_icon_color)?;
            created.push(id);
        }
        Ok(created)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::error::ErrorCode;
    use crate::model::InMemoryModel;
    use crate::tool::ToolType;
    use cw_math::Point3;

    fn setup() -> (CamDocument, InMemoryModel, ObjectId) {
        let mut model = InMemoryModel::new();
        let body = model.add_box_body("b", Point3::new(0.0, 0.0, 0.0), Point3::new(5.0, 5.0, 1.0));
        let mut doc = CamDocument::new();
        let mut input = doc.create_setup_input(OperationTypes::MillingOperation);
        input.models = vec![body];
        let s = doc.add_setup(input).unwrap();
        (doc, model, s)
    }

    #[test]
    fn round_trip_through_xml_and_instantiate() {
        let (mut doc, model, s) = setup();
        let folder = doc.add_folder(s, "F").unwrap();
        let input = doc.create_operation_input("contour3d").unwrap();
        let a = doc.add_operation(folder, input, &model).unwrap();
        doc.set_parameter_expression(a, "stepover", "1.5 mm")
            .unwrap();
        let mut tool = Tool::new("g1", ToolType::BallEndMill);
        tool.number = 4;
        doc.set_tool(a, tool).unwrap();
        doc.set_notes(a, "note", NoteIconColors::Red).unwrap();

        let mut t = CamTemplate::from_operations(&doc, &[folder]).unwrap();
        t.name = "finish".into();
        t.priority = Some(2.5);
        t.attributes.push(("g".into(), "k".into(), "v".into()));
        let text = t.to_xml();
        assert!(
            text.contains("strategy=\"contour_new\""),
            "templates store internal names"
        );
        assert!(text.contains("tool-library-version=\"37\""));
        assert!(text.contains("version=\"1.5\""));
        let back = CamTemplate::from_xml(&text).unwrap();
        assert_eq!(back, t);
        assert_eq!(
            back.operations[0].parameters,
            [TemplateParameter {
                name: "stepover".into(),
                expression: "1.5 mm".into(),
                cad_objects: Vec::new(),
            }]
        );

        let created = doc
            .create_from_template(s, &back, AutomaticGenerationModes::ForceGeneration, &model)
            .unwrap();
        assert_eq!(created.len(), 1);
        let o = doc.object(created[0]).unwrap();
        assert_eq!(o.strategy, "contour3d");
        assert_eq!(o.tool.as_ref().unwrap().number, 4);
        assert_eq!(
            o.parameters.item_by_name("stepover").unwrap().expression(),
            "1.5 mm"
        );
        assert_eq!(o.notes, "note");
        assert!(doc.is_toolpath_valid(created[0]));
        let path = std::env::temp_dir().join(format!(
            "cw-cam-template-{}.{EXTENSION}",
            std::process::id()
        ));
        back.save(&path).unwrap();
        assert_eq!(CamTemplate::from_file(&path).unwrap(), back);
        std::fs::remove_file(&path).unwrap();
    }

    #[test]
    fn refusals() {
        let (mut doc, model, s) = setup();
        assert_eq!(
            CamTemplate::from_operations(&doc, &[s]).unwrap_err().code,
            ErrorCode::BadApiCall
        );
        assert_eq!(
            CamTemplate::from_operations(&doc, &[]).unwrap_err().code,
            ErrorCode::BadApiCall
        );
        let input = doc.create_operation_input("face").unwrap();
        let f = doc.add_operation(s, input, &model).unwrap();
        assert!(CamTemplate::hole_template_from_operations(&doc, &[f]).is_err());
        let input = doc.create_operation_input("drill").unwrap();
        let d = doc.add_operation(s, input, &model).unwrap();
        let mut h = CamTemplate::hole_template_from_operations(&doc, &[d]).unwrap();
        assert!(!h.is_valid(), "a hole template needs a signature");
        assert!(!h.set_hole_signature_xml("<a"));
        assert!(h.set_hole_signature_xml("<hole><segment/></hole>"));
        assert!(h.is_valid());
        let back = CamTemplate::from_xml(&h.to_xml()).unwrap();
        assert!(back.is_hole_template);
        assert_eq!(back.hole_signature, h.hole_signature);
        let mut plain = CamTemplate::default();
        assert!(!plain.set_hole_signature_xml("<hole/>"));
        assert_eq!(plain.hole_signature_xml(), "");
        assert!(CamTemplate::from_xml("<template-document/>").is_err());
        assert!(CamTemplate::from_xml("not xml").is_err());
        let bad = h
            .to_xml()
            .replace("strategy=\"drill\"", "strategy=\"nope\"");
        assert!(CamTemplate::from_xml(&bad).is_err());
        assert!(
            doc.create_from_template(
                s,
                &CamTemplate::default(),
                AutomaticGenerationModes::SkipGeneration,
                &model
            )
            .is_err()
        );
    }
}
