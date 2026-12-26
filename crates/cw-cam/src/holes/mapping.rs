//! The Hole Manager state a document keeps (`HoleGroupActionMapping`): the action, template
//! and thread chosen for each hole group (named by its first hole's signature), the staged
//! group edits, the Hole Manager options and which bodies are recognised.

use super::hole_group::{HoleGroup, HoleGroupAction};
use super::hole_signature::HoleSignature;
use super::manager::HoleManagerOptions;
use super::modification::{HoleGroupsModification, ModificationError};
use super::pmi::BadOptionalAccess;
use super::segment::{stoi, stoul};
use crate::xml::Element;

/// Which bodies the Hole Manager recognises (`ModelSelectionMode`).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ModelSelectionMode {
    /// 0: the bodies of every setup.
    #[default]
    SetupModels = 0,
    /// 1: an explicit body list.
    SelectedModels = 1,
    /// 2: every body of the manufacturing model.
    AllModels = 2,
}

impl ModelSelectionMode {
    /// The persisted token.
    #[must_use]
    pub fn token(self) -> &'static str {
        match self {
            ModelSelectionMode::SetupModels => "SetupModels",
            ModelSelectionMode::SelectedModels => "SelectedModels",
            ModelSelectionMode::AllModels => "AllModels",
        }
    }

    /// The mode of a token; any other text is the setup models.
    #[must_use]
    pub fn from_token(s: &str) -> Self {
        match s {
            "SelectedModels" => ModelSelectionMode::SelectedModels,
            "AllModels" => ModelSelectionMode::AllModels,
            _ => ModelSelectionMode::SetupModels,
        }
    }
}

/// One group's stored choice.
#[derive(Clone, Debug, PartialEq)]
pub struct HoleGroupEntry {
    /// The signature of the group's first hole.
    pub signature: HoleSignature,
    /// The action.
    pub action: HoleGroupAction,
    /// The document template id, for a template action.
    pub template: Option<u64>,
    /// The thread designation, for a template action.
    pub thread: Option<String>,
}

/// The stored Hole Manager state of a document.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct HoleGroupActionMapping {
    /// One entry per group.
    pub entries: Vec<HoleGroupEntry>,
    /// The options (none until the Hole Manager was first committed).
    pub options: Option<HoleManagerOptions>,
    /// The model selection.
    pub model_selection: Option<ModelSelectionMode>,
    /// The bodies of `SelectedModels`.
    pub model_bodies: Vec<String>,
    /// The manufacturing model.
    pub manufacturing_model: String,
    /// The staged edits.
    pub modifications: Vec<HoleGroupsModification>,
}

impl HoleManagerOptions {
    fn parameter_xml(&self) -> Element {
        let mut table = Element::new("OptionsPars");
        for (key, expression) in [
            (
                "templateLibraryLocation",
                crate::params::quote(&self.template_library_location),
            ),
            ("machiningTypes", self.machining_types.to_string()),
            (
                "onlyIncludeTemplatesWithPriority",
                self.only_include_templates_with_priority.to_string(),
            ),
            (
                "displayTemplateColors",
                self.display_template_colors.to_string(),
            ),
            (
                "includePartialHoles",
                self.include_partial_holes.to_string(),
            ),
            ("limitHoleDiameter", self.limit_hole_diameter.to_string()),
            (
                "maximumHoleDiameter",
                format!("{}mm", self.maximum_hole_diameter),
            ),
        ] {
            table
                .children
                .push(Element::new(&format!("holemanager_{key}")).attr("expression", expression));
        }
        table
    }
    fn read_parameters(table: &Element) -> Result<Self, ModificationError> {
        use crate::expr::{Unit, eval::evaluate_str};
        let mut opts = Self::default();
        for param in &table.children {
            let Some(name) = param
                .get("name")
                .unwrap_or(&param.name)
                .strip_prefix("holemanager_")
            else {
                continue;
            };
            let field = |key| {
                param
                    .get(key)
                    .or_else(|| param.find(key).map(|e| e.text.as_str()))
            };
            let Some(text) = field("expression")
                .filter(|s| !s.is_empty())
                .or_else(|| field("value"))
            else {
                continue;
            };
            let flag = || match text.trim() {
                "1" => Ok(true),
                "0" => Ok(false),
                s => evaluate_str(s, None)
                    .as_bool()
                    .ok_or(ModificationError::Invalid),
            };
            match name {
                "templateLibraryLocation" => {
                    opts.template_library_location = evaluate_str(text, None)
                        .as_str()
                        .unwrap_or(text)
                        .to_string()
                }
                "machiningTypes" => opts.machining_types = stoi(text)?,
                "onlyIncludeTemplatesWithPriority" => {
                    opts.only_include_templates_with_priority = flag()?
                }
                "displayTemplateColors" => opts.display_template_colors = flag()?,
                "includePartialHoles" => opts.include_partial_holes = flag()?,
                "limitHoleDiameter" => opts.limit_hole_diameter = flag()?,
                "maximumHoleDiameter" => {
                    // Preserve literal millimetres exactly across repeated saves.
                    opts.maximum_hole_diameter = text
                        .trim()
                        .strip_suffix("mm")
                        .unwrap_or(text)
                        .trim()
                        .parse::<f64>()
                        .ok()
                        .or_else(|| evaluate_str(text, Some(Unit::Mm)).as_f64())
                        .filter(|d| d.is_finite())
                        .ok_or_else(|| ModificationError::Number(text.into()))?
                }
                _ => {}
            }
        }
        Ok(opts)
    }
}

impl HoleGroupActionMapping {
    /// `getMatchingGroupIndices`: the entries whose signature fits every hole of the group
    /// (turned round where needed), in order.
    pub fn matching_group_indices(
        &self,
        group: &HoleGroup,
    ) -> Result<Vec<usize>, BadOptionalAccess> {
        let opts = super::hole_signature::HoleMatchingOptions {
            color: true,
            symmetric: true,
            check_split_face: true,
            ..super::hole_signature::HoleMatchingOptions::default()
        };
        let mut out = Vec::new();
        for (i, e) in self.entries.iter().enumerate() {
            if group.matches_signature(&e.signature, &opts, true)? {
                out.push(i);
            }
        }
        Ok(out)
    }
}

impl HoleGroupActionMapping {
    /// `getAsXmlFragment`: a `HoleData` element. The model selection, when one is stored,
    /// and the manufacturing model, when the selection is not the setup models and a model is
    /// named, are attributes; then the `HoleGroupEntries` (each group's signature, its action
    /// and, for a template action, the template id and the thread when one is chosen), the
    /// bodies of a selected-models selection (`ModelBodies`, each `Body` by `RefId`) and the
    /// staged edits (`Modifications`) follow.
    pub fn to_xml(&self) -> Result<Element, BadOptionalAccess> {
        let mut root = Element::new("HoleData");
        if let Some(mode) = self.model_selection {
            root.set_attr("ModelSelection", mode.token());
        }
        let mut entries = Element::new("HoleGroupEntries");
        for e in &self.entries {
            let mut g = Element::new("HoleGroup")
                .child(e.signature.to_xml()?)
                .attr("Action", e.action.as_str());
            if e.action == HoleGroupAction::HoleTemplate {
                g = g.attr("Template", e.template.unwrap_or(0).to_string());
                if let Some(t) = e.thread.as_deref().filter(|t| !t.is_empty()) {
                    g = g.attr("Thread", t);
                }
            }
            entries = entries.child(g);
        }
        root = root.child(entries);
        if let Some(opts) = &self.options {
            root = root.child(opts.parameter_xml());
        }
        if self.model_selection == Some(ModelSelectionMode::SelectedModels)
            && !self.model_bodies.is_empty()
        {
            let mut bodies = Element::new("ModelBodies");
            for b in &self.model_bodies {
                let id = if b.is_empty() { "0" } else { b.as_str() };
                bodies = bodies.child(Element::new("Body").attr("RefId", id));
            }
            root = root.child(bodies);
        }
        if self
            .model_selection
            .is_some_and(|m| m != ModelSelectionMode::SetupModels)
            && !self.manufacturing_model.is_empty()
        {
            root.set_attr("ManufacturingModel", self.manufacturing_model.clone());
        }
        if !self.modifications.is_empty() {
            let mut mods = Element::new("Modifications");
            for m in &self.modifications {
                mods = mods.child(m.to_xml()?);
            }
            root = root.child(mods);
        }
        Ok(root)
    }

    /// `HoleGroupActionMapping(const DOM::Element&)`: the mapping read from its element. A
    /// group without an `Action` is skipped, an unknown action is ignore, and a group whose
    /// signature is missing or not valid is dropped; a body without a `RefId` has no reference.
    pub fn from_xml(e: &Element) -> Result<Self, ModificationError> {
        let mut m = HoleGroupActionMapping {
            model_selection: e.get("ModelSelection").map(ModelSelectionMode::from_token),
            manufacturing_model: e.get("ManufacturingModel").unwrap_or_default().to_string(),
            ..HoleGroupActionMapping::default()
        };
        for c in &e.children {
            match c.name.as_str() {
                "HoleGroupEntries" => {
                    for g in c.find_all("HoleGroup") {
                        let Some(action) = g.get("Action") else {
                            continue;
                        };
                        let action = HoleGroupAction::from_name(action).unwrap_or_default();
                        let template = g.get("Template").map(stoul).transpose()?.map(u64::from);
                        let thread = g.get("Thread").map(str::to_string);
                        let mut signature = None;
                        for s in g.find_all("holeSignature") {
                            signature = Some(HoleSignature::from_xml(s)?);
                        }
                        let Some(signature) = signature.filter(HoleSignature::is_valid) else {
                            continue;
                        };
                        m.entries.push(HoleGroupEntry {
                            signature,
                            action,
                            template,
                            thread,
                        });
                    }
                }
                "OptionsPars" => m.options = Some(HoleManagerOptions::read_parameters(c)?),
                "ModelBodies" => {
                    for b in c.find_all("Body") {
                        let r = match b.get("RefId") {
                            Some(v) => stoi(v)?.to_string(),
                            None => String::new(),
                        };
                        m.model_bodies.push(r);
                    }
                }
                "Modifications" => {
                    for x in c.find_all("Modification") {
                        if let Some(md) = HoleGroupsModification::from_xml(x)? {
                            m.modifications.push(md);
                        }
                    }
                }
                _ => {}
            }
        }
        Ok(m)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::holes::modification::ModificationKind;
    use crate::holes::modification::tests::bore;

    #[test]
    fn persisted_options_keep_explicit_false_and_units() {
        let opts = HoleManagerOptions {
            template_library_location: "local://A & B/it's".into(),
            machining_types: 5,
            only_include_templates_with_priority: true,
            display_template_colors: false,
            include_partial_holes: true,
            limit_hole_diameter: true,
            maximum_hole_diameter: 8.35,
        };
        let mapping = HoleGroupActionMapping {
            options: Some(opts.clone()),
            ..Default::default()
        };
        let xml = mapping.to_xml().unwrap().to_document();
        let read = |s| {
            HoleGroupActionMapping::from_xml(&crate::xml::parse(s).unwrap())
                .unwrap()
                .options
        };
        assert_eq!(read(&xml), Some(opts));
        assert_eq!(read("<HoleData/>"), None);
        let partial=read(r#"<HoleData><OptionsPars><parameter name="holemanager_maximumHoleDiameter" expression="0.5in"/><holemanager_displayTemplateColors value="0"/></OptionsPars></HoleData>"#).unwrap();
        assert_eq!(
            partial,
            HoleManagerOptions {
                maximum_hole_diameter: 12.7,
                display_template_colors: false,
                ..Default::default()
            }
        );
    }

    #[test]
    fn hole_data_round_trips_and_skips_groups_without_action() {
        let sig = bore(3.0, 0.0, [0.0, 0.0, 1.0], 1).signature.signature;
        let m = HoleGroupActionMapping {
            entries: vec![
                HoleGroupEntry {
                    signature: sig.clone(),
                    action: HoleGroupAction::HoleTemplate,
                    template: Some(5),
                    thread: Some("M6x1".into()),
                },
                HoleGroupEntry {
                    signature: sig.clone(),
                    action: HoleGroupAction::SimpleDrill,
                    template: None,
                    thread: None,
                },
            ],
            options: None,
            model_selection: Some(ModelSelectionMode::SelectedModels),
            model_bodies: vec!["12".into(), "13".into()],
            manufacturing_model: "mm".into(),
            modifications: vec![HoleGroupsModification::new(
                sig,
                0,
                ModificationKind::Merge(vec![1]),
            )],
        };
        let x = m.to_xml().unwrap();
        assert_eq!(x.get("ModelSelection"), Some("SelectedModels"));
        assert_eq!(x.get("ManufacturingModel"), Some("mm"));
        let g = x.find("HoleGroupEntries").unwrap();
        assert_eq!(g.children[0].get("Template"), Some("5"));
        assert_eq!(g.children[1].get("Template"), None);
        let back = HoleGroupActionMapping::from_xml(&x).unwrap();
        assert_eq!(back.to_xml().unwrap(), x);
        assert_eq!(back.model_bodies, m.model_bodies);
        assert_eq!(back.model_selection, m.model_selection);
        assert_eq!(back.manufacturing_model, "mm");
        assert_eq!(back.modifications.len(), 1);

        let mut x2 = x.clone();
        x2.children[0].children[0]
            .attrs
            .retain(|(k, _)| k != "Action");
        x2.set_attr("ModelSelection", "bogus");
        let back = HoleGroupActionMapping::from_xml(&x2).unwrap();
        assert_eq!(back.entries.len(), 1);
        assert_eq!(back.model_selection, Some(ModelSelectionMode::SetupModels));
    }
}
