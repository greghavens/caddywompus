//! A component's nest authoring: how nesting treats the component, kept with the component
//! as a JSON object.
//!
//! Every value is optional. An authored component type overrides the type detected from the
//! component's contents; a detected type can itself be ignored by the component's ignore
//! flags. Numbers that are not set read as NaN; the flip that is not set reads as flipped for
//! a component that is nested automatically or as a body.

use serde_json::{Map, Value};

/// How nesting treats a component.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NestComponentType {
    /// Not authored: the type is detected from the component's contents.
    Automatic,
    /// Sheet metal, nested by its flat pattern.
    SheetMetal,
    /// A body, nested by its silhouette on its nesting face.
    Body,
    /// Sketches, nested by their profiles.
    Sketch,
    /// Left out of nesting.
    Ignore,
}

impl NestComponentType {
    /// The type's number (0 automatic, 1 sheet metal, 2 body, 3 sketch, 4 ignore).
    #[must_use]
    pub fn number(self) -> i32 {
        match self {
            Self::Automatic => 0,
            Self::SheetMetal => 1,
            Self::Body => 2,
            Self::Sketch => 3,
            Self::Ignore => 4,
        }
    }

    /// The text the authoring stores for the type (`None` for automatic, which is stored by
    /// leaving the type out).
    fn text(self) -> Option<&'static str> {
        match self {
            Self::Automatic => None,
            Self::SheetMetal => Some("SheetMetal"),
            Self::Body => Some("Body"),
            Self::Sketch => Some("Sketch"),
            Self::Ignore => Some("Ignore"),
        }
    }
}

/// Ignore flag: a component detected as sheet metal is ignored.
pub const IGNORE_SHEET_METAL: i32 = 1;
/// Ignore flag: a component detected as sketches is ignored.
pub const IGNORE_SKETCH: i32 = 2;
/// Ignore flag: a component detected as a body is ignored.
pub const IGNORE_BODY: i32 = 4;

/// How an authored component's thickness is found.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ThicknessType {
    /// The authored thickness.
    Authored,
    /// Calculated from the component's geometry.
    Automatic,
}

/// A value given as a number and, optionally, the expression it came from.
#[derive(Clone, Debug, PartialEq)]
pub struct AuthoredValue {
    /// The value (NaN when not set).
    pub value: f64,
    /// The expression, when one was given.
    pub expression: Option<String>,
}

/// A component's nest authoring.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct NestAuthoring {
    object: Map<String, Value>,
}

impl NestAuthoring {
    /// The authoring held in `text`; text that is not a JSON object is no authoring.
    #[must_use]
    pub fn parse(text: &str) -> Self {
        match serde_json::from_str::<Value>(text) {
            Ok(Value::Object(object)) => Self { object },
            _ => Self::default(),
        }
    }

    /// The authoring as stored: compact JSON with its keys in order.
    #[must_use]
    pub fn to_text(&self) -> String {
        let sorted: std::collections::BTreeMap<&String, &Value> = self.object.iter().collect();
        serde_json::to_string(&sorted).unwrap_or_default()
    }

    /// Whether nothing is authored.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.object.is_empty()
    }

    fn number(&self, key: &str) -> f64 {
        self.object
            .get(key)
            .map_or(f64::NAN, |v| v.as_f64().unwrap_or(0.0))
    }

    fn set_number(&mut self, key: &str, value: f64) {
        if value.is_nan() {
            self.object.remove(key);
        } else {
            self.object.insert(key.into(), Value::from(value));
        }
    }

    /// A stored whole number; any other value reads as zero.
    fn integer(&self, key: &str) -> Option<i32> {
        self.object.get(key).map(|v| {
            v.as_f64()
                .filter(|x| {
                    x.fract() == 0.0 && *x >= f64::from(i32::MIN) && *x <= f64::from(i32::MAX)
                })
                .map_or(0, |x| x as i32)
        })
    }

    fn text(&self, key: &str) -> Option<String> {
        self.object
            .get(key)
            .map(|v| v.as_str().unwrap_or_default().to_owned())
    }

    /// The authored component type: the stored text matched exactly, anything else automatic.
    #[must_use]
    pub fn component_type(&self) -> NestComponentType {
        match self.text("ComponentType").as_deref() {
            Some("SheetMetal") => NestComponentType::SheetMetal,
            Some("Body") => NestComponentType::Body,
            Some("Sketch") => NestComponentType::Sketch,
            Some("Ignore") => NestComponentType::Ignore,
            _ => NestComponentType::Automatic,
        }
    }

    /// Sets the authored component type; automatic leaves the type out.
    pub fn set_component_type(&mut self, kind: NestComponentType) {
        match kind.text() {
            Some(t) => {
                self.object.insert("ComponentType".into(), Value::from(t));
            }
            None => {
                self.object.remove("ComponentType");
            }
        }
    }

    /// Whether the body is nested seen from the side away from its nesting face. Not set:
    /// flipped for an automatic or body component, not for the others.
    #[must_use]
    pub fn is_flipped(&self) -> bool {
        match self.object.get("Flipped") {
            Some(v) => v.as_bool().unwrap_or(false),
            None => matches!(
                self.component_type(),
                NestComponentType::Automatic | NestComponentType::Body
            ),
        }
    }

    /// Sets the flip.
    pub fn set_flipped(&mut self, flipped: bool) {
        self.object.insert("Flipped".into(), Value::from(flipped));
    }

    /// Whether a body is authored (the body itself carries the mark).
    #[must_use]
    pub fn has_body(&self) -> bool {
        self.object.contains_key("Body")
    }

    /// Records whether a body is authored.
    pub fn set_has_body(&mut self, has: bool) {
        if has {
            self.object.insert("Body".into(), Value::from(true));
        } else {
            self.object.remove("Body");
        }
    }

    /// Whether a nesting face is authored (the face itself carries the mark).
    #[must_use]
    pub fn has_face(&self) -> bool {
        self.object.contains_key("Face")
    }

    /// Records whether a nesting face is authored.
    pub fn set_has_face(&mut self, has: bool) {
        if has {
            self.object.insert("Face".into(), Value::from(true));
        } else {
            self.object.remove("Face");
        }
    }

    /// The authored offset (NaN when not set).
    #[must_use]
    pub fn offset(&self) -> f64 {
        self.number("Offset")
    }

    /// Sets the authored offset; NaN removes it.
    pub fn set_offset(&mut self, offset: f64) {
        self.set_number("Offset", offset);
    }

    fn value(&self, key: &str, expression_key: &str) -> AuthoredValue {
        AuthoredValue {
            value: self.number(key),
            expression: self.text(expression_key),
        }
    }

    fn set_value(&mut self, key: &str, expression_key: &str, value: &AuthoredValue) {
        self.object.remove(key);
        self.object.remove(expression_key);
        if value.value.is_nan() {
            return;
        }
        self.object.insert(key.into(), Value::from(value.value));
        match &value.expression {
            Some(e) => {
                self.object
                    .insert(expression_key.into(), Value::from(e.as_str()));
            }
            None => {
                self.object.remove(expression_key);
            }
        }
    }

    /// The authored thickness and its expression.
    #[must_use]
    pub fn thickness(&self) -> AuthoredValue {
        self.value("Thickness", "ThicknessExpression")
    }

    /// Sets the authored thickness; a NaN value removes it and its expression.
    pub fn set_thickness(&mut self, thickness: &AuthoredValue) {
        self.set_value("Thickness", "ThicknessExpression", thickness);
    }

    /// How the thickness is found: from the stored type for an authored component (authored
    /// when not stored), always automatic for one that is not.
    #[must_use]
    pub fn thickness_type(&self) -> ThicknessType {
        if self.component_type() == NestComponentType::Automatic {
            return ThicknessType::Automatic;
        }
        match self.integer("ThicknessType") {
            Some(t) if t != 0 => ThicknessType::Automatic,
            _ => ThicknessType::Authored,
        }
    }

    /// Sets how the thickness is found.
    pub fn set_thickness_type(&mut self, kind: ThicknessType) {
        let t = i32::from(kind == ThicknessType::Automatic);
        self.object.insert("ThicknessType".into(), Value::from(t));
    }

    /// The authored grain orientation and its expression.
    #[must_use]
    pub fn grain_orientation(&self) -> AuthoredValue {
        self.value("GrainOrientation", "GrainOrientationExpression")
    }

    /// Sets the authored grain orientation; a NaN value removes it and its expression.
    pub fn set_grain_orientation(&mut self, grain: &AuthoredValue) {
        self.set_value("GrainOrientation", "GrainOrientationExpression", grain);
    }

    /// The authored translation configuration (empty when not set).
    #[must_use]
    pub fn translation_configuration(&self) -> String {
        self.text("TransConfig").unwrap_or_default()
    }

    /// Sets the translation configuration.
    pub fn set_translation_configuration(&mut self, config: &str) {
        self.object
            .insert("TransConfig".into(), Value::from(config));
    }

    /// The detected types the component ignores ([`IGNORE_SKETCH`] when not set).
    #[must_use]
    pub fn ignored_automatic_types(&self) -> i32 {
        self.integer("IgnoreAuto").unwrap_or(IGNORE_SKETCH)
    }

    /// Sets the detected types the component ignores.
    pub fn set_ignored_automatic_types(&mut self, flags: i32) {
        self.object
            .insert("IgnoreAuto".into(), Value::from(flags & 0xff));
    }

    /// The overriding quantity (0 when not set).
    #[must_use]
    pub fn override_quantity(&self) -> i32 {
        self.integer("QuantityOverride").unwrap_or(0)
    }

    /// Whether a quantity override is set.
    #[must_use]
    pub fn is_quantity_override(&self) -> bool {
        self.object.contains_key("QuantityOverride")
    }

    /// Sets the overriding quantity; `None` clears it.
    pub fn set_override_quantity(&mut self, quantity: Option<i32>) {
        match quantity {
            Some(q) => {
                self.object
                    .insert("QuantityOverride".into(), Value::from(q));
            }
            None => {
                self.object.remove("QuantityOverride");
            }
        }
    }

    /// The type the component is nested as: the authored type, or else the detected one
    /// unless the ignore flags leave it out.
    #[must_use]
    pub fn effective_type(&self, detected: NestComponentType) -> NestComponentType {
        let authored = self.component_type();
        if authored != NestComponentType::Automatic {
            return authored;
        }
        let flags = self.ignored_automatic_types();
        let ignored = match detected {
            NestComponentType::Body => flags & IGNORE_BODY != 0,
            NestComponentType::SheetMetal => flags & IGNORE_SHEET_METAL != 0,
            NestComponentType::Sketch => flags & IGNORE_SKETCH != 0,
            _ => false,
        };
        if ignored {
            NestComponentType::Ignore
        } else {
            detected
        }
    }
}

/// What a component holds, for detecting its type.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ComponentContents {
    /// The component is sheet metal with a flat pattern to nest: an aggregated flat pattern,
    /// a flat body, or a valid flat pattern.
    pub sheet_metal_with_flat: bool,
    /// The component has bodies.
    pub has_body: bool,
    /// The component has sketches.
    pub has_sketch: bool,
    /// The component has child occurrences.
    pub has_children: bool,
    /// The component is the design's root.
    pub is_root: bool,
    /// The component is aggregated and the root has child occurrences.
    pub aggregated_under_root: bool,
}

/// The type detected from a component's contents: sheet metal with a flat pattern, else a
/// body, else sketches, else automatic (nothing to nest); a component with child occurrences
/// is ignored when it is the root or is aggregated under a root with children.
#[must_use]
pub fn detected_type(contents: &ComponentContents) -> NestComponentType {
    let kind = if contents.sheet_metal_with_flat {
        NestComponentType::SheetMetal
    } else if contents.has_body {
        NestComponentType::Body
    } else if contents.has_sketch {
        NestComponentType::Sketch
    } else {
        return NestComponentType::Automatic;
    };
    if contents.has_children && (contents.is_root || contents.aggregated_under_root) {
        NestComponentType::Ignore
    } else {
        kind
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_component_type_is_stored_as_text_and_matched_exactly() {
        let mut a = NestAuthoring::default();
        assert_eq!(a.component_type(), NestComponentType::Automatic);
        for (kind, text) in [
            (NestComponentType::SheetMetal, "SheetMetal"),
            (NestComponentType::Body, "Body"),
            (NestComponentType::Sketch, "Sketch"),
            (NestComponentType::Ignore, "Ignore"),
        ] {
            a.set_component_type(kind);
            assert_eq!(a.to_text(), format!(r#"{{"ComponentType":"{text}"}}"#));
            assert_eq!(NestAuthoring::parse(&a.to_text()).component_type(), kind);
        }
        a.set_component_type(NestComponentType::Automatic);
        assert!(a.is_empty());
        for other in [r#"{"ComponentType":"body"}"#, r#"{"ComponentType":2}"#] {
            assert_eq!(
                NestAuthoring::parse(other).component_type(),
                NestComponentType::Automatic
            );
        }
        assert!(NestAuthoring::parse("[1]").is_empty());
    }

    #[test]
    fn an_unset_flip_reads_as_flipped_for_automatic_and_body_components() {
        let mut a = NestAuthoring::default();
        assert!(a.is_flipped());
        a.set_component_type(NestComponentType::Body);
        assert!(a.is_flipped());
        for kind in [
            NestComponentType::SheetMetal,
            NestComponentType::Sketch,
            NestComponentType::Ignore,
        ] {
            a.set_component_type(kind);
            assert!(!a.is_flipped());
        }
        a.set_component_type(NestComponentType::Body);
        a.set_flipped(false);
        assert!(!a.is_flipped());
        assert!(!NestAuthoring::parse(r#"{"Flipped":1}"#).is_flipped());
    }

    #[test]
    fn unset_numbers_read_as_nan_and_values_keep_their_expressions() {
        let mut a = NestAuthoring::default();
        assert!(a.offset().is_nan() && a.thickness().value.is_nan());
        assert_eq!(a.thickness().expression, None);
        a.set_thickness(&AuthoredValue {
            value: 0.3,
            expression: Some("3 mm".into()),
        });
        a.set_offset(0.5);
        assert_eq!(
            a.to_text(),
            r#"{"Offset":0.5,"Thickness":0.3,"ThicknessExpression":"3 mm"}"#
        );
        a.set_thickness(&AuthoredValue {
            value: 0.4,
            expression: None,
        });
        assert_eq!(a.to_text(), r#"{"Offset":0.5,"Thickness":0.4}"#);
        a.set_thickness(&AuthoredValue {
            value: f64::NAN,
            expression: Some("x".into()),
        });
        a.set_offset(f64::NAN);
        assert!(a.is_empty());
        // a value that is not a number reads as zero
        assert_eq!(NestAuthoring::parse(r#"{"Offset":"a"}"#).offset(), 0.0);
    }

    #[test]
    fn a_quantity_override_is_set_read_and_cleared() {
        let mut a = NestAuthoring::parse("{}");
        assert!(!a.is_quantity_override());
        assert_eq!(a.override_quantity(), 0);
        a.set_override_quantity(Some(5));
        assert!(a.is_quantity_override());
        assert_eq!(a.override_quantity(), 5);
        assert_eq!(a.to_text(), r#"{"QuantityOverride":5}"#);
        // a value that is not a whole number reads as 0, still as an override
        let b = NestAuthoring::parse(r#"{"QuantityOverride":2.5}"#);
        assert!(b.is_quantity_override());
        assert_eq!(b.override_quantity(), 0);
        a.set_override_quantity(None);
        assert!(!a.is_quantity_override());
        assert_eq!(a.to_text(), "{}");
    }

    #[test]
    fn the_thickness_is_automatic_unless_an_authored_component_says_otherwise() {
        let mut a = NestAuthoring::default();
        assert_eq!(a.thickness_type(), ThicknessType::Automatic);
        a.set_thickness_type(ThicknessType::Authored);
        assert_eq!(a.thickness_type(), ThicknessType::Automatic);
        a.set_component_type(NestComponentType::Body);
        assert_eq!(a.thickness_type(), ThicknessType::Authored);
        a.set_thickness_type(ThicknessType::Automatic);
        assert_eq!(a.thickness_type(), ThicknessType::Automatic);
        let mut b = NestAuthoring::default();
        b.set_component_type(NestComponentType::Sketch);
        assert_eq!(b.thickness_type(), ThicknessType::Authored);
    }

    #[test]
    fn detected_types_are_ignored_by_flag_sketches_by_default() {
        // flags that are not a whole number read as none
        assert_eq!(
            NestAuthoring::parse(r#"{"IgnoreAuto":4.5}"#).ignored_automatic_types(),
            0
        );
        let a = NestAuthoring::default();
        assert_eq!(a.ignored_automatic_types(), IGNORE_SKETCH);
        assert_eq!(
            a.effective_type(NestComponentType::Sketch),
            NestComponentType::Ignore
        );
        assert_eq!(
            a.effective_type(NestComponentType::Body),
            NestComponentType::Body
        );
        let mut b = NestAuthoring::default();
        b.set_ignored_automatic_types(IGNORE_BODY | IGNORE_SHEET_METAL);
        assert_eq!(
            b.effective_type(NestComponentType::Body),
            NestComponentType::Ignore
        );
        assert_eq!(
            b.effective_type(NestComponentType::SheetMetal),
            NestComponentType::Ignore
        );
        assert_eq!(
            b.effective_type(NestComponentType::Sketch),
            NestComponentType::Sketch
        );
        assert_eq!(
            b.effective_type(NestComponentType::Automatic),
            NestComponentType::Automatic
        );
        // an authored type is never ignored
        b.set_component_type(NestComponentType::Body);
        assert_eq!(
            b.effective_type(NestComponentType::Sketch),
            NestComponentType::Body
        );
    }

    #[test]
    fn a_component_is_detected_by_what_it_holds() {
        let c = |sm, body, sketch| ComponentContents {
            sheet_metal_with_flat: sm,
            has_body: body,
            has_sketch: sketch,
            ..ComponentContents::default()
        };
        assert_eq!(
            detected_type(&c(true, true, true)),
            NestComponentType::SheetMetal
        );
        assert_eq!(
            detected_type(&c(false, true, true)),
            NestComponentType::Body
        );
        assert_eq!(
            detected_type(&c(false, false, true)),
            NestComponentType::Sketch
        );
        assert_eq!(
            detected_type(&c(false, false, false)),
            NestComponentType::Automatic
        );
        // children make the root, or a component aggregated under a root with children, ignored
        let mut parent = c(false, true, false);
        parent.has_children = true;
        assert_eq!(detected_type(&parent), NestComponentType::Body);
        parent.is_root = true;
        assert_eq!(detected_type(&parent), NestComponentType::Ignore);
        parent.is_root = false;
        parent.aggregated_under_root = true;
        assert_eq!(detected_type(&parent), NestComponentType::Ignore);
        parent.has_children = false;
        assert_eq!(detected_type(&parent), NestComponentType::Body);
    }
}
