//! The section view style and detail view style a new drawing holds.
//!
//! A new drawing has one of each, both named after the drawing's measurement: "Metric50"
//! in a metric drawing, "Imperial24" otherwise. Their sizes follow the measurement too.
//! Every text uses text style "Standard", every line linetype "Continuous", and every
//! colour is the layer's except the hatch background of a section view, which has none.
//! The styles are the current section view and detail view styles, and the drawing
//! variables name them.

use super::visual_styles::StyleColor;

/// The name of both view styles of a drawing with the given measurement.
#[must_use]
pub fn view_style_name(metric: bool) -> &'static str {
    if metric { "Metric50" } else { "Imperial24" }
}

/// A text of a view style: text style "Standard", the layer's colour and a height.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ViewText {
    /// The text colour.
    pub color: StyleColor,
    /// The text height.
    pub height: f64,
}

/// A line of a view style: linetype "Continuous", a line weight and the layer's colour.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ViewLine {
    /// The line weight in hundredths of a millimetre.
    pub weight: i32,
    /// The line colour.
    pub color: StyleColor,
}

/// The values of a section view style, in the order the binary format records them.
#[derive(Clone, Debug, PartialEq)]
pub struct SectionViewStyleDef {
    /// The name, also its description and display name.
    pub name: &'static str,
    /// The style flags.
    pub flags: u32,
    /// The identifier text.
    pub identifier: ViewText,
    /// The colour of the start and end arrows (both use the default arrow head).
    pub arrow_color: StyleColor,
    /// The arrow size.
    pub arrow_size: f64,
    /// The letters an identifier never uses.
    pub excluded_letters: &'static str,
    /// How far the arrow extends past its line.
    pub arrow_extension: f64,
    /// Where the identifier sits.
    pub identifier_position: i32,
    /// The identifier's offset.
    pub identifier_offset: f64,
    /// Where the arrow sits.
    pub arrow_position: i32,
    /// The cutting plane line.
    pub plane_line: ViewLine,
    /// The end and bend lines.
    pub bend_line: ViewLine,
    /// How far an end line runs past the cut.
    pub end_line_overshoot: f64,
    /// The length of an end line.
    pub end_line_length: f64,
    /// The length of a bend line.
    pub bend_line_length: f64,
    /// The view label text.
    pub label: ViewText,
    /// Where the view label attaches.
    pub label_attachment: i32,
    /// The view label's offset.
    pub label_offset: f64,
    /// The view label's alignment.
    pub label_alignment: i32,
    /// The view label's field pattern.
    pub label_pattern: &'static str,
    /// The hatch colour.
    pub hatch_color: StyleColor,
    /// The hatch background colour.
    pub hatch_background: StyleColor,
    /// The hatch pattern name.
    pub hatch_pattern: &'static str,
    /// The hatch pattern scale.
    pub hatch_scale: f64,
    /// The hatch transparency value.
    pub hatch_transparency: i32,
    /// The two switches after the hatch transparency, both off.
    pub switches: [bool; 2],
    /// The hatch angles in radians.
    pub hatch_angles: [f64; 6],
}

/// The values of a detail view style, in the order the binary format records them.
#[derive(Clone, Debug, PartialEq)]
pub struct DetailViewStyleDef {
    /// The name, also its description and display name.
    pub name: &'static str,
    /// The style flags.
    pub flags: u32,
    /// The identifier text.
    pub identifier: ViewText,
    /// The identifier's text that follows the arrow (empty).
    pub identifier_suffix: &'static str,
    /// The identifier's offset.
    pub identifier_offset: f64,
    /// Where the identifier sits.
    pub identifier_placement: u8,
    /// The colour of the arrow (the default arrow head).
    pub arrow_color: StyleColor,
    /// The arrow size.
    pub arrow_size: f64,
    /// The detail boundary line.
    pub boundary_line: ViewLine,
    /// The view label text.
    pub label: ViewText,
    /// Where the view label attaches.
    pub label_attachment: i32,
    /// The view label's offset.
    pub label_offset: f64,
    /// The view label's alignment.
    pub label_alignment: i32,
    /// The view label's field pattern.
    pub label_pattern: &'static str,
    /// The connection line.
    pub connection_line: ViewLine,
    /// The border line.
    pub border_line: ViewLine,
    /// The model edge kind (0 smooth).
    pub model_edge: u8,
}

/// The hatch angles of a section view, in degrees.
const HATCH_DEGREES: [f64; 6] = [0.0, 90.0, 15.0, 75.0, -15.0, 105.0];

/// The section view style of a new drawing with the given measurement.
#[must_use]
pub fn section_view_style(metric: bool) -> SectionViewStyleDef {
    let m = |metric_value: f64, imperial: f64| if metric { metric_value } else { imperial };
    let text = |height: f64| ViewText {
        color: StyleColor::ByLayer,
        height,
    };
    SectionViewStyleDef {
        name: view_style_name(metric),
        flags: 0x2 | 0x4 | 0x40 | if metric { 0x20 } else { 0x8 },
        identifier: text(m(5.0, 0.24)),
        arrow_color: StyleColor::ByLayer,
        arrow_size: m(5.0, 0.24),
        excluded_letters: "I, O, Q, S, X, Z",
        arrow_extension: m(10.0, 0.48),
        identifier_position: if metric { 0 } else { 3 },
        identifier_offset: m(2.5, 0.18),
        arrow_position: i32::from(!metric),
        plane_line: ViewLine {
            weight: 25,
            color: StyleColor::ByLayer,
        },
        bend_line: ViewLine {
            weight: 50,
            color: StyleColor::ByLayer,
        },
        end_line_overshoot: m(5.0, 0.24),
        end_line_length: m(2.5, 0.0),
        bend_line_length: m(5.0, 0.24),
        label: text(m(5.0, 0.24)),
        label_attachment: i32::from(!metric),
        label_offset: m(15.0, 0.75),
        label_alignment: 1,
        label_pattern: if metric {
            "%<\\AcVar ViewSectionStartId>%-%<\\AcVar ViewSectionEndId>% \
             (%<\\AcVar ViewScale \\f \"%sn\">%)"
        } else {
            "%<\\AcVar ViewType \\f \"%tc1\">% %<\\AcVar ViewSectionStartId>%-\
             %<\\AcVar ViewSectionEndId>%\\PSCALE %<\\AcVar ViewScale \\f \"%sn\">%"
        },
        hatch_color: StyleColor::ByLayer,
        hatch_background: StyleColor::NoColor,
        hatch_pattern: "ANSI31",
        hatch_scale: 1.0,
        hatch_transparency: 0,
        switches: [false; 2],
        hatch_angles: HATCH_DEGREES.map(|d| d * std::f64::consts::PI / 180.0),
    }
}

/// The detail view style of a new drawing with the given measurement.
#[must_use]
pub fn detail_view_style(metric: bool) -> DetailViewStyleDef {
    let m = |metric_value: f64, imperial: f64| if metric { metric_value } else { imperial };
    let text = |height: f64| ViewText {
        color: StyleColor::ByLayer,
        height,
    };
    let line = ViewLine {
        weight: 25,
        color: StyleColor::ByLayer,
    };
    DetailViewStyleDef {
        name: view_style_name(metric),
        flags: 0x3,
        identifier: text(m(5.0, 0.24)),
        identifier_suffix: "",
        identifier_offset: m(5.0, 0.36),
        identifier_placement: if metric { 1 } else { 3 },
        arrow_color: StyleColor::ByLayer,
        arrow_size: m(5.0, 0.24),
        boundary_line: line,
        label: text(m(5.0, 0.24)),
        label_attachment: i32::from(!metric),
        label_offset: m(15.0, 0.75),
        label_alignment: 1,
        label_pattern: if metric {
            "%<\\AcVar ViewDetailId>% (%<\\AcVar ViewScale \\f \"%sn\">%)"
        } else {
            "%<\\AcVar ViewType \\f \"%tc1\">% %<\\AcVar ViewDetailId>%\\PSCALE \
             %<\\AcVar ViewScale \\f \"%sn\">%"
        },
        connection_line: line,
        border_line: line,
        model_edge: 0,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn names_and_sizes_follow_the_measurement() {
        let (si, sm) = (section_view_style(false), section_view_style(true));
        assert_eq!((si.name, sm.name), ("Imperial24", "Metric50"));
        assert_eq!((si.flags, sm.flags), (0x4e, 0x66));
        assert_eq!((si.identifier.height, sm.identifier.height), (0.24, 5.0));
        assert_eq!((si.label_offset, sm.label_offset), (0.75, 15.0));
        assert_eq!(si.hatch_background, StyleColor::NoColor);
        assert!((si.hatch_angles[1] - std::f64::consts::FRAC_PI_2).abs() < 1e-15);
        assert!(
            si.label_pattern
                .ends_with("\\PSCALE %<\\AcVar ViewScale \\f \"%sn\">%")
        );
        assert!(
            sm.label_pattern
                .ends_with(" (%<\\AcVar ViewScale \\f \"%sn\">%)")
        );

        let (di, dm) = (detail_view_style(false), detail_view_style(true));
        assert_eq!((di.name, dm.name), ("Imperial24", "Metric50"));
        assert_eq!(di.flags, 3);
        assert_eq!((di.identifier_offset, dm.identifier_offset), (0.36, 5.0));
        assert_eq!((di.identifier_placement, dm.identifier_placement), (3, 1));
        assert_eq!((di.label_attachment, dm.label_attachment), (1, 0));
        assert!(di.label_pattern.starts_with("%<\\AcVar ViewType"));
        assert_eq!(
            dm.label_pattern,
            "%<\\AcVar ViewDetailId>% (%<\\AcVar ViewScale \\f \"%sn\">%)"
        );
    }
}
