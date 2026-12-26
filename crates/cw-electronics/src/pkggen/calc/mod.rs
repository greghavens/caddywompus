//! Package calculators: from the dialog record of one package type to the
//! footprint elements, the package name and description, the 3D model
//! parameters and the package metadata.
//!
//! The shared land-pattern arithmetic (pad sizes from lead tolerances and
//! fillet goals, plated pad and drill sizes, silkscreen and assembly
//! outlines, pin-one marker, name and value texts, paste apertures) lives
//! here; each package type adds its own layout.

use super::constant;
use super::footprint::{BoundingBox, Circle, Elem, Pad, Rect, Text, Wire};
use super::ipc;
use super::py::{Num, Value, fixed_rounded};
use super::record::{GenError, GenResult, Record, pick, sqrt};

/// Unit conversion of the hosting design.
#[derive(Clone, Debug, PartialEq)]
pub struct Units {
    /// The design's default length unit (`mm`, `in`, `mil`, ...).
    pub default_length: String,
}

impl Default for Units {
    fn default() -> Self {
        Self {
            default_length: "mm".into(),
        }
    }
}

impl Units {
    /// Converts a value between two unit names.
    pub fn convert(&self, v: f64, from: &str, to: &str) -> GenResult<f64> {
        cw_units::convert(v, from, to, None)
            .map_err(|e| GenError::BadValue(format!("unit conversion: {e:?}")))
    }

    /// Converts centimetres to millimetres.
    pub fn mm(&self, v: f64) -> GenResult<f64> {
        self.convert(v, "cm", "mm")
    }
}

/// State shared by every calculator: the package type, the input record,
/// the metadata built so far and the host's units.
#[derive(Clone, Debug, PartialEq)]
pub struct Base {
    /// Package type.
    pub pkg_type: String,
    /// Input record.
    pub ui: Record,
    /// Metadata (every key of [`constant::META_PROPERTIES`], initially
    /// empty text).
    pub metadata: Record,
    /// Units of the hosting design.
    pub units: Units,
}

impl Base {
    /// A calculator state for a package type.
    pub fn new(pkg_type: &str) -> Self {
        let mut metadata = Record::new();
        for k in constant::META_PROPERTIES {
            metadata.set(k, "");
        }
        Self {
            pkg_type: pkg_type.into(),
            ui: Record::new(),
            metadata,
            units: Units::default(),
        }
    }
}

/// One package type's calculator.
pub trait Calculator {
    /// Shared state.
    fn base(&self) -> &Base;
    /// Shared state, mutable.
    fn base_mut(&mut self) -> &mut Base;
    /// Footprint elements.
    fn footprint(&mut self) -> GenResult<Vec<Elem>>;
    /// Package name.
    fn package_name(&mut self) -> GenResult<String>;
    /// Package description (short line, then the full text in a paragraph).
    fn package_description(&mut self) -> GenResult<String>;
    /// Parameters for the 3D model script.
    fn model_data(&mut self) -> GenResult<Record>;
    /// Package metadata.
    fn metadata(&mut self) -> GenResult<Record>;

    /// Sets the input record.
    fn set_ui_input(&mut self, ui: Record) {
        self.base_mut().ui = ui;
    }
}

/// Base metadata: name, nominal body size and height in millimetres, and
/// the mounting type from the pad kinds of the footprint.
pub fn base_metadata(c: &mut dyn Calculator, rotated: bool) -> GenResult<Record> {
    let name = c.package_name()?;
    c.base_mut().metadata.set("ipcName", name);
    let ui = c.base().ui.clone();
    if [
        "bodyLengthMax",
        "bodyWidthMax",
        "bodyLengthMin",
        "bodyWidthMin",
    ]
    .iter()
    .all(|k| ui.has(k))
    {
        let ten = Num::Int(10);
        let two = Num::Int(2);
        let length = ((ui.n("bodyLengthMax")? + ui.n("bodyLengthMin")?) / two * ten)
            .round(4)
            .text();
        let width = ((ui.n("bodyWidthMax")? + ui.n("bodyWidthMin")?) / two * ten)
            .round(4)
            .text();
        let md = &mut c.base_mut().metadata;
        if rotated {
            md.set("bodyWidth", length);
            md.set("bodyLength", width);
        } else {
            md.set("bodyLength", length);
            md.set("bodyWidth", width);
        }
    }
    if ui.has("bodyHeightMax") {
        let h = (ui.n("bodyHeightMax")? * Num::Int(10)).round(4).text();
        c.base_mut().metadata.set("height", h);
    }
    let (mut smd, mut pth) = (false, false);
    for e in c.footprint()? {
        match e {
            Elem::Smd(_) => smd = true,
            Elem::Pad(_) => pth = true,
            _ => {}
        }
    }
    let md = &mut c.base_mut().metadata;
    if smd {
        md.set("mountingType", "SMD");
    }
    if pth {
        md.set("mountingType", "PTH");
    }
    if smd && pth {
        md.set("mountingType", "COMBO");
    }
    Ok(md.clone())
}

/// Drill size = lead diameter + hole over lead of the density level.
pub fn pad_drill_size(density: i64, terminal_diam: f64) -> GenResult<f64> {
    Ok(terminal_diam + pick(&ipc::PTH_HOLE_DIAMETER_FACTOR, density)?)
}

/// Pad diameter = the larger of drill + 2 × annular ring + fabrication
/// allowance and drill × pad-to-hole ratio.
pub fn pad_diameter(density: i64, terminal_diam: f64, pad_hole_ratio: f64) -> GenResult<f64> {
    let allowance = pick(&ipc::FAB_ALLOWANCE, density)?;
    let drill = pad_drill_size(density, terminal_diam)?;
    let option_1 = drill + 2.0 * ipc::MIN_ANNULAR_RING_WIDTH + allowance;
    let option_2 = drill * pad_hole_ratio;
    Ok(super::footprint::pmax(option_1, option_2))
}

/// SMD pad size and centre distance from lead span and pad (terminal)
/// tolerances, with the heel goal tightened for narrow terminal tolerance
/// under the body.
#[allow(clippy::too_many_arguments)]
pub fn smd_data1(
    ui: &Record,
    lead_span_max: f64,
    lead_span_min: f64,
    pad_width_max: f64,
    pad_width_min: f64,
    pad_height_max: f64,
    pad_height_min: f64,
    body_width_max: f64,
    toe_goal: f64,
    heel_goal: f64,
    side_goal: f64,
) -> GenResult<(f64, f64, f64)> {
    let fab_tol = ui.f("fabricationTolerance")?;
    let place_tol = ui.f("placementTolerance")?;
    let s_max = lead_span_max - pad_width_min * 2.0;
    let s_min = lead_span_min - pad_width_max * 2.0;
    let s_tol = s_max - s_min;
    let l_range = lead_span_max - lead_span_min;
    let t_range = pad_width_max - pad_width_min;
    let w_range = pad_height_max - pad_height_min;
    let s_tol_rms = sqrt(l_range * l_range + t_range * t_range * 2.0)?;
    let s_diff = s_tol - s_tol_rms;
    let s_max_actual = s_max - s_diff / 2.0;
    let s_min_actual = s_min + s_diff / 2.0;
    let s_diff_actual = s_max_actual - s_min_actual;
    let toe_tol =
        sqrt((l_range * l_range) + 4.0 * (fab_tol * fab_tol) + 4.0 * (place_tol * place_tol))?;
    let z_max = lead_span_min + toe_tol + (2.0 * toe_goal);
    let heel_tol = sqrt(
        (s_diff_actual * s_diff_actual) + 4.0 * (fab_tol * fab_tol) + 4.0 * (place_tol * place_tol),
    )?;
    let mut heel_goal = heel_goal;
    if t_range <= 0.0500 && s_min <= body_width_max {
        heel_goal = pick(&[0.0250, 0.0150, 0.0050], ui.i("densityLevel")?)?;
    }
    let g_min = s_max_actual - (2.0 * heel_goal) - heel_tol;
    let side_tol =
        sqrt((w_range * w_range) + 4.0 * (fab_tol * fab_tol) + 4.0 * (place_tol * place_tol))?;
    let y_ref = pad_height_min + 2.0 * side_goal + side_tol;
    Ok(((z_max - g_min) / 2.0, y_ref, (z_max + g_min) / 2.0))
}

/// SMD pad size and centre distance from lead span, terminal length and
/// terminal width ranges and fillet goals.
#[allow(clippy::too_many_arguments)]
pub fn smd_data(
    ui: &Record,
    l_min: f64,
    l_max: f64,
    t_min: f64,
    t_max: f64,
    w_min: f64,
    w_max: f64,
    toe_goal: f64,
    heel_goal: f64,
    side_goal: f64,
) -> GenResult<(f64, f64, f64)> {
    let l_range = l_max - l_min;
    let t_range = t_max - t_min;
    let w_range = w_max - w_min;
    let fab_tol = ui.f("fabricationTolerance")?;
    let place_tol = ui.f("placementTolerance")?;
    let s_tol_rms = sqrt(l_range * l_range + t_range * t_range + t_range * t_range)?;
    let s_max = l_max - (2.0 * t_min);
    let s_min = l_min - (2.0 * t_max);
    let s_tol = s_max - s_min;
    let s_diff = s_tol - s_tol_rms;
    let s_max_actual = s_max - s_diff / 2.0;
    let s_min_actual = s_min + s_diff / 2.0;
    let s_diff_actual = s_max_actual - s_min_actual;
    let toe_tol =
        sqrt((l_range * l_range) + 4.0 * (fab_tol * fab_tol) + 4.0 * (place_tol * place_tol))?;
    let z_max = l_min + toe_tol + (2.0 * toe_goal);
    let heel_tol = sqrt(
        (s_diff_actual * s_diff_actual) + 4.0 * (fab_tol * fab_tol) + 4.0 * (place_tol * place_tol),
    )?;
    let g_min = s_max_actual - (2.0 * heel_goal) - heel_tol;
    let side_tol =
        sqrt((w_range * w_range) + 4.0 * (fab_tol * fab_tol) + 4.0 * (place_tol * place_tol))?;
    let y_ref = w_min + 2.0 * side_goal + side_tol;
    Ok(((z_max - g_min) / 2.0, y_ref, (z_max + g_min) / 2.0))
}

fn mapped(ui: &Record, map: &Value, max: &str, min: &str) -> GenResult<f64> {
    let mut v = ui.f(max)?;
    if map.as_str() == Some(ipc::MAP_NOM) {
        v = (ui.f(max)? + ui.f(min)?) / 2.0;
    }
    if map.as_str() == Some(ipc::MAP_MIN) {
        v = ui.f(min)?;
    }
    Ok(v)
}

/// Body width for the silkscreen by the mapping (maximum, nominal, minimum).
pub fn silkscreen_body_width(ui: &Record, map: &Value) -> GenResult<f64> {
    mapped(ui, map, "bodyWidthMax", "bodyWidthMin")
}

/// Body length for the silkscreen by the mapping.
pub fn silkscreen_body_length(ui: &Record, map: &Value) -> GenResult<f64> {
    mapped(ui, map, "bodyLengthMax", "bodyLengthMin")
}

/// Pad width for the silkscreen by the mapping.
pub fn silkscreen_smd_width(ui: &Record, map: &Value) -> GenResult<f64> {
    mapped(ui, map, "padWidthMax", "padWidthMin")
}

/// Pad length for the silkscreen by the mapping.
pub fn silkscreen_smd_length(ui: &Record, map: &Value) -> GenResult<f64> {
    mapped(ui, map, "padHeightMax", "padHeightMin")
}

/// Paste apertures of a thermal pad: a grid of rectangles centred on the
/// pad.
#[allow(clippy::too_many_arguments)]
pub fn build_solder_paste_of_thermal_pad(
    out: &mut Vec<Elem>,
    pad_length: f64,
    pad_width: f64,
    paste_rows: i64,
    paste_cols: i64,
    aperture_length: f64,
    aperture_width: f64,
    gap_x: f64,
    gap_y: f64,
) {
    let rows = paste_rows as f64;
    let cols = paste_cols as f64;
    let left = (pad_length - cols * aperture_length - (cols - 1.0) * gap_x) / 2.0;
    let top = (pad_width - rows * aperture_width - (rows - 1.0) * gap_y) / 2.0;
    let sx = -pad_length / 2.0 + left;
    let sy = -pad_width / 2.0 + top;
    for i in 0..paste_rows.max(0) {
        for j in 0..paste_cols.max(0) {
            let x = sx + j as f64 * (aperture_length + gap_x);
            let y = sy + i as f64 * (aperture_width + gap_y);
            out.push(Rect::new(x, y, x + aperture_length, y + aperture_width).into());
        }
    }
}

/// Assembly outline (layer 51) of a body centred on the origin.
pub fn build_assembly_body_outline(
    out: &mut Vec<Elem>,
    body_width: f64,
    body_length: f64,
    stroke: f64,
) {
    let (w, l) = (body_width / 2.0, body_length / 2.0);
    out.push(Wire::new(-w, -l, -w, l, stroke).on(51).into());
    out.push(Wire::new(-w, l, w, l, stroke).on(51).into());
    out.push(Wire::new(w, l, w, -l, stroke).on(51).into());
    out.push(Wire::new(w, -l, -w, -l, stroke).on(51).into());
}

/// Pin-one marker dot beside (or above) the first pad.
#[allow(clippy::too_many_arguments)]
pub fn build_silkscreen_pin_one_marker(
    out: &mut Vec<Elem>,
    pin_one_x: f64,
    pin_one_y: f64,
    pad_width: f64,
    pad_height: f64,
    body_width: f64,
    at_left: bool,
) {
    let size = ipc::SILK_DOT_PIN_MARKER_SIZE;
    let clearance = ipc::SILK_PIN_MARKER_DOT_CLEARANCE + size / 2.0;
    let pad_x = pin_one_x - pad_width / 2.0;
    let pad_y = pin_one_y + pad_height / 2.0;
    let x = if pad_x < -body_width / 2.0 {
        if at_left {
            pad_x - clearance
        } else if (-body_width / 2.0 - pad_x).abs() / 2.0 < clearance {
            -body_width / 2.0 - clearance
        } else {
            (pad_x - body_width / 2.0) / 2.0
        }
    } else {
        -body_width / 2.0 - clearance
    };
    let y = if at_left {
        pin_one_y
    } else {
        pad_y + clearance
    };
    out.push(Circle::new(x, y, 0.0, size / 2.0).into());
}

/// Adds the `>NAME` text above and the `>VALUE` text below the footprint's
/// bounding box (which always includes the origin).
pub fn build_footprint_text(
    out: &mut Vec<Elem>,
    pos_x: Option<f64>,
    name_align: &str,
    value_align: &str,
) -> GenResult<()> {
    let mut bb = BoundingBox::default();
    for e in out.iter() {
        bb = bb.union(e.bounding_box()?);
    }
    let cx = (bb.x_min + bb.x_max) / 2.0;
    let cy = (bb.y_min + bb.y_max) / 2.0;
    let dy = bb.y_max - bb.y_min;
    for (value, y, align, layer) in [
        (">NAME", cy + dy / 2.0 + ipc::TEXT_CLEARANCE, name_align, 25),
        (
            ">VALUE",
            cy - dy / 2.0 - ipc::TEXT_CLEARANCE,
            value_align,
            27,
        ),
    ] {
        let mut t = Text::new(value, cx, y);
        if let Some(x) = pos_x {
            t.x = x;
        }
        t.size = ipc::TEXT_FONT_SIZE;
        t.font = ipc::TEXT_FONT.into();
        t.ratio = 8;
        t.align = align.into();
        t.distance = 50;
        t.layer = layer;
        out.push(t.into());
    }
    Ok(())
}

/// The default text placement: centred, name bottom-centre aligned, value
/// top-centre aligned.
pub fn build_footprint_text_default(out: &mut Vec<Elem>, pos_x: Option<f64>) -> GenResult<()> {
    build_footprint_text(out, pos_x, "bottom-center", "top-center")
}

/// Vias around a mounting hole, numbered from 2, clockwise from the top.
pub fn build_footprint_mounting_hole_vias(
    out: &mut Vec<Elem>,
    via_count: i64,
    via_diameter: f64,
    via_center_offset: f64,
    thermal_type: &Value,
    density: i64,
) -> GenResult<()> {
    if via_count == 0 {
        return Err(GenError::DivisionByZero);
    }
    let pi = std::f64::consts::PI;
    let interval = -2.0 * pi / via_count as f64;
    let drill = pad_drill_size(density, via_diameter)?;
    let diameter = pad_diameter(density, via_diameter, 0.0)?;
    for i in 0..via_count.max(0) {
        let a = pi / 2.0 + i as f64 * interval;
        let mut p = Pad::new(
            via_center_offset * a.cos(),
            via_center_offset * a.sin(),
            diameter,
            drill,
        );
        p.name = (i + 2).to_string();
        p.thermals = thermal_text(thermal_type)?;
        out.push(p.into());
    }
    Ok(())
}

/// A thermals attribute value: absent for `None`, the text otherwise.
pub fn thermal_text(v: &Value) -> GenResult<Option<String>> {
    match v {
        Value::None => Ok(None),
        Value::Str(s) => Ok(Some(s.clone())),
        _ => Err(GenError::WrongKind("thermals is not text".into())),
    }
}

/// Silkscreen of a round mounting body around a central pad: a circle when
/// it clears the pad, four arcs between the corners of a square pad, or
/// nothing.
pub fn build_silkscreen_mounting_hole(
    out: &mut Vec<Elem>,
    ui: &Record,
    pad_diameter: f64,
    pad_shape: &Value,
    body_width: f64,
) -> GenResult<()> {
    let stroke = ipc::SILK_STROKE_WIDTH;
    let pad_c = pad_diameter + 2.0 * ipc::SILK_CLEARANCE;
    let silk_w = silkscreen_body_width(ui, ui.req("silkscreenMappingTypeToBody")?)?;
    if pad_shape.as_str() == Some("Square") {
        if body_width * body_width > 2.0 * pad_c * pad_c {
            out.push(Circle::new(0.0, 0.0, stroke, silk_w / 2.0).into());
        } else if silk_w > pad_c {
            let a = pad_c / 2.0;
            let h = 0.5 * sqrt(silk_w * silk_w - pad_c * pad_c)?;
            let r = silk_w / 2.0;
            let curve = (360.0 / std::f64::consts::PI) * super::record::asin(h / r)?;
            out.push(Wire::new(a, -h, a, h, stroke).arc(curve).into());
            out.push(Wire::new(-a, h, -a, -h, stroke).arc(curve).into());
            out.push(Wire::new(h, a, -h, a, stroke).arc(curve).into());
            out.push(Wire::new(-h, -a, h, -a, stroke).arc(curve).into());
        }
    } else if silk_w > pad_c {
        out.push(Circle::new(0.0, 0.0, stroke, silk_w / 2.0).into());
    }
    Ok(())
}

/// Body size text `L X W X H ` in millimetres (nominal length and width,
/// maximum height), along x or y; the long form starts with a phrase.
pub fn body_description(ui: &Record, short: bool, x_direction: bool) -> GenResult<String> {
    let mut d = String::new();
    if !short {
        d.push_str(" with body size ");
    }
    let length = fixed_rounded(
        (ui.f("bodyLengthMax")? + ui.f("bodyLengthMin")?) / 2.0 * 10.0,
        2,
    );
    let width = fixed_rounded(
        (ui.f("bodyWidthMax")? + ui.f("bodyWidthMin")?) / 2.0 * 10.0,
        2,
    );
    let height = fixed_rounded(ui.f("bodyHeightMax")? * 10.0, 2);
    if x_direction {
        d.push_str(&format!("{length} X {width} X {height} "));
    } else {
        d.push_str(&format!("{width} X {length} X {height} "));
    }
    Ok(d)
}

/// Density suffix of SMD names: `M`, `N`, `L`.
pub fn density_level_for_smd(level: i64) -> &'static str {
    if level == 0 {
        "M"
    } else if level == 1 {
        "N"
    } else {
        "L"
    }
}

/// Producibility suffix of plated names: `A`, `B`, `C`.
pub fn producibility_level_for_pth(level: i64) -> &'static str {
    if level == 0 {
        "A"
    } else if level == 1 {
        "B"
    } else {
        "C"
    }
}

/// SMD pad roundness: the corner size for rounded rectangles, 100 for
/// oblong pads, 0 otherwise.
pub fn smd_pad_roundness(ui: &Record) -> GenResult<Num> {
    let shape = ui.req("padShape")?;
    match shape.as_str() {
        Some("Rounded Rectangle") => match ui.get("roundedPadCornerSize") {
            None => Ok(Num::Int(0)),
            Some(v) => v
                .as_num()
                .ok_or_else(|| GenError::WrongKind("roundedPadCornerSize".into())),
        },
        Some("Oblong") => Ok(Num::Int(constant::OBLONG_PAD_ROUNDNESS)),
        _ => Ok(Num::Int(0)),
    }
}

/// `str(round(v, 4))` of a number.
pub fn r4(v: Num) -> String {
    v.round(4).text()
}

/// `'{:.2f}'.format(round(v, 2))`.
pub fn f2(v: f64) -> String {
    fixed_rounded(v, 2)
}

/// Two-digit text of a whole number below ten (`07`), plain otherwise.
pub fn two_digits(v: i64) -> String {
    if v < 10 {
        format!("0{v}")
    } else {
        v.to_string()
    }
}

mod array;
mod bga;
mod dfn;
mod dip;
mod discrete;
mod dpak;
mod gap;
mod hardware;
mod header;
mod pair;
mod perimeter;
pub mod sod;
mod sot;

/// The calculator of a package type.
pub fn calculator(pkg_type: &str) -> GenResult<Box<dyn Calculator>> {
    let b = Base::new(pkg_type);
    Ok(match pkg_type {
        "radial_round_led"
        | "crystal_hc49"
        | "axial_resistor"
        | "radial_ecap"
        | "radial_dipped_rectangle" => Box::new(pair::Pair(b)),
        "plcc" | "oscillator_j" | "oscillator_l" | "soic" | "soj" | "son" | "qfp" | "qfn" => {
            Box::new(perimeter::Perimeter(b))
        }
        "chip" | "chip_led" | "moldedbody" | "melf" | "sodfl" => Box::new(discrete::Discrete(b)),
        "dfn2" | "dfn3" | "dfn4" => Box::new(dfn::Dfn(b)),
        "bga" => Box::new(bga::Bga(b)),
        "sot143" | "sot223" | "sot23" | "sotfl" => Box::new(sot::Sot(b)),
        "header_straight"
        | "header_right_angle"
        | "header_straight_socket"
        | "header_right_angle_socket"
        | "surface_mount_header_female"
        | "surface_mount_pin_header_straight"
        | "surface_mount_pin_header_right_angle" => Box::new(header::Header(b)),
        "snap_lock" | "female_standoff" | "male_female_standoff" => Box::new(hardware::Hardware(b)),
        "chiparray2sideconvex" | "chiparray2sideflat" | "chiparray4sideflat" => {
            Box::new(array::Array(b))
        }
        "crystal" | "ecap" | "cornerconcave" => Box::new(gap::Gap(b)),
        "dpak" => Box::new(dpak::Dpak(b)),
        "dip" | "dip_socket" => Box::new(dip::Dip(b)),
        constant::PKG_TYPE_SOD => Box::new(sod::Sod(b)),
        _ => return Err(GenError::UnknownType(pkg_type.into())),
    })
}
