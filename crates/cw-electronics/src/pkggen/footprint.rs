//! Footprint elements: plated pads, SMD pads, wires and arcs, texts,
//! circles, holes and paste rectangles; their library XML, their bounding
//! boxes, and their drawing into the package sketches.
//!
//! Element positions and sizes are in centimetres; the XML is written in
//! millimetres with four decimals.

use super::api::{H, P3, SketchApi};
use super::py::{Num, XmlNode, fixed_rounded};
use super::record::{GenError, GenResult};

/// Layers whose wires, circles and texts are drawn into the sketches.
pub const DRAW_LAYERS: [i64; 4] = [1, 21, 25, 27];

/// An axis-aligned box.
#[derive(Clone, Copy, Debug, PartialEq, Default)]
pub struct BoundingBox {
    /// Smallest x.
    pub x_min: f64,
    /// Smallest y.
    pub y_min: f64,
    /// Largest x.
    pub x_max: f64,
    /// Largest y.
    pub y_max: f64,
}

impl BoundingBox {
    /// A box from its extents.
    pub fn new(x_min: f64, y_min: f64, x_max: f64, y_max: f64) -> Self {
        Self {
            x_min,
            y_min,
            x_max,
            y_max,
        }
    }

    /// The smallest box holding both.
    pub fn union(self, o: BoundingBox) -> BoundingBox {
        BoundingBox::new(
            pmin(self.x_min, o.x_min),
            pmin(self.y_min, o.y_min),
            pmax(self.x_max, o.x_max),
            pmax(self.y_max, o.y_max),
        )
    }
}

/// Smaller of two decimals; the first wins ties and comparisons with NaN.
pub fn pmin(a: f64, b: f64) -> f64 {
    if b < a { b } else { a }
}

/// Larger of two decimals; the first wins ties and comparisons with NaN.
pub fn pmax(a: f64, b: f64) -> f64 {
    if b > a { b } else { a }
}

fn mm(v: f64) -> String {
    fixed_rounded(v * 10.0, 4)
}

/// Plated through-hole pad.
#[derive(Clone, Debug, PartialEq)]
pub struct Pad {
    /// Centre x.
    pub x: f64,
    /// Centre y.
    pub y: f64,
    /// Pad name.
    pub name: String,
    /// Drill diameter.
    pub drill: f64,
    /// Pad diameter.
    pub diameter: f64,
    /// Shape name (`Round`, `Square`, `Rounded Square`, ...).
    pub shape: String,
    /// Rotation in degrees.
    pub rotation: Option<f64>,
    /// Thermal connection flag.
    pub thermals: Option<String>,
}

impl Pad {
    /// A round pad.
    pub fn new(x: f64, y: f64, diameter: f64, drill: f64) -> Self {
        Self {
            x,
            y,
            name: String::new(),
            drill,
            diameter,
            shape: "Round".into(),
            rotation: None,
            thermals: None,
        }
    }
}

/// Surface-mount pad.
#[derive(Clone, Debug, PartialEq)]
pub struct Smd {
    /// Centre x.
    pub x: f64,
    /// Centre y.
    pub y: f64,
    /// Width (along x before rotation).
    pub width: f64,
    /// Height (along y before rotation).
    pub height: f64,
    /// Rotation text (`R90.0`).
    pub angle: Option<String>,
    /// Corner roundness in percent.
    pub roundness: Option<Num>,
    /// Layer number.
    pub layer: i64,
    /// Pad name.
    pub name: String,
    /// Thermal connection flag.
    pub thermals: Option<String>,
    /// Solder cream flag.
    pub cream: Option<String>,
}

impl Smd {
    /// A rectangular pad on the top layer.
    pub fn new(x: f64, y: f64, width: f64, height: f64) -> Self {
        Self {
            x,
            y,
            width,
            height,
            angle: None,
            roundness: None,
            layer: 1,
            name: String::new(),
            thermals: None,
            cream: None,
        }
    }
}

/// Straight wire, or arc when `curve` is set (degrees).
#[derive(Clone, Debug, PartialEq)]
pub struct Wire {
    /// Start x.
    pub x1: f64,
    /// Start y.
    pub y1: f64,
    /// End x.
    pub x2: f64,
    /// End y.
    pub y2: f64,
    /// Stroke width.
    pub width: f64,
    /// Cap style.
    pub cap: String,
    /// Layer number.
    pub layer: i64,
    /// Arc sweep in degrees.
    pub curve: Option<f64>,
}

impl Wire {
    /// A straight silkscreen wire.
    pub fn new(x1: f64, y1: f64, x2: f64, y2: f64, width: f64) -> Self {
        Self {
            x1,
            y1,
            x2,
            y2,
            width,
            cap: "round".into(),
            layer: 21,
            curve: None,
        }
    }

    /// The same wire on another layer.
    pub fn on(mut self, layer: i64) -> Self {
        self.layer = layer;
        self
    }

    /// The same wire as an arc.
    pub fn arc(mut self, curve: f64) -> Self {
        self.curve = Some(curve);
        self
    }
}

/// Text placeholder.
#[derive(Clone, Debug, PartialEq)]
pub struct Text {
    /// Anchor x.
    pub x: f64,
    /// Anchor y.
    pub y: f64,
    /// Height.
    pub size: f64,
    /// Font name.
    pub font: String,
    /// Stroke ratio in percent.
    pub ratio: i64,
    /// Alignment.
    pub align: String,
    /// Line distance in percent.
    pub distance: i64,
    /// Layer number.
    pub layer: i64,
    /// Text.
    pub value: String,
}

impl Text {
    /// A text with the default attributes.
    pub fn new(value: &str, x: f64, y: f64) -> Self {
        Self {
            x,
            y,
            size: 0.127,
            font: "proportional".into(),
            ratio: 8,
            align: "top-center".into(),
            distance: 50,
            layer: 25,
            value: value.into(),
        }
    }
}

/// Circle outline.
#[derive(Clone, Debug, PartialEq)]
pub struct Circle {
    /// Centre x.
    pub x: f64,
    /// Centre y.
    pub y: f64,
    /// Stroke width (zero: filled).
    pub width: f64,
    /// Radius.
    pub radius: f64,
    /// Layer number.
    pub layer: i64,
}

impl Circle {
    /// A silkscreen circle.
    pub fn new(x: f64, y: f64, width: f64, radius: f64) -> Self {
        Self {
            x,
            y,
            width,
            radius,
            layer: 21,
        }
    }
}

/// Non-plated hole.
#[derive(Clone, Debug, PartialEq)]
pub struct Hole {
    /// Centre x.
    pub x: f64,
    /// Centre y.
    pub y: f64,
    /// Drill diameter.
    pub drill: f64,
}

/// Filled rectangle (paste apertures).
#[derive(Clone, Debug, PartialEq)]
pub struct Rect {
    /// First corner x.
    pub x1: f64,
    /// First corner y.
    pub y1: f64,
    /// Second corner x.
    pub x2: f64,
    /// Second corner y.
    pub y2: f64,
    /// Layer number.
    pub layer: i64,
}

impl Rect {
    /// A cream-layer rectangle.
    pub fn new(x1: f64, y1: f64, x2: f64, y2: f64) -> Self {
        Self {
            x1,
            y1,
            x2,
            y2,
            layer: 31,
        }
    }
}

/// One footprint element.
#[derive(Clone, Debug, PartialEq)]
pub enum Elem {
    /// Plated pad.
    Pad(Pad),
    /// SMD pad.
    Smd(Smd),
    /// Wire or arc.
    Wire(Wire),
    /// Text.
    Text(Text),
    /// Circle.
    Circle(Circle),
    /// Hole.
    Hole(Hole),
    /// Rectangle.
    Rect(Rect),
}

impl From<Pad> for Elem {
    fn from(v: Pad) -> Self {
        Self::Pad(v)
    }
}
impl From<Smd> for Elem {
    fn from(v: Smd) -> Self {
        Self::Smd(v)
    }
}
impl From<Wire> for Elem {
    fn from(v: Wire) -> Self {
        Self::Wire(v)
    }
}
impl From<Text> for Elem {
    fn from(v: Text) -> Self {
        Self::Text(v)
    }
}
impl From<Circle> for Elem {
    fn from(v: Circle) -> Self {
        Self::Circle(v)
    }
}
impl From<Hole> for Elem {
    fn from(v: Hole) -> Self {
        Self::Hole(v)
    }
}
impl From<Rect> for Elem {
    fn from(v: Rect) -> Self {
        Self::Rect(v)
    }
}

/// Parses the degrees of a rotation text (`R90.0` → 90).
fn angle_degrees(angle: &str) -> GenResult<f64> {
    let rest: String = angle.chars().skip(1).collect();
    rest.trim()
        .parse::<f64>()
        .map_err(|_| GenError::BadValue(format!("could not convert string to float: '{rest}'")))
}

/// Centre of the arc a wire with `curve` degrees describes (the wire runs
/// from its second point to its first).
fn arc_geometry(w: &Wire, curve: f64) -> (f64, f64, f64, f64) {
    let dy = w.y1 - w.y2;
    let dx = w.x1 - w.x2;
    let chord = (dx * dx + dy * dy).sqrt();
    let chord_angle = dy.atan2(dx);
    let arc_angle = curve * (std::f64::consts::PI / 180.0);
    let radius = chord / (2.0 * (arc_angle / 2.0).sin());
    let start_angle = std::f64::consts::PI / 2.0 - arc_angle / 2.0 - chord_angle;
    let cx = w.x2 + radius * start_angle.cos();
    let cy = w.y2 - radius * start_angle.sin();
    (cx, cy, radius, arc_angle)
}

/// The mid point of an arc on the ray from its centre through a chord
/// point, or the matching point for half circles.
pub fn arc_mid_point(
    cx: f64,
    cy: f64,
    mx: f64,
    my: f64,
    radius: f64,
    angle: f64,
) -> GenResult<(f64, f64)> {
    let hx = mx - cx;
    let hy = my - cy;
    let h = (hx.powi(2) + hy.powi(2)).sqrt();
    if h == 0.0 {
        return Err(GenError::DivisionByZero);
    }
    let ux = hx / h;
    let uy = hy / h;
    let pi = std::f64::consts::PI;
    Ok(
        if (0.0 > angle && angle > -pi) || (0.0 < angle && angle < pi) {
            (cx + radius * ux, cy + radius * uy)
        } else if angle == pi {
            (mx + radius * uy, my - radius * ux)
        } else if angle == -pi {
            (mx - radius * uy, my + radius * ux)
        } else {
            (cx - radius * ux, cy - radius * uy)
        },
    )
}

impl Elem {
    /// The element as a library XML element.
    pub fn to_xml(&self) -> XmlNode {
        match self {
            Self::Pad(p) => {
                let mut n = XmlNode::new("pad");
                n.set("name", p.name.clone());
                n.set("x", mm(p.x));
                n.set("y", mm(p.y));
                n.set("drill", mm(p.drill));
                n.set("diameter", mm(p.diameter));
                n.set("shape", p.shape.to_lowercase());
                if let Some(r) = p.rotation {
                    n.set("rotation", fixed_rounded(r, 4));
                }
                if let Some(t) = &p.thermals {
                    n.set("thermals", t.clone());
                }
                n
            }
            Self::Smd(s) => {
                let mut n = XmlNode::new("smd");
                n.set("name", s.name.clone());
                n.set("x", mm(s.x));
                n.set("y", mm(s.y));
                n.set("dx", mm(s.width));
                n.set("dy", mm(s.height));
                n.set("layer", s.layer.to_string());
                if let Some(a) = &s.angle {
                    n.set("rot", a.clone());
                }
                if let Some(r) = s.roundness {
                    n.set("roundness", r.text());
                }
                if let Some(t) = &s.thermals {
                    n.set("thermals", t.clone());
                }
                if let Some(c) = &s.cream {
                    n.set("cream", c.clone());
                }
                n
            }
            Self::Wire(w) => {
                let mut n = XmlNode::new("wire");
                n.set("x1", mm(w.x1));
                n.set("y1", mm(w.y1));
                n.set("x2", mm(w.x2));
                n.set("y2", mm(w.y2));
                n.set("width", mm(w.width));
                n.set("layer", w.layer.to_string());
                n.set("cap", w.cap.clone());
                if let Some(c) = w.curve {
                    n.set("curve", fixed_rounded(c, 4));
                }
                n
            }
            Self::Text(t) => {
                let mut n = XmlNode::new("text");
                n.set("x", mm(t.x));
                n.set("y", mm(t.y));
                n.set("size", mm(t.size));
                n.set("layer", t.layer.to_string());
                n.set("font", t.font.clone());
                n.set("ratio", t.ratio.to_string());
                n.set("align", t.align.clone());
                n.set("distance", t.distance.to_string());
                n.text = Some(t.value.clone());
                n
            }
            Self::Circle(c) => {
                let mut n = XmlNode::new("circle");
                n.set("x", mm(c.x));
                n.set("y", mm(c.y));
                n.set("layer", c.layer.to_string());
                n.set("width", mm(c.width));
                n.set("radius", mm(c.radius));
                n
            }
            Self::Hole(h) => {
                let mut n = XmlNode::new("hole");
                n.set("x", mm(h.x));
                n.set("y", mm(h.y));
                n.set("drill", mm(h.drill));
                n
            }
            Self::Rect(r) => {
                let mut n = XmlNode::new("rectangle");
                n.set("x1", mm(r.x1));
                n.set("y1", mm(r.y1));
                n.set("x2", mm(r.x2));
                n.set("y2", mm(r.y2));
                n.set("layer", r.layer.to_string());
                n
            }
        }
    }

    /// The element's bounding box (texts give an empty box at the origin).
    pub fn bounding_box(&self) -> GenResult<BoundingBox> {
        Ok(match self {
            Self::Pad(p) => BoundingBox::new(
                p.x - p.diameter / 2.0,
                p.y - p.diameter / 2.0,
                p.x + p.diameter / 2.0,
                p.y + p.diameter / 2.0,
            ),
            Self::Smd(s) => {
                let mut b = BoundingBox::new(
                    s.x - s.width / 2.0,
                    s.y - s.height / 2.0,
                    s.x + s.width / 2.0,
                    s.y + s.height / 2.0,
                );
                if let Some(a) = &s.angle {
                    let r = angle_degrees(a)?.to_radians();
                    let (c, sn) = (r.cos(), r.sin());
                    let (hw, hh) = (s.width / 2.0, s.height / 2.0);
                    let x1 = -c * hw - sn * hh + s.x;
                    let x2 = c * hw - sn * hh + s.x;
                    let x3 = c * hw + sn * hh + s.x;
                    let x4 = -c * hw + sn * hh + s.x;
                    let y1 = -sn * hw + c * hh + s.y;
                    let y2 = sn * hw + c * hh + s.y;
                    let y3 = -sn * hw - c * hh + s.y;
                    let y4 = sn * hw - c * hh + s.y;
                    b = BoundingBox::new(
                        pmin(pmin(x1, x2), pmin(x3, x4)),
                        pmin(pmin(y1, y2), pmin(y3, y4)),
                        pmax(pmax(x1, x2), pmax(x3, x4)),
                        pmax(pmax(y1, y2), pmax(y3, y4)),
                    );
                }
                b
            }
            Self::Wire(w) => {
                let mut b = BoundingBox::new(
                    pmin(w.x1, w.x2),
                    pmin(w.y1, w.y2),
                    pmax(w.x1, w.x2),
                    pmax(w.y1, w.y2),
                );
                if let Some(curve) = w.curve {
                    let (cx, cy, radius, arc_angle) = arc_geometry(w, curve);
                    if (2.0 * (arc_angle / 2.0).sin()) == 0.0 {
                        return Err(GenError::DivisionByZero);
                    }
                    let sx = (w.x2 + w.x1) / 2.0;
                    let sy = (w.y2 + w.y1) / 2.0;
                    let s1x = (w.x1 + sx) / 2.0;
                    let s1y = (w.y1 + sy) / 2.0;
                    let s2x = (sx + w.x2) / 2.0;
                    let s2y = (sy + w.y2) / 2.0;
                    let pi = std::f64::consts::PI;
                    let (a, a1, a2) = if arc_angle == pi || arc_angle == -pi {
                        let m = arc_mid_point(w.x1, w.y1, sx, sy, radius, arc_angle)?;
                        (m, m, m)
                    } else {
                        (
                            arc_mid_point(cx, cy, sx, sy, radius, arc_angle)?,
                            arc_mid_point(cx, cy, s1x, s1y, radius, arc_angle)?,
                            arc_mid_point(cx, cy, s2x, s2y, radius, arc_angle)?,
                        )
                    };
                    let xs = [w.x1, w.x2, a.0, a1.0, a2.0];
                    let ys = [w.y1, w.y2, a.1, a1.1, a2.1];
                    b = BoundingBox::new(
                        xs.iter().copied().fold(xs[0], pmin),
                        ys.iter().copied().fold(ys[0], pmin),
                        xs.iter().copied().fold(xs[0], pmax),
                        ys.iter().copied().fold(ys[0], pmax),
                    );
                }
                b
            }
            Self::Text(_) => BoundingBox::default(),
            Self::Circle(c) => BoundingBox::new(
                c.x - c.radius,
                c.y - c.radius,
                c.x + c.radius,
                c.y + c.radius,
            ),
            Self::Hole(h) => BoundingBox::new(
                h.x - h.drill / 2.0,
                h.y - h.drill / 2.0,
                h.x + h.drill / 2.0,
                h.y + h.drill / 2.0,
            ),
            Self::Rect(r) => BoundingBox::new(
                pmin(r.x1, r.x2),
                pmin(r.y1, r.y2),
                pmax(r.x1, r.x2),
                pmax(r.y1, r.y2),
            ),
        })
    }

    /// Draws the element into a sketch (pads as fixed construction outlines;
    /// wires, circles and texts only on the drawn layers; holes and
    /// rectangles not at all).
    pub fn draw(&self, api: &mut dyn SketchApi, sketch: H) -> GenResult<()> {
        match self {
            Self::Pad(p) => {
                let c = [p.x, p.y, 0.0];
                if p.drill != 0.0 {
                    draw_circle_center_radius(api, sketch, c, p.drill / 2.0, true, true);
                }
                if p.shape == "Square" {
                    if p.rotation.is_some() {
                        return Err(GenError::WrongKind(
                            "rotation is not a rotation text".into(),
                        ));
                    }
                    draw_two_point_rectangle(
                        api, sketch, p.x, p.y, p.diameter, p.diameter, None, true, true,
                    )?;
                } else {
                    draw_circle_center_radius(api, sketch, c, p.diameter / 2.0, true, true);
                }
            }
            Self::Smd(s) => match s.roundness {
                Some(r) if r.truthy() => {
                    if s.width == s.height && r.f() == 100.0 {
                        draw_circle_center_radius(
                            api,
                            sketch,
                            [s.x, s.y, 0.0],
                            s.width / 2.0,
                            true,
                            true,
                        );
                    } else {
                        draw_pad_with_round_corner(
                            api,
                            sketch,
                            s.x,
                            s.y,
                            s.width,
                            s.height,
                            r.f(),
                            s.angle.as_deref(),
                            true,
                            true,
                        )?;
                    }
                }
                _ => {
                    draw_two_point_rectangle(
                        api,
                        sketch,
                        s.x,
                        s.y,
                        s.width,
                        s.height,
                        s.angle.as_deref(),
                        true,
                        true,
                    )?;
                }
            },
            Self::Wire(w) => {
                if !DRAW_LAYERS.contains(&w.layer) {
                    return Ok(());
                }
                let p1 = [w.x1, w.y1, 0.0];
                let p2 = [w.x2, w.y2, 0.0];
                match w.curve {
                    None => {
                        let line = api.add_line(sketch, p1, p2);
                        let a = api.start_point(line);
                        api.set_point_fixed(a, true);
                        let b = api.end_point(line);
                        api.set_point_fixed(b, true);
                        api.set_fixed(line, true);
                    }
                    Some(curve) => {
                        let (cx, cy, _, arc_angle) = arc_geometry(w, curve);
                        if (2.0 * (arc_angle / 2.0).sin()) == 0.0 {
                            return Err(GenError::DivisionByZero);
                        }
                        let arc =
                            api.add_arc_center_start_sweep(sketch, [cx, cy, 0.0], p2, -arc_angle);
                        let a = api.start_point(arc);
                        api.set_point_fixed(a, true);
                        let b = api.end_point(arc);
                        api.set_point_fixed(b, true);
                        api.set_fixed(arc, true);
                    }
                }
            }
            Self::Text(t) => {
                if !DRAW_LAYERS.contains(&t.layer) {
                    return Ok(());
                }
                let height = t.size;
                let mut pos = [t.x, t.y, 0.0];
                if t.align == "top-center" {
                    pos[1] -= height;
                }
                let text = api.add_text(sketch, &t.value, height, pos);
                let (lo, hi) = api.text_bounding_box(text);
                let text_width = (hi[0] - lo[0]).abs();
                let shift = [-text_width / 2.0, 0.0, 0.0];
                let mut shifted = false;
                for line in api.text_boundary_lines(text) {
                    if !shifted {
                        let a = api.start_point(line);
                        let b = api.end_point(line);
                        let pa = api.point_world_geometry(a);
                        let pb = api.point_world_geometry(b);
                        if (pa[1] - pb[1]).abs() < 1e-2 {
                            api.constrain_horizontal(sketch, line);
                            api.move_point(a, shift);
                            api.move_point(b, shift);
                            shifted = true;
                        }
                    }
                    api.set_fixed(line, true);
                }
            }
            Self::Circle(c) => {
                if !DRAW_LAYERS.contains(&c.layer) {
                    return Ok(());
                }
                draw_circle_center_radius(api, sketch, [c.x, c.y, 0.0], c.radius, false, true);
            }
            Self::Hole(_) | Self::Rect(_) => {}
        }
        Ok(())
    }
}

/// Rotates `p` about `(cx, cy)` by `angle` radians in the sketch plane.
fn rotate(p: P3, cx: f64, cy: f64, angle: f64) -> P3 {
    let (s, c) = angle.sin_cos();
    let dx = p[0] - cx;
    let dy = p[1] - cy;
    [cx + c * dx - s * dy, cy + s * dx + c * dy, p[2]]
}

/// Draws the rectangle of centre `(x, y)` and size `w` × `h` through its
/// two diagonal corners (rotated about the centre first when an angle text
/// is given).
#[allow(clippy::too_many_arguments)]
pub fn draw_two_point_rectangle(
    api: &mut dyn SketchApi,
    sketch: H,
    x: f64,
    y: f64,
    w: f64,
    h: f64,
    angle: Option<&str>,
    construction: bool,
    fixed: bool,
) -> GenResult<Vec<H>> {
    let mut a = [x - w / 2.0, y - h / 2.0, 0.0];
    let mut b = [x + w / 2.0, y + h / 2.0, 0.0];
    if let Some(angle) = angle {
        let r = angle_degrees(angle)?.to_radians();
        a = rotate(a, x, y, r);
        b = rotate(b, x, y, r);
    }
    let lines = api.add_two_point_rectangle(sketch, a, b);
    if construction {
        for &l in &lines {
            if api.is_valid(l) {
                api.set_construction(l, true);
            }
        }
    }
    if fixed {
        for &l in &lines {
            if api.is_valid(l) {
                api.set_fixed(l, true);
            }
        }
    }
    Ok(lines)
}

/// Draws a circle and sets its construction and fixed flags.
pub fn draw_circle_center_radius(
    api: &mut dyn SketchApi,
    sketch: H,
    center: P3,
    radius: f64,
    construction: bool,
    fixed: bool,
) -> H {
    let c = api.add_circle(sketch, center, radius);
    api.set_construction(c, construction);
    api.set_fixed(c, fixed);
    c
}

/// Draws a pad outline with rounded corners: four lines, then a fillet at
/// each corner of radius `min(w, h) / 2 × roundness %`.
#[allow(clippy::too_many_arguments)]
pub fn draw_pad_with_round_corner(
    api: &mut dyn SketchApi,
    sketch: H,
    x: f64,
    y: f64,
    w: f64,
    h: f64,
    roundness: f64,
    angle: Option<&str>,
    construction: bool,
    fixed: bool,
) -> GenResult<()> {
    let mut tl = [x - w / 2.0, y - h / 2.0, 0.0];
    let mut tr = [x + w / 2.0, y - h / 2.0, 0.0];
    let mut br = [x + w / 2.0, y + h / 2.0, 0.0];
    let mut bl = [x - w / 2.0, y + h / 2.0, 0.0];
    if let Some(angle) = angle {
        let r = angle_degrees(angle)?.to_radians();
        tl = rotate(tl, x, y, r);
        tr = rotate(tr, x, y, r);
        br = rotate(br, x, y, r);
        bl = rotate(bl, x, y, r);
    }
    let top = api.add_line(sketch, tl, tr);
    let right = api.add_line(sketch, tr, br);
    let bottom = api.add_line(sketch, br, bl);
    let left = api.add_line(sketch, bl, tl);
    let lines = [top, right, bottom, left];
    let radius = pmin(w / 2.0, h / 2.0) * roundness / 100.0;
    let mut arcs = Vec::new();
    for (l1, l2) in [(top, right), (right, bottom), (bottom, left), (left, top)] {
        let e = api.end_point(l1);
        let p1 = api.point_geometry(e);
        let s = api.start_point(l2);
        let p2 = api.point_geometry(s);
        arcs.push(api.add_fillet(sketch, l1, p1, l2, p2, radius));
    }
    if construction {
        for &c in lines.iter().chain(arcs.iter()) {
            if api.is_valid(c) {
                api.set_construction(c, true);
            }
        }
    }
    if fixed {
        for &c in lines.iter().chain(arcs.iter()) {
            if api.is_valid(c) {
                api.set_fixed(c, true);
            }
        }
    }
    Ok(())
}

/// The library `<package>` element of a footprint: name, description, then
/// the elements in order, written compactly.
pub fn package_xml(name: &str, description: &str, elems: &[Elem]) -> String {
    let mut root = XmlNode::new("package");
    root.set("name", name);
    let mut d = XmlNode::new("description");
    d.text = Some(description.into());
    root.children.push(d);
    for e in elems {
        root.children.push(e.to_xml());
    }
    root.to_xml()
}
