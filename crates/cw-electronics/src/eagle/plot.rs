//! Flatten drawing primitives into millimetres, resolving placed packages and gates.
use super::xml::Element as E;
/// Millimetre coordinates, Y up.
pub type Point = (f64, f64);
/// Display geometry used by the editor, routing and PDF output.
#[derive(Debug, Clone, PartialEq)]
pub enum Shape {
    /// Points, width and solid fill.
    Path(Vec<Point>, f64, bool),
    /// Center, radius and stroke width (0 for filled).
    Disk(Point, f64, f64),
    /// Baseline position, size, rotation in radians and content.
    Text(Point, f64, f64, String),
    /// Center, drill diameter and plating flag.
    Drill(Point, f64, bool),
}
/// Layer numbers paired with geometry, in drawing order.
pub type Plot = Vec<(usize, Shape)>;
pub(crate) fn n(e: &E, k: &str) -> f64 {
    e.attr(k)
        .and_then(|v| v.parse::<f64>().ok())
        .filter(|v| v.is_finite())
        .unwrap_or_default()
}
/// Placement in the owning coordinate system.
#[must_use]
pub fn xy(e: &E) -> Point {
    (n(e, "x"), n(e, "y"))
}
/// Rotation in radians, ignoring spin and reflection flags.
#[must_use]
pub fn rot(e: &E) -> f64 {
    e.attr("rot")
        .and_then(|s| s.split_once('R')?.1.parse::<f64>().ok())
        .filter(|a| a.is_finite())
        .unwrap_or_default()
        .to_radians()
}
/// Reflect an instance about its local Y axis.
#[must_use]
pub fn mirror(e: &E) -> bool {
    e.attr("rot").is_some_and(|r| r.contains('M'))
}
/// Map a local pin or pad through a rotation, optional reflection and translation.
#[must_use]
pub fn transform((x, y): Point, (u, v): Point, a: f64, m: bool) -> Point {
    let (s, c) = a.sin_cos();
    (
        u + if m { -1. } else { 1. } * (c * x - s * y),
        v + s * x + c * y,
    )
}
fn edge(p: &mut Vec<Point>, a: Point, b: Point, degrees: f64) {
    let r = degrees.to_radians();
    if r.abs() > 1e-8 && degrees.abs() < 360. && a != b {
        let f = 0.5 / (r / 2.).tan();
        let o = (
            (a.0 + b.0) / 2. - (b.1 - a.1) * f,
            (a.1 + b.1) / 2. + (b.0 - a.0) * f,
        );
        let d = (a.0 - o.0, a.1 - o.1);
        let count = (degrees.abs() / 3.).ceil() as usize;
        for i in 1..count {
            p.push(transform(d, o, r * i as f64 / count as f64, false))
        }
    }
    p.push(b);
}
#[derive(Default)]
struct Placement<'a> {
    item: Option<&'a E>,
    name: &'a str,
    value: &'a str,
    net: &'a str,
}
impl Placement<'_> {
    fn draw(&self, e: &E, out: &mut Plot) {
        let a = self.item.map_or(0., rot);
        let m = self.item.is_some_and(mirror);
        let pos = |p| transform(p, self.item.map_or((0., 0.), xy), a, m);
        let local = |p| pos(transform(p, xy(e), rot(e), mirror(e)));
        let mut l = n(e, "layer") as usize;
        if m {
            l = match l {
                1..=16 => 17 - l,
                21..=42 | 51..=52 => {
                    if l.is_multiple_of(2) {
                        l - 1
                    } else {
                        l + 1
                    }
                }
                _ => l,
            }
        }
        let w = n(e, "width").max(0.);
        let p1 = (n(e, "x1"), n(e, "y1"));
        let p2 = (n(e, "x2"), n(e, "y2"));
        let center = pos(xy(e));
        match e.name.as_str() {
            "wire" => {
                let mut v = vec![p1];
                edge(&mut v, p1, p2, n(e, "curve"));
                out.push((l, Shape::Path(v.into_iter().map(pos).collect(), w, false)))
            }
            "spline" => {
                if let Some(c) = super::spline::Curve::of(e) {
                    let mm = |(x, y): (i32, i32)| {
                        (
                            f64::from(x) / super::number::UNITS_PER_MM,
                            f64::from(y) / super::number::UNITS_PER_MM,
                        )
                    };
                    let v = c.drawn_samples().into_iter().map(|q| pos(mm(q)));
                    out.push((l, Shape::Path(v.collect(), w, false)))
                }
            }
            "polygon" | "polygonshape" => {
                let v: Vec<_> = e
                    .descendants()
                    .into_iter()
                    .filter(|x| x.name == "vertex")
                    .collect();
                if v.len() > 2 {
                    let mut path = vec![xy(v[0])];
                    for (i, x) in v.iter().enumerate() {
                        edge(&mut path, xy(x), xy(v[(i + 1) % v.len()]), n(x, "curve"))
                    }
                    out.push((
                        l,
                        Shape::Path(
                            path.into_iter().map(pos).collect(),
                            w,
                            e.attr("pour") != Some("cutout"),
                        ),
                    ))
                }
            }
            "circle" => out.push((l, Shape::Disk(center, n(e, "radius"), w))),
            "rectangle" | "frame" | "smd" => {
                let smd = e.name == "smd";
                let (u, v, c) = if smd {
                    (n(e, "dx") / 2., n(e, "dy") / 2., xy(e))
                } else {
                    (
                        (p2.0 - p1.0) / 2.,
                        (p2.1 - p1.1) / 2.,
                        ((p1.0 + p2.0) / 2., (p1.1 + p2.1) / 2.),
                    )
                };
                let points = [(-u, -v), (u, -v), (u, v), (-u, v), (-u, -v)]
                    .map(|p| pos(transform(p, c, rot(e), false)));
                out.push((l, Shape::Path(points.to_vec(), w, e.name != "frame")))
            }
            "pad" | "via" | "hole" => {
                let d = n(e, "drill");
                if e.name != "hole" {
                    let layer = if e.name == "pad" { 17 } else { 18 };
                    let mut r = n(e, "diameter") / 2.;
                    if r <= 0. {
                        r = d / 2. + (d * 0.25).clamp(0.1524, 0.508)
                    }
                    let shape = match e.attr("shape") {
                        Some("long") => {
                            Shape::Path(vec![local((-r, 0.)), local((r, 0.))], 2. * r, false)
                        }
                        Some("square") => Shape::Path(
                            [(-r, -r), (r, -r), (r, r), (-r, r)].map(local).to_vec(),
                            0.,
                            true,
                        ),
                        Some("octagon") => Shape::Path(
                            (0..8)
                                .map(|i| {
                                    let t = std::f64::consts::FRAC_PI_8;
                                    local(transform(
                                        (r / t.cos(), 0.),
                                        (0., 0.),
                                        (2 * i + 1) as f64 * t,
                                        false,
                                    ))
                                })
                                .collect(),
                            0.,
                            true,
                        ),
                        _ => Shape::Disk(center, r, 0.),
                    };
                    out.push((layer, shape))
                }
                if d > 0. {
                    out.push((
                        if e.name == "hole" { 45 } else { 44 },
                        Shape::Drill(center, d, e.name != "hole"),
                    ))
                }
            }
            "pin" => {
                let len = match e.attr("length") {
                    Some("point") => 0.,
                    Some("short") => 2.54,
                    Some("middle") => 5.08,
                    _ => 7.62,
                };
                out.push((
                    94,
                    Shape::Path(vec![center, local((len, 0.))], 0.1524, false),
                ));
                if !matches!(e.attr("visible"), Some("off" | "pad"))
                    && let Some(name) = e.attr("name")
                {
                    out.push((
                        93,
                        Shape::Text(
                            local((len + 0.5, 0.)),
                            1.5,
                            a + rot(e),
                            name.split('@').next().unwrap_or_default().into(),
                        ),
                    ))
                }
            }
            "label" | "text" | "attribute" => {
                let text = match e.name.as_str() {
                    "label" => self.net.into(),
                    "attribute" => {
                        if e.attr("display") == Some("off") || e.attr("x").is_none() {
                            return;
                        }
                        match e.attr("name") {
                            Some("NAME") => self.name.into(),
                            Some("VALUE") => self.value.into(),
                            _ => e.attr("value").unwrap_or_default().into(),
                        }
                    }
                    _ => e.text(),
                };
                let t = match text.as_str() {
                    ">NAME" | ">VALUE"
                        if self.item.is_some_and(|x| x.attr("smashed") == Some("yes")) =>
                    {
                        return;
                    }
                    ">NAME" => self.name,
                    ">VALUE" => self.value,
                    _ => &text,
                };
                let size = n(e, "size");
                if size > 0. && !t.is_empty() {
                    out.push((
                        l,
                        Shape::Text(
                            center,
                            size,
                            if m { -(a + rot(e)) } else { a + rot(e) },
                            t.into(),
                        ),
                    ))
                }
            }
            "net" | "bus" | "signal" => {
                let net = Placement {
                    net: e.attr("name").unwrap_or_default(),
                    ..Default::default()
                };
                for x in e.elements() {
                    net.draw(x, out)
                }
            }
            "plain" | "signals" | "nets" | "busses" | "segment" | "package" | "symbol" => {
                for x in e.elements() {
                    self.draw(x, out)
                }
            }
            _ => {}
        }
    }
}
pub(crate) fn named<'a>(e: &'a E, list: &str, key: Option<&str>) -> Option<&'a E> {
    e.child(list)?.elements().find(|x| x.attr("name") == key)
}
pub(crate) fn flatten(root: &E, scope: &E, sheet: &E) -> Plot {
    excluding(root, scope, sheet, None)
}
/// For isolation, omit routes and individual package contacts on the pour net.
pub(crate) fn excluding(root: &E, scope: &E, sheet: &E, own: Option<&E>) -> Plot {
    let mut out = Plot::new();
    for x in sheet.elements() {
        if x.name == "signals"
            && let Some(signal) = own
        {
            for other in x
                .elements()
                .filter(|v| v.attr("name") != signal.attr("name"))
            {
                Placement::default().draw(other, &mut out)
            }
        } else {
            Placement::default().draw(x, &mut out)
        }
    }
    for item in sheet
        .child("elements")
        .or_else(|| sheet.child("instances"))
        .into_iter()
        .flat_map(E::elements)
    {
        let part = if item.name == "instance" {
            let Some(p) = named(scope, "parts", item.attr("part")) else {
                continue;
            };
            p
        } else {
            item
        };
        let Some(lib) = named(root, "libraries", part.attr("library")) else {
            continue;
        };
        let shape = if item.name == "instance" {
            named(lib, "devicesets", part.attr("deviceset"))
                .and_then(|set| named(set, "gates", item.attr("gate")))
                .and_then(|g| named(lib, "symbols", g.attr("symbol")))
        } else {
            named(lib, "packages", part.attr("package"))
        };
        let mut placement = Placement {
            item: Some(item),
            name: part.attr("name").unwrap_or_default(),
            value: part
                .attr("value")
                .or_else(|| part.attr("deviceset"))
                .unwrap_or_default(),
            net: "",
        };
        if let Some(shape) = shape {
            if let Some(signal) = own {
                for v in shape.elements() {
                    if matches!(v.name.as_str(), "pad" | "smd")
                        && signal.children_named("contactref").any(|c| {
                            c.attr("element") == item.attr("name")
                                && c.attr("pad") == v.attr("name")
                        })
                    {
                        continue;
                    }
                    placement.draw(v, &mut out);
                }
            } else {
                placement.draw(shape, &mut out)
            }
        }
        placement.item = None;
        for attr in item.children_named("attribute") {
            placement.draw(attr, &mut out)
        }
    }
    out
}
