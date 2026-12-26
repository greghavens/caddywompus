//! `Sketch.importSVG(fullFilename, xPosition, yPosition, scale)`: reads an SVG file into
//! the sketch as fixed curves.
//!
//! The import runs in two passes. The first reads the file into kernel curves in SVG user
//! units: it walks the element tree, applies each element's `transform` and merges end
//! points that lie within 1e-4 of an earlier one. The second places the curves in the
//! sketch: SVG y points down, so the curves are mirrored in x, scaled by `scale` and by
//! 2.54/96 (SVG pixels to centimetres) and moved to (`xPosition`, `yPosition`). Their end
//! points become sketch points, shared between curves when they lie within 1e-4 cm of
//! each other, and every curve is fixed.
//!
//! Elements are matched by name without regard to case; attributes by exact name. A
//! number that cannot be read anywhere in the file fails the whole import and leaves the
//! sketch unchanged.

use std::collections::HashMap;
use std::path::Path;

use cw_geom::Circle3D;
use cw_math::{Matrix4, Point3, Vector3};

use crate::entity::{CurveGeometry, CurveKind, EntityId, SketchEntity, SketchLine};
use crate::error::SketchError;
use crate::sketch::Sketch;

/// Two end points closer than this are one point, in both passes.
const POINT_TOLERANCE: f64 = 1e-4;
/// A line is read only when its ends differ by at least this in x or in y (user units).
const LINE_TOLERANCE: f64 = 1e-4;
/// A curve this short is dropped as degenerate before it is placed.
const DEGENERATE_LENGTH: f64 = 1e-10;
/// Centimetres per SVG pixel (96 pixels to the inch).
const CM_PER_PX: f64 = 0.026_458_333_333_333_337;
/// SVG pixels per centimetre, the factor every unit but `px` and `pt` starts from.
const PX_PER_CM: f64 = 37.795_275_590_551_18;

// ─────────────────────────────────────── numbers ───────────────────────────────────────

/// A whole string read as a number: an optional sign, digits with an optional point and
/// exponent, or `inf`, `infinity` or `nan` in any case. Nothing else may follow, and the
/// last character may not be a sign or an exponent letter.
fn read_number(s: &str) -> Result<f64, SketchError> {
    let bad = || SketchError::InvalidInput("svg_number");
    let last = s.chars().last().ok_or_else(bad)?;
    if matches!(last, '+' | '-' | 'e' | 'E') {
        return Err(bad());
    }
    s.parse::<f64>().map_err(|_| bad())
}

/// The characters a plain number is made of.
fn is_number_char(c: u8) -> bool {
    c.is_ascii_digit() || matches!(c, b'+' | b'-' | b'.' | b'e' | b'E')
}

/// A length attribute: a plain number, or a number followed by a unit. `px` and `pt` keep
/// the number; every other unit scales it to pixels at 96 per inch through centimetres
/// (`mm`, `cm`, `m` as ten centimetres, `in`, `ft`), and an unknown unit is read as
/// centimetres.
fn read_length(value: &str) -> Result<f64, SketchError> {
    let bytes = value.as_bytes();
    if bytes.iter().all(|&c| is_number_char(c)) {
        return read_number(value);
    }
    // The longest proper prefix made only of number characters.
    let mut cut = bytes.len().saturating_sub(1);
    while !bytes[..cut].iter().all(|&c| is_number_char(c)) {
        cut -= 1;
    }
    let mut v = read_number(&value[..cut])?;
    let unit = &value[cut..];
    if unit != "pt" && unit != "px" {
        v *= PX_PER_CM;
        v = match unit {
            "mm" => v / 10.0,
            "m" => v * 10.0,
            "in" => v * 2.54,
            "ft" => v * 30.48,
            _ => v,
        };
    }
    Ok(v)
}

// ────────────────────────────────────── transforms ─────────────────────────────────────

/// The numbers of a transform's argument list: separated by white space or commas, and a
/// sign starts a new number unless it follows an exponent letter.
fn tokens(s: &str) -> Vec<&str> {
    let b = s.as_bytes();
    let skip = |c: u8| matches!(c, b'\t' | b'\n' | b'\r' | b' ' | b',');
    let stop = |c: u8| matches!(c, b'\t' | b'\n' | b'\r' | b' ' | b'+' | b',' | b'-');
    let mut out = Vec::new();
    let mut p = 0;
    while p < b.len() {
        while p < b.len() && skip(b[p]) {
            p += 1;
        }
        if p >= b.len() {
            break;
        }
        let start = p;
        let mut q = p + 1;
        while q < b.len() {
            let c = b[q];
            if stop(c) {
                break;
            }
            let next = b.get(q + 1).copied().unwrap_or(0);
            if matches!(c, b'e' | b'E') && (matches!(next, b'+' | b'-') || next.is_ascii_digit()) {
                q += if next.is_ascii_digit() { 1 } else { 2 };
                continue;
            }
            q += 1;
        }
        out.push(&s[start..q]);
        p = q;
    }
    out
}

/// What lies between the first `(` and the first `)` of `segment` (the rest after `(`
/// when `)` comes first); `None` without both.
fn arguments(segment: &str) -> Option<&str> {
    let open = segment.find('(')?;
    let close = segment.find(')')?;
    Some(if close > open {
        &segment[open + 1..close]
    } else {
        &segment[open + 1..]
    })
}

fn first(t: &[&str]) -> Result<f64, SketchError> {
    read_number(t.first().ok_or(SketchError::InvalidInput("svg_number"))?)
}

/// One transform function's matrix.
fn transform_function(kind: usize, segment: &str) -> Result<Matrix4, SketchError> {
    let mut m = Matrix4::IDENTITY;
    let Some(args) = arguments(segment) else {
        return Ok(m);
    };
    match kind {
        // matrix(a b c d e f), only with exactly six numbers.
        0 => {
            let t = tokens(args);
            if t.len() == 6 {
                let v: Vec<f64> = t.iter().map(|s| read_number(s)).collect::<Result<_, _>>()?;
                m = Matrix4::from_rows([
                    [v[0], v[2], 0.0, v[4]],
                    [v[1], v[3], 0.0, v[5]],
                    [0.0, 0.0, 1.0, 0.0],
                    [0.0, 0.0, 0.0, 1.0],
                ]);
            }
        }
        // rotate(angle [cx [cy]]), degrees, about the point.
        1 => {
            let t = tokens(args);
            let angle = first(&t)?;
            let cx = if t.len() > 1 { read_number(t[1])? } else { 0.0 };
            let cy = if t.len() > 2 { read_number(t[2])? } else { 0.0 };
            m = Matrix4::rotation(
                angle * std::f64::consts::PI / 180.0,
                Vector3::Z,
                Point3::new(cx, cy, 0.0),
            );
        }
        // translate(tx [ty]).
        2 => {
            let t = tokens(args);
            if !t.is_empty() {
                let tx = read_number(t[0])?;
                let ty = if t.len() > 1 { read_number(t[1])? } else { 0.0 };
                m = Matrix4::from_translation(Vector3::new(tx, ty, 0.0));
            }
        }
        // scale(s [sy]): uniform, then sy in y.
        3 => {
            let t = tokens(args);
            let s = first(&t)?;
            m = Matrix4::from_rows([
                [s, 0.0, 0.0, 0.0],
                [
                    0.0,
                    if t.len() > 1 { read_number(t[1])? } else { s },
                    0.0,
                    0.0,
                ],
                [0.0, 0.0, s, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ]);
        }
        // skewX(a) and skewY(a): the whole argument is one number, in degrees.
        _ => {
            let a = (read_number(args)? * std::f64::consts::PI / 180.0).tan();
            let (r, c) = if kind == 4 { (0, 1) } else { (1, 0) };
            m.set_cell(r, c, a)
                .map_err(|_| SketchError::InternalValidation("svg_matrix"))?;
        }
    }
    Ok(m)
}

/// A `transform` attribute: every occurrence of a function name starts a segment that
/// runs to the next one, and the segments' matrices multiply in document order.
fn read_transform(value: &str) -> Result<Matrix4, SketchError> {
    const NAMES: [&str; 6] = ["matrix", "rotate", "translate", "scale", "skewX", "skewY"];
    let mut starts: HashMap<usize, usize> = HashMap::new();
    for (kind, name) in NAMES.iter().enumerate() {
        let mut from = 0;
        while let Some(at) = value[from..].find(name) {
            starts.insert(from + at, kind);
            from += at + 1;
        }
    }
    let mut positions: Vec<usize> = starts.keys().copied().collect();
    positions.sort_unstable();
    let mut m = Matrix4::IDENTITY;
    for (i, &pos) in positions.iter().enumerate() {
        let end = positions.get(i + 1).copied().unwrap_or(value.len());
        m *= transform_function(starts[&pos], &value[pos..end])?;
    }
    Ok(m)
}

// ───────────────────────────────────── point merging ───────────────────────────────────

/// Points kept on a grid of cells twice the tolerance wide (rounded up to a power of two),
/// each filed under the two cells per axis its tolerance reaches. A point looks only in
/// its own cell and finds the latest filed point within the tolerance.
struct PointGrid<T> {
    tolerance: f64,
    cell: f64,
    half: f64,
    cells: HashMap<(u64, u64), Vec<(Point3, T)>>,
}

impl<T: Copy> PointGrid<T> {
    fn new(tolerance: f64) -> Self {
        // frexp(4·tol) = m·2^e with m in [0.5, 1): the cell is 2^e.
        let e = (tolerance * 4.0).log2().floor() as i32 + 1;
        Self {
            tolerance,
            cell: 2f64.powi(e),
            half: 2f64.powi(e - 1),
            cells: HashMap::new(),
        }
    }

    fn key(&self, v: f64) -> u64 {
        (v - v % self.cell + 0.0).to_bits()
    }

    /// The two cells per axis a point is filed under.
    fn reach(&self, v: f64) -> [u64; 2] {
        let own = v - v % self.cell;
        let below = (v - self.half) - (v - self.half) % self.cell;
        let other = if own == below {
            (v + self.half) - (v + self.half) % self.cell
        } else {
            below
        };
        [(own + 0.0).to_bits(), (other + 0.0).to_bits()]
    }

    fn find(&self, p: Point3) -> Option<(Point3, T)> {
        self.cells
            .get(&(self.key(p.x), self.key(p.y)))?
            .iter()
            .rev()
            .find(|(q, _)| q.distance_to(p) <= self.tolerance)
            .copied()
    }

    fn insert(&mut self, p: Point3, value: T) {
        let (xs, ys) = (self.reach(p.x), self.reach(p.y));
        let mut seen = Vec::with_capacity(4);
        for &kx in &xs {
            for &ky in &ys {
                if seen.contains(&(kx, ky)) {
                    continue;
                }
                seen.push((kx, ky));
                let tol = self.tolerance;
                let list = self.cells.entry((kx, ky)).or_default();
                if !list.iter().any(|(q, _)| q.distance_to(p) <= tol) {
                    list.push((p, value));
                }
            }
        }
    }
}

// ─────────────────────────────────────── the tree ──────────────────────────────────────

/// An element: its name as written, its attributes in document order, its child elements.
struct Element {
    name: String,
    attributes: Vec<(String, String)>,
    children: Vec<Element>,
}

fn qualified(name: &xml::name::OwnedName) -> String {
    match &name.prefix {
        Some(p) => format!("{p}:{}", name.local_name),
        None => name.local_name.clone(),
    }
}

fn read_tree(text: &str) -> Result<Element, SketchError> {
    use xml::reader::{EventReader, XmlEvent};
    let mut stack: Vec<Element> = Vec::new();
    for event in EventReader::from_str(text) {
        match event.map_err(|_| SketchError::InvalidInput("svg_unreadable"))? {
            XmlEvent::StartElement {
                name, attributes, ..
            } => stack.push(Element {
                name: qualified(&name),
                attributes: attributes
                    .iter()
                    .map(|a| (qualified(&a.name), a.value.clone()))
                    .collect(),
                children: Vec::new(),
            }),
            XmlEvent::EndElement { .. } => {
                let done = stack
                    .pop()
                    .ok_or(SketchError::InvalidInput("svg_unreadable"))?;
                match stack.last_mut() {
                    Some(parent) => parent.children.push(done),
                    None => return Ok(done),
                }
            }
            _ => {}
        }
    }
    Err(SketchError::InvalidInput("svg_unreadable"))
}

// ────────────────────────────────────── first pass ─────────────────────────────────────

/// A curve read from the file, in SVG user units.
#[derive(Clone, Copy, Debug, PartialEq)]
enum ReadCurve {
    Line(Point3, Point3),
    /// A full circle in the plane: centre, radius, normal.
    Circle(Point3, f64, Vector3),
}

struct Reader {
    points: PointGrid<()>,
    curves: Vec<ReadCurve>,
}

impl Reader {
    /// The merged position of `p`: the latest earlier point within the tolerance, or `p`
    /// itself, which is then kept.
    fn merge(&mut self, p: Point3) -> Point3 {
        if let Some((q, ())) = self.points.find(p) {
            return q;
        }
        self.points.insert(p, ());
        p
    }

    /// The children of an `svg` element (the root or a nested one).
    fn walk(&mut self, node: &Element, m: &Matrix4, skewed: bool) -> Result<(), SketchError> {
        for child in &node.children {
            if child.name.eq_ignore_ascii_case("use") {
                // `use` is read by its own handler, not yet ported.
            } else if child.name.eq_ignore_ascii_case("svg") {
                self.walk(child, m, skewed)?;
            } else {
                self.element(child, m, skewed)?;
            }
        }
        Ok(())
    }

    fn element(&mut self, node: &Element, m: &Matrix4, skewed: bool) -> Result<(), SketchError> {
        let name = node.name.as_str();
        if name.eq_ignore_ascii_case("line") {
            self.line(node, m)
        } else if name.eq_ignore_ascii_case("circle") {
            self.circle(node, m)
        } else if name.eq_ignore_ascii_case("switch") {
            for child in &node.children {
                self.element(child, m, skewed)?;
            }
            Ok(())
        } else if name.eq_ignore_ascii_case("g") {
            self.group(node, m, skewed)
        } else {
            // ellipse, rect, polyline, polygon, text and path have their own
            // handlers, ported one at a time; other elements are ignored.
            Ok(())
        }
    }

    /// A group: its `transform` applies to everything inside it, which is walked like an
    /// `svg` element. A transform naming a skew marks everything inside as skewed.
    fn group(&mut self, node: &Element, parent: &Matrix4, skewed: bool) -> Result<(), SketchError> {
        let mut own = Matrix4::IDENTITY;
        let mut skewed = skewed;
        if let Some((_, value)) = node.attributes.iter().find(|(k, _)| k == "transform") {
            own = read_transform(value)?;
            skewed = skewed || value.contains("skew");
        }
        self.walk(node, &(*parent * own), skewed)
    }

    fn line(&mut self, node: &Element, parent: &Matrix4) -> Result<(), SketchError> {
        let (mut x1, mut y1, mut x2, mut y2) = (0.0, 0.0, 0.0, 0.0);
        let mut own = Matrix4::IDENTITY;
        for (key, value) in &node.attributes {
            match key.as_str() {
                "x1" => x1 = read_length(value)?,
                "y1" => y1 = read_length(value)?,
                "x2" => x2 = read_length(value)?,
                "y2" => y2 = read_length(value)?,
                "transform" => own = read_transform(value)?,
                _ => {}
            }
        }
        let m = *parent * own;
        if (x1 - x2).abs() >= LINE_TOLERANCE || (y1 - y2).abs() >= LINE_TOLERANCE {
            let a = self.merge(m.transform_point(Point3::new(x1, y1, 0.0)));
            let b = self.merge(m.transform_point(Point3::new(x2, y2, 0.0)));
            self.curves.push(ReadCurve::Line(a, b));
        }
        Ok(())
    }
}

impl Reader {
    /// A circle: `cx`, `cy`, `r` and `transform`. The transform moves the centre and
    /// scales the radius by how far it moves the point `r` to the right of the centre; a
    /// circle stays a circle. Its centre is kept for merging, but never merged itself.
    fn circle(&mut self, node: &Element, parent: &Matrix4) -> Result<(), SketchError> {
        let (mut cx, mut cy, mut r) = (0.0, 0.0, 0.0);
        let mut own = Matrix4::IDENTITY;
        for (key, value) in &node.attributes {
            match key.as_str() {
                "cx" => cx = read_length(value)?,
                "cy" => cy = read_length(value)?,
                "r" => r = read_length(value)?,
                "transform" => own = read_transform(value)?,
                _ => {}
            }
        }
        let m = *parent * own;
        if r >= cw_math::tolerance::kernel::resabs() {
            let center = m.transform_point(Point3::new(cx, cy, 0.0));
            self.points.insert(center, ());
            let edge = m.transform_point(Point3::new(cx + r, cy, 0.0));
            self.curves.push(ReadCurve::Circle(
                center,
                center.distance_to(edge),
                Vector3::Z,
            ));
        }
        Ok(())
    }
}

/// The curves of an SVG document, in user units.
fn read_svg(text: &str) -> Result<Vec<ReadCurve>, SketchError> {
    let root = read_tree(text)?;
    if !root.name.eq_ignore_ascii_case("svg") {
        return Err(SketchError::InvalidInput("svg_invalid"));
    }
    let mut reader = Reader {
        points: PointGrid::new(POINT_TOLERANCE),
        curves: Vec::new(),
    };
    reader.walk(&root, &Matrix4::IDENTITY, false)?;
    Ok(reader.curves)
}

// ───────────────────────────────────── second pass ─────────────────────────────────────

/// SVG user units to sketch space: mirrored in x so y points up, scaled by `scale` and
/// by pixels-to-centimetres, moved to (`x`, `y`).
fn placement(x: f64, y: f64, scale: f64) -> Matrix4 {
    let flip =
        Matrix4::from_coordinate_system(Point3::ORIGIN, Vector3::X, -Vector3::Y, -Vector3::Z);
    let mut input = flip
        * Matrix4::from_rows([
            [scale, 0.0, 0.0, 0.0],
            [0.0, scale, 0.0, 0.0],
            [0.0, 0.0, scale, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ]);
    input.set_translation(Vector3::new(x, y, 0.0));
    input
        * Matrix4::from_rows([
            [CM_PER_PX, 0.0, 0.0, 0.0],
            [0.0, CM_PER_PX, 0.0, 0.0],
            [0.0, 0.0, CM_PER_PX, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ])
}

impl Sketch {
    /// `Sketch.importSVG(fullFilename, xPosition, yPosition, scale)`: reads the SVG file
    /// into this sketch (see the module documentation). Returns `true`.
    ///
    /// # Errors
    /// Code 3 when the file does not exist, is not XML, has no `svg` root element or holds
    /// a number that cannot be read; the sketch is then unchanged.
    pub fn import_svg(
        &mut self,
        full_filename: &str,
        x_position: f64,
        y_position: f64,
        scale: f64,
    ) -> Result<bool, SketchError> {
        let path = Path::new(full_filename);
        if !path.exists() {
            return Err(SketchError::InvalidArgument("svg_not_found"));
        }
        let text = std::fs::read_to_string(path)
            .map_err(|_| SketchError::InvalidInput("svg_unreadable"))?;
        let curves = read_svg(&text)?;
        let root = placement(x_position, y_position, scale);
        let mut points: PointGrid<EntityId> = PointGrid::new(POINT_TOLERANCE);
        let resabs = cw_math::tolerance::kernel::resabs();
        for curve in curves {
            match curve {
                ReadCurve::Circle(c, r, normal) => {
                    if r <= DEGENERATE_LENGTH {
                        continue;
                    }
                    // The circle starts on its reference direction, the x axis.
                    let start = root.transform_point(c + Vector3::X * r);
                    let (c, normal) = (root.transform_point(c), root.transform_vector(normal));
                    let r = c.distance_to(start);
                    // Every curve's ends become sketch points first; a circle's start and
                    // end are the same point, which no curve uses.
                    self.import_point(&mut points, start);
                    let center = self.add_raw_point(c);
                    if let Some(SketchEntity::Point(p)) = self.entities.last_mut() {
                        p.set_is_fixed(true);
                        p.is_visible = false;
                    }
                    points.insert(c, center);
                    let Ok(circle) = Circle3D::create_proper(c, normal.normalized(), r) else {
                        continue;
                    };
                    self.push_curve(
                        CurveKind::Circle,
                        CurveGeometry::Circle(circle),
                        vec![center],
                    );
                    if let Some(SketchEntity::Curve(curve)) = self.entities.last_mut() {
                        curve.set_is_fixed(true);
                    }
                }
                ReadCurve::Line(a, b) => {
                    if a.distance_to(b) <= DEGENERATE_LENGTH {
                        continue;
                    }
                    let (a, b) = (root.transform_point(a), root.transform_point(b));
                    let (pa, ia) = self.import_point(&mut points, a);
                    let (pb, ib) = self.import_point(&mut points, b);
                    if pa.distance_to(pb) > resabs {
                        self.push_curve(
                            CurveKind::Line,
                            CurveGeometry::Line(SketchLine::new(pa, pb)),
                            vec![ia, ib],
                        );
                        if let Some(SketchEntity::Curve(c)) = self.entities.last_mut() {
                            c.set_is_fixed(true);
                        }
                    }
                }
            }
        }
        Ok(true)
    }

    /// The sketch point of an imported end point: one made earlier in this import within
    /// the tolerance, or a new one.
    fn import_point(&mut self, grid: &mut PointGrid<EntityId>, p: Point3) -> (Point3, EntityId) {
        if let Some(found) = grid.find(p) {
            return found;
        }
        let id = self.add_raw_point(p);
        grid.insert(p, id);
        (p, id)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: f64, b: f64) {
        assert!((a - b).abs() < 1e-12, "{a} != {b}");
    }

    #[test]
    fn lengths_and_units() {
        close(read_length("12").unwrap(), 12.0);
        close(read_length("1.5e1").unwrap(), 15.0);
        close(read_length("10px").unwrap(), 10.0);
        close(read_length("10pt").unwrap(), 10.0);
        close(read_length("1cm").unwrap(), PX_PER_CM);
        close(read_length("10mm").unwrap(), PX_PER_CM);
        close(read_length("1in").unwrap(), PX_PER_CM * 2.54);
        close(read_length("1ft").unwrap(), PX_PER_CM * 30.48);
        close(read_length("1m").unwrap(), PX_PER_CM * 10.0);
        close(read_length("2pc").unwrap(), 2.0 * PX_PER_CM);
        // "2em" reads as "2e" then "m": an incomplete exponent fails the import.
        assert!(read_length("2em").is_err());
        // A comma is not part of a number: "1" with the unknown unit ",5".
        close(read_length("1,5").unwrap(), PX_PER_CM);
        assert!(read_length("abc").is_err());
    }

    #[test]
    fn tokens_split_on_signs_and_separators() {
        assert_eq!(tokens("1,2 3-4"), ["1", "2", "3", "-4"]);
        assert_eq!(tokens(" 1e-2,3E+4 5e6"), ["1e-2", "3E+4", "5e6"]);
        assert_eq!(tokens("1.5.5"), ["1.5.5"]);
        assert!(tokens(" , ").is_empty());
    }

    #[test]
    fn transforms_multiply_in_document_order() {
        let m = read_transform("translate(10,20) scale(2)").unwrap();
        let p = m.transform_point(Point3::new(1.0, 1.0, 0.0));
        close(p.x, 12.0);
        close(p.y, 22.0);
        let m = read_transform("rotate(90 1 0)").unwrap();
        let p = m.transform_point(Point3::new(2.0, 0.0, 0.0));
        close(p.x, 1.0);
        close(p.y, 1.0);
        let m = read_transform("matrix(1 2 3 4 5 6)").unwrap();
        let p = m.transform_point(Point3::new(1.0, 1.0, 0.0));
        close(p.x, 9.0);
        close(p.y, 12.0);
        // Five numbers: matrix() is the identity.
        assert_eq!(
            read_transform("matrix(1 2 3 4 5)").unwrap(),
            Matrix4::IDENTITY
        );
        let m = read_transform("skewX(45)").unwrap();
        let p = m.transform_point(Point3::new(0.0, 1.0, 0.0));
        close(p.x, 1.0);
        // translate with one number moves in x only.
        let p = read_transform("translate(3)")
            .unwrap()
            .transform_point(Point3::ORIGIN);
        close(p.x, 3.0);
        close(p.y, 0.0);
        // skew takes the whole argument as one number.
        assert!(read_transform("skewX( 45)").is_err());
    }

    #[test]
    fn the_root_must_be_svg() {
        assert!(matches!(
            read_svg("<html/>"),
            Err(SketchError::InvalidInput("svg_invalid"))
        ));
        assert!(read_svg("<SVG/>").is_ok());
        assert!(matches!(
            read_svg("<svg"),
            Err(SketchError::InvalidInput("svg_unreadable"))
        ));
    }

    #[test]
    fn lines_merge_close_ends_and_drop_short_ones() {
        let c = read_svg(
            r#"<svg><line x1="0" y1="0" x2="10" y2="0"/>
                <line x1="10.00005" y1="0" x2="10" y2="10"/>
                <line x1="5" y1="5" x2="5.00001" y2="5.00001"/>
                <switch><line x1="0" y1="0" x2="0" y2="3" transform="translate(1)"/></switch>
                <g transform="translate(0 100)"><g transform="scale(2)"><line x1="0" y1="0" x2="1" y2="1"/></g></g></svg>"#,
        )
        .unwrap();
        assert_eq!(
            c,
            vec![
                ReadCurve::Line(Point3::new(0.0, 0.0, 0.0), Point3::new(10.0, 0.0, 0.0)),
                ReadCurve::Line(Point3::new(10.0, 0.0, 0.0), Point3::new(10.0, 10.0, 0.0)),
                ReadCurve::Line(Point3::new(1.0, 0.0, 0.0), Point3::new(1.0, 3.0, 0.0)),
                ReadCurve::Line(Point3::new(0.0, 100.0, 0.0), Point3::new(2.0, 102.0, 0.0)),
            ]
        );
    }

    #[test]
    fn import_places_fixed_lines_sharing_points() {
        let dir = std::env::temp_dir().join(format!("cw_svg_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("a.svg");
        std::fs::write(
            &path,
            r#"<svg xmlns="http://www.w3.org/2000/svg"><line x1="0" y1="0" x2="96" y2="0"/><line x1="96" y1="0" x2="96" y2="96"/></svg>"#,
        )
        .unwrap();
        let mut s = Sketch::new("s", Matrix4::IDENTITY);
        let before_points = s.points().count();
        assert!(s.import_svg(path.to_str().unwrap(), 1.0, 2.0, 2.0).unwrap());
        let lines: Vec<_> = s.curves().iter().cloned().collect();
        assert_eq!(lines.len(), 2);
        assert!(lines.iter().all(crate::entity::SketchCurve::is_fixed));
        // 96 px = 2.54 cm, doubled, y down becomes y up.
        let CurveGeometry::Line(l0) = lines[0].geometry() else {
            panic!()
        };
        let CurveGeometry::Line(l1) = lines[1].geometry() else {
            panic!()
        };
        close(l0.start().x, 1.0);
        close(l0.start().y, 2.0);
        close(l0.end().x, 1.0 + 5.08);
        close(l1.end().y, 2.0 - 5.08);
        // Three new points: the corner is shared.
        assert_eq!(s.points().count(), before_points + 3);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn circles_keep_their_shape_and_get_a_hidden_fixed_centre() {
        let c = read_svg(
            r#"<svg><circle cx="10" cy="20" r="5" transform="scale(2 4)"/>
                <circle cx="0" cy="0" r="0"/>
                <line x1="20.00001" y1="80" x2="0" y2="0"/></svg>"#,
        )
        .unwrap();
        // Only x moves the radius; the line's end merges with the circle's centre.
        assert_eq!(
            c,
            vec![
                ReadCurve::Circle(Point3::new(20.0, 80.0, 0.0), 10.0, Vector3::Z),
                ReadCurve::Line(Point3::new(20.0, 80.0, 0.0), Point3::new(0.0, 0.0, 0.0)),
            ]
        );
        let dir = std::env::temp_dir().join(format!("cw_svg_c_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("c.svg");
        std::fs::write(&path, r#"<svg><circle cx="96" cy="96" r="96"/></svg>"#).unwrap();
        let mut s = Sketch::new("s", Matrix4::IDENTITY);
        let before = s.points().count();
        s.import_svg(path.to_str().unwrap(), 0.0, 0.0, 1.0).unwrap();
        let circle = s.curves().item(0).unwrap().clone();
        assert!(circle.is_fixed());
        let CurveGeometry::Circle(g) = circle.geometry() else {
            panic!()
        };
        close(g.center().x, 2.54);
        close(g.center().y, -2.54);
        close(g.radius(), 2.54);
        // A point where the circle starts, then the hidden fixed centre.
        assert_eq!(s.points().count(), before + 2);
        let points: Vec<_> = s.points().iter().cloned().collect();
        let start = &points[before];
        close(start.geometry().x, 5.08);
        let centre = &points[before + 1];
        assert!(centre.is_fixed() && !centre.is_visible());
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_bad_file_leaves_the_sketch_unchanged() {
        let mut s = Sketch::new("s", Matrix4::IDENTITY);
        let e = s
            .import_svg("/nonexistent/x.svg", 0.0, 0.0, 1.0)
            .unwrap_err();
        assert_eq!(e.code(), crate::error::SketchErrorCode::BadApiCallError);
        let dir = std::env::temp_dir().join(format!("cw_svg_bad_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("b.svg");
        std::fs::write(
            &path,
            r#"<svg><line x1="0" y1="0" x2="1" y2="1"/><line x1="q"/></svg>"#,
        )
        .unwrap();
        let count = s.iter().count();
        assert!(s.import_svg(path.to_str().unwrap(), 0.0, 0.0, 1.0).is_err());
        assert_eq!(s.iter().count(), count);
        let _ = std::fs::remove_dir_all(&dir);
    }
}
