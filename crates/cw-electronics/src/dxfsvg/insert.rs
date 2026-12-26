//! Build the plain drawing elements off-document, then attach them as one edit.
use super::{
    host_dxf, host_svg,
    records::{DxfRecord as D, Nurbs2, SvgRecord as S, ellipse_angle},
};
use crate::{
    eagle::{
        EagleFile,
        number::{mm_text_to_units, units_to_mm_text},
        xml::{Element as E, Node},
    },
    error::EcadError,
};
use cw_math::Point2;
use cw_nurbs::NurbsCurve2;
type Result<T> = std::result::Result<T, EcadError>;
type Point = [f64; 2];
/// Insertion target and placement in millimetres.
#[derive(Clone, Copy, Debug)]
pub struct Placement {
    /// Destination layer for the imported artwork.
    pub layer: u16,
    /// Translation after scaling.
    pub offset: Point,
    /// Magnification relative to DXF units or SVG at 96 pixels per inch.
    pub scale: f64,
    /// Width for DXF linework.
    pub width: f64,
    /// Zero-based target sheet on a schematic.
    pub sheet: usize,
}
impl Placement {
    /// Place artwork at its original size on the given electronics layer.
    pub fn new(layer: u16) -> Self {
        Self {
            layer,
            offset: [0., 0.],
            scale: 1.,
            width: 0.,
            sheet: 0,
        }
    }
}
fn invalid() -> EcadError {
    EcadError::caller("invalid drawing or insertion geometry")
}
fn mm(x: f64) -> Result<String> {
    mm_text_to_units(&x.to_string())
        .map(units_to_mm_text)
        .ok_or_else(invalid)
}
struct Builder {
    place: Placement,
    factor: f64,
    width: f64,
    elements: Vec<E>,
}
impl Builder {
    fn new(place: Placement, factor: f64) -> Result<Self> {
        if place.layer == 0
            || place.scale <= 0.
            || !place.scale.is_finite()
            || place.width < 0.
            || !place.width.is_finite()
        {
            return Err(invalid());
        }
        Ok(Self {
            place,
            factor: factor * place.scale,
            width: place.width,
            elements: Vec::new(),
        })
    }
    fn point(&self, p: Point) -> Result<[String; 2]> {
        Ok([
            mm(self.place.offset[0] + p[0] * self.factor)?,
            mm(self.place.offset[1] + p[1] * self.factor)?,
        ])
    }
    fn shape(&self, name: &str) -> Result<E> {
        Ok(E::new(name)
            .with_attr("width", mm(self.width)?)
            .with_attr("layer", self.place.layer.to_string()))
    }
    fn line(&mut self, a: Point, b: Point, angle: f64) -> Result<()> {
        let p = self.point(a)?;
        let q = self.point(b)?;
        if p == q {
            return Ok(());
        }
        let [x, y] = p;
        let [u, v] = q;
        let mut e = self
            .shape("wire")?
            .with_attr("x1", x)
            .with_attr("y1", y)
            .with_attr("x2", u)
            .with_attr("y2", v);
        if angle != 0. {
            e.set_attr("curve", angle.to_degrees().to_string())
        }
        self.elements.push(e);
        Ok(())
    }
    fn sample(&mut self, eval: &impl Fn(f64) -> Point, a: f64, b: f64, depth: usize) -> Result<()> {
        let p = eval(a);
        let q = eval(b);
        let error = [0.25, 0.5, 0.75].into_iter().any(|u| {
            let v = eval(a + u * (b - a));
            (v[0] - p[0] - u * (q[0] - p[0])).hypot(v[1] - p[1] - u * (q[1] - p[1])) * self.factor
                > 0.002
        });
        if error {
            if depth >= 20 || self.elements.len() > 1_000_000 {
                return Err(invalid());
            }
            let mid = (a + b) / 2.;
            self.sample(eval, a, mid, depth + 1)?;
            self.sample(eval, mid, b, depth + 1)
        } else {
            self.line(p, q, 0.)
        }
    }
    fn spline(&mut self, n: Nurbs2) -> Result<()> {
        let pts: Vec<_> = n
            .control_points
            .iter()
            .map(|&[x, y]| Point2::new(x, y))
            .collect();
        let degree = n.degree as usize;
        let c = if n.rational {
            NurbsCurve2::create_rational(&pts, degree, &n.knots, &n.weights, n.periodic)
        } else {
            NurbsCurve2::create_non_rational(&pts, degree, &n.knots, n.periodic)
        }
        .map_err(|_| invalid())?;
        let range = c.parameter_range();
        for w in c.knots().windows(2) {
            if w[0] >= range.start && w[1] <= range.end && w[0] < w[1] {
                self.sample(
                    &|u| {
                        let [x, y, _] = c.eval_at(u, 0)[0];
                        [x, y]
                    },
                    w[0],
                    w[1],
                    0,
                )?
            }
        }
        Ok(())
    }
    fn dxf(&mut self, d: D) -> Result<()> {
        match d {
            D::LineSeg { start, end } => self.line(start, end, 0.)?,
            D::CircArc {
                center,
                reference,
                radius,
                start,
                end,
                clockwise,
            } => {
                let dir = if clockwise { -1. } else { 1. };
                let angle = dir * (end - start);
                if angle.abs() >= std::f64::consts::TAU - 1e-9 {
                    let [x, y] = self.point(center)?;
                    self.elements.push(
                        self.shape("circle")?
                            .with_attr("x", x)
                            .with_attr("y", y)
                            .with_attr("radius", mm(radius * self.factor)?),
                    )
                } else {
                    let at = |t: f64| {
                        let (s, c) = (t * dir + reference[1].atan2(reference[0])).sin_cos();
                        [center[0] + radius * c, center[1] + radius * s]
                    };
                    self.line(at(start), at(end), angle)?
                }
            }
            D::EllipArc {
                center,
                major_axis,
                minor_axis,
                major_radius,
                minor_radius,
                start,
                end,
            } => {
                let param = |theta| ellipse_angle(major_radius / minor_radius, theta);
                self.sample(
                    &|t| {
                        let (s, c) = t.sin_cos();
                        std::array::from_fn(|i| {
                            center[i]
                                + major_axis[i] * major_radius * c
                                + minor_axis[i] * minor_radius * s
                        })
                    },
                    param(start),
                    param(end),
                    0,
                )?
            }
            D::NurbsCurve(n) => self.spline(n)?,
            D::MTextFragment(t) => {
                let [x, y] = self.point(t.location)?;
                self.elements.push(
                    E::new("text")
                        .with_attr("x", x)
                        .with_attr("y", y)
                        .with_attr("layer", self.place.layer.to_string())
                        .with_attr("size", mm(t.cap_height * self.factor)?)
                        .with_attr(
                            "rot",
                            format!(
                                "R{}",
                                t.direction[1]
                                    .atan2(t.direction[0])
                                    .to_degrees()
                                    .rem_euclid(360.)
                            ),
                        )
                        .with_text(t.text),
                )
            }
            _ => {}
        }
        Ok(())
    }
    fn svg(&mut self, s: S) -> Result<()> {
        match s {
            S::SetStyle { width, .. } => self.width = width * self.factor,
            S::LineSeg { start, end } => self.line(start, end, 0.)?,
            S::NurbsCurve(n) => self.spline(n)?,
            S::PolyShapePoints { mut points, .. } => {
                if points.first() == points.last() {
                    points.pop();
                }
                let mut poly = E::new("polygon")
                    .with_attr("width", "0")
                    .with_attr("layer", self.place.layer.to_string());
                for p in points {
                    let [x, y] = self.point(p)?;
                    poly.children.push(Node::Element(
                        E::new("vertex").with_attr("x", x).with_attr("y", y),
                    ))
                }
                if poly.children.len() >= 3 {
                    self.elements.push(poly)
                }
            }
            _ => {}
        }
        Ok(())
    }
    fn finish(self, file: &mut EagleFile) -> Result<usize> {
        let count = self.elements.len();
        if count == 0 {
            return Err(invalid());
        }
        let drawing = file.drawing_mut().ok_or_else(invalid)?;
        let target = if drawing.child("board").is_some() {
            drawing.child_mut("board")
        } else {
            drawing.path_mut(&["schematic", "sheets"]).and_then(|list| {
                list.elements_mut()
                    .filter(|e| e.name == "sheet")
                    .nth(self.place.sheet)
            })
        }
        .ok_or_else(invalid)?;
        if target.child("plain").is_none() {
            target.children.insert(0, Node::Element(E::new("plain")))
        }
        target
            .child_mut("plain")
            .unwrap()
            .children
            .extend(self.elements.into_iter().map(Node::Element));
        Ok(count)
    }
}
impl EagleFile {
    /// Insert DXF entities as editable geometry and return the number added.
    pub fn insert_dxf(&mut self, data: &[u8], placement: Placement) -> Result<usize> {
        let mut builder = Builder::new(placement, 10.)?;
        for d in host_dxf::load_dxf(data).ok_or_else(invalid)? {
            builder.dxf(d)?
        }
        builder.finish(self)
    }
    /// Insert SVG fills and strokes and return the number of elements added.
    pub fn insert_svg(&mut self, path: &str, text: &str, placement: Placement) -> Result<usize> {
        let mut builder = Builder::new(placement, 25.4 / 96.)?;
        for s in host_svg::load_svg(path, text).ok_or_else(invalid)? {
            builder.svg(s)?
        }
        builder.finish(self)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn board() -> EagleFile {
        EagleFile::parse("<eagle><drawing><board/></drawing></eagle>").unwrap()
    }
    #[test]
    fn inch_line_and_arc_on_second_sheet() {
        let mut file=EagleFile::parse("<eagle><drawing><schematic><sheets><sheet/><sheet/></sheets></schematic></drawing></eagle>").unwrap();
        let data=b"0\nSECTION\n2\nHEADER\n9\n$INSUNITS\n70\n1\n0\nENDSEC\n0\nSECTION\n2\nENTITIES\n0\nLINE\n8\nL\n10\n0\n20\n0\n11\n1\n21\n0\n0\nARC\n8\nL\n10\n0\n20\n0\n40\n1\n50\n0\n51\n90\n0\nENDSEC\n0\nEOF\n";
        let mut placement = Placement::new(97);
        placement.sheet = 1;
        assert_eq!(file.insert_dxf(data, placement).unwrap(), 2);
        let mut sheets = file
            .schematic()
            .unwrap()
            .child("sheets")
            .unwrap()
            .elements();
        assert!(sheets.next().unwrap().child("plain").is_none());
        let lines: Vec<_> = sheets
            .next()
            .unwrap()
            .child("plain")
            .unwrap()
            .elements()
            .collect();
        assert!(lines.iter().any(|e| e.attr("x2") == Some("25.4")));
        assert!(
            lines
                .iter()
                .any(|e| e.attr("curve") == Some("90") && e.attr("y2") == Some("25.4"))
        );
    }
    #[test]
    fn transformed_strokes_and_keyhole_fill() {
        let mut f = board();
        let svg = r#"<svg><g transform="translate(0,96)" style="stroke:red;fill:none"><line x2="96"/><path d="M0 0 Q12 20 24 0"/></g><path fill-rule="evenodd" d="M0 0H10V10H0Z M2 2H4V4H2Z"/></svg>"#;
        let count = f.insert_svg("test.svg", svg, Placement::new(21)).unwrap();
        assert!(count > 4);
        let plain = f.board().unwrap().child("plain").unwrap();
        let first = plain.child("wire").unwrap();
        assert_eq!(first.attr("x2"), Some("25.4"));
        assert_eq!(first.attr("y1"), Some("-25.4"));
        assert_eq!(plain.child("polygon").unwrap().elements().count(), 10);
        assert_eq!(plain.children_named("polygon").count(), 1);
    }
    #[test]
    fn failed_insertion_is_atomic() {
        let mut f = board();
        let original = f.clone();
        let svg = r#"<svg stroke="red"><line x2="96"/><line x2="100000"/></svg>"#;
        assert!(f.insert_svg("test.svg", svg, Placement::new(21)).is_err());
        assert_eq!(f, original);
        assert!(
            f.insert_svg("test.svg", "<svg/>", Placement::new(21))
                .is_err()
        );
        assert_eq!(f, original);
    }
}
