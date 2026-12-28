//! Shaded view images: a view's bodies faceted and rasterized with their display colours,
//! lit from the viewer, laid under the view's lines as an image of the view's own.

use std::io::Write;
use std::sync::Arc;

use cw_brep::BRepBody;
use cw_brep::facet::face::{FaceSettings, facet_body};
use cw_math::{Matrix4, Point2, Point3, Vector2};
use serde::{Deserialize, Serialize};

use crate::geometry2d::Placement;
use crate::projection::Projector;

/// Pixels per paper millimetre of a shaded image.
pub const PIXELS_PER_MM: f64 = 8.0;

/// The largest side of a shaded image (pixels); a larger view is drawn at a lower density.
pub const MAX_PIXELS: f64 = 2048.0;

/// The colour of a body without one of its own (linear RGB).
pub const DEFAULT_COLOR: [f32; 3] = [0.5, 0.5, 0.5];

/// Light reaching a surface facing away from the viewer, as a share of full light.
const AMBIENT: f64 = 0.3;

/// A view's shaded image on the sheet.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ShadedImage {
    /// The encoded PNG.
    #[serde(with = "crate::serde_util::arc_bytes")]
    pub(crate) data: Arc<Vec<u8>>,
    /// Lower-left corner (paper mm).
    #[serde(with = "crate::serde_util::p2")]
    pub(crate) origin: Point2,
    /// Image x-axis on the sheet (full width, mm).
    #[serde(with = "crate::serde_util::v2")]
    pub(crate) u: Vector2,
    /// Image y-axis on the sheet (full height, mm).
    #[serde(with = "crate::serde_util::v2")]
    pub(crate) v: Vector2,
}

impl ShadedImage {
    /// The image as placed by a view placement (a move or a change of scale).
    #[must_use]
    pub(crate) fn placed(&self, by: &Placement) -> Self {
        Self {
            data: Arc::clone(&self.data),
            origin: by.map(self.origin),
            u: self.u * by.k,
            v: self.v * by.k,
        }
    }

    /// Whether every coordinate is a finite number.
    #[must_use]
    pub(crate) fn is_finite(&self) -> bool {
        [
            self.origin.x,
            self.origin.y,
            self.u.x,
            self.u.y,
            self.v.x,
            self.v.y,
        ]
        .iter()
        .all(|x| x.is_finite())
    }

    /// The encoded PNG.
    #[must_use]
    pub fn data(&self) -> &Arc<Vec<u8>> {
        &self.data
    }

    /// Lower-left corner (paper mm).
    #[must_use]
    pub fn origin(&self) -> Point2 {
        self.origin
    }

    /// Width and height (paper mm).
    #[must_use]
    pub fn size(&self) -> (f64, f64) {
        (self.u.length(), self.v.length())
    }
}

/// A projected triangle: its sheet points (mm), their depths, and its colour.
struct Triangle {
    p: [Point2; 3],
    z: [f64; 3],
    rgb: [f64; 3],
}

/// The shaded image of bodies under a projector and placement: every face faceted, each
/// triangle filled with its body's colour lit by the cosine between its normal and the
/// direction to the viewer, nearer triangles hiding farther ones. `None` when nothing
/// faces the sheet.
#[must_use]
pub fn shade(
    bodies: &[(BRepBody, Matrix4)],
    colors: &[Option<[f32; 3]>],
    projector: &Projector,
    placement: &Placement,
) -> Option<ShadedImage> {
    let frame = projector.frame();
    let mut triangles = Vec::new();
    for (i, (body, m)) in bodies.iter().enumerate() {
        let rgb = colors.get(i).copied().flatten().unwrap_or(DEFAULT_COLOR);
        let Ok(faces) = facet_body(body, &settings_for(body)) else {
            continue;
        };
        for face in faces {
            let pts: Vec<Point3> = face
                .positions
                .iter()
                .map(|p| m.transform_point(*p))
                .collect();
            for t in &face.triangles {
                let [a, b, c] = t.map(|k| pts[k as usize]);
                let n = (b - a).cross(c - a);
                let len = n.length();
                if len <= 0.0 {
                    continue;
                }
                let lit = AMBIENT + (1.0 - AMBIENT) * (n.dot(frame.z) / len).abs();
                triangles.push(Triangle {
                    p: [a, b, c].map(|q| placement.map(projector.project(q))),
                    z: [a, b, c].map(|q| projector.depth(q)),
                    rgb: rgb.map(|c| f64::from(c) * lit),
                });
            }
        }
    }
    raster(&triangles)
}

/// Facet settings for a body's shaded image: a chord tolerance of a thousandth of its size.
fn settings_for(body: &BRepBody) -> FaceSettings {
    let b = body.bounding_box();
    let diag = b.min.distance_to(b.max);
    let diag = if diag.is_finite() && diag > 0.0 {
        diag
    } else {
        1.0
    };
    FaceSettings {
        surface_tol: (diag / 1000.0).max(1e-6),
        normal_tol: 15.0,
        max_edge_length: 0.0,
        grid_aspect_ratio: 0.0,
    }
}

fn raster(triangles: &[Triangle]) -> Option<ShadedImage> {
    let (mut lo, mut hi) = (
        Point2::new(f64::INFINITY, f64::INFINITY),
        Point2::new(f64::NEG_INFINITY, f64::NEG_INFINITY),
    );
    for t in triangles {
        for p in t.p {
            lo = Point2::new(lo.x.min(p.x), lo.y.min(p.y));
            hi = Point2::new(hi.x.max(p.x), hi.y.max(p.y));
        }
    }
    let (w_mm, h_mm) = (hi.x - lo.x, hi.y - lo.y);
    if !(w_mm.is_finite() && h_mm.is_finite()) || w_mm <= 0.0 || h_mm <= 0.0 {
        return None;
    }
    let density = PIXELS_PER_MM.min(MAX_PIXELS / w_mm.max(h_mm));
    let w = (w_mm * density).ceil().max(1.0);
    let h = (h_mm * density).ceil().max(1.0);
    // pixel counts are at most MAX_PIXELS, so they fit
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let (wp, hp) = (w as usize, h as usize);
    let mut depth = vec![f64::NEG_INFINITY; wp * hp];
    let mut rgba = vec![0u8; wp * hp * 4];
    // pixel centres: column x covers lo.x + (x .. x+1) / density, row 0 is the top
    let to_px = |p: Point2| ((p.x - lo.x) * density, (hi.y - p.y) * density);
    for t in triangles {
        let q = t.p.map(to_px);
        let area = edge(q[0], q[1], q[2]);
        if area == 0.0 {
            continue;
        }
        let xs = [q[0].0, q[1].0, q[2].0];
        let ys = [q[0].1, q[1].1, q[2].1];
        let x0 = xs
            .iter()
            .copied()
            .fold(f64::INFINITY, f64::min)
            .floor()
            .max(0.0);
        let x1 = xs
            .iter()
            .copied()
            .fold(f64::NEG_INFINITY, f64::max)
            .ceil()
            .min(w);
        let y0 = ys
            .iter()
            .copied()
            .fold(f64::INFINITY, f64::min)
            .floor()
            .max(0.0);
        let y1 = ys
            .iter()
            .copied()
            .fold(f64::NEG_INFINITY, f64::max)
            .ceil()
            .min(h);
        let color = t.rgb.map(srgb_byte);
        #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
        for py in (y0 as usize)..(y1 as usize) {
            for px in (x0 as usize)..(x1 as usize) {
                #[allow(clippy::cast_precision_loss)]
                let c = (px as f64 + 0.5, py as f64 + 0.5);
                let w0 = edge(q[1], q[2], c) / area;
                let w1 = edge(q[2], q[0], c) / area;
                let w2 = edge(q[0], q[1], c) / area;
                if w0 < 0.0 || w1 < 0.0 || w2 < 0.0 {
                    continue;
                }
                let z = w0 * t.z[0] + w1 * t.z[1] + w2 * t.z[2];
                let k = py * wp + px;
                if z <= depth[k] {
                    continue;
                }
                depth[k] = z;
                rgba[k * 4..k * 4 + 4].copy_from_slice(&[color[0], color[1], color[2], 255]);
            }
        }
    }
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let data = encode_png(wp as u32, hp as u32, &rgba);
    // the image's top row meets the extent's top, its left column the extent's left
    Some(ShadedImage {
        data: Arc::new(data),
        origin: Point2::new(lo.x, hi.y - h / density),
        u: Vector2::new(w / density, 0.0),
        v: Vector2::new(0.0, h / density),
    })
}

/// Twice the signed area of the triangle `a b c`.
fn edge(a: (f64, f64), b: (f64, f64), c: (f64, f64)) -> f64 {
    (b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0)
}

/// A linear channel as an sRGB byte.
fn srgb_byte(linear: f64) -> u8 {
    let l = linear.clamp(0.0, 1.0);
    let s = if l <= 0.003_130_8 {
        12.92 * l
    } else {
        1.055 * l.powf(1.0 / 2.4) - 0.055
    };
    // s lies in 0..=1
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let b = (s * 255.0).round() as u8;
    b
}

/// An 8-bit RGBA PNG of `rgba` (rows top first), unfiltered.
fn encode_png(width: u32, height: u32, rgba: &[u8]) -> Vec<u8> {
    let stride = width as usize * 4;
    let mut raw = Vec::with_capacity(rgba.len() + height as usize);
    for row in rgba.chunks(stride) {
        raw.push(0);
        raw.extend_from_slice(row);
    }
    let mut z = flate2::write::ZlibEncoder::new(Vec::new(), flate2::Compression::default());
    // an in-memory encoder cannot fail
    let compressed = z
        .write_all(&raw)
        .and_then(|()| z.finish())
        .unwrap_or_default();
    let mut out = b"\x89PNG\r\n\x1a\n".to_vec();
    let mut ihdr = Vec::with_capacity(13);
    ihdr.extend_from_slice(&width.to_be_bytes());
    ihdr.extend_from_slice(&height.to_be_bytes());
    ihdr.extend_from_slice(&[8, 6, 0, 0, 0]);
    chunk(&mut out, b"IHDR", &ihdr);
    chunk(&mut out, b"IDAT", &compressed);
    chunk(&mut out, b"IEND", &[]);
    out
}

fn chunk(out: &mut Vec<u8>, kind: &[u8; 4], data: &[u8]) {
    // chunk data here is far below 4 GiB
    #[allow(clippy::cast_possible_truncation)]
    out.extend_from_slice(&(data.len() as u32).to_be_bytes());
    out.extend_from_slice(kind);
    out.extend_from_slice(data);
    let mut crc = flate2::Crc::new();
    crc.update(kind);
    crc.update(data);
    out.extend_from_slice(&crc.sum().to_be_bytes());
}

#[cfg(test)]
mod tests {
    use std::io::Read;

    use super::*;
    use crate::drawing::{Drawing, ViewId};
    use crate::enums::{
        DrawingStandardTypes, DrawingUnitTypes, DrawingViewStyleTypes, ViewOrientationTypes,
    };
    use crate::model::{ModelBody, StaticModel};
    use crate::render::Primitive;
    use crate::view::DrawingPoint;

    /// Width, height and RGBA rows of a PNG this module wrote.
    fn decode(png: &[u8]) -> (usize, usize, Vec<u8>) {
        let w = u32::from_be_bytes(png[16..20].try_into().unwrap()) as usize;
        let h = u32::from_be_bytes(png[20..24].try_into().unwrap()) as usize;
        let len = u32::from_be_bytes(png[33..37].try_into().unwrap()) as usize;
        assert_eq!(&png[37..41], b"IDAT");
        let mut raw = Vec::new();
        flate2::read::ZlibDecoder::new(&png[41..41 + len])
            .read_to_end(&mut raw)
            .unwrap();
        let rgba = raw
            .chunks(w * 4 + 1)
            .flat_map(|row| row[1..].to_vec())
            .collect();
        (w, h, rgba)
    }

    fn drawing(color: Option<[f32; 3]>) -> (Drawing, ViewId) {
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        let mut body = ModelBody::new("b", "c", crate::test_support::block(10.0, 6.0, 2.0));
        body.color = color;
        d.set_model_reference(StaticModel::new("P").with_body(body).into_ref(), None);
        let s = d.active_sheet();
        let mut input = d.create_base_view_input();
        input.placement_point = Some(DrawingPoint::create(Point2::new(150.0, 120.0)));
        input
            .view_parameters
            .set_orientation(ViewOrientationTypes::Front)
            .unwrap();
        input.view_parameters.set_scale_value(1.0).unwrap();
        let v = d.add_base_view(s, &input).unwrap();
        (d, v)
    }

    fn images(d: &Drawing) -> usize {
        d.render_sheet(d.active_sheet())
            .unwrap()
            .primitives()
            .filter(|p| matches!(p, Primitive::Image { .. }))
            .count()
    }

    #[test]
    fn a_shaded_view_draws_its_body_under_its_lines_and_an_unshaded_one_does_not() {
        let (mut d, v) = drawing(Some([1.0, 0.0, 0.0]));
        assert!(d.view_shaded_image(v).unwrap().is_none());
        assert_eq!(images(&d), 0);
        d.set_view_style(v, DrawingViewStyleTypes::ShadedVisibleEdges)
            .unwrap();
        let image = d.view_shaded_image(v).unwrap().unwrap().clone();
        assert_eq!(images(&d), 1);
        // the image covers the view's lines: a 10 x 6 cm face at 1:1
        let (lo, hi) = d.view(v).unwrap().extent_mm().unwrap();
        let (w, h) = image.size();
        assert!((image.origin().x - lo.x).abs() < 0.2 && (image.origin().y - lo.y).abs() < 0.2);
        assert!((w - (hi.x - lo.x)).abs() < 0.2 && (h - (hi.y - lo.y)).abs() < 0.2);
        // its middle is the body's red, lit face on; outside the body it is clear
        let (pw, ph, rgba) = decode(image.data());
        let mid = ((ph / 2) * pw + pw / 2) * 4;
        assert_eq!(&rgba[mid..mid + 4], &[255, 0, 0, 255]);
        // Shaded with Hidden Edges also shades; back to visible edges removes the image
        d.set_view_style(v, DrawingViewStyleTypes::ShadedAndHiddenEdges)
            .unwrap();
        assert_eq!(images(&d), 1);
        d.set_view_style(v, DrawingViewStyleTypes::VisibleEdges)
            .unwrap();
        assert!(d.view_shaded_image(v).unwrap().is_none());
        assert_eq!(images(&d), 0);
    }

    #[test]
    fn a_body_without_a_colour_is_grey() {
        let (mut d, v) = drawing(None);
        d.set_view_style(v, DrawingViewStyleTypes::ShadedVisibleEdges)
            .unwrap();
        let (pw, ph, rgba) = decode(d.view_shaded_image(v).unwrap().unwrap().data());
        let mid = ((ph / 2) * pw + pw / 2) * 4;
        let g = srgb_byte(0.5);
        assert_eq!(&rgba[mid..mid + 4], &[g, g, g, 255]);
    }

    #[test]
    fn the_image_moves_scales_and_is_saved_with_its_view() {
        let (mut d, v) = drawing(None);
        d.set_view_style(v, DrawingViewStyleTypes::ShadedVisibleEdges)
            .unwrap();
        let before = d.view_shaded_image(v).unwrap().unwrap().clone();
        d.move_view_by(v, Vector2::new(5.0, -3.0)).unwrap();
        let moved = d.view_shaded_image(v).unwrap().unwrap().clone();
        assert!((moved.origin() - (before.origin() + Vector2::new(5.0, -3.0))).length() < 1e-9);
        // saved, reopened without the design, and rescaled from the image as opened
        let bytes = d.to_bytes(crate::persistence::FileKind::Drawing).unwrap();
        let mut back = Drawing::from_bytes(&bytes).unwrap().0;
        assert_eq!(back.view_shaded_image(v).unwrap(), Some(&moved));
        assert!(back.set_view_scale_from_editor(v, 2.0, None).unwrap());
        let (w, h) = back.view_shaded_image(v).unwrap().unwrap().size();
        let (w0, h0) = moved.size();
        assert!((w - 2.0 * w0).abs() < 1e-9 && (h - 2.0 * h0).abs() < 1e-9);
        assert!(back.set_view_scale_from_editor(v, 1.0, None).unwrap());
        assert_eq!(back.view_shaded_image(v).unwrap(), Some(&moved));
    }
}
