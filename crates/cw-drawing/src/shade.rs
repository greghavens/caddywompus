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

/// The fewest pixels across either side of an image, whatever the view's size on paper.
const MIN_PIXELS: f64 = 16.0;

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

impl ShadedImage {
    /// The image as drawn on a broken view: the parts outside its break windows, each moved
    /// as the view's lines are (named for CAD export by the view and part).
    #[must_use]
    pub(crate) fn pieces(&self, view: &crate::view::View) -> Vec<(String, ShadedImage)> {
        let breaks = view.break_mapper();
        if breaks.is_empty() {
            return vec![(file_name(&self.data), self.clone())];
        }
        let Some((w, h, rgba)) = decode(&self.data) else {
            return Vec::new();
        };
        let horizontal = breaks.horizontal;
        // the image's span along the break axis, and millimetres per pixel along it
        let (start, len_mm, n) = if horizontal {
            (self.origin.x, self.u.length(), w)
        } else {
            (self.origin.y, self.v.length(), h)
        };
        #[allow(clippy::cast_precision_loss)]
        let mm = len_mm / n as f64;
        let end = start + len_mm;
        // the kept spans: the image's span less every window
        let mut windows: Vec<(f64, f64)> = breaks.windows.clone();
        windows.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut kept = Vec::new();
        let mut at = start;
        for (a, b) in windows {
            if a > at {
                kept.push((at, a.min(end)));
            }
            at = at.max(b);
        }
        if at < end {
            kept.push((at, end));
        }
        let mut out = Vec::new();
        for (a, b) in kept.into_iter().filter(|(a, b)| b > a) {
            // the pixels the span overlaps, drawn over exactly the span: the image ends at
            // each cut line as the lines do
            #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
            let (i0, i1) = (
                ((a - start) / mm).floor().max(0.0) as usize,
                (((b - start) / mm).ceil().max(0.0) as usize).min(n),
            );
            if i1 <= i0 {
                continue;
            }
            let (cw, ch, crop) = if horizontal {
                let crop: Vec<u8> = (0..h)
                    .flat_map(|y| rgba[(y * w + i0) * 4..(y * w + i1) * 4].to_vec())
                    .collect();
                (i1 - i0, h, crop)
            } else {
                // rows run top first: the span's lowest pixel is the image's last row
                let (r0, r1) = (h - i1, h - i0);
                (w, r1 - r0, rgba[r0 * w * 4..r1 * w * 4].to_vec())
            };
            let (lo, size) = (a, b - a);
            let at = if horizontal {
                Point2::new(lo, self.origin.y)
            } else {
                Point2::new(self.origin.x, lo)
            };
            #[allow(clippy::cast_possible_truncation)]
            let data = encode_png(cw as u32, ch as u32, &crop);
            let (u, v) = if horizontal {
                (Vector2::new(size, 0.0), self.v)
            } else {
                (self.u, Vector2::new(0.0, size))
            };
            out.push((
                file_name(&data),
                ShadedImage {
                    data: Arc::new(data),
                    origin: breaks.map(at),
                    u,
                    v,
                },
            ));
        }
        out
    }
}

/// The folder, next to an exported CAD file, that generated images are written to. Images a
/// user placed are written beside the CAD file under their own file names, which hold no
/// folder, so the two never share a file.
pub const IMAGE_FOLDER: &str = "shaded-views";

/// The file a generated image is exported as: in [`IMAGE_FOLDER`], named by its content
/// (64-bit FNV-1a). A file of that name always holds those bytes, so writing one never
/// changes an image an earlier export of any drawing refers to.
fn file_name(png: &[u8]) -> String {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for &b in png {
        h ^= u64::from(b);
        h = h.wrapping_mul(0x0000_0100_0000_01b3);
    }
    format!("{IMAGE_FOLDER}/{h:016x}.png")
}

/// Width, height and RGBA rows (top first) of a PNG [`encode_png`] wrote.
fn decode(png: &[u8]) -> Option<(usize, usize, Vec<u8>)> {
    use std::io::Read;
    let w = u32::from_be_bytes(png.get(16..20)?.try_into().ok()?) as usize;
    let h = u32::from_be_bytes(png.get(20..24)?.try_into().ok()?) as usize;
    let len = u32::from_be_bytes(png.get(33..37)?.try_into().ok()?) as usize;
    if png.get(37..41)? != b"IDAT" {
        return None;
    }
    let mut raw = Vec::new();
    flate2::read::ZlibDecoder::new(png.get(41..41 + len)?)
        .read_to_end(&mut raw)
        .ok()?;
    if raw.len() != h * (w * 4 + 1) {
        return None;
    }
    let rgba = raw
        .chunks(w * 4 + 1)
        .flat_map(|row| row[1..].to_vec())
        .collect();
    Some((w, h, rgba))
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
                    z: [a, b, c].map(|q| nearness(projector, q)),
                    rgb: rgb.map(|c| f64::from(c) * lit),
                });
            }
        }
    }
    raster(&triangles)
}

/// A value that grows toward the viewer and varies linearly across a projected triangle:
/// the depth in a parallel projection, the reciprocal of the distance from the eye along
/// the view direction in a perspective one.
fn nearness(projector: &Projector, p: Point3) -> f64 {
    match projector {
        Projector::Orthographic(f) => f.depth(p),
        Projector::Perspective { frame, eye, .. } => 1.0 / (-(p - *eye).dot(frame.z)).max(1e-9),
    }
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
    // pixels per mm along each axis: the usual density, never fewer than MIN_PIXELS
    // across either side (so a small or thin view still fills) nor more than MAX_PIXELS
    let along = |mm: f64| PIXELS_PER_MM.max(MIN_PIXELS / mm).min(MAX_PIXELS / mm);
    let (dx, dy) = (along(w_mm), along(h_mm));
    let w = (w_mm * dx).ceil().max(1.0);
    let h = (h_mm * dy).ceil().max(1.0);
    // pixel counts are at most MAX_PIXELS, so they fit
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let (wp, hp) = (w as usize, h as usize);
    let mut depth = vec![f64::NEG_INFINITY; wp * hp];
    let mut rgba = vec![0u8; wp * hp * 4];
    // pixel centres: column x covers lo.x + (x .. x+1) / dx, row 0 is the top
    let to_px = |p: Point2| ((p.x - lo.x) * dx, (hi.y - p.y) * dy);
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
        // a triangle less than a pixel thick can miss every pixel centre: it is also drawn
        // along its edges, a pixel wide, so a thin face never vanishes
        let longest = (0..3)
            .map(|i| {
                let (a, b) = (q[i], q[(i + 1) % 3]);
                (b.0 - a.0).hypot(b.1 - a.1)
            })
            .fold(0.0, f64::max);
        if area.abs() / longest < 1.0 {
            for i in 0..3 {
                let (a, b) = (q[i], q[(i + 1) % 3]);
                let (za, zb) = (t.z[i], t.z[(i + 1) % 3]);
                let steps = (b.0 - a.0).abs().max((b.1 - a.1).abs()).ceil().max(1.0);
                #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                for k in 0..=(steps as usize) {
                    #[allow(clippy::cast_precision_loss)]
                    let f = k as f64 / steps;
                    let (x, y) = (a.0 + (b.0 - a.0) * f, a.1 + (b.1 - a.1) * f);
                    if !(x >= 0.0 && y >= 0.0 && x < w && y < h) {
                        continue;
                    }
                    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
                    let idx = (y as usize) * wp + (x as usize);
                    let z = za + (zb - za) * f;
                    if z <= depth[idx] {
                        continue;
                    }
                    depth[idx] = z;
                    rgba[idx * 4..idx * 4 + 4]
                        .copy_from_slice(&[color[0], color[1], color[2], 255]);
                }
            }
        }
    }
    #[allow(clippy::cast_possible_truncation, clippy::cast_sign_loss)]
    let data = encode_png(wp as u32, hp as u32, &rgba);
    // the image's top row meets the extent's top, its left column the extent's left
    Some(ShadedImage {
        data: Arc::new(data),
        origin: Point2::new(lo.x, hi.y - h / dy),
        u: Vector2::new(w / dx, 0.0),
        v: Vector2::new(0.0, h / dy),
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
    use super::*;
    use crate::drawing::{Drawing, ViewId};
    use crate::enums::{
        DrawingStandardTypes, DrawingUnitTypes, DrawingViewStyleTypes, ViewOrientationTypes,
    };
    use crate::model::{ModelBody, StaticModel};
    use crate::render::Primitive;
    use crate::view::DrawingPoint;

    fn decode(png: &[u8]) -> (usize, usize, Vec<u8>) {
        super::decode(png).unwrap()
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

    fn shaded_bar() -> (Drawing, ViewId, crate::model::ModelRef) {
        let model = StaticModel::new("Bar")
            .with_body(ModelBody::new(
                "b",
                "c",
                crate::test_support::block(40.0, 4.0, 2.0),
            ))
            .into_ref();
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        d.set_model_reference(model.clone(), None);
        let s = d.active_sheet();
        let mut input = d.create_base_view_input();
        input.placement_point = Some(DrawingPoint::create(Point2::new(200.0, 160.0)));
        input.view_parameters.set_scale_value(0.5).unwrap();
        let v = d.add_base_view(s, &input).unwrap();
        d.set_view_style(v, DrawingViewStyleTypes::ShadedVisibleEdges)
            .unwrap();
        (d, v, model)
    }

    #[test]
    fn a_broken_view_draws_its_image_cut_and_moved_like_its_lines_and_exports_it() {
        let (mut d, v, _) = shaded_bar();
        let s = d.active_sheet();
        let full = d.view_shaded_image(v).unwrap().unwrap().clone();
        assert!(d.auto_break(s, Some(&[Some(v)])).unwrap());
        let view = d.view(v).unwrap().clone();
        let pic = d.render_sheet(s).unwrap();
        let pieces: Vec<_> = pic
            .primitives()
            .filter_map(|p| match p {
                Primitive::Image {
                    origin, u, v, name, ..
                } => Some((*origin, *u, *v, name.clone())),
                _ => None,
            })
            .collect();
        // one piece on each side of every window
        assert_eq!(pieces.len(), view.breaks().len() + 1);
        // each piece covers exactly a stretch of the image between cut lines, moved as the
        // lines are: it ends at the cut lines, never in a gap
        let (x0, x1) = (full.origin().x, full.origin().x + full.size().0);
        let mut edges = vec![x0];
        for (a, b) in view.breaks() {
            edges.push(a);
            edges.push(b);
        }
        edges.push(x1);
        for ((o, u, w, _), span) in pieces.iter().zip(edges.chunks(2)) {
            let (a, b) = (span[0], span[1]);
            let start = view.break_map(Point2::new(a, full.origin().y));
            assert!((o.x - start.x).abs() < 1e-9, "{o:?} {a}");
            assert!((u.x - (b - a)).abs() < 1e-9, "{u:?} {a} {b}");
            assert!((o.y - full.origin().y).abs() < 1e-9 && (w.y - full.size().1).abs() < 1e-9);
        }
        // named by their content, so both CAD exports write them, and a second drawing's
        // different images never take the same names
        let files = crate::dxf::image_files(&pic);
        assert_eq!(files.len(), pieces.len());
        for (name, data, generated) in &files {
            assert!(generated);
            assert_eq!(name, &file_name(data));
            assert!(crate::image::image_pixel_size(data).is_some());
        }
        let (other, ov) = drawing(Some([0.0, 0.0, 1.0]));
        let mut other = other;
        other
            .set_view_style(ov, DrawingViewStyleTypes::ShadedVisibleEdges)
            .unwrap();
        assert_eq!(ov, v, "both drawings number their first view alike");
        let theirs = crate::dxf::image_files(&other.render_sheet(other.active_sheet()).unwrap());
        assert!(
            theirs
                .iter()
                .all(|(n, _, _)| files.iter().all(|(m, _, _)| m != n))
        );
        // a DXF shows them with transparency on (display flags 15)
        let text =
            crate::dxf::write_dxf(&pic, &crate::dxf::DxfOptions::default()).replace("\r\n", "\n");
        let image = text.split("100\nAcDbRasterImage\n").nth(1).unwrap();
        let image = image.split("  0\n").next().unwrap();
        assert!(image.contains(" 70\n15\n"), "{image}");
    }

    #[test]
    fn an_export_that_cannot_write_its_shaded_image_fails() {
        let (mut d, v) = drawing(None);
        d.set_view_style(v, DrawingViewStyleTypes::ShadedVisibleEdges)
            .unwrap();
        let dir = std::env::temp_dir().join(format!("cw-shade-export-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let out = dir.join("out.dxf");
        let options = |d: &mut Drawing| {
            crate::export::DrawingExportOptions::Dxf(
                d.create_dxf_export_options(out.to_str()).unwrap(),
            )
        };
        let o = options(&mut d);
        assert!(d.execute_export(Some(&o)).unwrap());
        let name = file_name(d.view_shaded_image(v).unwrap().unwrap().data());
        assert!(dir.join(&name).is_file());
        // a folder where the image goes: the image cannot be written, so the export fails
        std::fs::remove_file(dir.join(&name)).unwrap();
        std::fs::create_dir(dir.join(&name)).unwrap();
        // an earlier export of other content stands at the DXF's name
        let earlier = b"0\nSECTION\n0\nENDSEC\n0\nEOF\n".to_vec();
        std::fs::write(&out, &earlier).unwrap();
        assert!(d.execute_export(Some(&o)).is_err());
        // the earlier DXF is left as it was
        assert_eq!(std::fs::read(&out).unwrap(), earlier);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn breaks_cut_the_same_parts_of_a_view_at_another_scale() {
        let (mut d, v, _) = shaded_bar();
        let s = d.active_sheet();
        assert!(d.auto_break(s, Some(&[Some(v)])).unwrap());
        let shares = |d: &Drawing| {
            let view = d.view(v).unwrap();
            let (lo, hi) = view.extent_mm().unwrap();
            view.breaks()
                .iter()
                .map(|(a, b)| ((a - lo.x) / (hi.x - lo.x), (b - lo.x) / (hi.x - lo.x)))
                .collect::<Vec<_>>()
        };
        let before = shares(&d);
        let gap = d.view(v).unwrap().break_gap();
        // from the design, and from the geometry saved in the file
        assert!(d.set_view_scale_from_editor(v, 0.05, None).unwrap());
        let after = shares(&d);
        assert_eq!(before.len(), after.len());
        for (x, y) in before.iter().zip(&after) {
            assert!(
                (x.0 - y.0).abs() < 1e-9 && (x.1 - y.1).abs() < 1e-9,
                "{x:?} {y:?}"
            );
        }
        assert_eq!(d.view(v).unwrap().break_gap(), gap);
        let bytes = d.to_bytes(crate::persistence::FileKind::Drawing).unwrap();
        let mut back = Drawing::from_bytes(&bytes).unwrap().0;
        assert!(back.set_view_scale_from_editor(v, 0.5, None).unwrap());
        for (x, y) in before.iter().zip(&shares(&back)) {
            assert!(
                (x.0 - y.0).abs() < 1e-9 && (x.1 - y.1).abs() < 1e-9,
                "{x:?} {y:?}"
            );
        }
    }

    #[test]
    fn an_unbroken_shaded_view_is_exported_as_one_image() {
        let (d, _) = {
            let (mut d, v) = drawing(None);
            d.set_view_style(v, DrawingViewStyleTypes::ShadedVisibleEdges)
                .unwrap();
            (d, v)
        };
        let pic = d.render_sheet(d.active_sheet()).unwrap();
        assert_eq!(crate::dxf::image_files(&pic).len(), 1);
    }

    #[test]
    fn a_view_left_with_nothing_to_project_loses_its_image() {
        let (mut d, v, _) = shaded_bar();
        assert!(d.view_shaded_image(v).unwrap().is_some());
        d.set_view_components(v, Some(vec!["gone".into()])).unwrap();
        assert!(d.view_shaded_image(v).unwrap().is_none());
        assert_eq!(images(&d), 0);
    }

    #[test]
    fn perspective_depth_follows_the_nearer_point_across_the_screen() {
        // A triangle seen in perspective: at a screen point between its corners, the
        // interpolated value must be that of the 3D point drawn there.
        let frame =
            crate::projection::ViewFrame::for_orientation(ViewOrientationTypes::Front).unwrap();
        let lo = Point3::new(-5.0, -5.0, -20.0);
        let hi = Point3::new(5.0, 5.0, 5.0);
        let p = Projector::perspective(
            frame,
            (lo, hi),
            crate::enums::PerspectiveLensLengthTypes::Lens50mm,
        );
        let corners = [
            Point3::new(-4.0, -4.0, 4.0),
            Point3::new(4.0, -4.0, -18.0),
            Point3::new(0.0, 4.0, -18.0),
        ];
        let screen = corners.map(|c| p.project(c));
        let near = corners.map(|c| nearness(&p, c));
        // a point on the triangle, and the screen weights of where it is drawn
        // q = c0/2 + c1/4 + c2/4: on the triangle, nearer than the far edge's midpoint
        let q = Point3::new(-1.0, -2.0, -7.0);
        let s = p.project(q);
        let area = |a: Point2, b: Point2, c: Point2| (b - a).cross(c - a);
        let whole = area(screen[0], screen[1], screen[2]);
        let w = [
            area(s, screen[1], screen[2]) / whole,
            area(screen[0], s, screen[2]) / whole,
            area(screen[0], screen[1], s) / whole,
        ];
        let interpolated = w[0] * near[0] + w[1] * near[1] + w[2] * near[2];
        assert!((interpolated - nearness(&p, q)).abs() < 1e-12);
    }

    #[test]
    fn a_shaded_view_saved_without_its_image_gets_it_back_from_the_same_design() {
        let (mut d, v, model) = shaded_bar();
        let image = d.view_shaded_image(v).unwrap().unwrap().clone();
        // as an earlier build saved it: the style, no image
        d.view_mut(v).unwrap().shade = None;
        let bytes = d.to_bytes(crate::persistence::FileKind::Drawing).unwrap();
        let mut back = Drawing::from_bytes(&bytes).unwrap().0;
        assert!(back.view_shaded_image(v).unwrap().is_none());
        back.rebind_model_reference(model.clone());
        assert_eq!(back.view_shaded_image(v).unwrap(), Some(&image));
        // a design changed since the save leaves it for Get Latest
        let mut later = Drawing::from_bytes(&bytes).unwrap().0;
        let changed = StaticModel::new("Bar")
            .with_body(ModelBody::new(
                "b",
                "c",
                crate::test_support::block(40.0, 4.0, 2.0),
            ))
            .with_revision(model.revision() + 1)
            .into_ref();
        later.rebind_model_reference(changed);
        assert!(later.view_shaded_image(v).unwrap().is_none());
    }

    #[test]
    fn a_break_keeps_its_paper_gap_however_small_the_view_gets() {
        let (mut d, v, _) = shaded_bar();
        let s = d.active_sheet();
        assert!(d.auto_break(s, Some(&[Some(v)])).unwrap());
        assert!(d.set_view_scale_from_editor(v, 0.01, None).unwrap());
        let view = d.view(v).unwrap();
        let gap = view.break_gap();
        let (a, b) = view.breaks()[0];
        // the cut is now narrower than the gap, and the halves still sit a gap apart
        assert!(b - a < gap, "{} {gap}", b - a);
        let drawn = view.break_map(Point2::new(b, 0.0)).x - view.break_map(Point2::new(a, 0.0)).x;
        assert!((drawn - gap).abs() < 1e-9, "{drawn} {gap}");
    }

    #[test]
    fn breaks_keep_their_axis_when_the_design_turns_the_view_tall() {
        let (mut d, v, _) = shaded_bar();
        let s = d.active_sheet();
        assert!(d.auto_break(s, Some(&[Some(v)])).unwrap());
        let before = d.view(v).unwrap().breaks().to_vec();
        // the bar becomes a tall post: its front view is now 4 cm wide and 40 cm tall
        let mut m = StaticModel::new("Bar");
        m.edit_bodies(vec![ModelBody::new(
            "b",
            "c",
            crate::test_support::block(4.0, 40.0, 2.0),
        )]);
        d.reference.as_mut().unwrap().model = m.into_ref();
        d.update_all_references().unwrap();
        let view = d.view(v).unwrap();
        assert!(!view.longer_side_horizontal());
        // still cut across X, at the same shares of the view's width
        assert!(view.breaks_horizontal());
        assert_eq!(view.breaks().len(), before.len());
        let (lo, hi) = view.extent_mm().unwrap();
        for (a, b) in view.breaks() {
            assert!(lo.x <= a && b <= hi.x, "{a} {b} {lo:?} {hi:?}");
        }
        // and the axis is saved with the drawing
        let bytes = d.to_bytes(crate::persistence::FileKind::Drawing).unwrap();
        let back = Drawing::from_bytes(&bytes).unwrap().0;
        assert!(back.view(v).unwrap().breaks_horizontal());
    }

    #[test]
    fn hidden_lines_of_a_later_shaded_view_are_drawn_over_its_image() {
        // a first view with hidden lines only: a small block behind a larger one
        let mut behind = ModelBody::new("a", "c", crate::test_support::block(4.0, 4.0, 2.0));
        behind.transform =
            cw_math::Matrix4::from_translation(cw_math::Vector3::new(1.0, 1.0, -5.0));
        let front = ModelBody::new("b", "c", crate::test_support::block(10.0, 10.0, 2.0));
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        d.set_model_reference(
            StaticModel::new("P")
                .with_body(behind)
                .with_body(front)
                .into_ref(),
            None,
        );
        let s = d.active_sheet();
        let place = |d: &mut Drawing, x: f64| {
            let mut input = d.create_base_view_input();
            input.placement_point = Some(DrawingPoint::create(Point2::new(x, 120.0)));
            input
                .view_parameters
                .set_orientation(ViewOrientationTypes::Front)
                .unwrap();
            input.view_parameters.set_scale_value(1.0).unwrap();
            d.add_base_view(s, &input).unwrap()
        };
        let first = place(&mut d, 80.0);
        d.set_view_style(first, DrawingViewStyleTypes::VisibleAndHiddenEdges)
            .unwrap();
        assert!(d.view(first).unwrap().curves.iter().any(|c| !c.visible));
        let second = place(&mut d, 250.0);
        d.set_view_style(second, DrawingViewStyleTypes::ShadedAndHiddenEdges)
            .unwrap();
        let pic = d.render_sheet(s).unwrap();
        let at = |name: &str| pic.layers.iter().position(|l| l.name == name);
        let visible = at(crate::render::layers::VISIBLE).unwrap();
        for later in [
            crate::render::layers::HIDDEN,
            crate::render::layers::HIDDEN_NARROW,
            crate::render::layers::VISIBLE_NARROW,
        ] {
            assert!(at(later).is_none_or(|i| i > visible), "{later}");
        }
        assert!(
            pic.layers[visible]
                .primitives
                .iter()
                .any(|p| matches!(p, Primitive::Image { .. }))
        );
    }

    #[test]
    fn a_small_view_still_has_a_filled_image() {
        let (mut d, v) = drawing(Some([1.0, 0.0, 0.0]));
        d.set_view_style(v, DrawingViewStyleTypes::ShadedVisibleEdges)
            .unwrap();
        assert!(d.set_view_scale_from_editor(v, 1.0 / 200.0, None).unwrap());
        let (w, h, rgba) = decode(d.view_shaded_image(v).unwrap().unwrap().data());
        assert!(w.min(h) >= 16, "{w} x {h}");
        assert!(rgba.chunks(4).any(|p| p == [255, 0, 0, 255]));
    }

    #[test]
    fn a_placed_image_never_takes_a_generated_image_s_file() {
        let (mut d, v) = drawing(None);
        d.set_view_style(v, DrawingViewStyleTypes::ShadedVisibleEdges)
            .unwrap();
        let s = d.active_sheet();
        let dir = std::env::temp_dir().join(format!("cw-shade-clash-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(&dir).unwrap();
        let out = dir.join("out.dxf");
        let o = crate::export::DrawingExportOptions::Dxf(
            d.create_dxf_export_options(out.to_str()).unwrap(),
        );
        assert!(d.execute_export(Some(&o)).unwrap());
        let shaded = d.view_shaded_image(v).unwrap().unwrap().data().to_vec();
        let generated = file_name(&shaded);
        assert!(generated.starts_with(&format!("{IMAGE_FOLDER}/")));
        assert_eq!(std::fs::read(dir.join(&generated)).unwrap(), shaded);
        // a different PNG under the generated file's own name, placed on the sheet
        let base = std::path::Path::new(&generated).file_name().unwrap();
        let elsewhere = dir.join("source");
        std::fs::create_dir_all(&elsewhere).unwrap();
        let placed = elsewhere.join(base);
        let other = encode_png(2, 2, &[9; 16]);
        std::fs::write(&placed, &other).unwrap();
        let mut input = d.create_image_insert_input();
        input.set_image_file_path(placed.to_str());
        assert!(d.insert_image(s, Some(&input)).unwrap());
        let files = crate::dxf::image_files(&d.render_sheet(s).unwrap());
        assert_eq!(files.len(), 2);
        assert_ne!(files[0].0, files[1].0);
        // exporting again writes each to its own file: the earlier export's image is kept
        assert!(d.execute_export(Some(&o)).unwrap());
        assert_eq!(std::fs::read(dir.join(&generated)).unwrap(), shaded);
        assert_eq!(std::fs::read(dir.join(base)).unwrap(), other);
        // the image dictionary gives each definition its own key
        let text = std::fs::read_to_string(&out).unwrap().replace("\r\n", "\n");
        let dict = &text[text.find("ACAD_IMAGE_DICT").unwrap()..];
        let dict = &dict[dict.find("AcDbDictionary").unwrap()..];
        let dict = &dict[..dict.find("IMAGEDEF").unwrap()];
        let lines: Vec<&str> = dict.lines().map(str::trim).collect();
        let keys: Vec<&str> = lines
            .windows(2)
            .filter(|w| w[0] == "3")
            .map(|w| w[1])
            .filter(|k| !matches!(*k, "Model" | "Layout1"))
            .collect();
        let stem = std::path::Path::new(base)
            .file_stem()
            .unwrap()
            .to_str()
            .unwrap();
        assert_eq!(keys, [stem.to_string(), format!("{stem}_1")]);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn a_failed_export_keeps_the_images_an_earlier_export_shows() {
        let dir = std::env::temp_dir().join(format!("cw-shade-failed-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let source = dir.join("source");
        std::fs::create_dir_all(&source).unwrap();
        let logo = source.join("logo.png");
        let first = encode_png(2, 2, &[7; 16]);
        std::fs::write(&logo, &first).unwrap();
        let out = dir.join("out.dxf");
        let export = |logo_bytes: &[u8]| {
            std::fs::write(&logo, logo_bytes).unwrap();
            let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
            let s = d.active_sheet();
            let mut input = d.create_image_insert_input();
            input.set_image_file_path(logo.to_str());
            assert!(d.insert_image(s, Some(&input)).unwrap());
            let o = crate::export::DrawingExportOptions::Dxf(
                d.create_dxf_export_options(out.to_str()).unwrap(),
            );
            d.execute_export(Some(&o))
        };
        assert!(export(&first).unwrap());
        assert_eq!(std::fs::read(dir.join("logo.png")).unwrap(), first);
        // the second export cannot write its DXF: the earlier image must stay as it was
        std::fs::remove_file(&out).unwrap();
        std::fs::create_dir_all(&out).unwrap();
        let second = encode_png(2, 2, &[9; 16]);
        assert!(export(&second).is_err());
        assert_eq!(std::fs::read(dir.join("logo.png")).unwrap(), first);
        let _ = std::fs::remove_dir_all(&dir);
    }

    /// The paper windows of a view after breaking it (mm along X).
    fn windows(d: &Drawing, v: ViewId) -> Vec<(f64, f64)> {
        d.view(v).unwrap().breaks()
    }

    #[test]
    fn lines_and_image_are_cut_along_the_same_axis_after_the_view_turns_tall() {
        let (mut d, v, _) = shaded_bar();
        let s = d.active_sheet();
        assert!(d.auto_break(s, Some(&[Some(v)])).unwrap());
        let mut m = StaticModel::new("Bar");
        m.edit_bodies(vec![ModelBody::new(
            "b",
            "c",
            crate::test_support::block(4.0, 40.0, 2.0),
        )]);
        d.reference.as_mut().unwrap().model = m.into_ref();
        d.update_all_references().unwrap();
        let view = d.view(v).unwrap();
        let map = view.break_mapper();
        assert!(map.horizontal && !map.is_empty());
        // no drawn line crosses a gap: across X every line ends at a cut line
        let pic = d.render_sheet(s).unwrap();
        for (a, _) in &map.windows {
            let gap_lo = map.map(Point2::new(*a, 0.0)).x;
            let gap_hi = gap_lo + map.gap;
            for p in pic.layers.iter().flat_map(|l| &l.primitives) {
                if let Primitive::Shape { geometry, .. } = p
                    && let Some((lo, hi)) = geometry.extent()
                    && lo.y > view.extent_mm().unwrap().0.y - 1.0
                {
                    assert!(
                        !(lo.x < gap_lo - 1e-6 && hi.x > gap_hi + 1e-6),
                        "{lo:?} {hi:?} crosses {gap_lo}..{gap_hi}"
                    );
                }
            }
        }
    }

    #[test]
    fn a_line_ending_inside_a_window_stops_at_the_cut() {
        use crate::geometry2d::ViewGeometry;
        let map = crate::view::BreakMap {
            windows: vec![(5.0, 20.0)],
            gap: 2.0,
            horizontal: true,
        };
        let line = ViewGeometry::Line {
            start: Point2::new(0.0, 1.0),
            end: Point2::new(10.0, 1.0),
        };
        let pieces = crate::render::apply_breaks(&line, &map);
        assert_eq!(
            pieces,
            vec![ViewGeometry::Line {
                start: Point2::new(0.0, 1.0),
                end: Point2::new(5.0, 1.0),
            }]
        );
        // drawn, it ends at the cut line and never reaches into the gap
        let end = map.map(Point2::new(5.0, 1.0));
        assert!((end.x - 5.0).abs() < 1e-12);
    }

    #[test]
    fn rescaling_a_sheet_moves_breaks_with_their_views_once() {
        let (mut d, v, _) = shaded_bar();
        let s = d.active_sheet();
        assert!(d.auto_break(s, Some(&[Some(v)])).unwrap());
        let centre = d.view(v).unwrap().center_mm();
        let before = windows(&d, v);
        d.rescale_sheet_views(s, 0.5).unwrap();
        let after = windows(&d, v);
        assert_eq!(before.len(), after.len());
        for ((a0, b0), (a1, b1)) in before.iter().zip(&after) {
            // halved about the view's centre, as its lines are
            assert!(
                (a1 - (centre.x + (a0 - centre.x) * 0.5)).abs() < 1e-6,
                "{a0} {a1}"
            );
            assert!(
                (b1 - (centre.x + (b0 - centre.x) * 0.5)).abs() < 1e-6,
                "{b0} {b1}"
            );
        }
    }

    #[test]
    fn a_view_drawing_nothing_for_a_while_keeps_where_its_breaks_cut() {
        let (mut d, v, _) = shaded_bar();
        let s = d.active_sheet();
        assert!(d.auto_break(s, Some(&[Some(v)])).unwrap());
        let shares = d.view(v).unwrap().breaks.clone();
        let before = windows(&d, v);
        d.set_view_components(v, Some(vec!["gone".into()])).unwrap();
        assert!(windows(&d, v).is_empty());
        assert_eq!(d.view(v).unwrap().breaks, shares);
        d.set_view_components(v, None).unwrap();
        assert_eq!(windows(&d, v), before);
    }

    #[test]
    fn breaks_saved_in_paper_millimetres_are_read_as_shares() {
        let (mut d, v, _) = shaded_bar();
        let s = d.active_sheet();
        assert!(d.auto_break(s, Some(&[Some(v)])).unwrap());
        let paper = windows(&d, v);
        // as an older file holds them: paper windows, no shares and no axis
        let view = d.view_mut(v).unwrap();
        view.breaks.clear();
        view.break_axis = None;
        view.legacy_breaks.clone_from(&paper);
        view.adopt_legacy_breaks();
        assert!(view.legacy_breaks.is_empty() && view.break_axis == Some(true));
        let read = windows(&d, v);
        assert_eq!(read.len(), paper.len());
        for ((a0, b0), (a1, b1)) in paper.iter().zip(&read) {
            assert!((a0 - a1).abs() < 1e-9 && (b0 - b1).abs() < 1e-9);
        }
    }

    /// The file of `d` as an earlier build wrote it: each broken view's `breaks` in paper
    /// mm (`paper`), no shares and no axis.
    fn older_file(d: &Drawing, paper: &[(f64, f64)]) -> Vec<u8> {
        let bytes = d.to_bytes(crate::persistence::FileKind::Drawing).unwrap();
        let archive = cw_zip::ZipArchive::new(&bytes).unwrap();
        let entry = archive
            .by_name(crate::persistence::DOCUMENT_MEMBER)
            .unwrap();
        let mut json: serde_json::Value =
            serde_json::from_slice(&archive.read(entry).unwrap()).unwrap();
        let mut found = 0;
        for sheet in json["sheets"].as_array_mut().unwrap() {
            for view in sheet["content"]["views"].as_array_mut().unwrap() {
                let view = view.as_object_mut().unwrap();
                if view
                    .remove("break_shares")
                    .is_some_and(|b| !b.as_array().unwrap().is_empty())
                {
                    found += 1;
                    view.insert("breaks".into(), serde_json::json!(paper));
                } else {
                    view.insert("breaks".into(), serde_json::json!([]));
                }
                view.remove("break_axis");
            }
        }
        assert_eq!(found, 1);
        let text = serde_json::to_vec(&json).unwrap();
        let mut builder = cw_zip::ArchiveBuilder::new();
        builder
            .add_file(crate::persistence::DOCUMENT_MEMBER, &text)
            .unwrap();
        builder.to_vec(cw_zip::WriterOptions::default()).unwrap()
    }

    #[test]
    fn a_file_saved_with_paper_breaks_opens_with_the_same_cuts() {
        let (mut d, v, _) = shaded_bar();
        let s = d.active_sheet();
        assert!(d.auto_break(s, Some(&[Some(v)])).unwrap());
        let paper = windows(&d, v);
        let back = Drawing::from_bytes(&older_file(&d, &paper)).unwrap().0;
        let view = back.view(v).unwrap();
        assert!(view.breaks_horizontal());
        let read = view.breaks();
        assert_eq!(read.len(), paper.len());
        for ((a0, b0), (a1, b1)) in paper.iter().zip(&read) {
            assert!((a0 - a1).abs() < 1e-9 && (b0 - b1).abs() < 1e-9);
        }
    }

    #[test]
    fn an_older_file_saved_while_its_view_drew_nothing_keeps_its_breaks() {
        let (mut d, v, model) = shaded_bar();
        let s = d.active_sheet();
        assert!(d.auto_break(s, Some(&[Some(v)])).unwrap());
        let paper = windows(&d, v);
        d.set_view_components(v, Some(vec!["gone".into()])).unwrap();
        assert!(d.view(v).unwrap().extent_mm().is_none());
        let opened = Drawing::from_bytes(&older_file(&d, &paper)).unwrap().0;
        // saved again before the view draws: the paper windows stay in the file
        let again = opened
            .to_bytes(crate::persistence::FileKind::Drawing)
            .unwrap();
        let mut back = Drawing::from_bytes(&again).unwrap().0;
        assert_eq!(back.view(v).unwrap().legacy_breaks, paper);
        back.rebind_model_reference(model);
        back.set_view_components(v, None).unwrap();
        let view = back.view(v).unwrap();
        assert!(view.legacy_breaks.is_empty());
        let read = view.breaks();
        assert_eq!(read.len(), paper.len());
        for ((a0, b0), (a1, b1)) in paper.iter().zip(&read) {
            assert!((a0 - a1).abs() < 1e-9 && (b0 - b1).abs() < 1e-9);
        }
    }

    #[test]
    fn a_diagonal_face_thinner_than_a_pixel_still_shows() {
        // the quad (0,0) (50,100) (50,100.05) (0,0.05) mm lies between pixel centres
        let p = [
            Point2::new(0.0, 0.0),
            Point2::new(50.0, 100.0),
            Point2::new(50.0, 100.05),
            Point2::new(0.0, 0.05),
        ];
        let tri = |a: usize, b: usize, c: usize| Triangle {
            p: [p[a], p[b], p[c]],
            z: [0.0; 3],
            rgb: [1.0, 0.0, 0.0],
        };
        let img = raster(&[tri(0, 1, 2), tri(0, 2, 3)]).unwrap();
        let (_, _, rgba) = decode(img.data());
        let red = rgba.chunks(4).filter(|p| *p == [255, 0, 0, 255]).count();
        assert!(red >= 800, "{red} pixels");
    }

    #[test]
    fn a_thin_view_still_has_a_filled_image() {
        // a 5 m x 1 mm strip seen from the front at 1:20: 250 x 0.05 mm on paper
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        let mut body = ModelBody::new("b", "c", crate::test_support::block(500.0, 0.1, 1.0));
        body.color = Some([1.0, 0.0, 0.0]);
        d.set_model_reference(StaticModel::new("S").with_body(body).into_ref(), None);
        let s = d.active_sheet();
        let mut input = d.create_base_view_input();
        input.placement_point = Some(DrawingPoint::create(Point2::new(200.0, 150.0)));
        input
            .view_parameters
            .set_orientation(ViewOrientationTypes::Front)
            .unwrap();
        input.view_parameters.set_scale_value(0.05).unwrap();
        let v = d.add_base_view(s, &input).unwrap();
        d.set_view_style(v, DrawingViewStyleTypes::ShadedVisibleEdges)
            .unwrap();
        let (w, h, rgba) = decode(d.view_shaded_image(v).unwrap().unwrap().data());
        assert!(w <= 2048 && h >= 16, "{w} x {h}");
        assert!(rgba.chunks(4).any(|p| p == [255, 0, 0, 255]));
    }
}
