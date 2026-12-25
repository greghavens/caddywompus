//! `offset_ops.rs`: offset sheets and thickened sheets, shared by the
//! surface offset and thicken computes.
//!
//! - An **offset sheet** moves every face of a sheet its distance along its
//!   own normal. Edges between two faces are rebuilt where the moved faces
//!   meet (sharp corners); a free edge moves with its face, along the
//!   surface its points sweep when they move along the face normal (the
//!   edge's side surface).
//! - A **thickened sheet** is the solid between two offset sheets of the
//!   same sheet, closed by one side face on the side surface of every free
//!   edge.

use cw_brep::BRepBody;
use cw_geom::{Cone, Curve3D, Cylinder, Plane, Surface};
use cw_math::eval::{CurveEvaluator, SurfaceEvaluator};
use cw_math::{Point3, Vector3};
use cw_topology::{EdgeId, FaceId, FaceSides, Topology};

use crate::brep_build::{BodyBuilder, arc_curve, arc_curve_full, line_curve};
use crate::tweak::{TweakError, edge_faces, offset_surface, tweak_with_sides};

/// The tolerance under which a direction component counts as zero.
const PAR_TOL: f64 = 1e-9;

/// The tolerance the thickened faces are sewn with.
const SEW_TOL: f64 = 1e-6;

/// The free edges of a body (topology slots): the edges one face uses, with
/// that face.
pub(crate) fn free_edges(topo: &Topology) -> Vec<(EdgeId, FaceId)> {
    (0..topo.parts().edges.len())
        .map(|i| EdgeId::new(i as u32))
        .filter_map(|e| match edge_faces(topo, e)[..] {
            [f] if topo.edge_coedges(e).len() == 1 => Some((e, f)),
            _ => None,
        })
        .collect()
}

/// The surface swept by `curve`, an edge of a face on `surface`, when its
/// points move along the surface normal: a plane for a line (the normals
/// along it agree), and for a circle or arc about a common axis with the
/// surface a plane, cylinder or cone. `None` for any other edge.
pub(crate) fn side_surface(surface: &Surface, curve: &Curve3D) -> Option<Surface> {
    let normal = |p: Point3| {
        surface
            .normal_at_point(p)
            .ok()
            .and_then(|n| n.try_normalized())
    };
    let range = curve.parameter_range();
    let at = |f: f64| -> Option<Point3> {
        let t = if range.is_bounded() {
            range.start + (range.end - range.start) * f
        } else {
            f
        };
        curve.evaluate(t, 0).ok().map(|d| d.point)
    };
    match curve {
        Curve3D::Line(_) | Curve3D::InfiniteLine(_) => {
            let (p0, p1, pm) = (at(0.0)?, at(1.0)?, at(0.5)?);
            let dir = (p1 - p0).try_normalized()?;
            let n = normal(p0)?;
            // Every normal along the line must agree for the swept surface
            // to be a plane.
            for q in [p1, pm] {
                if normal(q)?.cross(n).length() > PAR_TOL.sqrt() {
                    return None;
                }
            }
            Some(Surface::Plane(Plane::create(p0, dir.cross(n)).ok()?))
        }
        Curve3D::Circle(_) | Curve3D::Arc(_) => {
            let (center, axis, radius) = match curve {
                Curve3D::Circle(c) => (c.center(), c.normal().try_normalized()?, c.radius()),
                Curve3D::Arc(a) => (a.center(), a.normal().try_normalized()?, a.radius()),
                _ => return None,
            };
            // The normal's radial and axial parts, the same all round.
            let split = |p: Point3| -> Option<(f64, f64, f64)> {
                let n = normal(p)?;
                let radial = (p - center).try_normalized()?;
                Some((n.dot(radial), n.dot(axis), n.dot(axis.cross(radial))))
            };
            let (rho, zeta, tang) = split(at(0.5)?)?;
            if tang.abs() > PAR_TOL.sqrt() {
                return None;
            }
            for f in [0.0, 0.25, 0.75] {
                let (r2, z2, _) = split(at(f)?)?;
                if (r2 - rho).abs() > PAR_TOL.sqrt() || (z2 - zeta).abs() > PAR_TOL.sqrt() {
                    return None;
                }
            }
            if zeta.abs() <= PAR_TOL {
                Some(Surface::Plane(Plane::create(center, axis).ok()?))
            } else if rho.abs() <= PAR_TOL {
                Some(Surface::Cylinder(
                    Cylinder::create(center, axis, radius).ok()?,
                ))
            } else {
                // A cone whose rulings run along the normals: about the
                // axis turned to the normal's axial side, opening or closing
                // with the radial part.
                let cone_axis = if zeta > 0.0 { axis } else { -axis };
                let half_angle = rho.atan2(zeta.abs());
                Some(Surface::Cone(
                    Cone::create(center, cone_axis, radius, half_angle).ok()?,
                ))
            }
        }
        _ => None,
    }
}

/// The sheet `distance` from `sheet`: every face moved along its own
/// normal, with sharp corners.
///
/// # Errors
/// As [`TweakError`]: `TopologyChange` when a face's offset collapses or the
/// moved faces no longer bound the same shape; `Unsupported` for a face or
/// free edge the offset cannot follow.
pub(crate) fn offset_sheet(sheet: &BRepBody, distance: f64) -> Result<BRepBody, TweakError> {
    let topo = sheet.topology();
    let mut changes = Vec::new();
    for handle in sheet.faces() {
        let face = sheet.face(handle).ok_or(TweakError::Unsupported)?;
        let d = if sheet.is_param_reversed(handle) {
            -distance
        } else {
            distance
        };
        let moved = offset_surface(&face.surface, d).ok_or(match face.surface {
            Surface::Plane(_)
            | Surface::Cylinder(_)
            | Surface::Cone(_)
            | Surface::Sphere(_)
            | Surface::Torus(_) => TweakError::TopologyChange,
            _ => TweakError::Unsupported,
        })?;
        changes.push((handle, moved));
    }
    let mut sides = Vec::new();
    for (edge, face) in free_edges(topo) {
        let curve = topo
            .edge(edge)
            .and_then(|e| e.curve.as_ref())
            .ok_or(TweakError::Unsupported)?;
        let surface = &topo.face(face).ok_or(TweakError::Unsupported)?.surface;
        sides.push((
            edge,
            side_surface(surface, curve).ok_or(TweakError::Unsupported)?,
        ));
    }
    tweak_with_sides(sheet, &changes, &sides)
}

/// One edge of a sheet as the side faces need it: its ends in edge
/// direction, the point halfway along it and its curve's kind.
struct EdgeShape {
    a: Point3,
    b: Point3,
    mid: Point3,
    closed: bool,
    /// The circle's centre and axis for a circular edge; `None` for a line.
    circle: Option<(Point3, Vector3)>,
}

fn edge_shape(topo: &Topology, edge: EdgeId) -> Option<EdgeShape> {
    let e = topo.edge(edge)?;
    let curve = e.curve.as_ref()?;
    let range = e.parameter_range()?;
    let mid = curve
        .evaluate(0.5 * (range.start + range.end), 0)
        .ok()?
        .point;
    let circle = match curve {
        Curve3D::Line(_) | Curve3D::InfiniteLine(_) => None,
        Curve3D::Circle(c) => Some((c.center(), c.normal())),
        Curve3D::Arc(a) => Some((a.center(), a.normal())),
        _ => return None,
    };
    Some(EdgeShape {
        a: topo.vertex(e.start)?.point,
        b: topo.vertex(e.end)?.point,
        mid,
        closed: e.start == e.end,
        circle,
    })
}

/// The curve of `shape` run from `from` to `to` (a whole turn from `from`
/// for a closed edge), and its tangent at the shape's middle point.
fn shape_curve(shape: &EdgeShape, from: Point3, to: Point3) -> Option<(Curve3D, Vector3)> {
    match shape.circle {
        None => Some((line_curve(from, to).ok()?, to - from)),
        Some((center, axis)) => {
            let tangent_about = |ax: Vector3| ax.cross(shape.mid - center);
            if shape.closed {
                return Some((
                    arc_curve_full(center, axis, from).ok()?,
                    tangent_about(axis),
                ));
            }
            // The arc about whichever sense of the axis passes the middle.
            for ax in [axis, -axis] {
                let curve = arc_curve(center, ax, from, to).ok()?;
                let t = curve.parameter_at_point(shape.mid).ok()?;
                let on = curve.evaluate(t, 0).ok()?.point;
                let r = curve.parameter_range();
                if (on - shape.mid).length() <= SEW_TOL && t >= r.start - 1e-9 && t <= r.end + 1e-9
                {
                    return Some((curve, tangent_about(ax)));
                }
            }
            None
        }
    }
}

/// The side face between the two moved copies of a free edge, on its side
/// surface: bounded by the two copies and, for an open edge, the straight
/// rails between their ends. The face's normal is chosen so that the face
/// lies to the left of the low copy run from its start to its end.
fn side_face(surface: Surface, lo: &EdgeShape, hi: &EdgeShape) -> Option<BRepBody> {
    let mut b = BodyBuilder::new().ok()?;
    let shell = b.shell(false, false).ok()?;
    let (lo_curve, tangent) = shape_curve(lo, lo.a, lo.b)?;
    let (hi_curve, _) = shape_curve(hi, hi.a, hi.b)?;
    let (la, lb) = (b.vertex(lo.a), b.vertex(lo.b));
    let (ha, hb) = (b.vertex(hi.a), b.vertex(hi.b));
    let lo_edge = b.edge(lo_curve, la, lb).ok()?;
    // The way from the low copy to the high one, at the low copy's middle.
    let across = hi_curve
        .parameter_at_point(lo.mid)
        .ok()
        .and_then(|t| hi_curve.evaluate(t, 0).ok())
        .map(|d| d.point - lo.mid)?;
    let hi_edge = b.edge(hi_curve, ha, hb).ok()?;
    let loops = if lo.closed {
        vec![vec![(lo_edge, true)], vec![(hi_edge, false)]]
    } else {
        let rail_b = b.line(lo.b, hi.b).ok()?;
        let rail_a = b.line(lo.a, hi.a).ok()?;
        vec![vec![
            (lo_edge, true),
            (rail_b, true),
            (hi_edge, false),
            (rail_a, false),
        ]]
    };
    let n = surface.normal_at_point(lo.mid).ok()?;
    let face = b.face(shell, surface, &loops).ok()?;
    if n.cross(tangent).dot(across) < 0.0 {
        b.reverse_face(face).ok()?;
    }
    let mut topo = b.finish().ok()?;
    for f in &mut topo.parts_mut().faces {
        f.sides = FaceSides::Sheet;
    }
    Some(BRepBody::from_built_topology(topo))
}

/// The solid between the offsets `lo` and `hi` (`lo < hi`) of `sheet`.
///
/// # Errors
/// `TopologyChange` when an offset collapses or the faces do not close up
/// into a solid; `Unsupported` for a face or free edge the offset cannot
/// follow.
pub(crate) fn thicken_sheet(sheet: &BRepBody, lo: f64, hi: f64) -> Result<BRepBody, TweakError> {
    let at = |d: f64| {
        if d == 0.0 {
            Ok(sheet.clone())
        } else {
            offset_sheet(sheet, d)
        }
    };
    let (lo_sheet, hi_sheet) = (at(lo)?, at(hi)?);
    let topo = sheet.topology();
    let mut sides = Vec::new();
    for (edge, face) in free_edges(topo) {
        let curve = topo
            .edge(edge)
            .and_then(|e| e.curve.as_ref())
            .ok_or(TweakError::Unsupported)?;
        let surface = &topo.face(face).ok_or(TweakError::Unsupported)?.surface;
        let side = side_surface(surface, curve).ok_or(TweakError::Unsupported)?;
        let lo_shape = edge_shape(lo_sheet.topology(), edge).ok_or(TweakError::Unsupported)?;
        let hi_shape = edge_shape(hi_sheet.topology(), edge).ok_or(TweakError::Unsupported)?;
        sides.push(side_face(side, &lo_shape, &hi_shape).ok_or(TweakError::Unsupported)?);
    }
    let mut parts: Vec<&BRepBody> = vec![&lo_sheet, &hi_sheet];
    parts.extend(sides.iter());
    let solid = crate::surface_ops::sew(&parts, SEW_TOL).map_err(|_| TweakError::TopologyChange)?;
    let m = crate::body_ops::measure(&solid).map_err(|_| TweakError::TopologyChange)?;
    if !m.is_solid || m.volume <= 0.0 {
        return Err(TweakError::TopologyChange);
    }
    Ok(solid)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::body_ops::{extent, measure};

    fn square_sheet(z: f64) -> BRepBody {
        let p = |x: f64, y: f64| Point3::new(x, y, z);
        let lines = vec![
            line_curve(p(-2.0, -2.0), p(2.0, -2.0)).unwrap(),
            line_curve(p(2.0, -2.0), p(2.0, 2.0)).unwrap(),
            line_curve(p(2.0, 2.0), p(-2.0, 2.0)).unwrap(),
            line_curve(p(-2.0, 2.0), p(-2.0, -2.0)).unwrap(),
        ];
        crate::surface_ops::planar_sheet(&[lines], Some(Vector3::new(0.0, 0.0, 1.0))).unwrap()
    }

    #[test]
    fn a_square_sheet_offsets_along_its_normal() {
        let moved = offset_sheet(&square_sheet(0.0), 1.0).unwrap();
        let (lo, hi) = extent(&moved);
        assert_eq!(
            [lo.x, lo.y, lo.z, hi.x, hi.y, hi.z],
            [-2.0, -2.0, 1.0, 2.0, 2.0, 1.0]
        );
        let m = measure(&moved).unwrap();
        assert!((m.area - 16.0).abs() < 1e-9);
    }

    fn cylinder_sheet() -> BRepBody {
        let solid = cw_brep::TemporaryBRepManager::get()
            .create_cylinder_or_cone(Point3::ORIGIN, 1.0, Point3::new(0.0, 0.0, 2.0), 1.0)
            .unwrap();
        let side = solid
            .faces()
            .into_iter()
            .find(|f| matches!(solid.face(*f).unwrap().surface, Surface::Cylinder(_)))
            .unwrap();
        crate::body_ops::keep_faces(&solid, &[side], true)
    }

    #[test]
    fn a_cylindrical_sheet_offsets_outward() {
        thicken_sheet(&cylinder_sheet(), 0.0, 0.25).unwrap();
        let moved = offset_sheet(&cylinder_sheet(), 0.25).unwrap();
        let (lo, hi) = extent(&moved);
        assert!((hi.x - 1.25).abs() < 1e-9 && lo.z.abs() < 1e-9 && (hi.z - 2.0).abs() < 1e-9);
    }

    #[test]
    fn a_square_sheet_thickens_into_a_slab() {
        let solid = thicken_sheet(&square_sheet(0.0), 0.0, 0.5).unwrap();
        let m = measure(&solid).unwrap();
        assert!(m.is_solid);
        assert!((m.volume - 8.0).abs() < 1e-9 && (m.area - 40.0).abs() < 1e-9);
        assert_eq!([m.faces, m.edges, m.vertices], [6, 12, 8]);
    }
}
