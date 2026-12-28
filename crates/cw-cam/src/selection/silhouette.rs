//! Project placed triangles along the setup Z axis. Every triangle contributes
//! positive coverage regardless of surface orientation, so a rear wall can
//! cover an opening and overlapping instances leave one boundary.
use super::*;
use cw_clipper::clipper::{IntPoint, Path, PolyFillType, area, simplify_polygons};
use std::collections::BTreeSet;

pub(super) fn project(
    model: &dyn DesignModel,
    targets: Vec<&EntityRef>,
    tolerance: f64,
) -> Option<Vec<PlanarLoop>> {
    if !tolerance.is_finite() || tolerance <= 0. {
        return None;
    }
    let scale = (8. / tolerance).clamp(1e6, 1e9);
    let grid = |x: f64| {
        let x = (x * scale).round();
        (x.abs() < 1e15).then_some(x as i64)
    };
    let mut paths = Vec::new();
    let mut top = f64::NEG_INFINITY;
    let bodies: BTreeSet<_> = targets
        .into_iter()
        .flat_map(|r| model.bodies_of(r))
        .collect();
    for body in bodies {
        let Some((mesh, _)) = model.print_mesh(&body) else {
            // Models can supply a precomputed outline instead of a mesh.
            for ring in model.planar_loops(&body)? {
                top = top.max(ring.z);
                let mut path = Vec::new();
                for (x, y) in ring.points {
                    path.push(IntPoint::new(grid(x)?, grid(y)?));
                }
                paths.push(path);
            }
            continue;
        };
        let mut nodes = Vec::with_capacity(mesh.nodes.len());
        for p in mesh.nodes {
            if !p.z.is_finite() {
                return None;
            }
            top = top.max(p.z);
            nodes.push(IntPoint::new(grid(p.x)?, grid(p.y)?));
        }
        for [a, b, c] in mesh.faces {
            let mut tri = vec![*nodes.get(a)?, *nodes.get(b)?, *nodes.get(c)?];
            let signed = area(&tri);
            if signed == 0. {
                continue;
            }
            if signed < 0. {
                tri.reverse();
            }
            paths.push(tri);
        }
    }
    if paths.is_empty() || !top.is_finite() {
        return None;
    }
    let rings = simplify_polygons(&paths, PolyFillType::NonZero).ok()?;
    let mut loops: Vec<_> = rings
        .into_iter()
        .map(|path: Path| PlanarLoop {
            z: top,
            points: path
                .into_iter()
                .map(|p| (p.x as f64 / scale, p.y as f64 / scale))
                .collect(),
        })
        .collect();
    loops.sort_by(|a, b| b.signed_area().total_cmp(&a.signed_area()));
    (!loops.is_empty()).then_some(loops)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::InMemoryModel;
    #[test]
    fn silhouettes_union_the_setup_with_explicit_bodies_without_changing_the_selection() {
        let mut model = InMemoryModel::new();
        let first = model.add_box_body("a", Point3::new(0., 0., 0.), Point3::new(2., 2., 1.));
        let second = model.add_box_body("b", Point3::new(1., 1., 1.), Point3::new(3., 3., 3.));
        let mut picks = CurveSelections::new();
        let s = picks.create_new_silhouette_selection();
        s.set_input_geometry(vec![first.clone()]).unwrap();
        let CurveSelectionKind::Silhouette {
            is_setup_model_selected,
            ..
        } = s.kind_mut()
        else {
            unreachable!()
        };
        *is_setup_model_selected = true;
        let loops = picks.resolve_in_setup(&model, &[first, second]);
        assert_eq!(loops.len(), 1);
        assert!(loops[0].closed);
        let ring = PlanarLoop {
            z: 3.,
            points: loops[0].points.iter().map(|p| (p.x, p.y)).collect(),
        };
        assert_eq!(ring.signed_area(), 7.);
        assert!(loops[0].points.iter().all(|p| p.z == 3.));
        assert_eq!(picks.items()[0].input_geometry().len(), 1);
    }
}
