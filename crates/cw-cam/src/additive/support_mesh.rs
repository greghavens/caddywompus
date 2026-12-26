//! Support geometry from the downward-facing regions of a print mesh.
use super::support::{Bar, BarSupportSettings, Mesh, bars_on_faces, overhang_faces};
use cw_math::Point3;
use std::collections::{BTreeMap, BTreeSet};

/// Geometry generated from overhangs.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// Distributed frusta.
    Bars,
    /// Frusta along exterior edges.
    EdgeBars,
    /// A closed volume extending down to the next lower surface.
    Volume,
    /// Vertical sheets along the boundary, without caps.
    Contour,
}
impl Kind {
    pub(crate) fn strategy(name: &str) -> Option<Self> {
        Some(match name {
            "bar_support" | "solid_bar_support" => Self::Bars,
            "edge_bar_support" => Self::EdgeBars,
            "volume_support" | "solid_volume_support" => Self::Volume,
            "edge_polyline_support" | "cluster_contour_polyline_support" => Self::Contour,
            _ => return None,
        })
    }
}

fn wall(mesh: &mut Mesh, a: usize, b: usize, c: usize, d: usize) {
    if a != b && b != c && c != a {
        mesh.faces.push([a, b, c]);
    }
    if a != c && c != d && d != a {
        mesh.faces.push([a, c, d]);
    }
}
fn frustum(out: &mut Mesh, bar: Bar) {
    let start = out.nodes.len();
    const N: usize = 32;
    for (p, width) in [(bar.bottom, bar.bottom_width), (bar.top, bar.top_width)] {
        for i in 0..N {
            let (y, x) = (std::f64::consts::TAU * i as f64 / N as f64).sin_cos();
            out.nodes.push(Point3::new(
                p.x + x * width * 0.5,
                p.y + y * width * 0.5,
                p.z,
            ));
        }
    }
    for i in 0..N {
        let a = start + i;
        let b = start + (i + 1) % N;
        wall(out, a, b, b + N, a + N);
        if i > 0 && i < N - 1 {
            out.faces.push([start, b, a]);
            out.faces.push([start + N, a + N, b + N]);
        }
    }
}

fn foot(mesh: &Mesh, p: Point3, s: &BarSupportSettings) -> Point3 {
    let bottom = mesh
        .hit_below(p.x, p.y, p.z, usize::MAX)
        .unwrap_or(s.platform_z)
        .max(s.platform_z);
    Point3::new(p.x, p.y, bottom)
}

/// Generate closed solids or open sheets in centimetres. Shared facets use one set of
/// boundary edges even when the input has separate indices on adjoining faces.
pub fn generate(mesh: &Mesh, kind: Kind, s: &BarSupportSettings) -> Option<Mesh> {
    generate_selected(mesh, kind, s, |_| true)
}

fn generate_selected(
    mesh: &Mesh,
    kind: Kind,
    s: &BarSupportSettings,
    select: impl Fn(usize) -> bool,
) -> Option<Mesh> {
    if mesh.faces.iter().flatten().any(|&i| i >= mesh.nodes.len())
        || ![
            s.anchor_distance,
            s.platform_width,
            s.part_width,
            s.min_height,
        ]
        .iter()
        .all(|v| v.is_finite() && *v > 0.)
        || !s.platform_z.is_finite()
        || !(0.0..=std::f64::consts::FRAC_PI_2).contains(&s.critical_angle)
        || mesh.nodes.iter().any(|p| {
            p.as_array()
                .iter()
                .any(|x| !x.is_finite() || x.abs() / s.anchor_distance > 1e12)
        })
    {
        return None;
    }
    let faces: Vec<_> = overhang_faces(mesh, s.critical_angle)
        .into_iter()
        .filter(|&f| select(f))
        .collect();
    let mut out = Mesh::default();
    if kind == Kind::Bars {
        // Reject grids that would exhaust memory before enumerating their anchors.
        let mut probes = 0.;
        for &i in &faces {
            let t = mesh.tri(i);
            let span = |a: [f64; 3]| {
                (a.into_iter().fold(f64::NEG_INFINITY, f64::max)
                    - a.into_iter().fold(f64::INFINITY, f64::min))
                    / s.anchor_distance
                    + 1.
            };
            probes += span(t.map(|p| p.x)) * span(t.map(|p| p.y));
            if probes > 10_000_000. {
                return None;
            }
        }
        for bar in bars_on_faces(mesh, s, &faces) {
            frustum(&mut out, bar)
        }
        return Some(out);
    }
    let mut vertices = BTreeMap::new();
    let mut top = Vec::new();
    let mut boundary = BTreeSet::new();
    for f in faces {
        let mut tri = mesh.tri(f);
        if tri.iter().all(|p| p.z < s.platform_z + s.min_height) {
            continue;
        }
        tri.swap(1, 2);
        let ids = tri.map(|p| {
            let key = p.as_array().map(|x| (x * 1e8).round() as i64);
            *vertices.entry(key).or_insert_with(|| {
                top.push(p);
                top.len() - 1
            })
        });
        if ids[0] == ids[1] || ids[1] == ids[2] || ids[2] == ids[0] {
            continue;
        }
        for i in 0..3 {
            let (a, b) = (ids[i], ids[(i + 1) % 3]);
            if !boundary.remove(&(b, a)) {
                boundary.insert((a, b));
            }
        }
        if kind == Kind::Volume {
            out.faces.push(ids);
        }
    }
    if kind == Kind::EdgeBars {
        for (a, b) in boundary {
            let a = top[a];
            let b = top[b];
            let n = ((b.x - a.x).hypot(b.y - a.y) / s.anchor_distance).ceil() as usize;
            if n > 1_000_000 {
                return None;
            }
            for i in 0..n {
                let t = i as f64 / n as f64;
                let p = Point3::new(
                    a.x + (b.x - a.x) * t,
                    a.y + (b.y - a.y) * t,
                    a.z + (b.z - a.z) * t,
                );
                let bottom = foot(mesh, p, s);
                if p.z - bottom.z >= s.min_height {
                    let on_platform = bottom.z == s.platform_z;
                    frustum(
                        &mut out,
                        Bar {
                            top: p,
                            bottom,
                            top_width: s.part_width,
                            bottom_width: if on_platform {
                                s.platform_width
                            } else {
                                s.part_width
                            },
                            on_platform,
                        },
                    );
                }
            }
        }
        return Some(out);
    }
    out.nodes = top;
    let n = out.nodes.len();
    for i in 0..n {
        let p = out.nodes[i];
        out.nodes.push(foot(mesh, p, s));
    }
    for i in 0..out.faces.len() {
        let [a, b, c] = out.faces[i];
        out.faces.push([a + n, c + n, b + n]);
    }
    for (a, b) in boundary {
        wall(&mut out, a + n, b + n, b, a)
    }
    Some(out)
}

use super::script::{FaceGroup, ScriptError, SupportScript, action};

impl SupportScript {
    /// Execute enabled geometry actions in script order. Face groups restrict anchor
    /// placement only, so unselected faces can still stop descending supports.
    /// Each mesh is tagged with its originating action serial.
    pub fn generate(
        &self,
        mesh: &Mesh,
        defaults: BarSupportSettings,
        groups: &[FaceGroup],
    ) -> Result<Vec<(u32, Mesh)>, ScriptError> {
        let mut outputs = Vec::new();
        for a in self.actions.iter().filter(|a| a.enabled) {
            if !a.face_groups.is_empty() && groups.len() != mesh.faces.len() {
                return Err(ScriptError("expected a group for every triangle".into()));
            }
            let kind = match a.action_type {
                action::AREA => Kind::Volume,
                action::BAR_AREA => Kind::Bars,
                action::BAR_EDGE => Kind::EdgeBars,
                action::EDGE | action::POLYLINE_CONTOUR => Kind::Contour,
                action::DELETE
                    if a.face_groups.is_empty() && !a.options.iter().any(|o| o.enabled) =>
                {
                    outputs.clear();
                    continue;
                }
                t => return Err(ScriptError(format!("unsupported support action {t}"))),
            };
            let mut settings = defaults;
            let mut seen = BTreeSet::new();
            for opt in a.options.iter().filter(|o| o.enabled) {
                if !seen.insert(&opt.id) {
                    return Err(ScriptError(format!("duplicate option {}", opt.id)));
                }
                let Some((_, v)) = opt.attrs.iter().find(|(name, _)| name == "value") else {
                    continue;
                };
                let number = || {
                    v.parse::<f64>()
                        .map_err(|_| ScriptError(format!("invalid value for {}", opt.id)))
                };
                match opt.id.as_str() {
                    "bar_area_anchor_distance" | "edge_anchor_distance" => {
                        settings.anchor_distance = number()? * 0.1
                    }
                    "bar_part_width" => settings.part_width = number()? * 0.1,
                    "bar_platform_width" => settings.platform_width = number()? * 0.1,
                    "cluster_critical_angle" => settings.critical_angle = number()?.to_radians(),
                    "action_description" => {}
                    _ => return Err(ScriptError(format!("unsupported option {}", opt.id))),
                }
            }
            let result = generate_selected(mesh, kind, &settings, |i| {
                a.face_groups.is_empty() || a.face_groups.contains(&groups[i])
            })
            .ok_or_else(|| ScriptError("invalid support input".into()))?;
            if !result.faces.is_empty() {
                outputs.push((a.serial, result))
            }
        }
        Ok(outputs)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        additive::{
            slice::BuildSettings,
            support::{bars_volume, generate_bar_supports, mesh_support_volume_and_area},
        },
        document::CamDocument,
        enums::OperationTypes,
        machine::{MachineDefinition, mch::tests::SAMPLE},
        model::{DesignModel, InMemoryModel},
    };
    #[test]
    fn only_boundary_walls_and_closed_solids() {
        let mut model = InMemoryModel::new();
        let part = model.add_box_body("floating", Point3::new(0., 0., 2.), Point3::new(1., 1., 3.));
        let (mesh, _) = model.print_mesh(&part).unwrap();
        let s = BarSupportSettings::default();
        let volume = generate(&mesh, Kind::Volume, &s).unwrap();
        let (v, a) = mesh_support_volume_and_area(&volume);
        assert!((v - 2.).abs() < 1e-12);
        assert_eq!(a, 0.);
        let wall = generate(&mesh, Kind::Contour, &s).unwrap();
        assert_eq!(mesh_support_volume_and_area(&wall), (0., 8.));
        let bars = generate(&mesh, Kind::Bars, &s).unwrap();
        let expected = bars_volume(&generate_bar_supports(&mesh, &s));
        let (v, a) = mesh_support_volume_and_area(&bars);
        assert_eq!(a, 0.);
        assert!((v / expected - 1.).abs() < 0.01);
        let edge = generate(&mesh, Kind::EdgeBars, &s).unwrap();
        assert_eq!(edge.nodes.len(), 12 * 64);
    }
    #[test]
    fn suppression_invalidates_build_and_omits_support() {
        let mut model = InMemoryModel::new();
        let part = model.add_box_body("part", Point3::new(0., 0., 1.), Point3::new(1., 1., 2.));
        let mut doc = CamDocument::new();
        let mut setup = doc.create_setup_input(OperationTypes::AdditiveOperation);
        setup.machine = Some(
            MachineDefinition::from_json_text(&SAMPLE.replace("milling", "additive")).unwrap(),
        );
        setup.models = vec![part];
        let s = doc.add_setup(setup).unwrap();
        let support = doc
            .add_operation(
                s,
                doc.create_operation_input("volume_support").unwrap(),
                &model,
            )
            .unwrap();
        let build = doc
            .add_operation(
                s,
                doc.create_operation_input("additive_buildstyle").unwrap(),
                &model,
            )
            .unwrap();
        doc.set_build_settings(
            build,
            BuildSettings {
                height: 1.,
                hatch: None,
            },
        )
        .unwrap();
        doc.generate_toolpath(&[s], &model).unwrap();
        assert_eq!(doc.support_meshes(support).unwrap().len(), 1);
        let stacks = &doc.additive_build(build).unwrap().0;
        assert_eq!(stacks.len(), 2);
        assert_eq!(stacks[1].1.first, 1);
        assert_eq!(stacks[0].1.first, 11);
        doc.set_suppressed(support, true).unwrap();
        assert!(doc.additive_build(build).is_none());
        doc.generate_all_toolpaths(true, &model);
        assert_eq!(doc.additive_build(build).unwrap().0.len(), 1);
    }

    #[test]
    fn script_restricts_anchors_without_removing_obstacles() {
        use super::super::script::ActionOption;
        let mut model = InMemoryModel::new();
        let top = model.add_box_body("top", Point3::new(0., 0., 2.), Point3::new(1., 1., 3.));
        let low = model.add_box_body("low", Point3::new(0., 0., 0.), Point3::new(1., 1., 1.));
        let (mut mesh, _) = model.print_mesh(&top).unwrap();
        let (lower, _) = model.print_mesh(&low).unwrap();
        let g = FaceGroup {
            id: 1,
            collection: 0,
        };
        let mut groups = vec![g; mesh.faces.len()];
        let n = mesh.nodes.len();
        mesh.nodes.extend(lower.nodes);
        mesh.faces
            .extend(lower.faces.into_iter().map(|f| f.map(|v| n + v)));
        groups.resize(
            mesh.faces.len(),
            FaceGroup {
                id: 2,
                collection: 0,
            },
        );
        let mut script = SupportScript::new("supports");
        script.add_action(action::AREA).unwrap();
        script.add_action(action::DELETE).unwrap();
        script.add_action(action::MODIFY).unwrap().enabled = false;
        let a = script.add_action(action::BAR_AREA).unwrap();
        a.face_groups.push(g);
        a.options.push(ActionOption {
            id: "bar_area_anchor_distance".into(),
            enabled: true,
            attrs: vec![("value".into(), "5".into())],
        });
        let serial = a.serial;
        let output = script
            .generate(&mesh, BarSupportSettings::default(), &groups)
            .unwrap();
        assert_eq!(output.len(), 1);
        assert_eq!(output[0].0, serial);
        assert_eq!(output[0].1.nodes.len(), 9 * 64);
        assert!(output[0].1.nodes.iter().all(|p| p.z >= 1.));
    }
}
