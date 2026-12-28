//! Additive layer stacks. CAM meshes use cm. Slice coordinates and heights are mm.
use super::{
    print_setting_doc::{PrintSetting, TechnologyKind},
    support::Mesh,
};
use crate::error::{CamError, CamResult};
use std::collections::BTreeMap;

/// An oriented chain without a duplicate closing point.
#[derive(Clone, Debug, PartialEq)]
pub struct Contour {
    /// Vertices in order.
    pub points: Vec<[f32; 2]>,
    /// Whether the end joins the start.
    pub closed: bool,
}
impl Contour {
    /// Positive for outer boundaries and negative for holes.
    pub fn signed_area(&self) -> f32 {
        if !self.closed || self.points.len() < 3 {
            return 0.;
        }
        self.points
            .iter()
            .zip(self.points.iter().cycle().skip(1))
            .map(|(a, b)| a[0] * b[1] - a[1] * b[0])
            .sum::<f32>()
            * 0.5
    }
}

/// A horizontal section of a part.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Layer {
    /// Raw polylines.
    pub contours: Vec<Contour>,
    /// Paired exposure endpoints.
    pub hatches: Vec<[[f32; 2]; 2]>,
}

/// Uniform stack indexed in whole layers relative to Z zero.
#[derive(Clone, Debug, PartialEq)]
pub struct SliceStack {
    /// First cutting plane.
    pub first: i32,
    /// Thickness in mm.
    pub height: f32,
    /// Sections including gaps.
    pub layers: Vec<Layer>,
}

type XY = [i32; 2];
type Vertex = [i32; 3];
type Edge = [XY; 2];
fn quant(v: f32) -> CamResult<i32> {
    if !v.is_finite() || v.abs() >= i32::MAX as f32 {
        return Err(CamError::bad_call("slice coordinate out of range"));
    }
    Ok(v.round() as i32)
}
fn cut(t: [Vertex; 3], z: i32) -> Edge {
    let mut edge = [[0; 2]; 2];
    for i in 0..3 {
        let (mut a, mut b) = (t[i], t[(i + 1) % 3]);
        if (a[2] < z) == (b[2] < z) {
            continue;
        }
        let up = a[2] < z;
        if !up {
            std::mem::swap(&mut a, &mut b)
        }
        let ratio = (f64::from(z) - f64::from(a[2])) / (f64::from(b[2]) - f64::from(a[2]));
        edge[usize::from(up)] = std::array::from_fn(|k| {
            (f64::from(a[k]) + (f64::from(b[k]) - f64::from(a[k])) * ratio).round() as i32
        });
    }
    edge
}
fn stitch(edges: Vec<Edge>) -> Vec<Contour> {
    let mut next = BTreeMap::<XY, Vec<XY>>::new();
    let mut balance = BTreeMap::<XY, i64>::new();
    for [a, b] in edges {
        if a == b {
            continue;
        }
        next.entry(a).or_default().push(b);
        *balance.entry(a).or_default() += 1;
        *balance.entry(b).or_default() -= 1;
    }
    let mut starts = balance.into_iter().filter(|(_, n)| *n > 0).map(|(p, _)| p);
    let mut contours = Vec::new();
    while !next.is_empty() {
        let first = starts
            .find(|p| next.contains_key(p))
            .unwrap_or_else(|| *next.first_key_value().unwrap().0);
        let mut p = first;
        let mut points = vec![];
        loop {
            points.push(p.map(|v| v as f32 / 1000.));
            let Some(targets) = next.get_mut(&p) else {
                break;
            };
            let q = targets.pop().unwrap();
            if targets.is_empty() {
                next.remove(&p);
            }
            p = q;
            if p == first {
                break;
            }
        }
        if p != first || points.len() >= 3 {
            contours.push(Contour {
                points,
                closed: p == first,
            });
        }
    }
    contours
}

/// Slice one mesh at an optional manual Z range. Exact plane vertices move up one substep.
pub fn slice(mesh: &Mesh, height: f32, range: Option<[f32; 2]>) -> CamResult<SliceStack> {
    if height <= 0.
        || !height.is_finite()
        || mesh.faces.is_empty()
        || mesh.faces.iter().flatten().any(|&i| i >= mesh.nodes.len())
    {
        return Err(CamError::bad_call("invalid slice mesh or layer height"));
    }
    let [a, b] = range.unwrap_or_else(|| {
        mesh.nodes
            .iter()
            .fold([f32::INFINITY, f32::NEG_INFINITY], |[lo, hi], p| {
                let z = (p.z * 10.) as f32;
                [lo.min(z), hi.max(z)]
            })
    });
    if b < a || !b.is_finite() {
        return Err(CamError::bad_call("invalid slice range"));
    }
    let count = quant(((b - a) / height).ceil().max(1.))?;
    let base = quant((a / height + 0.001).floor())?;
    let first = base
        .checked_add(1)
        .ok_or_else(|| CamError::bad_call("invalid first layer"))?;
    if count > 1_000_000 || base.checked_add(count).is_none() {
        return Err(CamError::bad_call("too many layers"));
    }
    let vertices: Vec<_> = mesh
        .nodes
        .iter()
        .map(|p| {
            let mut z = quant(((p.z * 10.) as f32 - base as f32 * height) * 100. / height)?;
            if z % 100 == 0 {
                z += 1
            }
            Ok([
                quant((p.x * 10.) as f32 * 1000.)?,
                quant((p.y * 10.) as f32 * 1000.)?,
                z,
            ])
        })
        .collect::<CamResult<_>>()?;
    let mut layers = Vec::with_capacity(count as usize);
    let mut spans = Vec::new();
    for face in &mesh.faces {
        let t = face.map(|i| vertices[i]);
        let z = t.map(|v| v[2].div_euclid(100));
        let start = (*z.iter().min().unwrap()).max(0);
        let end = (*z.iter().max().unwrap()).min(count);
        if start < end {
            spans.push((start, end, t))
        }
    }
    spans.sort_unstable_by_key(|s| s.0);
    let mut active = Vec::new();
    let mut pending = spans.into_iter().peekable();
    for batch in (0..count).step_by(64) {
        let limit = (batch + 64).min(count);
        let mut edges = vec![vec![]; (limit - batch) as usize];
        while pending.peek().is_some_and(|s| s.0 < limit) {
            active.push(pending.next().unwrap())
        }
        active.retain(|&(start, end, t)| {
            for i in start.max(batch)..end.min(limit) {
                edges[(i - batch) as usize].push(cut(t, (i + 1) * 100));
            }
            end > limit
        });
        layers.extend(edges.into_iter().map(|e| Layer {
            contours: stitch(e),
            hatches: Vec::new(),
        }));
    }
    Ok(SliceStack {
        first,
        height,
        layers,
    })
}

/// Layer thickness and optional hatch pitch in mm. Hatch angles are radians.
#[derive(serde::Serialize, serde::Deserialize, Clone, Copy, Debug, PartialEq)]
pub struct BuildSettings {
    /// Layer thickness.
    pub height: f32,
    /// Optional (pitch, drive angle) for exposure generation.
    pub hatch: Option<(f64, f64)>,
}

impl PrintSetting {
    /// Convert selected FFF layer heights from mm and process block thicknesses from microns.
    pub fn build_settings(&self) -> CamResult<BuildSettings> {
        let scale = match self.technology_kind() {
            Some(TechnologyKind::Fff)
                if self.sets.iter().any(|s| {
                    s.parameter(super::print_setting_doc::LAYER_HEIGHT)
                        .is_some()
                }) =>
            {
                1.
            }
            Some(_) => 0.001,
            None => return Err(CamError::bad_call("unsupported print technology")),
        };
        Ok(BuildSettings {
            height: (self.layer_thickness() * scale) as f32,
            hatch: None,
        })
    }
    /// Build the automatic stack using the setting's selected thickness.
    pub fn slice_mesh(&self, mesh: &Mesh) -> CamResult<SliceStack> {
        slice(mesh, self.build_settings()?.height, None)
    }
}

/// Slice stacks in model order for one build operation.
#[derive(Debug, Clone, PartialEq)]
pub struct Build(pub Vec<(crate::model::EntityRef, SliceStack)>);
impl Build {
    /// Slice each part in its current placement.
    pub fn generate(
        parts: &[crate::model::EntityRef],
        model: &dyn crate::model::DesignModel,
        settings: BuildSettings,
    ) -> CamResult<Self> {
        if parts.is_empty() {
            return Err(CamError::bad_call("empty build"));
        }
        let mut build = Self(Vec::new());
        for part in parts {
            let (mesh, _) = model
                .print_mesh(part)
                .ok_or_else(|| CamError::bad_call("missing print mesh"))?;
            build.add_mesh(part.clone(), &mesh, settings)?;
        }
        Ok(build)
    }

    pub(crate) fn add_mesh(
        &mut self,
        part: crate::model::EntityRef,
        mesh: &Mesh,
        settings: BuildSettings,
    ) -> CamResult<()> {
        let mut stack = slice(mesh, settings.height, None)?;
        if let Some((pitch, angle)) = settings.hatch {
            for layer in &mut stack.layers {
                layer.hatch(pitch, angle)?;
            }
        }
        self.0.push((part, stack));
        Ok(())
    }

    /// Export the stack with default part labels. Keep design object paths local.
    pub fn write_cli(&self, out: impl std::io::Write) -> std::io::Result<()> {
        write_cli(
            out,
            &self
                .0
                .iter()
                .map(|(_, stack)| ("", stack))
                .collect::<Vec<_>>(),
        )
    }
}

impl Layer {
    /// Clip parallel hatch lines to the closed boundaries using even-odd fill.
    /// Pitch is in mm and the drive angle in radians.
    pub fn hatch(&mut self, pitch: f64, angle: f64) -> CamResult<()> {
        use crate::toolpath::slicer::BoundarySlicer;
        if !pitch.is_finite() || pitch <= 0. || !angle.is_finite() {
            return Err(CamError::bad_call("invalid hatch settings"));
        }
        let mut slicer = BoundarySlicer::new(angle, 0.);
        for c in self.contours.iter().filter(|c| c.closed) {
            let points: Vec<_> = c.points.iter().map(|p| p.map(f64::from)).collect();
            slicer.add_boundary(&points, false);
        }
        let span = slicer.maximum() - slicer.minimum();
        if span / pitch > 1_000_000. {
            return Err(CamError::bad_call("too many hatch lines"));
        }
        let mut hatches = Vec::new();
        if span > 0. {
            slicer
                .process(pitch.max(span / 1024.))
                .map_err(CamError::bad_call)?;
            for i in 0..(span / pitch).ceil() as usize {
                let u = slicer.minimum() + (i as f64 + 0.5) * pitch;
                if u >= slicer.maximum() {
                    break;
                }
                let lines = slicer.slice_boundaries(u, false);
                for j in 0..lines.size() {
                    let (a, b) = lines.slice(j);
                    hatches.push([a, b].map(|p| p.map(|v| v as f32)));
                }
            }
        }
        self.hatches = hatches;
        Ok(())
    }
}

fn decimal(value: f64, precision: usize) -> String {
    let text = format!("{value:.precision$}");
    let trimmed = text.trim_end_matches('0');
    if trimmed.ends_with('.') {
        format!("{trimmed}0")
    } else {
        trimmed.to_owned()
    }
}

fn coordinates(
    out: &mut impl std::io::Write,
    points: impl Iterator<Item = [f32; 2]>,
) -> std::io::Result<()> {
    for p in points {
        for v in p {
            write!(out, ",{}", decimal(f64::from(v), 12))?;
        }
    }
    write!(out, "\r\n")
}

/// Write raw contours and any exposure hatches in ASCII Common Layer Interface format.
/// All models use the same layer thickness. Missing labels default to Part plus model index.
pub fn write_cli(
    mut out: impl std::io::Write,
    models: &[(&str, &SliceStack)],
) -> std::io::Result<()> {
    use std::io::ErrorKind::InvalidInput;
    let height = models.first().ok_or(InvalidInput)?.1.height;
    if !height.is_finite()
        || height <= 0.
        || models
            .iter()
            .any(|(name, m)| m.height != height || name.contains(['\n', '\r', ',', '\0']))
    {
        return Err(InvalidInput.into());
    }
    let mut layers = BTreeMap::<i64, Vec<(usize, &Layer)>>::new();
    let mut exposure = false;
    for (id, (_, stack)) in models.iter().enumerate() {
        for (i, l) in stack.layers.iter().enumerate() {
            layers
                .entry(i64::from(stack.first) + i as i64)
                .or_default()
                .push((id, l));
            exposure |= !l.hatches.is_empty();
        }
    }
    write!(
        out,
        "$$HEADERSTART\r\n$$VERSION/200\r\n$$ASCII\r\n$$UNITS/1.0\r\n"
    )?;
    for name in [
        "POINT_ATTRIBUTES",
        "LOOP_ATTRIBUTES",
        "LAYER_ATTRIBUTES",
        "MODEL_ATTRIBUTES",
        "LAYERSTACK_ATTRIBUTES",
        "RAW_POLYLINES",
        "ISLANDS",
        "EXPOSURE_POLYLINES",
    ] {
        let enabled = name == "RAW_POLYLINES" || (name == "EXPOSURE_POLYLINES" && exposure);
        write!(
            out,
            "$$USERDATA/\"EXPORT_{name}\",1,{}\r\n",
            u8::from(enabled)
        )?;
    }
    for (id, (name, _)) in models.iter().enumerate() {
        let fallback = format!("Part{id}");
        write!(
            out,
            "$$LABEL/{id},{}\r\n",
            if name.is_empty() {
                fallback.as_str()
            } else {
                *name
            }
        )?;
    }
    write!(out, "$$HEADEREND\r\n$$GEOMETRYSTART\r\n")?;
    for (index, sections) in layers {
        write!(
            out,
            "$$LAYER/{}\r\n",
            decimal(index as f64 * f64::from(height), 6)
        )?;
        for (id, l) in sections {
            for c in &l.contours {
                let area = c.signed_area();
                let dir = if area < 0. {
                    0
                } else if area > 0. {
                    1
                } else {
                    2
                };
                let n = c.points.len() + usize::from(c.closed && !c.points.is_empty());
                write!(out, "$$POLYLINE/{id},{dir},{n}")?;
                coordinates(&mut out, c.points.iter().copied().cycle().take(n))?;
            }
            if !l.hatches.is_empty() {
                write!(out, "$$HATCHES/{id},{}", l.hatches.len())?;
                coordinates(&mut out, l.hatches.iter().flatten().copied())?;
            }
        }
    }
    write!(out, "$$GEOMETRYEND\r\n")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::model::{DesignModel, InMemoryModel};
    use cw_math::Point3;
    fn block(lo: f64, hi: f64) -> Mesh {
        let mut model = InMemoryModel::new();
        let id = model.add_box_body("box", Point3::new(lo, lo, 0.), Point3::new(hi, hi, 1.3));
        model.print_mesh(&id).unwrap().0
    }
    #[test]
    fn plane_ties_and_residual_batch() {
        let mut mesh = block(0., 1.);
        let stack = slice(&mesh, 0.2, None).unwrap();
        assert_eq!(stack.first, 1);
        assert_eq!(stack.layers.len(), 65);
        for l in &stack.layers {
            assert_eq!(l.contours.len(), 1);
            assert!(l.contours[0].closed);
            assert!((l.contours[0].signed_area() - 100.).abs() < 1e-4);
        }
        let stack = slice(&mesh, 1., Some([-1., 14.])).unwrap();
        assert!(stack.layers[0].contours.is_empty());
        assert!(stack.layers[14].contours.is_empty());
        assert!(!stack.layers[13].contours.is_empty());
        mesh.faces.truncate(5);
        let stack = slice(&mesh, 1., Some([0., 1.])).unwrap();
        assert!(!stack.layers[0].contours[0].closed);
        assert!(slice(&mesh, 0., None).is_err());
        mesh.faces.push([0, 1, 99]);
        assert!(slice(&mesh, 1., None).is_err());
    }
    #[test]
    fn hole_hatching_and_merged_layer_records() {
        let mut mesh = block(0., 1.);
        let hole = block(0.2, 0.8);
        mesh.nodes.extend(hole.nodes);
        mesh.faces.extend(
            hole.faces
                .into_iter()
                .map(|[a, b, c]| [a + 8, c + 8, b + 8]),
        );
        let mut a = slice(&mesh, 1., Some([0., 2.])).unwrap();
        let l = &mut a.layers[1];
        assert_eq!(l.contours.len(), 2);
        assert!((l.contours.iter().map(Contour::signed_area).sum::<f32>() - 64.).abs() < 0.001);
        l.hatch(1., 0.).unwrap();
        assert_eq!(l.hatches.len(), 16);
        let length: f32 = l.hatches.iter().map(|[a, b]| (b[0] - a[0]).abs()).sum();
        assert!((length - 64.).abs() < 1e-4);
        let b = slice(&block(0., 1.), 1., Some([1., 3.])).unwrap();
        let mut bytes = Vec::new();
        write_cli(&mut bytes, &[("ring", &a), ("", &b)]).unwrap();
        let text = String::from_utf8(bytes).unwrap();
        assert!(text.contains("$$LABEL/1,Part1\r\n"));
        assert_eq!(text.matches("$$LAYER/").count(), 3);
        assert!(text.contains("$$POLYLINE/0,0,"));
        assert!(text.contains("$$POLYLINE/1,1,"));
        assert!(text.contains("$$HATCHES/0,16,"));
        assert!(text.ends_with("$$GEOMETRYEND\r\n"));
    }
    #[test]
    fn generate_build_for_document() {
        use crate::{
            document::CamDocument,
            enums::OperationTypes,
            machine::{MachineDefinition, mch::tests::SAMPLE},
        };
        let xml = r#"<printsetting xmlns="http://example.org/xml/2019/printsetting" id="7"><solution_uuid>test</solution_uuid><name>Example</name><technology>FFF</technology><platform_parameters strategy="x"><parameter_group group_id="pg"><parameter parameter_id="prm_layer_height" parameter_type="1" parameter_real_selected="0.2"/></parameter_group></platform_parameters></printsetting>"#;
        let mut settings = PrintSetting::from_xml(xml, None)
            .unwrap()
            .build_settings()
            .unwrap();
        assert_eq!(settings.height, 0.2);
        settings.hatch = Some((1., 0.));
        let mut model = InMemoryModel::new();
        let part = model.add_box_body(
            "local-object",
            Point3::new(0., 0., 0.),
            Point3::new(1., 1., 0.2),
        );
        let mut doc = CamDocument::new();
        let mut setup = doc.create_setup_input(OperationTypes::AdditiveOperation);
        setup.machine = Some(
            MachineDefinition::from_json_text(&SAMPLE.replace("milling", "additive")).unwrap(),
        );
        setup.models = vec![part.clone()];
        let s = doc.add_setup(setup).unwrap();
        let id = doc
            .add_operation(
                s,
                doc.create_operation_input("additive_buildstyle").unwrap(),
                &model,
            )
            .unwrap();
        doc.set_build_settings(id, settings).unwrap();
        doc.generate_toolpath(&[s], &model).unwrap();
        let mut bytes = Vec::new();
        doc.additive_build(id)
            .unwrap()
            .write_cli(&mut bytes)
            .unwrap();
        let text = String::from_utf8(bytes).unwrap();
        assert_eq!(text.matches("$$LAYER/").count(), 10);
        assert_eq!(text.matches("$$HATCHES/0,10,").count(), 10);
        assert!(!text.contains("local-object"));
        model.remove(&part);
        doc.check_validity(&model);
        assert!(doc.additive_build(id).is_none());
        doc.generate_toolpath(&[s], &model).unwrap();
        assert!(!doc.is_toolpath_valid(id));
    }
}
