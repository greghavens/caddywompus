//! Map CLD machine records to CAM operations, preserving source curves for export.
use super::{CldFile, Operation, Record, VERSION, Value, movement_value};
use crate::{
    document::{CamDocument, ObjectId, ObjectKind},
    error::{CamError, CamResult},
    model::DesignModel,
    tool::{Segment, Tool, ToolType},
    toolpath::{Move, MoveKind, Toolpath},
};
use cw_math::Vector3 as V;
use std::{fs, path::Path};
const X: [f64; 3] = [1., 0., 0.];
const Z: [f64; 3] = [0., 0., 1.];
fn invalid() -> CamError {
    CamError::bad_call("invalid CLD geometry or motion")
}
fn vector(a: [f64; 3]) -> CamResult<V> {
    if a.into_iter().all(f64::is_finite) {
        Ok(a.into())
    } else {
        Err(invalid())
    }
}
fn unit(a: [f64; 3]) -> CamResult<V> {
    let v = vector(a)?;
    if (v.length() - 1.).abs() > 1e-5 {
        return Err(invalid());
    }
    Ok(v.normalized())
}
fn arc(path: &mut Toolpath, mut m: Move, center: V, n: V) -> CamResult<()> {
    let from = V::from(path.moves.last().ok_or_else(invalid)?.target);
    let a = from - center;
    let b = V::from(m.target) - center;
    let x = a - n * a.dot(n);
    let y = n.cross(x);
    let end = b - n * b.dot(n);
    if x.length() < 1e-9 || (end.length() - x.length()).abs() > 0.001 {
        return Err(invalid());
    }
    if n.x.hypot(n.y) < 1e-9 {
        m.kind = MoveKind::Arc {
            center: center.into(),
            clockwise: n.z < 0.,
        };
    } else {
        // Subdivide non-XY arcs for consumers supporting only XY circles. 0.001 mm sagitta.
        let mut sweep = end.dot(y).atan2(end.dot(x));
        if sweep <= 0. {
            sweep += std::f64::consts::TAU
        }
        let count = (sweep / (2. * (1. - 0.0001 / x.length()).clamp(0., 1.).acos())).ceil();
        if count > 100_000. {
            return Err(invalid());
        }
        for i in 1..count as usize {
            let t = i as f64 / count;
            let (s, c) = (sweep * t).sin_cos();
            let p = center + x * c + y * s + n * (a.dot(n) + (b - a).dot(n) * t);
            path.moves.push(Move {
                target: p.into(),
                ..m
            });
        }
    }
    path.moves.push(m);
    Ok(())
}
impl Operation {
    /// Place millimetre moves in the document coordinate frame.
    pub fn to_toolpath(&self) -> CamResult<Toolpath> {
        let mut path = Toolpath {
            spindle_speed: self
                .value("SPINDLE", "SPEED")
                .and_then(Value::as_f64)
                .unwrap_or(0.),
            ..Default::default()
        };
        if !path.spindle_speed.is_finite() {
            return Err(invalid());
        }
        let (mut x, mut z, mut o) = (V::from(X), V::from(Z), V::from([0.; 3]));
        let mut kind = 0;
        let mut feeds = [None; 20];
        for record in &self.records {
            match record {
                Record::Workplane {
                    x_axis,
                    z_axis,
                    origin,
                } => {
                    x = unit(*x_axis)?;
                    z = unit(*z_axis)?;
                    o = vector(*origin)?;
                    if x.dot(z).abs() > 1e-5 {
                        return Err(invalid());
                    }
                    x = z.cross(x).cross(z).normalized();
                }
                Record::Movement(k) => kind = movement_value(k).ok_or_else(invalid)?,
                Record::Feed { movement, value } => {
                    if !value.is_finite() || *value < 0. {
                        return Err(invalid());
                    }
                    if let Some(k) = movement_value(movement) {
                        feeds[k as usize] = Some(*value)
                    }
                }
                Record::Line(to) | Record::Arc { to, .. } => {
                    let rotate = |[a, b, c]: [f64; 3]| x * a + z.cross(x) * b + z * c;
                    let point = |p| vector(((o + rotate(p)) * 0.1).into());
                    let target = point(*to)?.into();
                    if path.moves.is_empty() {
                        path.start = target
                    }
                    let feed = if kind == 0 {
                        0.
                    } else {
                        feeds[kind as usize].or(feeds[2]).ok_or_else(invalid)?
                    };
                    let m = Move {
                        kind: if kind == 0 {
                            MoveKind::Rapid
                        } else {
                            MoveKind::Linear
                        },
                        target,
                        feed,
                        movement: kind,
                        tool_axis: z.into(),
                    };
                    if let Record::Arc { center, normal, .. } = record {
                        if kind == 0 {
                            return Err(invalid());
                        }
                        arc(&mut path, m, point(*center)?, unit(rotate(*normal).into())?)?
                    } else {
                        path.moves.push(m)
                    }
                }
                Record::Pairs { word, .. }
                    if matches!(
                        word.as_str(),
                        "OPERATION" | "TOOL" | "HOLDER" | "SPINDLE" | "PARAM"
                    ) => {}
                Record::Coolant(_) => {}
                _ => return Err(CamError::bad_call("unsupported CLD record")),
            }
        }
        if path.moves.is_empty() {
            return Err(invalid());
        }
        Ok(path)
    }
    fn cutter(&self) -> CamResult<Option<Tool>> {
        if self.pairs("TOOL").is_none() {
            return Ok(None);
        }
        let text = |key| {
            self.value("TOOL", key)
                .map(Value::as_text)
                .unwrap_or_default()
        };
        let mut tool = Tool::new(
            &text("GUID"),
            ToolType::from_type_name(&text("TYPE")).ok_or_else(invalid)?,
        );
        tool.description = text("DESCRIPTION");
        let read = |key, default| -> CamResult<f64> {
            let Some(v) = self.value("TOOL", key) else {
                return Ok(default);
            };
            v.as_f64()
                .filter(|x| x.is_finite() && *x >= 0.)
                .ok_or_else(invalid)
        };
        tool.number = read("NUMBER", 1.)? as i32;
        tool.length_offset = read("LENGTH_COMP_ID", 1.)? as i32;
        tool.diameter_offset = read("RADIUS_COMP_ID", 1.)? as i32;
        let g = &mut tool.geometry;
        g.number_of_flutes = read("FLUTES", 1.)? as u32;
        for (key, v) in [
            ("DIAM", &mut g.cutter_diameter),
            ("CORNER_RAD", &mut g.corner_radius),
            ("LENGTH", &mut g.overall_length),
            ("FLUTE_LENGTH", &mut g.flute_length),
            ("SHAFT_DIAMETER", &mut g.shaft_diameter),
            ("SHOULDER_DIAMETER", &mut g.shoulder_diameter),
            ("SHOULDER_LENGTH", &mut g.shoulder_length),
            ("STICK_OUT", &mut g.body_length),
        ] {
            *v = read(key, *v * 10.)? / 10.;
        }
        if let Some(Value::Profile(points)) = self.value("HOLDER", "PROFILE") {
            for pair in points.windows(2) {
                let [[a, z], [b, w]] = [pair[0], pair[1]];
                if ![a, b, z, w].into_iter().all(f64::is_finite) || a < 0. || b < 0. || w < z {
                    return Err(invalid());
                }
                if w > z {
                    g.holder_sections.push(Segment {
                        height: (w - z) / 10.,
                        lower_diameter: a / 5.,
                        upper_diameter: b / 5.,
                    })
                }
            }
        }
        Ok(Some(tool))
    }
}
impl CamDocument {
    /// Import complete operation blocks atomically into a setup.
    pub fn import_cld(
        &mut self,
        setup: ObjectId,
        file: &Path,
        model: &dyn DesignModel,
    ) -> CamResult<Vec<ObjectId>> {
        if !matches!(self.object(setup)?.kind, ObjectKind::Setup(_))
            || self.is_effectively_suppressed(setup)
            || self.is_effectively_protected(setup)
        {
            return Err(CamError::bad_call("expected an editable setup"));
        }
        let data = CldFile::parse(
            &fs::read_to_string(file).map_err(|e| CamError::bad_call(e.to_string()))?,
        )?;
        if data.version != VERSION || data.operations.is_empty() {
            return Err(invalid());
        }
        let mut doc = self.clone();
        let mut ids = Vec::new();
        for op in data.operations {
            let mut input = doc.create_operation_input("cldToolpath")?;
            input.display_name = op
                .value("OPERATION", "NAME")
                .map(Value::as_text)
                .unwrap_or_default();
            if let Some(tool) = op.cutter()? {
                input.set_tool(tool);
            }
            let id = doc.add_operation(setup, input, model)?;
            doc.object_mut(id)?.imported_cld = Some(op);
            if !doc.generate_ids(&[id], false, model) || !doc.is_toolpath_valid(id) {
                return Err(invalid());
            }
            ids.push(id);
        }
        *self = doc;
        Ok(ids)
    }
}
