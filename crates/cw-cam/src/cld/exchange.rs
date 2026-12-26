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
                if ![a, b, z, w].into_iter().all(f64::is_finite)
                    || a < 0.
                    || b < 0.
                    || z < 0.
                    || w < 0.
                {
                    return Err(invalid());
                }
                if w > 0. {
                    g.holder_sections.push(Segment {
                        height: w / 10.,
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

fn pairs<const N: usize>(word: &str, items: [(&str, Value); N]) -> Record {
    Record::Pairs {
        word: word.into(),
        pairs: items.into_iter().map(|(k, v)| (k.into(), v)).collect(),
    }
}
fn quoted(text: &str) -> CamResult<Value> {
    if text.contains(['"', '\r', '\n']) {
        return Err(CamError::bad_call("invalid CLD field"));
    }
    Ok(Value::Quoted(text.into()))
}
fn write_tool(records: &mut Vec<Record>, t: &Tool) -> CamResult<()> {
    use Value::{Bare, Integer as I, Number as N};
    let g = &t.geometry;
    let mut profile = Vec::new();
    let mut gauge = 0.;
    for seg in &g.holder_sections {
        let start = seg.lower_diameter * 5.;
        if profile.last().is_none_or(|p: &[f64; 2]| p[0] != start) {
            profile.push([start, 0.])
        }
        profile.push([seg.upper_diameter * 5., seg.height * 10.]);
        gauge += seg.height;
    }
    if t.guid.contains([',', '\r', '\n', '"']) {
        return Err(invalid());
    }
    records.push(pairs(
        "TOOL",
        [
            ("DESCRIPTION", quoted(&t.description)?),
            ("TYPE", quoted(t.tool_type.type_name())?),
            ("GUID", Bare(t.guid.clone())),
            ("ID", I(1)),
            ("NUMBER", I(t.number.into())),
            ("LENGTH_COMP_ID", I(t.length_offset.into())),
            ("RADIUS_COMP_ID", I(t.diameter_offset.into())),
            ("DIAM", N(g.cutter_diameter * 10.)),
            ("CORNER_RAD", N(g.corner_radius * 10.)),
            ("LENGTH", N(g.overall_length * 10.)),
            ("FLUTE_LENGTH", N(g.flute_length * 10.)),
            ("FLUTES", I(g.number_of_flutes.into())),
            ("SHAFT_DIAMETER", N(g.shaft_diameter * 10.)),
            (
                "SHAFT_LENGTH",
                N(g.shaft_sections.iter().map(|s| s.height * 10.).sum()),
            ),
            ("SHOULDER_DIAMETER", N(g.shoulder_diameter * 10.)),
            ("SHOULDER_LENGTH", N(g.shoulder_length * 10.)),
            ("STICK_OUT", N(g.body_length * 10.)),
            ("GAUGE_LENGTH", N((g.body_length + gauge) * 10.)),
        ],
    ));
    if !profile.is_empty() {
        records.push(pairs(
            "HOLDER",
            [
                ("HOLDER_GAUGE_LENGTH", N(gauge * 10.)),
                ("PROFILE", Value::Profile(profile)),
            ],
        ))
    }
    Ok(())
}
impl CamDocument {
    /// Write one current operation. The extension is optional and compared case-insensitively.
    pub fn export_cld(&self, id: ObjectId, path: &Path) -> CamResult<std::path::PathBuf> {
        let o = self.object(id)?;
        if !self.is_toolpath_valid(id)
            || self.is_effectively_suppressed(id)
            || path.file_name().is_none()
        {
            return Err(invalid());
        }
        let tp = self.toolpath(id).ok_or_else(invalid)?;
        let mut op = if let Some(source) = &o.imported_cld {
            source.clone()
        } else {
            let mut records = vec![pairs(
                "OPERATION",
                [
                    ("NAME", quoted(&o.name)?),
                    (
                        "TYPE",
                        quoted(crate::strategy::Strategy::from_name(&o.strategy)?.title)?,
                    ),
                    ("ID", Value::Integer(id.into())),
                ],
            )];
            if let Some(t) = &o.tool {
                write_tool(&mut records, t)?
            }
            records.push(pairs(
                "SPINDLE",
                [
                    ("SPEED", Value::Number(tp.spindle_speed)),
                    ("RAMPING_SPEED", Value::Number(tp.spindle_speed)),
                    ("MODE", Value::Bare("RPM".into())),
                    ("DIR", Value::Bare("CW".into())),
                ],
            ));
            records.push(Record::Workplane {
                x_axis: X,
                z_axis: Z,
                origin: [0.; 3],
            });
            if let Some(face) = &o.face_path {
                records.extend_from_slice(&face.records)
            } else {
                let mm = |p: [f64; 3]| p.map(|v| v * 10.);
                let mut current = 0;
                records.push(Record::Movement("RAPID".into()));
                records.push(Record::Line(mm(tp.start)));
                let mut feeds = [None; 20];
                if tp.moves.is_empty() {
                    return Err(invalid());
                }
                for m in &tp.moves {
                    if m.tool_axis != Z {
                        return Err(CamError::bad_call("expected a vertical tool axis"));
                    }
                    let k = if m.kind == MoveKind::Rapid {
                        0
                    } else {
                        m.movement
                    };
                    let movement = super::movement_name(k).ok_or_else(invalid)?;
                    if k != 0 && feeds[k as usize] != Some(m.feed) {
                        records.push(Record::Feed {
                            movement: movement.into(),
                            value: m.feed,
                        });
                        feeds[k as usize] = Some(m.feed);
                    }
                    if current != k {
                        records.push(Record::Movement(movement.into()));
                        current = k
                    }
                    let to = mm(m.target);
                    records.push(match m.kind {
                        MoveKind::Arc { center, clockwise } => Record::Arc {
                            to,
                            center: mm(center),
                            normal: [0., 0., if clockwise { -1. } else { 1. }],
                        },
                        _ => Record::Line(to),
                    })
                }
            }
            Operation { records }
        };
        if let Some(Record::Pairs { pairs, .. }) = op
            .records
            .iter_mut()
            .find(|r| matches!(r,Record::Pairs{word,..} if word=="OPERATION"))
        {
            for (key, v) in pairs {
                match key.as_str() {
                    "NAME" => *v = quoted(&o.name)?,
                    "TYPE" if o.imported_cld.is_some() => *v = quoted("CLD Toolpath")?,
                    "ID" => *v = Value::Integer(id.into()),
                    _ => {}
                }
            }
        }
        let data = CldFile {
            version: VERSION.into(),
            comments: vec![],
            operations: vec![op],
        }
        .to_text();
        let mut dest = path.as_os_str().to_owned();
        if !path
            .extension()
            .is_some_and(|ext| ext.eq_ignore_ascii_case(super::FILE_TYPE))
        {
            dest.push(".");
            dest.push(super::FILE_TYPE)
        }
        fs::write(&dest, data).map_err(|e| CamError::bad_call(e.to_string()))?;
        Ok(dest.into())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{enums::OperationTypes, model::InMemoryModel};
    use cw_math::Point3;
    #[test]
    fn generated_and_imported_face() {
        let mut m = InMemoryModel::new();
        let body = m.add_box_body("part", Point3::new(0., 0., 0.), Point3::new(6., 4., 2.));
        let mut d = CamDocument::new();
        let mut i = d.create_setup_input(OperationTypes::MillingOperation);
        i.models = vec![body];
        let s = d.add_setup(i).unwrap();
        let mut input = d.create_operation_input("face").unwrap();
        let mut tool = Tool::new("tool", ToolType::FlatEndMill);
        tool.geometry.cutter_diameter = 1.2;
        tool.geometry.holder_sections = vec![
            Segment {
                lower_diameter: 1.,
                upper_diameter: 2.,
                height: 2.,
            },
            Segment {
                lower_diameter: 2.,
                upper_diameter: 2.,
                height: 1.,
            },
        ];
        input.set_tool(tool);
        let op = d.add_operation(s, input, &m).unwrap();
        let dest = std::env::temp_dir().join(uuid::Uuid::new_v4().to_string());
        assert!(d.export_cld(op, &dest).is_err());
        d.generate_toolpath(&[s], &m).unwrap();
        let file = d.export_cld(op, &dest).unwrap();
        assert_eq!(file.extension().unwrap(), super::super::FILE_TYPE);
        assert!(d.import_cld(op, &file, &m).is_err());
        let id = d.import_cld(s, &file, &m).unwrap()[0];
        let obj = d.object(id).unwrap();
        assert_eq!(obj.strategy, "cldToolpath");
        assert_eq!(obj.name, d.object(op).unwrap().name);
        assert_eq!(
            obj.tool.as_ref().unwrap().geometry.holder_sections,
            d.object(op)
                .unwrap()
                .tool
                .as_ref()
                .unwrap()
                .geometry
                .holder_sections
        );
        let first = d.toolpath(id).unwrap().clone();
        assert!((first.feed_distance() - d.toolpath(op).unwrap().feed_distance()).abs() < 1e-5);
        d.clear_toolpath(&[id]).unwrap();
        d.generate_toolpath(&[id], &m).unwrap();
        assert_eq!(d.toolpath(id).unwrap(), &first);
        let bytes = fs::read_to_string(&file).unwrap();
        assert_eq!(d.export_cld(id, &file).unwrap(), file);
        let reexport = CldFile::parse(&fs::read_to_string(&file).unwrap()).unwrap();
        let echo = &reexport.operations[0];
        assert_eq!(
            echo.value("OPERATION", "TYPE").unwrap().as_text(),
            "CLD Toolpath"
        );
        assert_eq!(
            echo.value("OPERATION", "ID"),
            Some(&Value::Integer(id.into()))
        );
        assert_eq!(
            echo.records[1..],
            CldFile::parse(&bytes).unwrap().operations[0].records[1..]
        );
        fs::write(
            &file,
            bytes + "OPERATION BEGIN\nLINE TO(NaN,0,0)\nOPERATION END\n",
        )
        .unwrap();
        assert!(d.import_cld(s, &file, &m).is_err());
        assert_eq!(d.all_operations(Some(s)), [op, id]);
        fs::remove_file(file).unwrap();
    }
    #[test]
    fn tilted_arc_in_shifted_frame() {
        let op = Operation {
            records: vec![
                Record::Workplane {
                    x_axis: [0., 1., 0.],
                    z_axis: Z,
                    origin: [10., 20., 30.],
                },
                Record::Line([10., 0., 0.]),
                Record::Feed {
                    movement: "CUTTING".into(),
                    value: 500.,
                },
                Record::Movement("FINISH_CUTTING".into()),
                Record::Arc {
                    to: [0., 0., -10.],
                    center: [0.; 3],
                    normal: [0., 1., 0.],
                },
            ],
        };
        let path = op.to_toolpath().unwrap();
        assert_eq!(path.start, [1., 3., 3.]);
        assert_eq!(path.moves.last().unwrap().target, [1., 2., 2.]);
        assert_eq!(path.moves.last().unwrap().feed, 500.);
        assert!((path.feed_distance() - std::f64::consts::FRAC_PI_2).abs() < 0.0001);
    }
}
