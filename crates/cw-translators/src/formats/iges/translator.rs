//! The IGES consumer and producer (`ATF::IGESConsumer`, `ATF::IGESProducer`): the
//! translation-run side of the writer and the reader.

use std::collections::HashSet;
use std::path::PathBuf;

use super::read::read;
use super::write::write;
use crate::atf::model::{NodeId, Universe};
use crate::atf::processor::{
    ConsumeContext, Consumer, ConsumptionReturn, EventManager, Producer, Severity,
};
use crate::clock::LocalTime;
use crate::error::{FileErrorCode, Result, TranslatorError};
use crate::options::{IgesConsumerOptions, IgesProducerOptions};

/// The file name extensions of IGES files.
pub const IGES_EXTENSIONS: [&str; 2] = ["igs", "iges"];

/// The global-section date form `YYYYMMDD.HHNNSS`.
#[must_use]
pub fn iges_date(t: &LocalTime) -> String {
    format!(
        "{:04}{:02}{:02}.{:02}{:02}{:02}",
        t.year, t.month, t.day, t.hour, t.minute, t.second
    )
}

/// `ATF::IGESConsumer`: records the objects the run admits and writes them at the end.
#[derive(Debug)]
pub struct IgesConsumer {
    path: PathBuf,
    options: IgesConsumerOptions,
    admitted: HashSet<NodeId>,
    stamp: Option<LocalTime>,
}

impl IgesConsumer {
    /// A consumer writing to `path`.
    #[must_use]
    pub fn new(path: impl Into<PathBuf>, options: IgesConsumerOptions) -> Self {
        Self {
            path: path.into(),
            options,
            admitted: HashSet::new(),
            stamp: None,
        }
    }

    /// Uses a fixed time stamp instead of the current local time.
    #[must_use]
    pub fn with_stamp(mut self, stamp: LocalTime) -> Self {
        self.stamp = Some(stamp);
        self
    }
}

impl Consumer for IgesConsumer {
    fn begin_process(&mut self, _u: &Universe, _e: &mut EventManager) -> Result<()> {
        self.admitted.clear();
        Ok(())
    }

    fn consume(
        &mut self,
        _u: &Universe,
        ctx: &ConsumeContext,
        _events: &mut EventManager,
    ) -> ConsumptionReturn {
        self.admitted.insert(ctx.node);
        ConsumptionReturn::Release
    }

    fn end_process(&mut self, u: &Universe, events: &mut EventManager) -> Result<()> {
        let stamp = self.stamp.unwrap_or_else(crate::clock::now);
        let name = self
            .path
            .file_name()
            .map(|n| n.to_string_lossy().into_owned())
            .unwrap_or_default();
        let text = write(
            u,
            Some(&self.admitted),
            &name,
            &self.options,
            &iges_date(&stamp),
            events,
        )?;
        let mut file = match std::fs::File::create(&self.path) {
            Ok(f) => f,
            Err(e) => {
                events.object(
                    Severity::Warning,
                    None,
                    format!("{} not written: {e}", self.path.display()),
                );
                return Ok(());
            }
        };
        std::io::Write::write_all(&mut file, text.as_bytes()).map_err(|e| {
            TranslatorError::file(
                FileErrorCode::Unknown,
                format!("{}: {e}", self.path.display()),
            )
        })
    }
}

/// `ATF::IGESProducer`: reads an IGES file.
#[derive(Debug)]
pub struct IgesProducer {
    path: PathBuf,
    options: IgesProducerOptions,
}

impl IgesProducer {
    /// A producer reading `path`.
    #[must_use]
    pub fn new(path: impl Into<PathBuf>, options: IgesProducerOptions) -> Self {
        Self {
            path: path.into(),
            options,
        }
    }
}

impl Producer for IgesProducer {
    fn load_universe(&mut self, events: &mut EventManager) -> Result<Universe> {
        let bytes =
            std::fs::read(&self.path).map_err(|e| TranslatorError::io(&self.path, &e, false))?;
        let name = self
            .path
            .file_stem()
            .map(|s| s.to_string_lossy().into_owned())
            .unwrap_or_default();
        read(&bytes, &name, &self.options, events)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::atf::filter::ProcessorOptions;
    use crate::atf::model::{AtfData, AtfNode, RenderStyle, Rgba};
    use crate::atf::processor::{HostProductInfo, TranslationProcessor};
    use crate::atf::settings::TessellationSettings;
    use crate::formats::iges::file::{Entity, IgesFile, Param, parse};
    use crate::tess::{mesh_volume, tessellate_body};
    use crate::units::AtfUnit;
    use cw_brep::{BRepBody, OrientedBoundingBox3D, TemporaryBRepManager};
    use cw_math::{Matrix4, Point3, Vector3};

    struct Once(Option<Universe>);
    impl Producer for Once {
        fn load_universe(&mut self, _: &mut EventManager) -> Result<Universe> {
            self.0.take().ok_or_else(|| TranslatorError::failed("once"))
        }
    }

    fn volume(b: &BRepBody) -> f64 {
        let s = TessellationSettings {
            surface_tolerance: 1e-2,
            ..TessellationSettings::default()
        };
        mesh_volume(&tessellate_body(b, &s).unwrap())
    }

    fn area(b: &BRepBody) -> f64 {
        let s = TessellationSettings {
            surface_tolerance: 1e-2,
            ..TessellationSettings::default()
        };
        let m = tessellate_body(b, &s).unwrap();
        m.triangles
            .iter()
            .map(|t| {
                let p = |k: usize| m.positions[t[k] as usize];
                (p(1) - p(0)).cross(p(2) - p(0)).length() / 2.0
            })
            .sum()
    }

    fn bodies() -> Vec<(&'static str, BRepBody)> {
        let m = TemporaryBRepManager::get();
        let obb = OrientedBoundingBox3D::create(
            Point3::new(1.0, 2.0, 3.0),
            Vector3::new(1.0, 0.0, 0.0),
            Vector3::new(0.0, 1.0, 0.0),
            2.0,
            3.0,
            4.0,
        )
        .unwrap();
        vec![
            ("Box", m.create_box(&obb).unwrap()),
            (
                "Cylinder",
                m.create_cylinder_or_cone(
                    Point3::new(0.0, 0.0, 0.0),
                    1.5,
                    Point3::new(0.0, 0.0, 4.0),
                    1.5,
                )
                .unwrap(),
            ),
            (
                "Cone",
                m.create_cylinder_or_cone(
                    Point3::new(0.0, 0.0, 0.0),
                    2.0,
                    Point3::new(1.0, 0.0, 3.0),
                    0.5,
                )
                .unwrap(),
            ),
            (
                "Sphere",
                m.create_sphere(Point3::new(1.0, 1.0, 1.0), 2.0).unwrap(),
            ),
            (
                "Torus",
                m.create_torus(
                    Point3::new(0.0, 0.0, 0.0),
                    Vector3::new(0.0, 1.0, 0.0),
                    3.0,
                    1.0,
                )
                .unwrap(),
            ),
        ]
    }

    fn universe(unit: AtfUnit, solid: bool) -> Universe {
        let mut u = Universe::new("Parts", Some(unit), false);
        let red = u.add(AtfNode::new(
            "Red paint",
            AtfData::RenderStyle(RenderStyle {
                color: Rgba {
                    r: 255,
                    g: 0,
                    b: 0,
                    a: 255,
                },
                texture: None,
            }),
        ));
        let root = u.root();
        for (k, (name, b)) in bodies().into_iter().enumerate() {
            let mut n = AtfNode::new(
                name,
                AtfData::Brep {
                    body: Box::new(b),
                    solid,
                },
            );
            if k == 0 {
                n.style = Some(red);
            }
            u.add_child(root, n);
        }
        u
    }

    fn write_with(u: &Universe, o: &IgesConsumerOptions) -> String {
        let mut ev = EventManager::default();
        write(u, None, "t.igs", o, "20261222.101500", &mut ev).unwrap()
    }

    fn breps(u: &Universe) -> Vec<(&str, &BRepBody, bool)> {
        u.nodes()
            .iter()
            .filter_map(|n| match &n.data {
                AtfData::Brep { body, solid } => Some((n.name.as_str(), &**body, *solid)),
                _ => None,
            })
            .collect()
    }

    /// A surface whose counts outrun its data and a solid of a kind that is not read are
    /// each reported, and the rest of the file is read.
    #[test]
    fn what_is_lost_is_reported_as_an_error() {
        let text = write_with(
            &universe(AtfUnit::Millimeter, true),
            &IgesConsumerOptions::default(),
        );
        let (mut f, _) = parse(text.as_bytes()).unwrap();
        let surface = f.entities.iter_mut().find(|e| e.kind == 128).unwrap();
        surface.params[0] = Param::Int(9_000_000_000_000_000);
        f.entities
            .push(Entity::new(158, 0, vec![Param::Real(1.0); 4]));
        let mut ev = EventManager::default();
        let back = read(
            f.write().as_bytes(),
            "t",
            &IgesProducerOptions::default(),
            &mut ev,
        )
        .unwrap();
        assert!(!breps(&back).is_empty());
        let lost: Vec<&str> = ev
            .events()
            .iter()
            .filter(|e| e.severity == Severity::Error)
            .map(|e| e.message.as_str())
            .collect();
        assert!(lost.iter().any(|m| m.contains("type 158")), "{lost:?}");
        assert!(lost.iter().any(|m| m.contains("type 128")), "{lost:?}");
    }

    /// Files that each use one type of entity, written out in full: the file, the entity's
    /// place in it, and the values (from 0) nothing is defined without.
    #[allow(clippy::too_many_lines)]
    fn one_of_each() -> Vec<(String, IgesFile, usize, Vec<usize>)> {
        use super::super::read::{Kind, fields};
        struct Made(Vec<Entity>);
        impl Made {
            fn add(&mut self, kind: i64, form: i64, params: Vec<Param>) -> Param {
                let mut e = Entity::new(kind, form, params);
                e.status.subordinate = 1;
                self.0.push(e);
                Param::Ptr(self.0.len() - 1)
            }
            fn reals(&mut self, kind: i64, form: i64, v: &[f64]) -> Param {
                self.add(kind, form, reals(v))
            }
        }
        fn reals(v: &[f64]) -> Vec<Param> {
            v.iter().map(|x| Param::Real(*x)).collect()
        }
        fn ints(v: &[i64]) -> Vec<Param> {
            v.iter().map(|x| Param::Int(*x)).collect()
        }
        let mut m = Made(Vec::new());
        let line = |m: &mut Made, a: [f64; 3], b: [f64; 3]| m.reals(110, 0, &[a, b].concat());
        let corners = [[0., 0., 0.], [1., 0., 0.], [1., 1., 0.], [0., 1., 0.]];
        let sides: Vec<Param> = (0..4)
            .map(|k| line(&mut m, corners[k], corners[(k + 1) % 4]))
            .collect();
        let square = m.add(102, 0, [ints(&[4]), sides.clone()].concat());
        let within = [
            [0.2, 0.2, 0.],
            [0.2, 0.8, 0.],
            [0.8, 0.8, 0.],
            [0.8, 0.2, 0.],
        ];
        let hole: Vec<Param> = (0..4)
            .map(|k| line(&mut m, within[k], within[(k + 1) % 4]))
            .collect();
        let hole = m.add(102, 0, [ints(&[4]), hole].concat());
        let axis = line(&mut m, [0., 0., 0.], [0., 0., 1.]);
        let beside = line(&mut m, [1., 0., 0.], [1., 0., 1.]);
        let top = line(&mut m, [0., 1., 0.], [1., 1., 1.]);
        let origin = m.reals(116, 0, &[0., 0., 0.]);
        let up = m.reals(123, 0, &[0., 0., 1.]);
        let along = m.reals(123, 0, &[1., 0., 0.]);
        let patch = [
            ints(&[1, 1, 1, 1, 0, 0, 1, 0, 0]),
            reals(&[0., 0., 1., 1., 0., 0., 1., 1., 1., 1., 1., 1.]),
            reals(&[0., 0., 0., 1., 0., 0., 0., 1., 0., 1., 1., 0.]),
        ]
        .concat();
        let sheet = m.add(128, 0, patch.clone());
        let bound = |m: &mut Made, c: &Param| {
            let (s, c) = (sheet.clone(), c.clone());
            let p = vec![Param::Int(1), s, Param::Int(0), c, Param::Int(2)];
            m.add(142, 0, p)
        };
        let (outer, inner) = (bound(&mut m, &square), bound(&mut m, &hole));
        let mut ring = vec![Param::Int(0), Param::Int(1), sheet.clone(), Param::Int(4)];
        for side in &sides {
            ring.extend([side.clone(), Param::Int(1), Param::Int(0)]);
        }
        let boundary = m.add(141, 0, ring.clone());
        let words = vec![Param::Int(3)];
        let note = [
            ints(&[1]),
            words,
            reals(&[1., 1.]),
            ints(&[1]),
            reals(&[1.5, 0.]),
            ints(&[0, 0]),
            reals(&[0., 0., 0.]),
            vec![Param::Str("abc".into())],
        ]
        .concat();
        let noted = m.add(212, 0, note.clone());
        let arrow = [ints(&[1]), reals(&[0.1, 0.1, 0., 0., 0., 1., 1.])].concat();
        let leader = m.add(214, 2, arrow.clone());
        let part = [
            ints(&[0]),
            vec![Param::Str("part".into())],
            ints(&[1]),
            vec![sides[0].clone()],
        ]
        .concat();
        let figure = m.add(308, 0, part.clone());

        // The plane x = u, y = v of one parametric patch.
        let mut power = vec![0.0; 48];
        (power[1], power[20]) = (1.0, 1.0);
        let c = |p: &Param| p.clone();
        let of = |p: &[&Param], v: &[f64]| -> Vec<Param> {
            p.iter().map(|p| (*p).clone()).chain(reals(v)).collect()
        };
        let none = Vec::new;
        let mut list: Vec<(i64, i64, Vec<Param>, Vec<usize>)> = vec![
            (100, 0, reals(&[0., 0., 0., 1., 0., 0., 1.]), none()),
            (
                102,
                0,
                [ints(&[2]), sides[..2].to_vec()].concat(),
                vec![0, 1, 2],
            ),
            (
                104,
                1,
                reals(&[1., 0., 4., 0., 0., -1., 0., 1., 0., 0., 0.5]),
                none(),
            ),
            (
                106,
                11,
                [ints(&[1, 2]), reals(&[3., 0., 0., 1., 1.])].concat(),
                vec![0, 1],
            ),
            (
                106,
                12,
                [ints(&[2, 2]), reals(&[0., 0., 0., 1., 1., 1.])].concat(),
                vec![0, 1],
            ),
            (
                106,
                13,
                [ints(&[3, 2]), reals(&[1.; 6]), reals(&[2.; 6])].concat(),
                vec![0, 1],
            ),
            (
                106,
                63,
                [ints(&[1, 3]), reals(&[0., 0., 0., 1., 0., 1., 1.])].concat(),
                vec![0, 1],
            ),
            (
                108,
                1,
                [reals(&[0., 0., 1., 0.]), vec![c(&square)]].concat(),
                none(),
            ),
            (110, 0, reals(&[0., 0., 0., 1., 2., 3.]), none()),
            (
                112,
                0,
                [
                    ints(&[3, 1, 3, 1]),
                    reals(&[0., 1.]),
                    reals(&[0., 1.]),
                    reals(&[0.; 10]),
                ]
                .concat(),
                vec![3, 4, 5],
            ),
            (
                114,
                0,
                [ints(&[1, 1, 1, 1]), reals(&[0., 1., 0., 1.]), reals(&power)].concat(),
                (2..8).collect(),
            ),
            (116, 0, reals(&[1., 2., 3.]), none()),
            (
                118,
                1,
                [vec![c(&sides[0]), c(&top)], ints(&[0, 0])].concat(),
                vec![0, 1],
            ),
            (120, 0, of(&[&axis, &beside], &[0., 3.]), vec![0, 1]),
            (122, 0, of(&[&sides[0]], &[0., 0., 1.]), vec![0]),
            (125, 0, reals(&[1., 2.]), none()),
            (
                126,
                0,
                [
                    ints(&[1, 1, 0, 0, 1, 0]),
                    reals(&[0., 0., 1., 1., 1., 1., 0., 0., 0., 1., 0., 0.]),
                ]
                .concat(),
                [0, 1].into_iter().chain(6..18).collect(),
            ),
            (128, 0, patch, (0..4).chain(9..33).collect()),
            (
                130,
                0,
                [
                    vec![c(&sides[0])],
                    ints(&[1, 0, 0, 0]),
                    reals(&[1., 0., 0., 0., 0., 0., 1.]),
                ]
                .concat(),
                vec![0],
            ),
            (
                140,
                0,
                [reals(&[0., 0., 1., 1.]), vec![c(&sheet)]].concat(),
                vec![4],
            ),
            (141, 0, ring, vec![2, 3]),
            (
                142,
                0,
                vec![
                    Param::Int(1),
                    c(&sheet),
                    Param::Int(0),
                    c(&square),
                    Param::Int(2),
                ],
                none(),
            ),
            (
                143,
                0,
                vec![Param::Int(0), c(&sheet), Param::Int(1), c(&boundary)],
                vec![1, 2, 3],
            ),
            (
                144,
                0,
                vec![
                    c(&sheet),
                    Param::Int(1),
                    Param::Int(1),
                    c(&outer),
                    c(&inner),
                ],
                vec![0, 2, 3, 4],
            ),
            (190, 0, of(&[&origin, &up], &[]), vec![0, 1]),
            (190, 1, of(&[&origin, &up, &along], &[]), vec![0, 1, 2]),
            (192, 0, of(&[&origin, &up], &[1.]), vec![0, 1]),
            (192, 1, of(&[&origin, &up], &[1.]), vec![0, 1, 3]),
            (194, 0, of(&[&origin, &up], &[1., 30.]), vec![0, 1]),
            (194, 1, of(&[&origin, &up], &[1., 30.]), vec![0, 1, 4]),
            (196, 0, of(&[&origin], &[1.]), vec![0]),
            (196, 1, of(&[&origin], &[1.]), vec![0, 2, 3]),
            (198, 0, of(&[&origin, &up], &[3., 1.]), vec![0, 1]),
            (198, 1, of(&[&origin, &up], &[3., 1.]), vec![0, 1, 4]),
            (
                202,
                0,
                [
                    of(&[&noted], &[0., 0., 0., 0., 1.]),
                    of(&[&leader, &leader], &[]),
                ]
                .concat(),
                none(),
            ),
            (206, 0, of(&[&noted, &leader], &[0., 0., 0.]), none()),
            (210, 0, vec![c(&noted), Param::Int(1), c(&leader)], vec![1]),
            (212, 0, note, vec![0]),
            (214, 2, arrow, vec![0]),
            (
                216,
                0,
                vec![
                    c(&noted),
                    c(&leader),
                    c(&leader),
                    Param::Int(0),
                    Param::Int(0),
                ],
                none(),
            ),
            (222, 0, of(&[&noted, &leader], &[0., 0.]), none()),
            (222, 1, of(&[&noted, &leader], &[0., 0., 0.]), none()),
            (308, 0, part, vec![2, 3]),
            (
                402,
                7,
                [ints(&[2]), sides[..2].to_vec()].concat(),
                vec![0, 1, 2],
            ),
            (
                408,
                0,
                [vec![c(&figure)], reals(&[1., 2., 3., 1.])].concat(),
                vec![0],
            ),
        ];
        // The reference directions come after the radii.
        for (kind, form, params, _) in &mut list {
            match (*kind, *form) {
                (192 | 194 | 198, 1) => params.push(along.clone()),
                (196, 1) => params.extend([up.clone(), along.clone()]),
                (202, 0) => {
                    let leaders = params.split_off(6);
                    params.truncate(1);
                    params.extend(ints(&[0, 0]));
                    params.extend(reals(&[0., 0., 1.]));
                    params.extend(leaders);
                }
                (206, 0) => params.insert(2, Param::Int(0)),
                (222, 1) => params[4] = Param::Int(0),
                _ => {}
            }
        }
        let mut out = Vec::new();
        for (kind, form, params, needs) in list {
            let mut entities = m.0.clone();
            let mut at = entities.len();
            entities.push(Entity::new(kind, form, params));
            // A definition and a boundary are read through what uses them.
            let user = match kind {
                141 => Some((143, vec![c(&sheet)])),
                142 => Some((144, vec![c(&sheet)])),
                308 => Some((408, vec![])),
                _ => None,
            };
            if let Some((kind, _)) = user {
                entities[at].status.subordinate = 1;
                let this = Param::Ptr(at);
                let params = match kind {
                    143 => vec![Param::Int(0), c(&sheet), Param::Int(1), this],
                    144 => vec![c(&sheet), Param::Int(1), Param::Int(0), this],
                    _ => [vec![this], reals(&[0., 0., 0., 1.])].concat(),
                };
                entities.push(Entity::new(kind, 0, params));
            }
            // Something that can always be read stands beside it.
            entities.push(Entity::new(116, 0, reals(&[9., 9., 9.])));
            let f = IgesFile {
                entities,
                ..IgesFile::default()
            };
            let (f, _) = parse(f.write().as_bytes()).unwrap();
            at = at.min(f.entities.len());
            out.push((format!("{kind} form {form}"), f, at, needs));
        }
        // A matrix, and the entities of a solid: of each type the first.
        let mut entities = vec![
            Entity::new(110, 0, reals(&[0., 0., 0., 1., 0., 0.])),
            Entity::new(
                124,
                0,
                reals(&[0., -1., 0., 5., 1., 0., 0., 6., 0., 0., 1., 7.]),
            ),
            Entity::new(116, 0, reals(&[9., 9., 9.])),
        ];
        entities[0].transform = Some(1);
        let f = IgesFile {
            entities,
            ..IgesFile::default()
        };
        out.push(("124".into(), f, 1, Vec::new()));
        let mut u = Universe::new("Box", Some(AtfUnit::Millimeter), false);
        let root = u.root();
        let body = Box::new(bodies().remove(0).1);
        u.add_child(
            root,
            AtfNode::new("Box", AtfData::Brep { body, solid: true }),
        );
        let (mut f, _) = parse(write_with(&u, &IgesConsumerOptions::default()).as_bytes()).unwrap();
        f.entities.push(Entity::new(116, 0, reals(&[9., 9., 9.])));
        for kind in [186, 502, 504, 508, 510, 514] {
            let at = f.entities.iter().position(|e| e.kind == kind).unwrap();
            let e = &f.entities[at];
            let needs = (0..fields(e).unwrap().unwrap().len())
                .filter(|&k| match kind {
                    186 | 502 => k == 0,
                    504 => true,
                    508 => k == 0 || matches!((k - 1) % 5, 1 | 2),
                    510 => k != 2,
                    _ => k == 0 || k % 2 == 1,
                })
                .collect();
            out.push((kind.to_string(), f.clone(), at, needs));
        }
        for (name, f, at, needs) in &out {
            let all = fields(&f.entities[*at]).unwrap().unwrap();
            let named: Vec<usize> = (0..all.len())
                .filter(|&k| all[k].kind != Kind::Text && all[k].blank.is_none())
                .collect();
            // The count of holes is needed here because there is one.
            let needs: Vec<usize> = needs
                .iter()
                .copied()
                .filter(|&k| !name.starts_with("144") || k != 2)
                .collect();
            assert_eq!(named, needs, "{name}");
        }
        out
    }

    /// Every value of every type of entity, left blank, left out with all that follow it,
    /// and made unreadable. What has a default is read as if it were written out; what
    /// nothing is defined without, and what cannot be read, is reported as lost.
    #[test]
    fn blank_and_missing_values_take_their_defaults_and_unreadable_ones_are_lost() {
        use super::super::read::{Kind, fields};
        let run = |f: &IgesFile| {
            let mut ev = EventManager::default();
            let options = IgesProducerOptions::default();
            let back = read(f.write().as_bytes(), "t", &options, &mut ev);
            let lost: Vec<String> = ev
                .events()
                .iter()
                .filter(|e| e.severity == Severity::Error)
                .map(|e| e.message.clone())
                .collect();
            (back.map_err(|e| e.detail), lost)
        };
        for (name, f, at, needs) in one_of_each() {
            let whole = run(&f);
            let bare = ["190", "192", "194"].iter().any(|k| name.starts_with(k));
            assert!(bare || whole.1.is_empty(), "{name}: {:?}", whole.1);
            let of = fields(&f.entities[at]).unwrap().unwrap();
            let named = format!("entity {} (type {})", 2 * at + 1, f.entities[at].kind);
            let with = |change: &dyn Fn(&mut Vec<Param>)| {
                let mut f = f.clone();
                change(&mut f.entities[at].params);
                run(&f)
            };
            let standing = |k: usize| match (of[k].kind, of[k].blank.unwrap_or(0.0)) {
                (Kind::Real, v) => Param::Real(v),
                (Kind::Text, _) => Param::Null,
                #[allow(clippy::cast_possible_truncation)]
                (_, v) => Param::Int(v as i64),
            };
            for k in 0..of.len() {
                let text = of[k].kind == Kind::Text;
                // A long list repeats its first members.
                if k > 8 && k + 2 < of.len() {
                    continue;
                }
                if !text {
                    {
                        let wrong = "1.2.3";
                        let (_, lost) = with(&|p| p[k] = Param::Str(wrong.into()));
                        assert!(
                            lost.iter().any(|m| m.starts_with(&named)),
                            "{name} {k}: {lost:?}"
                        );
                    }
                }
                let blank = with(&|p| p[k] = Param::Null);
                if needs.contains(&k) {
                    assert!(
                        blank.1.iter().any(|m| m.starts_with(&named)),
                        "{name} {k}: {:?}",
                        blank.1
                    );
                } else {
                    let said = with(&|p| p[k] = standing(k));
                    assert_eq!(blank, said, "{name} {k}");
                }
                let short = with(&|p| p.truncate(k));
                // A trimmed surface that ends after its surface is the whole of it.
                let untrimmed = name.starts_with("144") && k == 1;
                let stands =
                    untrimmed || (k..of.len()).all(|j| of[j].may_end && !needs.contains(&j));
                if stands {
                    let said = with(&|p| {
                        p.truncate(k);
                        if untrimmed {
                            p.extend([0, 0, 0].map(Param::Int));
                        } else {
                            p.extend((k..of.len()).map(standing));
                        }
                    });
                    assert_eq!(short, said, "{name} from {k}");
                } else {
                    assert!(
                        short.1.iter().any(|m| m.starts_with(&named)),
                        "{name} from {k}: {:?}",
                        short.1
                    );
                }
            }
        }
    }

    /// A trimmed sheet whose number of holes is 1.5 is lost, not read without its hole.
    #[test]
    fn a_fractional_boundary_count_does_not_fill_a_hole() {
        let point = |x: f64, y: f64| [x, y, 0.0].map(Param::Real);
        let line = |a: [f64; 2], b: [f64; 2]| {
            Entity::new(110, 0, [point(a[0], a[1]), point(b[0], b[1])].concat())
        };
        let mut entities = vec![Entity::new(
            108,
            0,
            [0.0, 0.0, 1.0, 0.0, 0.0].map(Param::Real).to_vec(),
        )];
        let mut boundary = |s: f64| {
            let first = entities.len();
            // A hole, of negative size here, runs the other way round.
            let t = s.abs();
            let c = [[-t, -s], [t, -s], [t, s], [-t, s]];
            for k in 0..4 {
                entities.push(line(c[k], c[(k + 1) % 4]));
            }
            let mut members = vec![Param::Int(4)];
            members.extend((first..first + 4).map(Param::Ptr));
            entities.push(Entity::new(102, 0, members));
            let curve = entities.len() - 1;
            entities.push(Entity::new(
                142,
                0,
                vec![
                    Param::Int(1),
                    Param::Ptr(0),
                    Param::Int(0),
                    Param::Ptr(curve),
                    Param::Int(2),
                ],
            ));
            entities.len() - 1
        };
        let (outer, inner) = (boundary(10.0), boundary(-4.0));
        entities[0].params[4] = Param::Int(0);
        for e in &mut entities {
            e.status.subordinate = 1;
        }
        entities.push(Entity::new(
            144,
            0,
            vec![
                Param::Ptr(0),
                Param::Int(1),
                Param::Int(1),
                Param::Ptr(outer),
                Param::Ptr(inner),
            ],
        ));
        let mut f = super::super::file::IgesFile {
            entities,
            ..Default::default()
        };
        f.global.unit_flag = 10;
        let options = IgesProducerOptions::default();
        let mut ev = EventManager::default();
        let back = read(f.write().as_bytes(), "t", &options, &mut ev);
        assert!(ev.events().is_empty(), "{:?}", ev.events());
        let back = back.unwrap();
        assert!((area(breps(&back)[0].1) - (400.0 - 64.0)).abs() < 1e-6);
        f.entities.last_mut().unwrap().params[2] = Param::Real(1.5);
        let mut ev = EventManager::default();
        assert!(read(f.write().as_bytes(), "t", &options, &mut ev).is_err());
        assert!(ev.events().iter().any(|e| e.severity == Severity::Error
            && e.message.contains("type 144")
            && e.message.contains("no count")));
    }

    /// Text where a number belongs, in a surface's coordinates and in a matrix.
    #[test]
    fn text_in_place_of_a_number_loses_the_entity() {
        let text = write_with(
            &universe(AtfUnit::Millimeter, true),
            &IgesConsumerOptions::default(),
        );
        let (whole, _) = parse(text.as_bytes()).unwrap();
        let lost = |f: &super::super::file::IgesFile| {
            let mut ev = EventManager::default();
            let options = IgesProducerOptions::default();
            let back = read(f.write().as_bytes(), "t", &options, &mut ev).unwrap();
            let lost: Vec<String> = ev
                .events()
                .iter()
                .filter(|e| e.severity == Severity::Error)
                .map(|e| e.message.clone())
                .collect();
            (breps(&back).len(), lost)
        };
        let (all, none) = lost(&whole);
        assert!(none.is_empty(), "{none:?}");
        let mut f = whole.clone();
        let surface = f.entities.iter_mut().find(|e| e.kind == 128).unwrap();
        let int = |k: usize| usize::try_from(surface.int(k).unwrap()).unwrap();
        let (k1, k2, m1, m2) = (int(0), int(1), int(2), int(3));
        let last = 9 + (k1 + m1 + 2) + (k2 + m2 + 2) + 4 * (k1 + 1) * (k2 + 1) - 1;
        surface.params[last] = Param::Str("abc".into());
        let (_, lines) = lost(&f);
        assert!(lines[0].contains("type 128") && lines[0].contains("not a number"));
        assert!(
            lines.len() > 1,
            "what uses the surface is lost, too: {lines:?}"
        );
        // An entity placed by a matrix that cannot be read is not put anywhere.
        let mut f = whole;
        let solid = f.entities.iter().position(|e| e.kind == 186).unwrap();
        let mut matrix = vec![Param::Real(1.0); 12];
        matrix[3] = Param::Str("1.2.3".into());
        f.entities.push(Entity::new(124, 0, matrix));
        f.entities[solid].transform = Some(f.entities.len() - 1);
        let (rest, lines) = lost(&f);
        assert_eq!(rest, all - 1, "{lines:?}");
    }

    #[test]
    fn solids_round_trip_as_brep_objects_in_each_unit() {
        let originals = bodies();
        for unit in [AtfUnit::Millimeter, AtfUnit::Inch, AtfUnit::Centimeter] {
            let u = universe(unit, true);
            let text = write_with(&u, &IgesConsumerOptions::default());
            for l in text.lines() {
                assert_eq!(l.len(), 80);
            }
            let (f, _) = parse(text.as_bytes()).unwrap();
            assert_eq!(f.entities.iter().filter(|e| e.kind == 186).count(), 5);
            let back = read(
                text.as_bytes(),
                "t",
                &IgesProducerOptions::default(),
                &mut EventManager::default(),
            )
            .unwrap();
            assert_eq!(back.file.length_unit, Some(unit));
            let got = breps(&back);
            assert_eq!(got.len(), 5, "{unit:?}");
            for ((name, b, solid), (oname, ob)) in got.iter().zip(&originals) {
                assert_eq!(name, oname);
                assert!(solid);
                let (v0, v1) = (volume(ob), volume(b));
                assert!((v0 - v1).abs() < 2e-3 * v0, "{unit:?} {name}: {v0} {v1}");
            }
            // The style came back on the box.
            let bx = back.nodes().iter().find(|n| n.name == "Box").unwrap();
            let st = bx.style.unwrap();
            assert!(
                matches!(&back.node(st).data, AtfData::RenderStyle(r) if r.color.r == 255 && r.color.g == 0)
            );
            assert_eq!(back.node(st).name, "Red paint");
        }
    }

    #[test]
    fn analytic_faces_and_surface_outputs() {
        let originals = bodies();
        let u = universe(AtfUnit::Millimeter, true);
        // Analytic face entities in the B-rep objects.
        let o = IgesConsumerOptions {
            solid_face_type: 1,
            ..IgesConsumerOptions::default()
        };
        let text = write_with(&u, &o);
        let (f, _) = parse(text.as_bytes()).unwrap();
        for k in [190, 192, 194, 196, 198] {
            assert!(f.entities.iter().any(|e| e.kind == k), "{k}");
        }
        let back = read(
            text.as_bytes(),
            "t",
            &IgesProducerOptions::default(),
            &mut EventManager::default(),
        )
        .unwrap();
        for ((name, b, _), (_, ob)) in breps(&back).iter().zip(&originals) {
            let (v0, v1) = (volume(ob), volume(b));
            assert!((v0 - v1).abs() < 2e-3 * v0, "analytic {name}: {v0} {v1}");
        }
        // Solids as bounded surfaces in a group, and as trimmed surfaces.
        for (out, kind) in [(0, 143), (1, 144)] {
            let o = IgesConsumerOptions {
                solid_output_type: 0,
                surface_output_type: out,
                ..IgesConsumerOptions::default()
            };
            let text = write_with(&u, &o);
            let (f, _) = parse(text.as_bytes()).unwrap();
            assert_eq!(
                f.entities
                    .iter()
                    .filter(|e| e.kind == 402 && e.form == 7)
                    .count(),
                5
            );
            let faces = f.entities.iter().filter(|e| e.kind == kind).count();
            assert!(faces >= 5 + 6, "{kind}: {faces}");
            if kind == 144 {
                // Parameter-space curves: dependent, use flag 05.
                assert!(
                    f.entities.iter().any(|e| e.kind == 126
                        && e.status.use_flag == 5
                        && e.status.subordinate == 1)
                );
            }
            let mut ev = EventManager::default();
            let back = read(
                text.as_bytes(),
                "t",
                &IgesProducerOptions::default(),
                &mut ev,
            )
            .unwrap();
            assert!(ev.events().is_empty(), "{kind}: {:?}", ev.events());
            let sheets = breps(&back);
            assert_eq!(
                sheets.len(),
                faces,
                "{kind}: {:?}",
                sheets.iter().map(|(n, _, _)| *n).collect::<Vec<_>>()
            );
            assert!(sheets.iter().all(|(_, _, solid)| !solid));
            // Each original's surface area is the sum over its faces.
            let total: f64 = sheets.iter().map(|(_, b, _)| area(b)).sum();
            let want: f64 = originals.iter().map(|(_, b)| area(b)).sum();
            assert!((total - want).abs() < 3e-3 * want, "{kind}: {total} {want}");
        }
        // Wireframe: the edges as free curves.
        let o = IgesConsumerOptions {
            solid_output_type: 2,
            ..IgesConsumerOptions::default()
        };
        let text = write_with(&u, &o);
        let back = read(
            text.as_bytes(),
            "t",
            &IgesProducerOptions::default(),
            &mut EventManager::default(),
        )
        .unwrap();
        assert!(breps(&back).is_empty());
        let curves = back
            .nodes()
            .iter()
            .filter(|n| matches!(n.data, AtfData::Curve(_)))
            .count();
        // 12 box edges, the two circles of the cylinder and of the cone (the kernel's
        // side faces have no seam edge), the sphere's and torus's none.
        assert_eq!(curves, 12 + 2 + 2);
    }

    #[test]
    fn assemblies_names_hidden_curves_and_sets() {
        let m = TemporaryBRepManager::get();
        let mut u = Universe::new("Asm", Some(AtfUnit::Millimeter), true);
        let part = u.add(AtfNode::new("Ball", AtfData::Part { children: vec![] }));
        let mut hidden = AtfNode::new(
            "Hidden ball",
            AtfData::Brep {
                body: Box::new(m.create_sphere(Point3::new(0.0, 0.0, 0.0), 1.0).unwrap()),
                solid: true,
            },
        );
        hidden.visible = false;
        u.add_child(part, hidden);
        let line = cw_geom::Line3D::create(Point3::new(0.0, 0.0, 0.0), Point3::new(1.0, 1.0, 0.0))
            .unwrap();
        u.add_child(
            part,
            AtfNode::new("Diagonal", AtfData::Curve(cw_geom::Curve3D::Line(line))),
        );
        let set = u.add_child(
            part,
            AtfNode::new("Marks", AtfData::GeometricSet { children: vec![] }),
        );
        u.add_child(
            set,
            AtfNode::new("Mark", AtfData::Point(Point3::new(1.0, 2.0, 3.0))),
        );
        let root = u.root();
        for (k, x) in [0.0, 5.0].iter().enumerate() {
            let mut t = Matrix4::IDENTITY;
            t.m[0][3] = *x;
            u.add_child(
                root,
                AtfNode::new(
                    format!("Ball:{}", k + 1),
                    AtfData::Instance {
                        target: part,
                        transform: t,
                    },
                ),
            );
        }
        let text = write_with(&u, &IgesConsumerOptions::default());
        let (f, _) = parse(text.as_bytes()).unwrap();
        assert_eq!(f.entities.iter().filter(|e| e.kind == 308).count(), 1);
        assert_eq!(f.entities.iter().filter(|e| e.kind == 408).count(), 2);
        assert!(
            f.entities
                .iter()
                .any(|e| e.kind == 186 && e.status.blank == 1)
        );
        // One name entity per distinct name.
        let names: Vec<&str> = f
            .entities
            .iter()
            .filter(|e| e.kind == 406 && e.form == 15)
            .filter_map(|e| match e.p(1) {
                Some(crate::formats::iges::file::Param::Str(s)) => Some(s.as_str()),
                _ => None,
            })
            .collect();
        let mut dedup = names.clone();
        dedup.sort_unstable();
        dedup.dedup();
        assert_eq!(names.len(), dedup.len());
        let back = read(
            text.as_bytes(),
            "asm",
            &IgesProducerOptions::default(),
            &mut EventManager::default(),
        )
        .unwrap();
        assert!(back.is_assembly());
        let occ = back.occurrences();
        // Two placed balls, two curves and two set members (the root's own part is empty).
        let balls: Vec<_> = occ
            .iter()
            .filter(|o| matches!(back.node(o.node).data, AtfData::Brep { .. }))
            .collect();
        assert_eq!(balls.len(), 2);
        assert!(balls.iter().all(|o| !back.node(o.node).visible));
        let xs: Vec<f64> = balls.iter().map(|o| o.world.m[0][3]).collect();
        assert!(xs.contains(&0.0) && xs.iter().any(|x| (x - 5.0).abs() < 1e-12));
        assert!(
            back.nodes()
                .iter()
                .any(|n| n.name == "Diagonal" && matches!(n.data, AtfData::Curve(_)))
        );
        let marks = back.nodes().iter().find(|n| n.name == "Marks").unwrap();
        let AtfData::GeometricSet { children } = &marks.data else {
            panic!("set")
        };
        assert_eq!(children.len(), 1);
        assert!(
            matches!(back.node(children[0]).data, AtfData::Point(p) if p.distance_to(Point3::new(1.0, 2.0, 3.0)) < 1e-12)
        );
    }

    #[test]
    fn drawing_dimensions_keep_their_paths_and_planes() {
        use crate::atf::extension::ExtensionData;
        use crate::ext::dwg_iges::{CopiousPair, Dimension, Leader, Planar};
        let mut out = IgesConsumerOptions {
            want_dwg_drawing: Some(Default::default()),
            ..Default::default()
        };
        let input = IgesProducerOptions {
            want_iges_drawing: Some(Default::default()),
            ..Default::default()
        };
        let mut frame = cw_math::Matrix4::IDENTITY;
        frame.m[0][3] = 4.;
        let arrow = Leader {
            path: CopiousPair {
                planar: Planar {
                    form: 1,
                    plane: frame,
                    ..Default::default()
                },
                z: 2.,
                points: vec![[1., 2.], [3., 2.]],
            },
            tip: [0., 1.],
            height: 0.2,
            width: 0.1,
        };
        for (kind, form, count) in [
            (202, 0, 2),
            (206, 0, 2),
            (210, 0, 3),
            (216, 0, 2),
            (222, 0, 1),
            (222, 1, 2),
            (214, 1, 1),
        ] {
            let mut u = Universe::new("Drawing", Some(AtfUnit::Millimeter), false);
            let mut n = AtfNode::new(
                "Measure",
                AtfData::AnnotationCallout {
                    text: if kind == 214 {
                        String::new()
                    } else {
                        "10".into()
                    },
                    position: Point3::new(1., 2., 3.),
                },
            );
            if kind != 214 {
                let d = Dimension {
                    kind,
                    point: [2., 3.],
                    radius: 4.,
                    planar: Planar {
                        form,
                        plane: frame,
                        ..Default::default()
                    },
                };
                n.extensions.push(d.to_content());
            }
            for j in 0..count {
                let mut l = arrow.clone();
                l.tip[0] = f64::from(j);
                n.extensions.push(l.to_content());
            }
            if matches!(kind, 202 | 216) {
                n.extensions.push(CopiousPair::default().to_content());
                let mut line = arrow.path.clone();
                line.planar.form = 40;
                n.extensions.push(line.to_content());
            }
            u.add_child(u.root(), n);
            for _ in 0..2 {
                let data = write_with(&u, &out);
                let mut file = parse(data.as_bytes()).unwrap().0;
                let e = file.entities.iter().find(|e| e.kind == kind).unwrap();
                assert_eq!(e.form, form);
                if kind == 216 {
                    assert_eq!(e.int(3), Some(0));
                    assert!(e.int(4).unwrap() > 0);
                }
                if kind == 202 {
                    assert_eq!(e.real(5), Some(40.));
                }
                u = read(
                    data.as_bytes(),
                    "Drawing",
                    &input,
                    &mut EventManager::default(),
                )
                .unwrap();
                let node = u.nodes().iter().find(|n| n.name == "Measure").unwrap();
                let leaders: Vec<_> = node
                    .extensions
                    .iter()
                    .filter(|e| e.is(Leader::TYPE_ID))
                    .map(|e| Leader::from_content(e).unwrap())
                    .collect();
                assert_eq!(leaders.len(), count as usize);
                assert_eq!(leaders[0].path.points, arrow.path.points);
                assert_eq!(leaders[0].path.planar.plane, frame);
                assert_eq!(leaders.last().unwrap().tip, [f64::from(count - 1), 1.]);
                if kind == 214 {
                    file.entities
                        .iter_mut()
                        .find(|e| e.kind == 214)
                        .unwrap()
                        .params[0] = super::super::file::Param::Int(i64::MAX);
                    assert!(
                        read(
                            file.write().as_bytes(),
                            "Drawing",
                            &input,
                            &mut EventManager::default()
                        )
                        .is_err()
                    );
                }
            }
            if kind == 222 {
                out.want_dwg_drawing
                    .as_mut()
                    .unwrap()
                    .radius_dimension_mapping = false;
                let file = parse(write_with(&u, &out).as_bytes()).unwrap().0;
                assert!(!file.entities.iter().any(|e| matches!(e.kind, 214 | 222)));
                assert!(file.entities.iter().any(|e| e.kind == 212));
                out.want_dwg_drawing
                    .as_mut()
                    .unwrap()
                    .radius_dimension_mapping = true;
            }
        }
    }

    #[test]
    fn drawing_notes_and_groups_preserve_order_and_flags() {
        use crate::atf::extension::ExtensionData;
        use crate::ext::dwg_iges::{EntityFlags, Group};
        let mut u = Universe::new("Drawing", Some(AtfUnit::Centimeter), false);
        let mut g = AtfNode::new("Dimensions", AtfData::Group { members: vec![] });
        g.extensions.push(Group(15).to_content());
        let group = u.add_child(u.root(), g);
        let mut p = AtfNode::new("Center", AtfData::Point(Point3::ORIGIN));
        p.extensions.push(
            EntityFlags {
                usage: 4,
                hierarchy: 2,
                subordinate: 0,
            }
            .to_content(),
        );
        let center = u.add_child(u.root(), p);
        let label = u.add_child(
            u.root(),
            AtfNode::new(
                "Note",
                AtfData::AnnotationCallout {
                    text: "Drill".into(),
                    position: Point3::new(1., 2., 0.),
                },
            ),
        );
        u.node_mut(group).data = AtfData::Group {
            members: vec![label, center],
        };
        let mut out = IgesConsumerOptions {
            want_dwg_drawing: Some(Default::default()),
            ..Default::default()
        };
        let opts = IgesProducerOptions {
            want_iges_drawing: Some(Default::default()),
            ..Default::default()
        };
        for _ in 0..2 {
            let data = write_with(&u, &out);
            let f = parse(data.as_bytes()).unwrap().0;
            let g = f.entities.iter().find(|e| e.kind == 402).unwrap();
            assert_eq!((g.form, g.int(0)), (15, Some(2)));
            let p = f.entities.iter().find(|e| e.kind == 116).unwrap();
            assert_eq!(
                (p.status.use_flag, p.status.hierarchy, p.status.subordinate),
                (4, 2, 2)
            );
            u = read(
                data.as_bytes(),
                "Drawing",
                &opts,
                &mut EventManager::default(),
            )
            .unwrap();
            let ids = u
                .nodes()
                .iter()
                .find_map(|n| match &n.data {
                    AtfData::Group { members } => Some(members),
                    _ => None,
                })
                .unwrap();
            assert_eq!(u.node(ids[0]).name, "Note");
            assert_eq!(u.node(ids[1]).name, "Center");
        }
        out.want_dwg_drawing.as_mut().unwrap().group_mapping = 0;
        let data = write_with(&u, &out);
        let f = parse(data.as_bytes()).unwrap().0;
        assert!(f.entities.iter().all(|e| e.kind != 402));
        assert_eq!(
            f.entities
                .iter()
                .filter(|e| matches!(e.kind, 116 | 212) && e.status.subordinate == 0)
                .count(),
            2
        );
    }

    #[test]
    fn drawing_notes_keep_lines_and_scaled_anchor_only_in_drawing_mode() {
        use crate::options::DwgIgesDrawingOptions;
        let mut u = Universe::new("Notes", Some(AtfUnit::Millimeter), false);
        let anchor = Point3::new(-1.5, 2., 0.25);
        let lines = "First, line;  \n\nØ 12 ± 0.2  repeated across a record boundary with a final diameter Ø 12";
        u.add_child(
            u.root(),
            AtfNode::new(
                "Label",
                AtfData::AnnotationCallout {
                    text: lines.into(),
                    position: anchor,
                },
            ),
        );
        let disabled = write_with(&u, &IgesConsumerOptions::default());
        assert!(
            !parse(disabled.as_bytes())
                .unwrap()
                .0
                .entities
                .iter()
                .any(|e| e.kind == 212)
        );
        let opts = IgesConsumerOptions {
            want_dwg_drawing: Some(DwgIgesDrawingOptions {
                default_text_font: 3,
                ..Default::default()
            }),
            ..Default::default()
        };
        let data = write_with(&u, &opts);
        let f = parse(data.as_bytes()).unwrap().0;
        let note = f.entities.iter().find(|e| e.kind == 212).unwrap();
        assert_eq!(note.int(0), Some(3));
        assert_eq!(note.int(4), Some(3));
        assert_eq!(note.real(9), Some(-15.));
        let input = IgesProducerOptions {
            want_iges_drawing: Some(Default::default()),
            ..Default::default()
        };
        let back = read(
            data.as_bytes(),
            "Notes",
            &input,
            &mut EventManager::default(),
        )
        .unwrap();
        assert!(back.nodes().iter().any(|n|matches!(&n.data,AtfData::AnnotationCallout{text,position} if text==lines && position.distance_to(anchor)<1e-10)));
    }

    #[test]
    fn consumer_run_and_reader_errors() {
        let dir = std::env::temp_dir().join(format!("cw-iges-run-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let path = dir.join("p.igs");
        let mut c = IgesConsumer::new(&path, IgesConsumerOptions::default())
            .with_stamp(crate::clock::at_offset(1_766_400_000, 3600));
        let mut p = Once(Some(universe(AtfUnit::Millimeter, true)));
        let mut proc = TranslationProcessor::new(
            HostProductInfo::new("t"),
            &mut p,
            &mut c,
            ProcessorOptions::default(),
        );
        assert!(proc.process());
        drop(proc);
        let text = std::fs::read_to_string(&path).unwrap();
        assert!(text.contains("15H20251222.114000"));
        let mut prod = IgesProducer::new(&path, IgesProducerOptions::default());
        assert_eq!(
            breps(&prod.load_universe(&mut EventManager::default()).unwrap()).len(),
            5
        );
        // No global section: an invalid file; nothing readable: an empty file.
        let err = read(
            b"not iges",
            "x",
            &IgesProducerOptions::default(),
            &mut EventManager::default(),
        )
        .unwrap_err();
        assert_eq!(
            err.kind,
            crate::error::ErrorKind::File(FileErrorCode::InvalidFile)
        );
        let empty = crate::formats::iges::file::IgesFile::default().write();
        let err = read(
            empty.as_bytes(),
            "x",
            &IgesProducerOptions::default(),
            &mut EventManager::default(),
        )
        .unwrap_err();
        assert_eq!(
            err.kind,
            crate::error::ErrorKind::File(FileErrorCode::EmptyFile)
        );
        std::fs::remove_dir_all(&dir).unwrap();
    }
}
