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
    use crate::formats::iges::file::{Entity, Param, parse};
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

    /// Every count, index, flag and pointer of the entities a file is made of, changed to a
    /// value that is none, costs the entity; so does a missing last value.
    #[test]
    fn no_count_or_pointer_that_cannot_be_read_becomes_zero() {
        use super::super::read::{Use, flaw, uses};
        for solids in [true, false] {
            let mut u = universe(AtfUnit::Millimeter, solids);
            let mut o = IgesConsumerOptions::default();
            for kind in [143, 144] {
                if !solids {
                    o.sheet_face_type = kind;
                }
                let (f, _) = parse(write_with(&u, &o).as_bytes()).unwrap();
                let count = f.entities.len();
                for e in &f.entities {
                    assert_eq!(flaw(e, count), None, "{e:?}");
                    let Some(uses) = uses(e).unwrap() else {
                        continue;
                    };
                    for (k, of) in uses.iter().enumerate() {
                        let wrong: &[Param] = match of {
                            Use::Text => &[],
                            Use::Real => &[Param::Str("x".into())],
                            Use::Int => &[Param::Real(1.5), Param::Str("x".into())],
                            Use::Entity | Use::Member => {
                                &[Param::Real(1.5), Param::Int(2), Param::Int(999_999)]
                            }
                        };
                        for w in wrong {
                            let mut bad = e.clone();
                            bad.params[k] = w.clone();
                            assert!(flaw(&bad, count).is_some(), "{} {k} {w:?}", e.kind);
                        }
                    }
                    if !uses.is_empty() {
                        let mut short = e.clone();
                        short.params.truncate(uses.len() - 1);
                        assert!(flaw(&short, count).is_some(), "{}", e.kind);
                    }
                }
            }
            u.file.length_unit = Some(AtfUnit::Inch);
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
