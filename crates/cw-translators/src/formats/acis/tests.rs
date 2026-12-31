use std::f64::consts::PI;

use cw_brep::{BRepBody, OrientedBoundingBox3D, TemporaryBRepManager};
use cw_geom::{Circle3D, Curve3D, Cylinder, Line3D, Plane, Surface};
use cw_math::eval::CurveEvaluator;
use cw_math::{Point3, Vector3};

use super::layout::{SUBTYPE_TAG, Target};
use super::*;
use crate::atf::settings::TessellationSettings;
use crate::formats::exchange::face_walk;
use crate::tess::{mesh_volume, tessellate_body};
use cw_sab::acis::entities::form::{XCoedge, XEdge, XFace, XShell};
use cw_sab::acis::entities::geometry::{reversed_surface, surface_as_nurbs, trim_curve};

const DATE: &str = "Tue Dec 22 10:00:00 2026";

fn opts(version: i32) -> SaveOptions {
    SaveOptions {
        version,
        date: DATE.into(),
    }
}

fn volume(b: &BRepBody) -> f64 {
    let s = TessellationSettings {
        surface_tolerance: 1e-3,
        ..TessellationSettings::default()
    };
    mesh_volume(&tessellate_body(b, &s).unwrap())
}

fn unit_box() -> BRepBody {
    let obb = OrientedBoundingBox3D::create(
        Point3::new(1.0, 2.0, 3.0),
        Vector3::new(1.0, 0.0, 0.0),
        Vector3::new(0.0, 1.0, 0.0),
        2.0,
        3.0,
        4.0,
    )
    .unwrap();
    TemporaryBRepManager::get().create_box(&obb).unwrap()
}

fn circle(z: f64, r: f64) -> Curve3D {
    Curve3D::Circle(
        Circle3D::create_by_center(Point3::new(0.0, 0.0, z), Vector3::new(0.0, 0.0, 1.0), r)
            .unwrap(),
    )
}

/// A tube: a cylinder of radius 2 with a coaxial hole of radius 1, height 3.
fn tube() -> BRepBody {
    let h = 3.0;
    let vertices = vec![
        Point3::new(2.0, 0.0, 0.0),
        Point3::new(2.0, 0.0, h),
        Point3::new(1.0, 0.0, 0.0),
        Point3::new(1.0, 0.0, h),
    ];
    let closed = |c: Curve3D, v: usize| XEdge {
        curve: trim_curve(&c, vertices[v], vertices[v], true).unwrap(),
        start: v,
        end: v,
        degenerate: false,
        params: None,
        discontinuities: None,
    };
    let line = |a: usize, b: usize| XEdge {
        curve: Curve3D::Line(Line3D::create(vertices[a], vertices[b]).unwrap()),
        start: a,
        end: b,
        degenerate: false,
        params: None,
        discontinuities: None,
    };
    let edges = vec![
        closed(circle(0.0, 2.0), 0),
        closed(circle(h, 2.0), 1),
        closed(circle(0.0, 1.0), 2),
        closed(circle(h, 1.0), 3),
        line(0, 1),
        line(2, 3),
    ];
    let c = |edge: usize, forward: bool| XCoedge { edge, forward };
    let z = Vector3::new(0.0, 0.0, 1.0);
    let o = Point3::new(0.0, 0.0, 0.0);
    let faces = vec![
        XFace {
            surface: Surface::Plane(Plane::create(o, z * -1.0).unwrap()),
            same_sense: true,
            loops: vec![vec![c(0, false)], vec![c(2, true)]],
            blend: None,
        },
        XFace {
            surface: Surface::Plane(Plane::create(Point3::new(0.0, 0.0, h), z).unwrap()),
            same_sense: true,
            loops: vec![vec![c(1, true)], vec![c(3, false)]],
            blend: None,
        },
        XFace {
            surface: Surface::Cylinder(Cylinder::create(o, z, 2.0).unwrap()),
            same_sense: true,
            loops: vec![vec![c(0, true), c(4, true), c(1, false), c(4, false)]],
            blend: None,
        },
        XFace {
            surface: Surface::Cylinder(Cylinder::create(o, z, 1.0).unwrap()),
            same_sense: false,
            loops: vec![vec![c(2, false), c(5, true), c(3, true), c(5, false)]],
            blend: None,
        },
    ];
    let x = XBody {
        wires: Vec::new(),
        vertices,
        edges,
        lumps: vec![vec![XShell {
            faces,
            closed: true,
        }]],
    };
    to_body(&x).unwrap()
}

/// A cylinder whose side is the exact NURBS form of the cylinder and whose circular edges
/// are NURBS curves.
fn nurbs_cylinder() -> BRepBody {
    let m = TemporaryBRepManager::get();
    let cyl = m
        .create_cylinder_or_cone(
            Point3::new(0.0, 0.0, 0.0),
            1.5,
            Point3::new(0.0, 0.0, 2.0),
            1.5,
        )
        .unwrap();
    let mut x = from_body(&cyl).unwrap();
    for e in &mut x.edges {
        if let Curve3D::Circle(c) = &e.curve {
            let n = Curve3D::Nurbs(c.as_nurbs_curve().unwrap());
            let (a, b) = (x.vertices[e.start], x.vertices[e.end]);
            e.curve = trim_curve(&n, a, b, e.start == e.end).unwrap();
        }
    }
    let probe = x.clone();
    for f in x
        .lumps
        .iter_mut()
        .flatten()
        .flat_map(|s| s.faces.iter_mut())
    {
        if matches!(f.surface, Surface::Cylinder(_)) {
            let pts = probe.face_points(f);
            f.surface = Surface::Nurbs(surface_as_nurbs(&f.surface, &pts, false).unwrap());
        }
    }
    to_body(&x).unwrap()
}

fn shapes() -> Vec<(&'static str, BRepBody)> {
    let m = TemporaryBRepManager::get();
    vec![
        ("box", unit_box()),
        ("tube", tube()),
        (
            "sphere",
            m.create_sphere(Point3::new(1.0, -2.0, 0.5), 1.25).unwrap(),
        ),
        (
            "cone",
            m.create_cylinder_or_cone(
                Point3::new(0.0, 0.0, 0.0),
                2.0,
                Point3::new(0.0, 0.0, 3.0),
                0.0,
            )
            .unwrap(),
        ),
        (
            "frustum",
            m.create_cylinder_or_cone(
                Point3::new(0.0, 1.0, 0.0),
                2.0,
                Point3::new(0.0, 1.0, 3.0),
                1.0,
            )
            .unwrap(),
        ),
        (
            "torus",
            m.create_torus(
                Point3::new(0.0, 0.0, 1.0),
                Vector3::new(0.0, 0.0, 1.0),
                3.0,
                1.0,
            )
            .unwrap(),
        ),
        ("nurbs", nurbs_cylinder()),
    ]
}

#[test]
fn round_trips_keep_faces_and_volume() {
    for (name, body) in shapes() {
        let v0 = volume(&body);
        assert!(v0 > 0.0, "{name}: {v0}");
        let faces = face_walk(&body).len();
        for version in [7, 232] {
            let o = opts(version);
            let text = sat_text(std::slice::from_ref(&body), &o).unwrap();
            let bin = sab_bytes(std::slice::from_ref(&body), &o).unwrap();
            for (form, data) in [("text", text.into_bytes()), ("binary", bin)] {
                let back =
                    read_bodies(&data).unwrap_or_else(|e| panic!("{name} {version} {form}: {e}"));
                assert_eq!(back.len(), 1, "{name} {version} {form}");
                assert_eq!(face_walk(&back[0]).len(), faces, "{name} {version} {form}");
                let v1 = volume(&back[0]);
                assert!(
                    (v0 - v1).abs() <= 2e-3 * v0,
                    "{name} {version} {form}: {v0} {v1}"
                );
            }
        }
    }
}

#[test]
fn known_volumes() {
    let t = volume(&tube());
    assert!((t - 9.0 * PI).abs() < 1e-2 * t, "{t}");
    let n = volume(&nurbs_cylinder());
    assert!((n - 4.5 * PI).abs() < 1e-2 * n, "{n}");
}

#[test]
fn header_lines() {
    let b = unit_box();
    let product = crate::formats::TOOLKIT;
    let line2 = format!(
        "{} {product} 20 ASM 232.8.1.65535 NT 24 {DATE} \n",
        product.len()
    );
    let line3 = "10 9.999999999999999547e-07 1.000000000000000036e-10 \n";
    let t = sat_text(std::slice::from_ref(&b), &opts(7)).unwrap();
    let expect = format!("700 0 1 0           \n{line2}{line3}body $-1 -1 $-1 $1 $-1 $-1 #\n");
    assert!(t.starts_with(&expect), "{t}");
    assert!(t.ends_with("#\nEnd-of-ACIS-data "));
    let t = sat_text(std::slice::from_ref(&b), &opts(232)).unwrap();
    let expect = format!(
        "23200 0 2 2           \n{line2}{line3}asmheader $-1 -1 @13 232.8.1.65535 #\nbody $-1 -1 $-1 $2 $-1 $-1 #\n"
    );
    assert!(t.starts_with(&expect), "{t}");
    assert!(t.ends_with("#\nEnd-of-ASM-data "));
    // Without a date the third string is empty.
    let none = SaveOptions {
        version: 7,
        date: String::new(),
    };
    let t = sat_text(std::slice::from_ref(&b), &none).unwrap();
    assert!(t.contains(" NT 0  \n"), "{t}");
}

#[test]
fn binary_signatures_and_markers() {
    let b = unit_box();
    for (v, magic, end) in [
        (7, &b"ACIS BinaryFile"[..], "ACIS"),
        (218, b"ACIS BinaryFile", "ASM"),
        (219, b"ASM BinaryFile4", "ASM"),
        (232, b"ASM BinaryFile4", "ASM"),
    ] {
        let d = sab_bytes(std::slice::from_ref(&b), &opts(v)).unwrap();
        assert_eq!(&d[..15], magic, "{v}");
        let tail = [
            &[0x0Eu8, 3][..],
            b"End",
            &[0x0E, 2],
            b"of",
            &[0x0E, end.len() as u8],
            end.as_bytes(),
            &[0x0D, 4],
            b"data",
        ]
        .concat();
        assert!(d.ends_with(&tail), "{v}");
        let header = decode(&d).unwrap().header;
        let t = Target::for_enum(v).unwrap();
        assert_eq!(header.version, t.header);
        assert_eq!(header.flags, t.flags());
        assert_eq!(header.entities, if v == 7 { 1 } else { 2 });
        assert_eq!(header.units, 10.0);
    }
}

#[test]
fn version_table() {
    let flags: Vec<(i32, i64, i64)> = [7, 218, 219, 220, 223, 224, 225, 226, 227, 228, 232]
        .iter()
        .map(|&v| {
            let t = Target::for_enum(v).unwrap();
            (v, t.header, t.flags())
        })
        .collect();
    assert_eq!(
        flags,
        [
            (7, 700, 0),
            (218, 21800, 12),
            (219, 21900, 8),
            (220, 22000, 4),
            (223, 22300, 4),
            (224, 22400, 2),
            (225, 22500, 6),
            (226, 22600, 4),
            (227, 22700, 4),
            (228, 22800, 2),
            (232, 23200, 2),
        ]
    );
    assert!(Target::for_enum(217).is_none());
    assert!(Target::for_enum(233).is_none());
    assert_eq!(
        Target::for_enum(7).unwrap().end_marker(),
        "End-of-ACIS-data"
    );
    assert_eq!(
        Target::for_enum(218).unwrap().end_marker(),
        "End-of-ASM-data"
    );
    // New geometry carries the current kernel's tag.
    assert_eq!(SUBTYPE_TAG, 23100);
}

#[test]
fn subtype_names_and_tags() {
    let b = nurbs_cylinder();
    let t7 = sat_text(std::slice::from_ref(&b), &opts(7)).unwrap();
    assert!(
        t7.contains("{ exactsur full nubs ") || t7.contains("{ exactsur full nurbs "),
        "{t7}"
    );
    assert!(t7.contains("{ exactcur full nurbs "), "{t7}");
    let t = sat_text(std::slice::from_ref(&b), &opts(232)).unwrap();
    assert!(
        t.contains("{ exact_spl_sur 23100 full nurbs 2 1 both "),
        "{t}"
    );
    assert!(t.contains("{ exact_int_cur 23100 full nurbs 2 "), "{t}");
    assert!(t.contains("UNEXTENDED UNEXTENDED } I I #"), "{t}");
}

#[test]
fn reals_print_as_the_kernel_prints_them() {
    for (v, s) in [
        (1.0, "1"),
        (0.0, "0"),
        (-0.0, "-0"),
        (10.0, "10"),
        (0.5, "0.5"),
        (1e-6, "9.999999999999999547e-07"),
        (1e-10, "1.000000000000000036e-10"),
        (123.456, "123.4560000000000031"),
        (0.0001, "0.0001000000000000000048"),
        (1e19, "1e+19"),
        (-2.5e-5, "-2.50000000000000012e-05"),
    ] {
        assert_eq!(text::real(v), s, "{v}");
    }
}

#[test]
fn ctime_layout() {
    let t = crate::clock::LocalTime {
        year: 2026,
        month: 12,
        day: 1,
        hour: 9,
        minute: 5,
        second: 7,
        offset: 0,
    };
    assert_eq!(ctime(&t), "Tue Dec  1 09:05:07 2026");
}

#[test]
fn reader_accepts_sequence_numbers_and_refuses_unknown_surfaces() {
    let b = unit_box();
    let t = sat_text(std::slice::from_ref(&b), &opts(7)).unwrap();
    // Number every record.
    let mut n = 0;
    let numbered: Vec<String> = t
        .lines()
        .enumerate()
        .map(|(i, l)| {
            if i >= 3 && l.ends_with('#') {
                n += 1;
                format!("-{} {l}", n - 1)
            } else {
                l.to_string()
            }
        })
        .collect();
    let back = read_bodies(numbered.join("\n").as_bytes()).unwrap();
    assert_eq!(face_walk(&back[0]).len(), 6);
    let odd = t.replacen("plane-surface", "mystery-surface", 1);
    let e = read_bodies(odd.as_bytes()).unwrap_err();
    assert_eq!(e.kind, crate::error::ErrorKind::Unsupported, "{e}");
    assert!(e.detail.contains("mystery-surface"), "{e}");
}

/// A cylinder of radius 2 and height 3 whose rims start half a turn from their circles'
/// reference direction, over parameters −π to π (as the kernel saves an extruded circle).
fn half_turn_cylinder() -> BRepBody {
    let h = 3.0;
    let z = Vector3::new(0.0, 0.0, 1.0);
    let x = Vector3::new(1.0, 0.0, 0.0);
    let circle = |height: f64| {
        Circle3D::create_with_reference(Point3::new(0.0, 0.0, height), z, x, 2.0)
            .unwrap()
            .with_range_start(-PI)
    };
    // The vertices sit where the circles evaluate at −π, a hair below the axis.
    let vertices: Vec<Point3> = [0.0, h]
        .iter()
        .map(|&height| circle(height).evaluate(-PI, 0).unwrap().point)
        .collect();
    let rim = |v: usize, height: f64| {
        let c = circle(height);
        XEdge {
            curve: trim_curve(&Curve3D::Circle(c), vertices[v], vertices[v], true).unwrap(),
            start: v,
            end: v,
            degenerate: false,
            params: None,
            discontinuities: None,
        }
    };
    let edges = vec![
        rim(0, 0.0),
        rim(1, h),
        XEdge {
            curve: Curve3D::Line(Line3D::create(vertices[0], vertices[1]).unwrap()),
            start: 0,
            end: 1,
            degenerate: false,
            params: None,
            discontinuities: None,
        },
    ];
    let c = |edge: usize, forward: bool| XCoedge { edge, forward };
    let o = Point3::new(0.0, 0.0, 0.0);
    let faces = vec![
        XFace {
            surface: Surface::Cylinder(Cylinder::create(o, z, 2.0).unwrap()),
            same_sense: true,
            loops: vec![vec![c(0, true), c(2, true), c(1, false), c(2, false)]],
            blend: None,
        },
        XFace {
            surface: Surface::Plane(Plane::create(Point3::new(0.0, 0.0, h), z).unwrap()),
            same_sense: true,
            loops: vec![vec![c(1, true)]],
            blend: None,
        },
        XFace {
            surface: Surface::Plane(Plane::create(o, z * -1.0).unwrap()),
            same_sense: true,
            loops: vec![vec![c(0, false)]],
            blend: None,
        },
    ];
    let x = XBody {
        wires: Vec::new(),
        vertices,
        edges,
        lumps: vec![vec![XShell {
            faces,
            closed: true,
        }]],
    };
    to_body(&x).unwrap()
}

/// A closed circular edge read back keeps its circle's reference direction and starts
/// its parameters at the edge's stored start, so the faceter sees the parameters the
/// kernel works in.
#[test]
fn closed_circles_keep_their_stored_parameters() {
    let body = half_turn_cylinder();
    for version in [7, 232] {
        let o = opts(version);
        let text = sat_text(std::slice::from_ref(&body), &o).unwrap();
        let bin = sab_bytes(std::slice::from_ref(&body), &o).unwrap();
        for (form, data) in [("text", text.into_bytes()), ("binary", bin)] {
            let back = read_bodies(&data).unwrap();
            let topo = back[0].topology();
            let mut circles = 0;
            for e in back[0].edges() {
                let e = topo.edge(e).unwrap();
                if let Some(Curve3D::Circle(c)) = &e.curve {
                    circles += 1;
                    let r = c.parameter_range();
                    assert!((r.start + PI).abs() < 1e-12, "{version} {form}: {r:?}");
                    let x = c.reference_vector();
                    assert!((x.x - 1.0).abs() < 1e-12 && x.y.abs() < 1e-12, "{x:?}");
                }
            }
            assert_eq!(circles, 2, "{version} {form}");
        }
    }
}

/// A reversed plane keeps its second direction and turns its first: the parameters the
/// kernel works a reversed face in.
#[test]
fn a_reversed_plane_turns_its_first_direction() {
    let p = Plane::create(Point3::new(0.0, 0.0, 0.0), Vector3::new(0.0, 0.0, 1.0)).unwrap();
    let Surface::Plane(r) = reversed_surface(&Surface::Plane(p), &[]).unwrap() else {
        panic!("a plane");
    };
    assert!((r.u_direction() + p.u_direction()).length() < 1e-15);
    assert!((r.v_direction() - p.v_direction()).length() < 1e-15);
    assert!((r.normal() + p.normal()).length() < 1e-15);
}

/// A sphere turned off the world axes keeps its own axes through a save and a read, in text
/// and binary: the faceter lays its latitude and longitude lines on them.
#[test]
fn a_sphere_keeps_its_axes() {
    let mut body = TemporaryBRepManager::get()
        .create_sphere(Point3::new(1.0, 2.0, -1.0), 0.5)
        .unwrap();
    let turn = cw_math::Matrix4::rotation_about_axis(1.1, Vector3::new(1.0, -2.0, 0.5));
    TemporaryBRepManager::get()
        .transform(Some(&mut body), Some(turn))
        .unwrap();
    let axes = |b: &BRepBody| {
        let topo = b.topology();
        let spheres: Vec<(Vector3, Vector3, bool)> = b
            .faces()
            .into_iter()
            .filter_map(|f| match &topo.face(f).unwrap().surface {
                Surface::Sphere(s) => {
                    Some((s.pole(), s.reference_direction(), s.longitude_reversed()))
                }
                _ => None,
            })
            .collect();
        assert_eq!(spheres.len(), 1);
        spheres[0]
    };
    let (pole, reference, reversed) = axes(&body);
    assert!(
        (pole - Vector3::new(0.0, 0.0, 1.0)).length() > 0.1,
        "{pole:?}"
    );
    assert!(!reversed);
    for version in [7, 232] {
        let o = opts(version);
        let text = sat_text(std::slice::from_ref(&body), &o).unwrap();
        let bin = sab_bytes(std::slice::from_ref(&body), &o).unwrap();
        for (form, data) in [("text", text.into_bytes()), ("binary", bin)] {
            let back = read_bodies(&data).unwrap();
            let (p, r, rev) = axes(&back[0]);
            assert!((p - pole).length() < 1e-12, "{version} {form}: {p:?}");
            assert!((r - reference).length() < 1e-12, "{version} {form}: {r:?}");
            assert!(!rev, "{version} {form}");
        }
    }
}

/// A body saved with its modelling history carries the writing kernel's version where the
/// units go (80 for kernel 232.8): it is read in centimetres like any other stored body. A
/// history header with some other units value is still read in those units.
#[test]
fn a_history_header_does_not_rescale_the_body() {
    let b = unit_box();
    let t = sat_text(std::slice::from_ref(&b), &opts(232)).unwrap();
    let units = "\n10 9.999999999999999547e-07";
    assert!(t.starts_with("23200 0 2 2 ") && t.contains(units), "{t}");
    let with = |flags: &str, value: &str| {
        let s = t
            .replacen("23200 0 2 2 ", &format!("23200 0 2 {flags} "), 1)
            .replacen(units, &format!("\n{value} 9.999999999999999547e-07"), 1);
        let back = read_bodies(s.as_bytes()).unwrap();
        let bb = back[0].bounding_box();
        (bb.min, bb.max)
    };
    let (min, max) = with("2", "10");
    let (hmin, hmax) = with("3", "80");
    assert!(hmin.distance_to(min) < 1e-12 && hmax.distance_to(max) < 1e-12);
    // A value that is no unit leaves the coordinates as they are.
    for none in ["NaN", "0", "-1", "inf", "mm", "1O"] {
        let (nmin, nmax) = with("2", none);
        assert!(nmin.distance_to(min) < 1e-12 && nmax.distance_to(max) < 1e-12);
    }
    let (smin, smax) = with("3", "20");
    assert!(smin.distance_to(Point3::new(min.x * 2.0, min.y * 2.0, min.z * 2.0)) < 1e-12);
    assert!(smax.distance_to(Point3::new(max.x * 2.0, max.y * 2.0, max.z * 2.0)) < 1e-12);
}

/// A body read back gets the exact extent of its geometry: a whole torus reaches only its
/// tube's radius along its axis, and a sphere only its radius.
#[test]
fn read_bodies_get_their_exact_extent() {
    let m = TemporaryBRepManager::get();
    let c = Point3::new(1.0, -2.0, 0.5);
    let torus = m
        .create_torus(c, Vector3::new(0.0, 0.0, 1.0), 1.1, 0.4)
        .unwrap();
    let sphere = m.create_sphere(c, 0.75).unwrap();
    for (name, body, reach) in [
        ("torus", torus, Vector3::new(1.5, 1.5, 0.4)),
        ("sphere", sphere, Vector3::new(0.75, 0.75, 0.75)),
    ] {
        for version in [7, 232] {
            let o = opts(version);
            let text = sat_text(std::slice::from_ref(&body), &o).unwrap();
            let bin = sab_bytes(std::slice::from_ref(&body), &o).unwrap();
            for (form, data) in [("text", text.into_bytes()), ("binary", bin)] {
                let back = read_bodies(&data).unwrap();
                let b = back[0].bounding_box();
                assert!(
                    b.min.distance_to(c - reach) < 1e-9,
                    "{name} {version} {form}: {b:?}"
                );
                assert!(
                    b.max.distance_to(c + reach) < 1e-9,
                    "{name} {version} {form}: {b:?}"
                );
            }
        }
    }
}

/// A torus turned off the world axes keeps its own reference direction (`v = 0`) through a
/// save and a read, in text and binary: the faceter lays its lines round the axis from it.
#[test]
fn a_torus_keeps_its_reference_direction() {
    let m = TemporaryBRepManager::get();
    let mut body = m
        .create_torus(
            Point3::new(1.0, 2.0, -1.0),
            Vector3::new(0.0, 0.0, 1.0),
            1.1,
            0.4,
        )
        .unwrap();
    let turn = cw_math::Matrix4::rotation_about_axis(2.3, Vector3::new(1.0, -2.0, 0.5));
    m.transform(Some(&mut body), Some(turn)).unwrap();
    let frame = |b: &BRepBody| {
        let topo = b.topology();
        let tori: Vec<(Vector3, Vector3, bool)> = b
            .faces()
            .into_iter()
            .filter_map(|f| match &topo.face(f).unwrap().surface {
                Surface::Torus(t) => Some((
                    t.get_data().1.normalized(),
                    t.reference_direction(),
                    t.longitude_reversed(),
                )),
                _ => None,
            })
            .collect();
        assert_eq!(tori.len(), 1);
        tori[0]
    };
    let (axis, reference, reversed) = frame(&body);
    // The turned reference is not the one the axis alone would give.
    let derived = cw_geom::conventions::torus_reference_direction(axis);
    assert!(
        (reference - derived).length() > 0.1,
        "{reference:?} {derived:?}"
    );
    assert!(!reversed);
    for version in [7, 232] {
        let o = opts(version);
        let text = sat_text(std::slice::from_ref(&body), &o).unwrap();
        let bin = sab_bytes(std::slice::from_ref(&body), &o).unwrap();
        for (form, data) in [("text", text.into_bytes()), ("binary", bin)] {
            let back = read_bodies(&data).unwrap();
            let (a, r, rev) = frame(&back[0]);
            assert!((a - axis).length() < 1e-12, "{version} {form}: {a:?}");
            assert!((r - reference).length() < 1e-12, "{version} {form}: {r:?}");
            assert!(!rev, "{version} {form}");
        }
    }
}

/// A cylinder turned off the world axes keeps its stored major axis as the direction of
/// `v = 0` through a save and a read: the faceter lays its lines round the axis from it.
#[test]
fn a_cylinder_keeps_its_reference_direction() {
    let m = TemporaryBRepManager::get();
    let mut body = m
        .create_cylinder_or_cone(
            Point3::new(0.0, 0.0, 0.0),
            1.5,
            Point3::new(0.0, 0.0, 3.0),
            1.5,
        )
        .unwrap();
    let turn = cw_math::Matrix4::rotation_about_axis(1.9, Vector3::new(1.0, -2.0, 0.5));
    m.transform(Some(&mut body), Some(turn)).unwrap();
    let frame = |b: &BRepBody| {
        let topo = b.topology();
        let found: Vec<(Vector3, Vector3)> = b
            .faces()
            .into_iter()
            .filter_map(|f| match &topo.face(f).unwrap().surface {
                Surface::Cylinder(c) => Some((c.axis(), c.reference_direction())),
                _ => None,
            })
            .collect();
        assert_eq!(found.len(), 1);
        found[0]
    };
    let (axis, reference) = frame(&body);
    let derived = cw_geom::conventions::circle_reference_direction(axis);
    assert!(
        (reference - derived).length() > 0.1,
        "{reference:?} {derived:?}"
    );
    for version in [7, 232] {
        let o = opts(version);
        let text = sat_text(std::slice::from_ref(&body), &o).unwrap();
        let bin = sab_bytes(std::slice::from_ref(&body), &o).unwrap();
        for (form, data) in [("text", text.into_bytes()), ("binary", bin)] {
            let back = read_bodies(&data).unwrap();
            let (a, r) = frame(&back[0]);
            assert!((a - axis).length() < 1e-12, "{version} {form}: {a:?}");
            assert!((r - reference).length() < 1e-12, "{version} {form}: {r:?}");
        }
    }
}

#[test]
fn simulation_tags_remain_local_to_each_body() {
    let data = simulation_smt(&[unit_box(), unit_box()], &["left".into(), "right".into()]).unwrap();
    assert_eq!(data.matches("FUSION_GEOMETRY_ID").count(), 54);
    assert_eq!(data.matches("FUSION_OCCURRENCE_PATH @4 left").count(), 27);
    assert_eq!(data.matches("FUSION_OCCURRENCE_PATH @5 right").count(), 27);
    let bodies = read_bodies(data.as_bytes()).unwrap();
    assert_eq!(bodies.len(), 2);
    assert!((volume(&bodies[0]) - 24.).abs() < 1e-8);
}
