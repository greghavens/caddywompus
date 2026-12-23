use super::*;
use cw_brep::TemporaryBRepManager;
use cw_geom::{Circle3D, InfiniteLine3D, Line3D};

struct Host;
impl GraphicsHost for Host {
    fn font_exists(&self, font: &str) -> bool {
        font == "Sans"
    }
    fn measure_text(&self, text: &str, _font: &str, size: f64, _b: bool, _i: bool) -> (f64, f64) {
        (text.chars().count() as f64 * size * 0.5, size)
    }
    fn appearance_in_design(&self, id: &str) -> bool {
        id == "Steel"
    }
    fn resources_folder(&self) -> Option<PathBuf> {
        Some(std::env::temp_dir())
    }
}

fn coords(n: usize) -> CustomGraphicsCoordinates {
    let pts: Vec<Point3> = (0..n)
        .map(|i| Point3::new(i as f64, (i * i) as f64, 0.0))
        .collect();
    CustomGraphicsCoordinates::from_points(&pts)
}

#[test]
fn groups_and_items() {
    let mut g = CustomGraphicsGroups::new(None);
    assert_eq!(g.item(0).unwrap_err().code_value(), 3);
    let a = g.add();
    let b = g.add();
    assert_eq!(g.item(1).unwrap(), b);
    let child = g.add_group(a).unwrap();
    assert_eq!(g.parent(child).unwrap(), GraphicsParent::Group(a));
    assert_eq!(g.parent(a).unwrap(), GraphicsParent::Component);
    let m = g.add_mesh(child, Some(&coords(3)), &[], &[], &[]).unwrap();
    assert_eq!(g.group_count(a).unwrap(), 1);
    assert!(g.group_item(a, 1).is_err());
    assert!(g.add_group(m).is_err());
    g.delete(a).unwrap();
    assert_eq!(g.count(), 1);
    assert_eq!(g.attributes(m).unwrap_err().code_value(), 4);
    assert_eq!(g.attributes(child).unwrap_err().code_value(), 4);
    // Once data exists the collection answers with index errors only.
    g.delete(b).unwrap();
    assert_eq!(g.item(0).unwrap_err().code_value(), 3);
}

#[test]
fn entity_defaults_and_opacity() {
    let mut g = CustomGraphicsGroups::new(None);
    let a = g.add();
    let at = g.attributes(a).unwrap();
    assert!(at.visible && at.selectable);
    assert_eq!(at.cull_mode, CullMode::Back);
    assert_eq!(at.depth_priority, 0);
    assert_eq!(at.opacity(), (1.0, false));
    assert!(at.color().is_none());
    assert_eq!(at.transform, Matrix4::IDENTITY);
    let at = g.attributes_mut(a).unwrap();
    at.set_opacity(0.1, true);
    assert_eq!(at.opacity(), (f64::from(0.1f32), true));
}

#[test]
fn mesh_rules() {
    let mut g = CustomGraphicsGroups::new(None);
    let a = g.add();
    assert!(g.add_mesh(a, None, &[], &[], &[]).is_err());
    assert!(
        g.add_mesh(a, Some(&coords(3)), &[], &[], &[0, 1, 2])
            .is_err()
    );
    assert!(
        g.add_mesh(a, Some(&coords(3)), &[0, 1, 2], &[], &[0, 0])
            .is_err()
    );
    let c =
        CustomGraphicsCoordinates::create(&[0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0, 0.0]).unwrap();
    let m = g.add_mesh(a, Some(&c), &[], &[], &[]).unwrap();
    let Drawable::Mesh(mesh) = g.drawable(m).unwrap() else {
        panic!()
    };
    assert_eq!(mesh.triangles(), vec![[0, 1, 2]]);
    assert_eq!(mesh.corner_normals(), vec![[Vector3::Z; 3]]);
    let Drawable::Mesh(mesh) = g.drawable_mut(m).unwrap() else {
        panic!()
    };
    assert!(mesh.set_vertex_index_list(Some(&[])).is_err());
    assert!(mesh.set_normal_vectors(None).is_err());
    mesh.set_normal_vectors(Some(&[0.0, 0.0, -1.0])).unwrap();
    mesh.set_vertex_index_list(Some(&[0, 1, 2])).unwrap();
    mesh.set_normal_index_list(Some(&[0, 0, 0])).unwrap();
    assert_eq!(mesh.corner_normals(), vec![[-Vector3::Z; 3]]);
    let bb = g.bounding_box(m).unwrap();
    assert_eq!(
        (bb.min, bb.max),
        (Point3::ORIGIN, Point3::new(1.0, 1.0, 0.0))
    );
}

#[test]
fn line_strips() {
    let mut g = CustomGraphicsGroups::new(None);
    let a = g.add();
    let l = g
        .add_lines(a, Some(&coords(8)), &[], true, &[3, 5])
        .unwrap();
    let Drawable::Lines(lines) = g.drawable_mut(l).unwrap() else {
        panic!()
    };
    assert_eq!(lines.polylines(), vec![vec![0, 1, 2], vec![3, 4, 5, 6, 7]]);
    assert_eq!(lines.weight, 1.0);
    assert!(lines.is_screen_space_line_style);
    lines.set_line_strip_lengths(Some(&[])).unwrap();
    assert_eq!(lines.polylines(), vec![(0..8).collect::<Vec<_>>()]);
    lines.is_line_strip = false;
    lines.set_index_list(Some(&[7, 6, 5])).unwrap();
    assert_eq!(lines.polylines(), vec![vec![7, 6]]);
    assert!(lines.set_index_list(None).is_err());
}

#[test]
fn curves() {
    let mut g = CustomGraphicsGroups::new(None);
    let a = g.add();
    assert!(g.add_curve(a, None).is_err());
    let inf = Curve3D::InfiniteLine(InfiniteLine3D::create(Point3::ORIGIN, Vector3::X).unwrap());
    assert_eq!(g.add_curve(a, Some(&inf)).unwrap_err().code_value(), 3);
    let line = Curve3D::Line(Line3D::create(Point3::ORIGIN, Point3::new(2.0, 0.0, 0.0)).unwrap());
    let c = g.add_curve(a, Some(&line)).unwrap();
    g.attributes_mut(c).unwrap().name = "edge".into();
    let line2 = Curve3D::Line(Line3D::create(Point3::ORIGIN, Point3::new(4.0, 0.0, 0.0)).unwrap());
    assert_eq!(g.set_curve(c, Some(&line2)).unwrap(), c);
    let circle =
        Curve3D::Circle(Circle3D::create_by_center(Point3::ORIGIN, Vector3::Z, 1.0).unwrap());
    let other = g.add_group(a).unwrap();
    let c2 = g.set_curve(c, Some(&circle)).unwrap();
    assert_ne!(c2, c);
    assert_eq!(g.attributes(c2).unwrap().name, "edge");
    assert_eq!(g.group_item(a, 1).unwrap(), c2);
    assert_eq!(g.group_item(a, 0).unwrap(), other);
    assert!(g.attributes(c).is_err());
    let bb = g.bounding_box(c2).unwrap();
    assert!((bb.max.x - 1.0).abs() < 1e-9 && (bb.min.y + 1.0).abs() < 0.01);
    // An arc shares the circle's display class: changed in place.
    let arc = Curve3D::Arc(
        cw_geom::Arc3D::create_by_center(Point3::ORIGIN, Vector3::Z, Vector3::X, 1.0, 0.0, 1.0)
            .unwrap(),
    );
    assert_eq!(g.set_curve(c2, Some(&arc)).unwrap(), c2);
}

#[test]
fn point_sets_and_images() {
    let mut g = CustomGraphicsGroups::new(None);
    let a = g.add();
    assert!(
        g.add_point_set(a, Some(&coords(2)), &[], PointType::PointCloud, None)
            .is_err()
    );
    let p = g
        .add_point_set(a, Some(&coords(2)), &[1], PointType::PointCloud, Some(""))
        .unwrap();
    assert!(
        g.add_point_set(
            a,
            Some(&coords(2)),
            &[],
            PointType::UserDefined,
            Some("no such dot.png")
        )
        .is_err()
    );
    g.add_point_set(
        a,
        Some(&coords(2)),
        &[],
        PointType::UserDefined,
        Some("https://example.org/dot.png"),
    )
    .unwrap();
    let Drawable::PointSet(ps) = g.drawable_mut(p).unwrap() else {
        panic!()
    };
    assert_eq!(ps.point_indices(), vec![1]);
    assert!(ps.set_point_type(PointType::UserDefined).is_err());
    assert!(
        g.set_point_image(p, Some("/nonexistent dir/dot.png"))
            .is_err()
    );
    let dir = std::env::temp_dir().join(format!("cw-render-cg-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let img = dir.join("dot.png");
    std::fs::write(&img, b"\x89PNG").unwrap();
    g.set_point_image(p, img.to_str()).unwrap();
    let Drawable::PointSet(ps) = g.drawable_mut(p).unwrap() else {
        panic!()
    };
    assert_eq!(ps.point_type(), PointType::UserDefined);
    assert_eq!(ps.point_image(), img.to_str().unwrap());
    ps.set_point_type(PointType::PointCloud).unwrap();
    assert_eq!(ps.point_image(), "");
    // With a host, relative names resolve against the resource folder.
    g.set_host(Some(Box::new(Host)));
    let rel = format!("cw-render-cg-{}/dot.png", std::process::id());
    g.set_point_image(p, Some(&rel)).unwrap();
    std::fs::remove_dir_all(&dir).unwrap();
}

#[test]
fn text_and_colour_need_the_host() {
    let mut g = CustomGraphicsGroups::new(Some(Box::new(Host)));
    let a = g.add();
    assert!(
        g.add_text(a, None, Some("Sans"), 1.0, Matrix4::IDENTITY)
            .is_err()
    );
    assert!(
        g.add_text(a, Some("x"), None, 1.0, Matrix4::IDENTITY)
            .is_err()
    );
    assert!(
        g.add_text(a, Some("x"), Some("Sans"), 0.0, Matrix4::IDENTITY)
            .is_err()
    );
    assert!(
        g.add_text(a, Some("x"), Some("Nope"), 1.0, Matrix4::IDENTITY)
            .is_err()
    );
    let t = g
        .add_text(
            a,
            Some("abcd"),
            Some("Sans"),
            2.0,
            Matrix4::from_translation(Vector3::new(1.0, 0.0, 0.0)),
        )
        .unwrap();
    assert_eq!(g.text_extents(t).unwrap(), (4.0, 2.0));
    let bb = g.bounding_box(t).unwrap();
    assert_eq!(
        (bb.min, bb.max),
        (Point3::new(1.0, -2.0, 0.0), Point3::new(5.0, 0.0, 0.0))
    );
    assert!(g.set_text_font(t, Some("Nope")).is_err());
    assert!(
        g.set_color(t, Some(ColorEffect::appearance(Some("Wood")).unwrap()))
            .is_err()
    );
    g.set_color(t, Some(ColorEffect::appearance(Some("Steel")).unwrap()))
        .unwrap();
    g.set_color(t, None).unwrap();
    let mut headless = CustomGraphicsGroups::new(None);
    let h = headless.add();
    let t2 = headless
        .add_text(h, Some("x"), Some("Any"), 1.0, Matrix4::IDENTITY)
        .unwrap();
    assert!(headless.text_extents(t2).is_err());
}

#[test]
fn bodies_are_copied() {
    let mut g = CustomGraphicsGroups::new(None);
    let a = g.add();
    assert!(g.add_brep_body(a, None).is_err());
    let mut body = TemporaryBRepManager::get()
        .create_sphere(Point3::ORIGIN, 2.0)
        .unwrap();
    let e = g.add_brep_body(a, Some(&body)).unwrap();
    body.set_bounding_box(BoundingBox3::new(
        Point3::ORIGIN,
        Point3::new(9.0, 9.0, 9.0),
    ));
    let bb = g.bounding_box(e).unwrap();
    assert!((bb.max.x - 2.0).abs() < 1e-9);
    let gb = g.bounding_box(a).unwrap();
    assert_eq!(gb.max, bb.max);
}

#[test]
fn selection_follows_children_selectable() {
    let mut g = CustomGraphicsGroups::new(None);
    let a = g.add();
    let inner = g.add_group(a).unwrap();
    let m = g.add_mesh(inner, Some(&coords(3)), &[], &[], &[]).unwrap();
    assert_eq!(g.selection_target(m).unwrap(), Some(m));
    g.set_children_selectable(inner, false).unwrap();
    assert_eq!(g.selection_target(m).unwrap(), Some(inner));
    g.set_children_selectable(a, false).unwrap();
    g.attributes_mut(a).unwrap().selectable = false;
    assert_eq!(g.selection_target(m).unwrap(), None);
    assert!(g.set_children_selectable(m, true).is_err());
}

#[test]
fn transforms_compose_down_the_tree() {
    let mut g = CustomGraphicsGroups::new(None);
    let a = g.add();
    g.attributes_mut(a).unwrap().transform =
        Matrix4::from_translation(Vector3::new(10.0, 0.0, 0.0));
    let p = g
        .add_point_set(a, Some(&coords(2)), &[], PointType::PointCloud, Some(""))
        .unwrap();
    g.attributes_mut(p).unwrap().transform = Matrix4::from_translation(Vector3::new(0.0, 5.0, 0.0));
    let bb = g.bounding_box(p).unwrap();
    assert_eq!(
        (bb.min, bb.max),
        (Point3::new(10.0, 5.0, 0.0), Point3::new(11.0, 6.0, 0.0))
    );
}

#[test]
fn uri_detection() {
    assert!(looks_like_uri("file:///x.png"));
    assert!(looks_like_uri("dot.png"));
    assert!(looks_like_uri("/abs/dot.png"));
    assert!(looks_like_uri("http://user@host.example:8080/a/b?q=1#top"));
    assert!(looks_like_uri(""));
    assert!(!looks_like_uri("C:"));
    assert!(!looks_like_uri("C:\\x.png"));
    assert!(!looks_like_uri("my image.png"));
    assert!(!looks_like_uri("a_b.png"));
    assert!(!looks_like_uri("host:123456"));
}

#[test]
fn unchecked_buffers_and_defaults() {
    // Opacity is stored as a 32-bit float without a check; a new entity has no colour
    // effect; vertex indices are not range-checked; a new line set has weight and scale 1,
    // both stored as 32-bit floats; text styles are separate from the text, which keeps
    // inline codes verbatim.
    let mut g = CustomGraphicsGroups::new(None);
    let a = g.add();
    g.attributes_mut(a).unwrap().set_opacity(f64::NAN, false);
    assert!(g.attributes(a).unwrap().opacity().0.is_nan());
    assert!(g.attributes(a).unwrap().color().is_none());
    let m = g
        .add_mesh(a, Some(&coords(3)), &[0, 1, 9], &[], &[])
        .unwrap();
    let Drawable::Mesh(mesh) = g.drawable(m).unwrap() else {
        panic!()
    };
    assert_eq!(mesh.vertex_index_list(), &[0, 1, 9]);
    let l = g.add_lines(a, Some(&coords(3)), &[], false, &[]).unwrap();
    let Drawable::Lines(lines) = g.drawable(l).unwrap() else {
        panic!()
    };
    assert_eq!((lines.weight, lines.line_style_scale), (1.0f32, 1.0f32));
    let t = g
        .add_text(a, Some("<b>x</b>"), Some("Any"), 1.0, Matrix4::IDENTITY)
        .unwrap();
    let Drawable::Text(text) = g.drawable(t).unwrap() else {
        panic!()
    };
    assert!(!(text.is_bold || text.is_italic || text.is_underline || text.is_strike_through));
    assert_eq!(text.formatted_text(), "<b>x</b>");
}

#[test]
fn infinite_line_assignment_and_screen_boxes() {
    // An infinite line is another display class, so the entity is rebuilt, and the rebuild
    // fails with code 2.
    let mut g = CustomGraphicsGroups::new(None);
    let a = g.add();
    let line = Curve3D::Line(Line3D::create(Point3::ORIGIN, Point3::new(2.0, 0.0, 0.0)).unwrap());
    let c = g.add_curve(a, Some(&line)).unwrap();
    let inf = Curve3D::InfiniteLine(InfiniteLine3D::create(Point3::ORIGIN, Vector3::X).unwrap());
    assert_eq!(g.set_curve(c, Some(&inf)).unwrap_err().code_value(), 2);
    // The box ignores view placement and view scale; an empty group gives a zero box at
    // the origin.
    let at = g.attributes_mut(c).unwrap();
    at.view_placement = Some(ViewPlacement::create(
        Point3::ORIGIN,
        crate::enums::ViewCorner::UpperLeft,
        cw_math::Point2::new(5.0, 5.0),
    ));
    at.view_scale = Some(ViewScale::create(10.0, Point3::ORIGIN).unwrap());
    let bb = g.bounding_box(c).unwrap();
    assert_eq!(
        (bb.min, bb.max),
        (Point3::ORIGIN, Point3::new(2.0, 0.0, 0.0))
    );
    let empty = g.add_group(a).unwrap();
    let eb = g.bounding_box(empty).unwrap();
    assert_eq!((eb.min, eb.max), (Point3::ORIGIN, Point3::ORIGIN));
}

#[test]
fn text_codes_and_point_image_resolution() {
    // Inline formatting codes are kept verbatim. A missing image passes only as a string of
    // the URI form; a string outside that form needs an existing file.
    let mut g = CustomGraphicsGroups::new(None);
    let a = g.add();
    let raw = "<b>bold</b> plain";
    let t = g
        .add_text(a, Some(raw), Some("Sans"), 1.0, cw_math::Matrix4::IDENTITY)
        .unwrap();
    let Drawable::Text(text) = g.drawable(t).unwrap() else {
        panic!()
    };
    assert_eq!(text.formatted_text(), raw);
    let pts = coords(1);
    for ok in ["dot.png", "file:///dot.png", "/abs/dot.png"] {
        g.add_point_set(a, Some(&pts), &[], PointType::UserDefined, Some(ok))
            .unwrap();
    }
    assert_eq!(
        g.add_point_set(
            a,
            Some(&pts),
            &[],
            PointType::UserDefined,
            Some("my dot.png")
        )
        .unwrap_err()
        .code_value(),
        3
    );
    let dir = std::env::temp_dir().join(format!("cw-render-pt-{}", std::process::id()));
    std::fs::create_dir_all(&dir).unwrap();
    let file = dir.join("my dot.png");
    std::fs::write(&file, b"x").unwrap();
    g.add_point_set(
        a,
        Some(&pts),
        &[],
        PointType::UserDefined,
        Some(file.to_str().unwrap()),
    )
    .unwrap();
    std::fs::remove_dir_all(&dir).unwrap();
}
