use super::*;
const A: Contact = Contact {
    element: "A",
    pad: "1",
};
const B: Contact = Contact {
    element: "B",
    pad: "1",
};
fn options() -> Options {
    Options {
        grid: 0.25,
        width: 0.2,
        clearance: 0.25,
        via: None,
    }
}
fn board(obstacles: &str, rot: &str) -> EagleFile {
    EagleFile::parse(&format!(
        r#"<eagle><drawing><board><plain>
 <wire x1="0" y1="0" x2="10" y2="0" layer="20"/><wire x1="10" y1="0" x2="10" y2="8" layer="20"/>
 <wire x1="10" y1="8" x2="0" y2="8" layer="20"/><wire x1="0" y1="8" x2="0" y2="0" layer="20"/>
 {obstacles}</plain><libraries><library name="parts"><packages><package name="single">
 <smd name="1" layer="1" x="0" y="0" dx="1" dy="1"/></package></packages></library></libraries>
 <elements><element name="A" library="parts" package="single" x="1" y="4"/>
 <element name="B" library="parts" package="single" x="9" y="4" rot="{rot}"/></elements>
 <signals><signal name="N"><contactref element="A" pad="1"/><contactref element="B" pad="1"/>
 <wire x1="1" y1="4" x2="9" y2="4" layer="19" width="0"/></signal></signals>
 </board></drawing></eagle>"#
    ))
    .unwrap()
}
fn signal(f: &EagleFile) -> &E {
    named(f.board().unwrap(), "signals", Some("N")).unwrap()
}
#[test]
fn direct_and_repeat() {
    let mut f = board("", "R0");
    assert_eq!(f.quick_route_signal("N", options()).unwrap(), 1);
    let mut saved = EagleFile::parse(&f.to_text("\n")).unwrap();
    assert_eq!(saved.quick_route("N", B, A, options()).unwrap(), 0);
    let wires = signal(&saved).children_named("wire").collect::<Vec<_>>();
    assert_eq!(wires.len(), 1);
    assert_eq!(wires[0].attr("layer"), Some("1"))
}
#[test]
fn detour_matches_clearance_and_blocked_is_atomic() {
    let mut f = board(
        r#"<wire x1="5" y1="2" x2="5" y2="6" layer="1" width="0.3"/>"#,
        "R0",
    );
    assert!(f.quick_route("N", A, B, options()).unwrap() >= 3);
    for w in signal(&f).children_named("wire") {
        let [a, b] = connect::ends(w);
        assert!(space::separation(mm(a), mm(b), (5., 2.), (5., 6.)) >= 0.5 - 1e-9)
    }
    let mut f = board(
        r#"<rectangle x1="4" x2="6" y1="0" y2="8" layer="41"/>"#,
        "R0",
    );
    let before = f.clone();
    assert!(f.quick_route_signal("N", options()).is_err());
    assert_eq!(f, before);
}
#[test]
fn via_links_opposite_sides() {
    let mut f = board("", "MR0");
    assert!(f.quick_route("N", A, B, options()).is_err());
    let mut opt = options();
    opt.via = Some(Via {
        drill: 0.3,
        diameter: 0.65,
    });
    f.quick_route_signal("N", opt).unwrap();
    assert_eq!(signal(&f).children_named("via").count(), 1);
    let (x, y) = xy(signal(&f).child("via").unwrap());
    for center in [1., 9.] {
        assert!((x - center).abs().max((y - 4.).abs()) >= 0.72)
    }
    assert_eq!(f.quick_route("N", A, B, opt).unwrap(), 0);
}

#[test]
fn group_and_fanout() {
    let mut f = board("", "R0");
    let guide = Guide {
        x: 5.,
        y: 6.,
        layer: 1,
    };
    let link = Connection {
        signal: "N",
        from: A,
        to: B,
        guides: &[guide],
    };
    let bad = Connection {
        signal: "missing",
        ..link
    };
    let before = f.clone();
    assert!(f.route_group(&[link, bad], options()).is_err());
    assert_eq!(f, before);
    f.route_group(&[link], options()).unwrap();
    assert!(
        signal(&f)
            .children_named("wire")
            .any(|e| connect::ends(e).contains(&(units(5.), units(6.))))
    );
    for pattern in [Fanout::Rectangle, Fanout::Butterfly] {
        let mut f = board("", "R0");
        let opt = Options {
            via: Some(Via {
                drill: 0.3,
                diameter: 0.6,
            }),
            ..options()
        };
        assert!(f.fanout("A", pattern, 0.5, opt).is_err());
        assert_eq!(f.fanout("A", pattern, 2., opt).unwrap(), 1);
        assert_eq!(f.fanout("A", pattern, 2., opt).unwrap(), 0);
        let (x, y) = xy(signal(&f).child("via").unwrap());
        assert!(x > 1.5);
        assert_eq!(y == 4., pattern == Fanout::Rectangle)
    }
}

#[test]
fn tune_both_sides_and_preserve_endpoints() {
    let mut f = board(
        r#"<rectangle layer="41" x1="0" x2="10" y1="4.5" y2="8"/>"#,
        "R0",
    );
    f.quick_route("N", A, B, options()).unwrap();
    let before = f.clone();
    assert!(f.tune_wire("N", 0, 7., 0.25).is_err());
    assert_eq!(before, f);
    let target = 10.12345;
    let actual = f.tune_wire("N", 0, target, 0.25).unwrap();
    assert!((actual - target).abs() < 0.000004);
    let mut saved = EagleFile::parse(&f.to_text("\n")).unwrap();
    let mut total = 0.;
    for w in signal(&saved).children_named("wire") {
        let [a, b] = connect::ends(w).map(mm);
        assert!(a.1 <= 4. && b.1 <= 4.);
        total += (b.0 - a.0).hypot(b.1 - a.1)
    }
    assert!((total - target).abs() < 0.000004);
    assert_eq!(saved.quick_route_signal("N", options()).unwrap(), 0)
}
