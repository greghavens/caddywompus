//! The exchange writer's canonical form of each object.
//!
//! An exported drawing is written from the objects the reader took, not from the
//! file text: each object writes its attributes in a fixed order and leaves out the
//! ones at their default, whatever the source file held. Objects the reader does not
//! take in their place are not written. The compatibility notes at the end of the
//! file are chosen by what the writer wrote.
use super::{
    number::mm_text_to_units,
    xml::{Element, Node},
};

/// How an attribute is written.
#[derive(Clone, Copy)]
enum Write {
    /// Always, as the object holds it.
    Always,
    /// Left out when it equals this default.
    Unless(&'static str),
}
use Write::{Always, Unless};

/// Whether two attribute texts are the same value: lengths compare as lengths.
fn same(a: &str, b: &str) -> bool {
    a == b
        || matches!(
            (mm_text_to_units(a), mm_text_to_units(b)),
            (Some(x), Some(y)) if x == y
        )
}

/// Rewrites the attributes of `e` in the order of `spec`, leaving out those at their
/// default and every attribute the object does not write.
fn rewrite(e: &mut Element, spec: &[(&str, Write)]) {
    let old = std::mem::take(&mut e.attrs);
    for (name, how) in spec {
        let Some((_, v)) = old.iter().find(|(k, _)| k == name) else {
            continue;
        };
        if let Unless(d) = how
            && same(v, d)
        {
            continue;
        }
        e.attrs.push(((*name).to_string(), v.clone()));
    }
}

/// Puts the attributes named in `order` first, in that order, and keeps the others
/// after them as they were.
fn reorder(e: &mut Element, order: &[&str]) {
    e.attrs
        .sort_by_key(|(k, _)| order.iter().position(|o| o == k).unwrap_or(order.len()));
}

/// The solder mask of a via or pad the way the reader takes it: attributes are read
/// last to first, so the first `alwaysstop`/`stop` or `solderMask` in the file
/// decides. `None` when neither is there.
fn mask(e: &Element, flag: &str) -> Option<bool> {
    e.attrs.iter().find_map(|(k, v)| match k.as_str() {
        k if k == flag => Some(v == "yes"),
        "solderMask" => Some(v != "off"),
        _ => None,
    })
}

/// Cream for an SMD the way the reader takes it (first `cream` or `solderPaste`).
fn cream(e: &Element) -> Option<bool> {
    e.attrs.iter().find_map(|(k, v)| match k.as_str() {
        "cream" => Some(v == "yes"),
        "solderPaste" => Some(v != "off"),
        _ => None,
    })
}

fn via(e: &mut Element, stop: i32) {
    let drill = e.attr("drill").and_then(mm_text_to_units);
    let mut on = mask(e, "alwaysstop").unwrap_or(false);
    if e.attr("alwaysstop").is_none() && drill.is_some_and(|d| d > stop) {
        on = true;
    }
    e.set_attr("alwaysstop", if on { "yes" } else { "no" });
    rewrite(
        e,
        &[
            ("x", Always),
            ("y", Always),
            ("extent", Always),
            ("drill", Always),
            ("diameter", Unless("0")),
            ("shape", Unless("round")),
            ("alwaysstop", Unless("no")),
            ("locked", Unless("no")),
            ("grouprefs", Always),
        ],
    );
    e.open_close = true;
}

/// The route tag of a contact reference the way the reader takes it: `route="all"`
/// clears it, `route="any"` without a tag of its own gives `?`, and otherwise the
/// `routetag` read stays. Contacts with the same tag on one element count as joined.
pub(crate) fn route_tag(e: &Element) -> String {
    let tag = e.attr("routetag").unwrap_or_default();
    match e.attr("route") {
        Some("all") => String::new(),
        Some("any") if tag.is_empty() => "?".to_owned(),
        _ => tag.to_owned(),
    }
}

fn contactref(e: &mut Element) {
    let tag = route_tag(e);
    if tag.is_empty() {
        e.attrs.retain(|(k, _)| k != "route" && k != "routetag");
    } else {
        e.set_attr("route", "any");
        e.set_attr("routetag", &tag);
    }
    rewrite(
        e,
        &[
            ("uuid", Always),
            ("element", Always),
            ("pad", Always),
            ("route", Always),
            ("routetag", Always),
        ],
    );
}

fn smd(e: &mut Element) {
    let stop = mask(e, "stop").unwrap_or(true);
    let paste = cream(e).unwrap_or(true);
    e.set_attr("stop", if stop { "yes" } else { "no" });
    e.set_attr("cream", if paste { "yes" } else { "no" });
    rewrite(
        e,
        &[
            ("name", Always),
            ("x", Always),
            ("y", Always),
            ("dx", Always),
            ("dy", Always),
            ("layer", Always),
            ("locked", Unless("no")),
            ("roundness", Unless("0")),
            ("rot", Unless("R0")),
            ("stop", Unless("yes")),
            ("thermals", Unless("yes")),
            ("cream", Unless("yes")),
        ],
    );
}

fn text(e: &mut Element) {
    rewrite(
        e,
        &[
            ("x", Always),
            ("y", Always),
            ("locked", Unless("no")),
            ("size", Always),
            ("layer", Always),
            ("font", Unless("proportional")),
            ("fontFamily", Always),
            ("ratio", Unless("8")),
            ("distance", Unless("50")),
            ("rot", Unless("R0")),
            ("restrictlayers", Always),
            ("align", Unless("bottom-left")),
            ("grouprefs", Always),
        ],
    );
}

fn dimension(e: &mut Element) {
    let angle = e.attr("dtype") == Some("angle");
    let mut spec = vec![
        ("x1", Always),
        ("y1", Always),
        ("x2", Always),
        ("y2", Always),
        ("x3", Always),
        ("y3", Always),
        ("locked", Unless("no")),
        ("textsize", Always),
        ("textratio", Unless("8")),
        ("layer", Always),
        ("dtype", Unless("parallel")),
        ("width", Unless("0.13")),
        ("extwidth", Unless("0")),
        ("extlength", Unless("0")),
        ("extoffset", Unless("0")),
    ];
    if !angle {
        spec.extend([
            ("unit", Unless("mm")),
            ("precision", Unless("2")),
            ("visible", Unless("no")),
        ]);
    }
    spec.push(("grouprefs", Always));
    rewrite(e, &spec);
}

/// A polygon is read as a copper pour inside a signal and as a shape elsewhere, and
/// each is written back as a polygon of its own form.
fn polygon(e: &mut Element, in_signal: bool) {
    let pour = e.attr("pour").unwrap_or("solid");
    if in_signal {
        let pour = if pour == "hatch" { "hatch" } else { "solid" };
        e.set_attr("pour", pour);
        if e.attr("width").is_none() {
            e.set_attr("width", "0.1524");
        }
        if e.attr("spacing").is_none() {
            e.set_attr("spacing", "1.27");
        }
        if e.attr("thermals").is_none() {
            e.set_attr("thermals", "yes");
        }
        rewrite(
            e,
            &[
                ("width", Always),
                ("layer", Always),
                ("spacing", Always),
                ("pour", Always),
                ("isolate", Unless("0")),
                ("orphans", Unless("no")),
                ("thermals", Always),
                ("rank", Unless("1")),
                ("locked", Unless("no")),
                ("grouprefs", Always),
            ],
        );
    } else {
        let pour = if pour == "cutout" { "cutout" } else { "solid" };
        e.set_attr("pour", pour);
        if e.attr("width").is_none() {
            e.set_attr("width", "0.1524");
        }
        rewrite(
            e,
            &[
                ("width", Always),
                ("layer", Always),
                ("pour", Always),
                ("locked", Unless("no")),
                ("grouprefs", Always),
            ],
        );
    }
}

fn element(e: &mut Element) {
    e.set_attr("smashed", "yes");
    if e.attr("populate") == Some("yes") {
        e.remove_attr("populate");
    }
    for (k, d) in [("locked", "no"), ("rot", "R0")] {
        if e.attr(k) == Some(d) {
            e.remove_attr(k);
        }
    }
    reorder(
        e,
        &[
            "name",
            "logical_identifier",
            "flat_ref_des",
            "library",
            "library_urn",
            "package",
            "package3d_urn",
            "override_package3d_urn",
            "override_package_urn",
            "override_locally_modified",
            "value",
            "base_value",
            "x",
            "y",
            "locked",
            "populate",
            "smashed",
            "rot",
            "grouprefs",
        ],
    );
    e.open_close = true;
}

fn instance(e: &mut Element) {
    e.set_attr("smashed", "yes");
    if e.attr("rot") == Some("R0") {
        e.remove_attr("rot");
    }
    reorder(
        e,
        &["part", "gate", "x", "y", "smashed", "rot", "grouprefs"],
    );
}

/// The settings of a drawing, in the writer's order.
fn settings(e: &mut Element) {
    const ORDER: [&str; 5] = [
        "alwaysvectorfont",
        "keepoldvectorfont",
        "verticaltext",
        "violationmode",
        "extendedlayers",
    ];
    let key = |n: &Node| match n {
        Node::Element(s) if s.name == "setting" => ORDER
            .iter()
            .position(|k| s.attr(k).is_some())
            .unwrap_or(ORDER.len()),
        _ => ORDER.len() + 1,
    };
    e.children.sort_by_key(key);
    e.children.retain(|n| {
        !matches!(n, Node::Element(s) if s.name == "setting"
            && s.attr("keepoldvectorfont") == Some("no"))
    });
}

/// Rewrites every object below `e` in its canonical form; `stop` is the drill above
/// which a via is stopped (the design rules' via stop limit).
pub(crate) fn canonical(e: &mut Element, stop: i32) {
    walk(e, "", stop)
}

fn walk(e: &mut Element, parent: &str, stop: i32) {
    match e.name.as_str() {
        "via" => via(e, stop),
        "smd" => smd(e),
        "contactref" => contactref(e),
        "text" => text(e),
        "dimension" => dimension(e),
        "polygon" => polygon(e, parent == "signal"),
        "element" => element(e),
        "instance" => instance(e),
        "settings" => settings(e),
        _ => {}
    }
    let name = e.name.clone();
    e.children
        .retain(|n| !matches!(n, Node::Element(c) if c.name == "probe" && name != "segment"));
    for c in e.elements_mut() {
        walk(c, &name, stop)
    }
}

/// A compatibility note: what sets it, its version attributes, the words that tell
/// it apart from other notes of its version, and the text written when the source
/// file did not carry it.
struct Note {
    version: &'static str,
    minversion: Option<&'static str>,
    keys: &'static [&'static str],
    text: &'static str,
    set: fn(&Element) -> bool,
}

fn any(root: &Element, f: impl Fn(&Element) -> bool) -> bool {
    root.descendants().into_iter().any(f)
}

fn has(e: &Element, k: &str) -> bool {
    e.attr(k).is_some_and(|v| !v.is_empty())
}

fn custom_font(e: &Element) -> bool {
    e.attr("font") == Some("custom") && has(e, "fontFamily")
}

/// The notes in the order the writer lists them.
const NOTES: [Note; 15] = [
    Note {
        version: "6.3",
        minversion: Some("6.2.2"),
        keys: &[],
        text: "Texts of this drawing hold more than one line; versions before 6.2.2 \
               show them as one line.",
        set: |r| any(r, |e| e.name == "text" && e.text().contains('\n')),
    },
    Note {
        version: "8.2",
        minversion: None,
        keys: &[],
        text: "Libraries of this drawing carry online library ids, which versions \
               before 8.2 neither read nor keep.",
        set: |r| any(r, |e| e.name == "library" && has(e, "urn")),
    },
    Note {
        version: "8.3",
        minversion: None,
        keys: &["URN"],
        text: "Packages, symbols and devices of this drawing carry URNs, which \
               versions before 8.3 neither read nor keep.",
        set: |r| {
            any(r, |e| {
                matches!(e.name.as_str(), "package" | "symbol" | "deviceset") && has(e, "urn")
            })
        },
    },
    Note {
        version: "8.3",
        minversion: None,
        keys: &["3D"],
        text: "This drawing links 3D packages to its devices, which versions before \
               8.3 neither read nor keep.",
        set: |r| {
            any(r, |e| {
                matches!(e.name.as_str(), "packages3d" | "package3dinstances")
                    || (matches!(e.name.as_str(), "element" | "part") && has(e, "package3d_urn"))
            })
        },
    },
    Note {
        version: "9.5",
        minversion: None,
        keys: &["group"],
        text: "This drawing keeps groups, which versions before 9.5 neither read nor \
               keep.",
        set: |r| {
            any(r, |e| {
                has(e, "grouprefs") || (e.name == "groups" && e.elements().next().is_some())
            })
        },
    },
    Note {
        version: "9.4",
        minversion: None,
        keys: &[],
        text: "Parts of this drawing override their 3D packages, which versions \
               before 9.4 neither read nor keep.",
        set: |r| any(r, |e| has(e, "override_package3d_urn")),
    },
    Note {
        version: "8.4",
        minversion: None,
        keys: &[],
        text: "This drawing holds SPICE probes or mappings, which versions before 8.4 \
               do not read.",
        set: |r| any(r, |e| matches!(e.name.as_str(), "spice" | "probe")),
    },
    Note {
        version: "9.5",
        minversion: None,
        keys: &["ilter"],
        text: "This drawing keeps filter expressions, which versions before 9.5 do \
               not read.",
        set: |r| any(r, |e| e.name == "filters" && e.elements().next().is_some()),
    },
    Note {
        version: "9.7",
        minversion: None,
        keys: &["view"],
        text: "This drawing keeps named views, which older versions do not read.",
        set: |r| {
            any(r, |e| {
                e.name == "namedviews" && e.elements().next().is_some()
            })
        },
    },
    Note {
        version: "9.0",
        minversion: None,
        keys: &[],
        text: "Labels of this drawing are aligned, which versions before 9.0 do not \
               read.",
        set: |r| any(r, |e| e.name == "label" && has(e, "align")),
    },
    Note {
        version: "8.5",
        minversion: None,
        keys: &[],
        text: "Holes, vias, wires or polygons of this drawing are locked; versions \
               before 8.5 do not read the lock.",
        set: |r| {
            any(r, |e| {
                matches!(e.name.as_str(), "hole" | "via" | "wire" | "polygon")
                    && e.attr("locked") == Some("yes")
            })
        },
    },
    Note {
        version: "9.7",
        minversion: Some("9.7.0"),
        keys: &["true type"],
        text: "Texts of this drawing use custom fonts, which versions before 9.7.0 \
               do not show correctly.",
        set: |r| {
            any(r, |e| {
                matches!(e.name.as_str(), "text" | "label") && custom_font(e)
            })
        },
    },
    Note {
        version: "9.7",
        minversion: Some("9.7.0"),
        keys: &["supply"],
        text: "Supply parts of this drawing allow their values to be overridden, \
               which versions before 9.7.0 do not handle correctly.",
        set: |r| any(r, |e| e.attr("allow_supply_override") == Some("yes")),
    },
    Note {
        version: "9.7",
        minversion: Some("9.7.0"),
        keys: &["inner layer"],
        text: "Restrict polygons of this drawing restrict inner layers; older \
               versions read only their top or bottom layer.",
        set: |r| any(r, |e| e.name == "polygon" && has(e, "restrictlayers")),
    },
    Note {
        version: "9.7",
        minversion: Some("9.7.0"),
        keys: &["join"],
        text: "Wires of this drawing carry a join property, which versions before \
               9.7.0 do not read.",
        set: |_| false,
    },
];

/// Whether a note of the source file is the one `n` stands for: the same version,
/// and the words that tell `n` apart from the other notes of that version.
fn matches(src: &Element, n: &Note) -> bool {
    let text = src.text();
    src.attr("version") == Some(n.version)
        && src.attr("minversion") == n.minversion
        && n.keys.iter().all(|k| text.contains(k))
}

/// The compatibility notes for `root` after its objects were written: each note
/// whose objects were written, with the source file's text for it when the source
/// carried it. `None` when no note applies.
pub(crate) fn notes(root: &Element, source: Option<&Element>) -> Option<Element> {
    let mut out = Element::new("compatibility");
    for n in &NOTES {
        if !(n.set)(root) {
            continue;
        }
        let text = source
            .and_then(|s| s.children_named("note").find(|s| matches(s, n)))
            .map(Element::text)
            .unwrap_or_else(|| format!("\n{}\n", n.text));
        let mut note = Element::new("note").with_attr("version", n.version);
        if let Some(m) = n.minversion {
            note = note.with_attr("minversion", m);
        }
        out = out.with_child(note.with_attr("severity", "warning").with_text(text));
    }
    let any = out.elements().next().is_some();
    any.then_some(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::eagle::xml::XmlDocument;

    fn doc(body: &str) -> Element {
        XmlDocument::parse(body).unwrap().root
    }

    fn written(body: &str, stop: i32) -> String {
        let mut e = doc(body);
        canonical(&mut e, stop);
        XmlDocument::new(e).write("\n")
    }

    fn attrs(e: &Element) -> Vec<String> {
        e.attrs.iter().map(|(k, v)| format!("{k}={v}")).collect()
    }

    #[test]
    fn a_contact_writes_any_route_as_its_tag() {
        let mut e = doc(
            r#"<signal><contactref element="A" pad="1" route="any"/><contactref pad="2" route="all" routetag="X" element="A"/><contactref element="A" pad="3" routetag="T"/><contactref element="A" pad="4" route="any" routetag="U"/><contactref element="A" pad="5" route="all"/><contactref routetag="" element="A" pad="6"/></signal>"#,
        );
        canonical(&mut e, 0);
        let v: Vec<_> = e.elements().map(attrs).collect();
        assert_eq!(
            v,
            [
                vec!["element=A", "pad=1", "route=any", "routetag=?"],
                vec!["element=A", "pad=2"],
                vec!["element=A", "pad=3", "route=any", "routetag=T"],
                vec!["element=A", "pad=4", "route=any", "routetag=U"],
                vec!["element=A", "pad=5"],
                vec!["element=A", "pad=6"],
            ]
        );
    }

    #[test]
    fn a_via_is_written_in_order_with_its_mask_as_a_stop() {
        let mut e = doc(
            r#"<signal><via x="1" y="2" extent="1-16" drill="0.8" solderMask="off" locked="yes" shape="octagon" diameter="1.5"/><via x="3" y="4" extent="1-16" drill="0.2" solderMask="offset" solderMaskOffset="0.1" alwaysstop="no"/><via x="5" y="6" extent="1-16" drill="0" diameter="0" shape="round" alwaysstop="no" locked="no"/><via x="7" y="8" extent="1-16" drill="0.2" alwaysstop="no" solderMask="auto"/><via x="9" y="9" extent="1-16" drill="0.4"/><via x="9" y="9" extent="1-16" drill="0.5"/></signal>"#,
        );
        canonical(&mut e, 128_000);
        let v: Vec<_> = e.elements().collect();
        // A drill above the stop limit stops the via; the first mask attribute decides.
        assert_eq!(
            attrs(v[0]),
            [
                "x=1",
                "y=2",
                "extent=1-16",
                "drill=0.8",
                "diameter=1.5",
                "shape=octagon",
                "alwaysstop=yes",
                "locked=yes"
            ]
        );
        assert_eq!(
            attrs(v[1]),
            ["x=3", "y=4", "extent=1-16", "drill=0.2", "alwaysstop=yes"]
        );
        assert_eq!(attrs(v[2]), ["x=5", "y=6", "extent=1-16", "drill=0"]);
        assert_eq!(attrs(v[3]), ["x=7", "y=8", "extent=1-16", "drill=0.2"]);
        // The limit itself does not stop a via; above it does.
        assert_eq!(attrs(v[4]), ["x=9", "y=9", "extent=1-16", "drill=0.4"]);
        assert_eq!(
            attrs(v[5]),
            ["x=9", "y=9", "extent=1-16", "drill=0.5", "alwaysstop=yes"]
        );
        assert!(v.iter().all(|v| v.open_close));
        assert!(
            written(r#"<via x="0" y="0" extent="1-16" drill="0"/>"#, 0).ends_with("\n</via>\n")
        );
    }

    #[test]
    fn an_smd_writes_its_mask_and_paste_as_stop_and_cream() {
        let mut e = doc(
            r#"<package><smd name="1" x="-1.4" y="0" dx="1.6" dy="1.8" layer="1" solderPaste="off" solderMask="offset" solderMaskOffset="0.05" roundness="25" rot="R90" thermals="no"/><smd name="2" x="1" y="0" dx="1" dy="1" layer="1" stop="no" cream="yes" solderMask="auto" rot="R0" roundness="0" locked="yes"/><smd name="3" x="1" y="0" dx="1" dy="1" layer="16" solderMask="off" stop="yes" solderPaste="auto" thermals="yes"/></package>"#,
        );
        canonical(&mut e, 0);
        let v: Vec<_> = e.elements().collect();
        assert_eq!(
            attrs(v[0]),
            [
                "name=1",
                "x=-1.4",
                "y=0",
                "dx=1.6",
                "dy=1.8",
                "layer=1",
                "roundness=25",
                "rot=R90",
                "thermals=no",
                "cream=no"
            ]
        );
        assert_eq!(
            attrs(v[1]),
            [
                "name=2",
                "x=1",
                "y=0",
                "dx=1",
                "dy=1",
                "layer=1",
                "locked=yes",
                "stop=no"
            ]
        );
        assert_eq!(
            attrs(v[2]),
            [
                "name=3", "x=1", "y=0", "dx=1", "dy=1", "layer=16", "stop=no"
            ]
        );
    }

    #[test]
    fn texts_and_dimensions_keep_only_what_the_writer_writes() {
        let mut e = doc(
            r#"<plain><text x="1" y="2" size="2" layer="25" limitedwidth="250" align="bottom-left" ratio="8" distance="50" font="proportional" rot="R0" locked="no">a</text><text x="1" y="2" layer="25" size="2" align="center" ratio="12" distance="80" font="vector" rot="R90" locked="yes">b</text><dimension x1="40" y1="3" x2="41" y2="3" x3="40.5" y3="4" textsize="200" width="200" extwidth="200" extlength="200" extoffset="200" layer="47"/><dimension x1="0" y1="0" x2="1" y2="0" x3="0" y3="1" textsize="1" layer="47" dtype="angle" unit="inch" precision="3" visible="yes" width="0.13" textratio="8"/><dimension x1="0" y1="0" x2="1" y2="0" x3="0" y3="1" textsize="1" layer="47" dtype="radius" unit="inch" precision="3" visible="yes" textratio="9"/></plain>"#,
        );
        canonical(&mut e, 0);
        let v: Vec<_> = e.elements().collect();
        assert_eq!(attrs(v[0]), ["x=1", "y=2", "size=2", "layer=25"]);
        assert_eq!(
            attrs(v[1]),
            [
                "x=1",
                "y=2",
                "locked=yes",
                "size=2",
                "layer=25",
                "font=vector",
                "ratio=12",
                "distance=80",
                "rot=R90",
                "align=center"
            ]
        );
        assert_eq!(
            attrs(v[2]),
            [
                "x1=40",
                "y1=3",
                "x2=41",
                "y2=3",
                "x3=40.5",
                "y3=4",
                "textsize=200",
                "layer=47",
                "width=200",
                "extwidth=200",
                "extlength=200",
                "extoffset=200"
            ]
        );
        assert_eq!(
            attrs(v[3]),
            [
                "x1=0",
                "y1=0",
                "x2=1",
                "y2=0",
                "x3=0",
                "y3=1",
                "textsize=1",
                "layer=47",
                "dtype=angle"
            ]
        );
        assert_eq!(
            attrs(v[4])[7..],
            [
                "textratio=9",
                "layer=47",
                "dtype=radius",
                "unit=inch",
                "precision=3",
                "visible=yes"
            ]
        );
    }

    #[test]
    fn a_polygon_is_written_as_a_pour_in_a_signal_and_as_a_shape_elsewhere() {
        let mut e = doc(
            r#"<board><plain><polygon width="0.1524" layer="21" spacing="1.27" isolate="1" pour="hatch" rank="2"/><polygon layer="21" pour="cutout" locked="yes"/></plain><signals><signal name="S"><polygon width="0.2" layer="1" spacing="0.6" isolate="0.3" thermalwidth="1" hatchspacing="1" rank="2" orphans="yes" pour="hatch"/><polygon layer="16" isolate="0" rank="1" orphans="no" pour="cutout"/></signal></signals></board>"#,
        );
        canonical(&mut e, 0);
        let all = e.descendants();
        let p: Vec<_> = all.iter().filter(|e| e.name == "polygon").collect();
        assert_eq!(attrs(p[0]), ["width=0.1524", "layer=21", "pour=solid"]);
        assert_eq!(
            attrs(p[1]),
            ["width=0.1524", "layer=21", "pour=cutout", "locked=yes"]
        );
        assert_eq!(
            attrs(p[2]),
            [
                "width=0.2",
                "layer=1",
                "spacing=0.6",
                "pour=hatch",
                "isolate=0.3",
                "orphans=yes",
                "thermals=yes",
                "rank=2"
            ]
        );
        assert_eq!(
            attrs(p[3]),
            [
                "width=0.1524",
                "layer=16",
                "spacing=1.27",
                "pour=solid",
                "thermals=yes"
            ]
        );
    }

    #[test]
    fn elements_and_instances_are_smashed_and_ordered() {
        let mut e = doc(
            r#"<x><element name="R3" library="L" package="P" value="27R" x="1" y="2" rot="R270" populate="yes" locked="no"/><element name="R4" extra="k" rot="R0" smashed="yes" populate="no" library="L" package="P" value="1" x="0" y="0" locked="yes"><attribute name="NAME"/></element><instance part="C2" gate="G$1" x="1" y="2" rot="MR0" smashed="yes"/><instance rot="R0" part="C3" gate="G$1" x="1" y="2"/></x>"#,
        );
        canonical(&mut e, 0);
        let v: Vec<_> = e.elements().collect();
        assert_eq!(
            attrs(v[0]),
            [
                "name=R3",
                "library=L",
                "package=P",
                "value=27R",
                "x=1",
                "y=2",
                "smashed=yes",
                "rot=R270"
            ]
        );
        assert_eq!(
            attrs(v[1]),
            [
                "name=R4",
                "library=L",
                "package=P",
                "value=1",
                "x=0",
                "y=0",
                "locked=yes",
                "populate=no",
                "smashed=yes",
                "extra=k"
            ]
        );
        assert!(v[0].open_close && v[1].open_close);
        assert_eq!(
            attrs(v[2]),
            [
                "part=C2",
                "gate=G$1",
                "x=1",
                "y=2",
                "smashed=yes",
                "rot=MR0"
            ]
        );
        assert_eq!(
            attrs(v[3]),
            ["part=C3", "gate=G$1", "x=1", "y=2", "smashed=yes"]
        );
        assert!(!v[3].open_close);
    }

    #[test]
    fn settings_follow_the_writer_order_and_probes_stay_only_on_net_segments() {
        let mut e = doc(
            r#"<drawing><settings><setting alwaysvectorfont="no"/><setting verticaltext="up"/><drillsymbolsettings/><setting keepoldvectorfont="yes"/><setting keepoldvectorfont="no"/></settings><plain><probe x="1" y="1" size="1" layer="21">P</probe></plain><net><segment><probe x="1" y="1" size="1" layer="97">P</probe></segment></net></drawing>"#,
        );
        canonical(&mut e, 0);
        let s: Vec<_> = e.child("settings").unwrap().elements().map(attrs).collect();
        assert_eq!(
            s,
            [
                vec!["alwaysvectorfont=no".to_string()],
                vec!["keepoldvectorfont=yes".to_string()],
                vec!["verticaltext=up".to_string()],
                vec![],
            ]
        );
        assert_eq!(e.child("plain").unwrap().elements().count(), 0);
        assert_eq!(e.path(&["net", "segment"]).unwrap().elements().count(), 1);
    }

    #[test]
    fn notes_follow_what_was_written_in_the_writer_order() {
        let root = doc(
            r#"<eagle><drawing><library urn="u"><packages><package name="p" urn="a"/></packages></library><plain><text x="0" y="0" size="1" layer="1">a
b</text></plain><signal><wire x1="0" y1="0" x2="1" y2="0" width="0" layer="1" locked="yes"/></signal></drawing></eagle>"#,
        );
        let source = doc(
            "<compatibility><note version=\"8.3\" severity=\"warning\">\nsource 3D words\n</note><note version=\"8.3\" severity=\"warning\">\nsource URN words\n</note><note version=\"9.5\" severity=\"warning\">\ngroup words\n</note></compatibility>",
        );
        let n = notes(&root, Some(&source)).unwrap();
        let got: Vec<_> = n.elements().map(|e| (attrs(e), e.text())).collect();
        assert_eq!(got.len(), 4);
        assert_eq!(
            got[0].0,
            ["version=6.3", "minversion=6.2.2", "severity=warning"]
        );
        assert_eq!(got[1].0, ["version=8.2", "severity=warning"]);
        assert_eq!(
            got[2],
            (
                vec!["version=8.3".to_string(), "severity=warning".to_string()],
                "\nsource URN words\n".to_string()
            )
        );
        assert_eq!(got[3].0, ["version=8.5", "severity=warning"]);
        assert!(got[3].1.starts_with('\n') && got[3].1.ends_with('\n'));
        assert!(notes(&doc("<eagle><drawing/></eagle>"), Some(&source)).is_none());
        // A lock on a text or SMD is not one the note is about.
        assert!(
            notes(
                &doc(r#"<eagle><text locked="yes"/><smd locked="yes"/></eagle>"#),
                None
            )
            .is_none()
        );
    }
}
