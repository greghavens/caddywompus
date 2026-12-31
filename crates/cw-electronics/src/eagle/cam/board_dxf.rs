use crate::clipper::{ClipType, Clipper, IntPoint, Path, Paths, PolyFillType, PolyType};
use crate::eagle::number::mm_text_to_units as u;
use crate::eagle::xml::{Element as E, XmlDocument};
use crate::outline::{self, ContactLayer, PadGeometry, PadShapeRules, Piece, Transform};

/// A pour as collected: signal, layer, rank, filled outline, width.
pub(crate) type PourEntry = (String, i32, i32, Paths, i32);
/// A spoke ray: its two end points and its direction.
type Ray = ([(i64, i64); 2], (i64, i64));

/// Tolerance flags for pour obstacle outlines: the coarse arc tolerance.
const OBSTACLE_FLAGS: u32 = 4;

/// What a pass over the contacts gathers per contact, in contact order.
#[derive(Default)]
pub(crate) struct Contacts {
    /// Centre and the half sizes along x and y as placed.
    pub centres: Vec<((i32, i32), i32, i32)>,
    /// Spoke rotation (4096ths of a turn) and the half sizes along it.
    pub angles: Vec<(u16, i32, i32)>,
    /// The contact's own outline pieces.
    pub outlines: Vec<Paths>,
}

pub fn rot_flags(rot: Option<&str>) -> u16 {
    let r = rot.unwrap_or("R0");
    let mirror = r.contains('M');
    let deg: f64 = r
        .trim_start_matches(|c: char| c.is_ascii_alphabetic())
        .parse()
        .unwrap_or(0.0);
    let a = ((deg / 360.0 * 4096.0).round() as i64).rem_euclid(4096) as u16;
    a | if mirror { 0x1000 } else { 0 }
}

/// A contact's rotation flags on its element: the two angles added in degrees and only
/// then turned into 4096ths of a turn, the mirror bit set when exactly one is mirrored.
pub(crate) fn contact_flags(own: Option<&str>, element: Option<&str>) -> u16 {
    let parse = |r: Option<&str>| {
        let r = r.unwrap_or("R0");
        let deg: f64 = r
            .trim_start_matches(|c: char| c.is_ascii_alphabetic())
            .parse()
            .unwrap_or(0.0);
        (r.contains('M'), deg)
    };
    let ((mo, a), (me, b)) = (parse(own), parse(element));
    let t = (((a + b) / 360.0 * 4096.0).round() as i64).rem_euclid(4096) as u16;
    t | if mo != me { 0x1000 } else { 0 }
}

/// The package an element of `board` places, from the library it names; `None` when
/// the board has no such library or package.
pub(crate) fn package<'a>(board: &'a E, el: &E) -> Option<&'a E> {
    board
        .child("libraries")?
        .children_named("library")
        .find(|l| l.attr("name") == el.attr("library"))?
        .child("packages")?
        .children_named("package")
        .find(|k| k.attr("name") == el.attr("package"))
}

pub fn params(board: &E) -> std::collections::HashMap<String, String> {
    let mut m = std::collections::HashMap::new();
    if let Some(dr) = board.child("designrules") {
        for p in dr.children_named("param") {
            m.insert(
                p.attr("name").unwrap_or("").to_string(),
                p.attr("value").unwrap_or("").to_string(),
            );
        }
    }
    m
}

pub(crate) fn len(p: &std::collections::HashMap<String, String>, k: &str, dflt: f64) -> i32 {
    p.get(k)
        .and_then(|v| crate::eagle::dotnet::parse_length_mm(v))
        .map(|mm| (mm * 320000.0).round() as i32)
        .unwrap_or((dflt * 320000.0).round() as i32)
}

pub(crate) fn ring(p: &std::collections::HashMap<String, String>, group: &str, drill: i32) -> i32 {
    let rv: f64 = p
        .get(&format!("rv{group}"))
        .and_then(|v| v.parse().ok())
        .unwrap_or(0.25);
    let lo = len(p, &format!("rlMin{group}"), 0.254);
    let hi = len(p, &format!("rlMax{group}"), 0.508);
    let r = ((f64::from(drill) * rv).round() as i32).max(lo).min(hi);
    drill + 2 * r
}

pub(crate) fn path_of(c: &outline::Contour) -> Path {
    let mut p: Path = c
        .points
        .iter()
        .map(|&(x, y)| IntPoint::new(x.into(), y.into()))
        .collect();
    if !crate::clipper::orientation(&p) {
        p.reverse();
    }
    p
}

/// Signal-less copper drawn in the board's plain section and in packages on `layer`, grown by `off`.
pub fn plain_copper(
    doc: &XmlDocument,
    layer: i32,
    clip: &mut Clipper,
    off: i32,
    flags: u32,
) -> usize {
    let board = doc.root.child("drawing").unwrap().child("board").unwrap();
    let mut n = 0;
    let mut add = |clip: &mut Clipper, pieces: Vec<Piece>, keep: bool| {
        if keep {
            let mut k = Clipper::new(0);
            for piece in pieces {
                if let Piece::Contour(c) = piece {
                    let p: Path = c
                        .points
                        .iter()
                        .map(|&(x, y)| IntPoint::new(x.into(), y.into()))
                        .collect();
                    k.add_path(&p, PolyType::Subject, true).unwrap();
                }
            }
            for q in k
                .execute(
                    ClipType::Union,
                    PolyFillType::EvenOdd,
                    PolyFillType::EvenOdd,
                )
                .unwrap()
                .unwrap_or_default()
            {
                clip.add_path(&q, PolyType::Subject, true).unwrap();
                n += 1;
            }
            return;
        }
        for piece in pieces {
            if let Piece::Contour(c) = piece {
                clip.add_path(&path_of(&c), PolyType::Subject, true)
                    .unwrap();
                n += 1;
            }
        }
    };
    let on = |e: &E| e.attr("layer").and_then(|v| v.parse::<i32>().ok()) == Some(layer);
    if let Some(plain) = board.child("plain") {
        for r in plain.children_named("rectangle").filter(|e| on(e)) {
            let a = (
                r.attr("x1").and_then(u).unwrap_or(0),
                r.attr("y1").and_then(u).unwrap_or(0),
            );
            let b = (
                r.attr("x2").and_then(u).unwrap_or(0),
                r.attr("y2").and_then(u).unwrap_or(0),
            );
            add(
                clip,
                outline::rectangle_outline(a, b, rot_flags(r.attr("rot")), off, flags),
                false,
            );
        }
        for c in plain.children_named("circle").filter(|e| on(e)) {
            let at = (
                c.attr("x").and_then(u).unwrap_or(0),
                c.attr("y").and_then(u).unwrap_or(0),
            );
            let (rr, cw) = (
                c.attr("radius").and_then(u).unwrap_or(0),
                c.attr("width").and_then(u).unwrap_or(0),
            );
            if off != 0 && cw != 0 {
                let code = outline::flag_code(flags);
                let seg = true;
                let mut pcs = Vec::new();
                for st in [0.0, std::f64::consts::PI] {
                    pcs.extend(
                        outline::arc_band(
                            (f64::from(at.0), f64::from(at.1)),
                            f64::from(rr),
                            cw / 2,
                            off,
                            st,
                            std::f64::consts::PI,
                            seg,
                            0,
                            code,
                            code,
                        )
                        .into_iter()
                        .map(Piece::Contour),
                    );
                }
                let mut k = Clipper::new(0);
                for pc in &pcs {
                    if let Piece::Contour(c) = pc {
                        k.add_path(&path_of(c), PolyType::Subject, true).unwrap();
                    }
                }
                let uni = k
                    .execute(
                        ClipType::Union,
                        PolyFillType::NonZero,
                        PolyFillType::NonZero,
                    )
                    .unwrap()
                    .unwrap_or_default();
                let area = |p: &Path| {
                    let mut a = 0i128;
                    for i in 0..p.len() {
                        let (q, r) = (p[i], p[(i + 1) % p.len()]);
                        a += i128::from(q.x) * i128::from(r.y) - i128::from(r.x) * i128::from(q.y);
                    }
                    a
                };
                let outer_area = uni.iter().map(|p| area(p).abs()).max().unwrap_or(0);
                let outers: Paths = uni
                    .into_iter()
                    .filter(|p| area(p).abs() == outer_area)
                    .collect();
                let rho = (f64::from(rr) - f64::from(cw / 2)) - f64::from(off);
                let mut k2 = Clipper::new(0);
                k2.add_paths(&outers, PolyType::Subject, true).unwrap();
                if rho > 0.0 {
                    let nin = outline::segment_count(rho, code, Some(std::f64::consts::PI));
                    let m = 2 * nin;
                    let rnd = |v: f64| v.round() as i64;
                    let inner: Path = (0..m)
                        .map(|j| {
                            let a = f64::from(j) * (std::f64::consts::TAU / f64::from(m));
                            IntPoint::new(
                                rnd(a.cos() * rho) + i64::from(at.0),
                                rnd(a.sin() * rho) + i64::from(at.1),
                            )
                        })
                        .collect();
                    k2.add_path(&inner, PolyType::Clip, true).unwrap();
                }
                for q in k2
                    .execute(
                        ClipType::Difference,
                        PolyFillType::NonZero,
                        PolyFillType::NonZero,
                    )
                    .unwrap()
                    .unwrap_or_default()
                {
                    clip.add_path(&q, PolyType::Subject, true).unwrap();
                }
                continue;
            }
            add(clip, outline::circle_outline(at, rr, cw, off, flags), true);
        }
        for w in plain.children_named("wire").filter(|e| on(e)) {
            let curve = w
                .attr("curve")
                .and_then(|v| v.parse::<f64>().ok())
                .unwrap_or(0.0);
            let shape = crate::outline::WireShape {
                start: (
                    w.attr("x1").and_then(u).unwrap_or(0),
                    w.attr("y1").and_then(u).unwrap_or(0),
                ),
                end: (
                    w.attr("x2").and_then(u).unwrap_or(0),
                    w.attr("y2").and_then(u).unwrap_or(0),
                ),
                width: w.attr("width").and_then(u).unwrap_or(0),
                curve: (curve * 1e6).round() as i32,
                styles: crate::outline::CapStyles {
                    end_cap: 1,
                    join: 1,
                    setting: 16,
                },
            };
            let caps = crate::outline::wire_caps(1, 1, 16, None, curve);
            add(
                clip,
                outline::wire_outline(
                    &shape,
                    off,
                    (if curve != 0.0 {
                        outline::ARC_BY_COUNT
                    } else {
                        0
                    }) | flags,
                    caps,
                ),
                false,
            );
        }
        let keep = doc
            .root
            .child("drawing")
            .and_then(|d| d.child("settings"))
            .is_some_and(|st| {
                st.children_named("setting")
                    .any(|e| e.attr("keepoldvectorfont") == Some("yes"))
            });
        let font = if keep {
            crate::eagle::vfont::VectorFont::old()
        } else {
            crate::eagle::vfont::VectorFont::standard()
        };
        for t in plain.children_named("text").filter(|e| on(e)) {
            for w in text_wires(&font, t, None) {
                let shape = crate::outline::WireShape {
                    start: w.start,
                    end: w.end,
                    width: w.width,
                    curve: (w.curve * 1e6).round() as i32,
                    styles: crate::outline::CapStyles {
                        end_cap: 1,
                        join: 1,
                        setting: 16,
                    },
                };
                let caps = crate::outline::wire_caps(1, 1, 16, None, w.curve);
                let tfl = flags;
                add(
                    clip,
                    outline::wire_outline(
                        &shape,
                        off,
                        (if w.curve != 0.0 {
                            outline::ARC_BY_COUNT
                        } else {
                            0
                        }) | tfl,
                        caps,
                    ),
                    false,
                );
            }
        }
    }
    for el in board
        .child("elements")
        .into_iter()
        .flat_map(|e| e.children_named("element"))
    {
        let Some(pkg) = package(board, el) else {
            continue;
        };
        let ef = rot_flags(el.attr("rot"));
        let t = Transform::new(
            ef,
            (
                el.attr("x").and_then(u).unwrap_or(0),
                el.attr("y").and_then(u).unwrap_or(0),
            ),
            None,
        );
        let want = if ef & 0x1000 != 0 { 17 - layer } else { layer };
        let pon = |e: &E| e.attr("layer").and_then(|v| v.parse::<i32>().ok()) == Some(want);
        for c in pkg.children_named("circle").filter(|e| pon(e)) {
            let at = t.apply((
                c.attr("x").and_then(u).unwrap_or(0),
                c.attr("y").and_then(u).unwrap_or(0),
            ));
            let (rr, cw) = (
                c.attr("radius").and_then(u).unwrap_or(0),
                c.attr("width").and_then(u).unwrap_or(0),
            );

            if off != 0 && cw != 0 {
                for q in circle_arc_obstacle(at, rr, cw, off, flags) {
                    clip.add_path(&q, PolyType::Subject, true).unwrap();
                }
            } else if off != 0 {
                add(
                    clip,
                    vec![Piece::Contour(outline::circle(
                        at.0,
                        at.1,
                        2 * (rr + cw / 2 + off),
                        crate::outline::flag_code(flags),
                        0.0,
                        0,
                    ))],
                    false,
                );
            } else {
                add(clip, outline::circle_outline(at, rr, cw, off, flags), true);
            }
        }
        for r in pkg.children_named("rectangle").filter(|e| pon(e)) {
            let a = t.apply((
                r.attr("x1").and_then(u).unwrap_or(0),
                r.attr("y1").and_then(u).unwrap_or(0),
            ));
            let b = t.apply((
                r.attr("x2").and_then(u).unwrap_or(0),
                r.attr("y2").and_then(u).unwrap_or(0),
            ));
            add(clip, outline::rectangle_outline(a, b, 0, off, flags), false);
        }
        let keep = doc
            .root
            .child("drawing")
            .and_then(|d| d.child("settings"))
            .is_some_and(|st| {
                st.children_named("setting")
                    .any(|e| e.attr("keepoldvectorfont") == Some("yes"))
            });
        let font = if keep {
            crate::eagle::vfont::VectorFont::old()
        } else {
            crate::eagle::vfont::VectorFont::standard()
        };
        for tx in pkg.children_named("text").filter(|e| pon(e)) {
            let uu = |k: &str| tx.attr(k).and_then(u).unwrap_or(0);
            let align = match tx.attr("align").unwrap_or("bottom-left") {
                "bottom-left" => 0,
                "bottom-center" => 1,
                "bottom-right" => 2,
                "center-left" => 3,
                "center" => 4,
                "center-right" => 5,
                "top-left" => 6,
                "top-center" => 7,
                "top-right" => 8,
                _ => 0,
            };
            let trot = rot_flags(tx.attr("rot"))
                | if tx.attr("rot").is_some_and(|r| r.contains('S')) {
                    0x4000
                } else {
                    0
                };
            let rot = crate::eagle::vfont::compose(trot, ef);
            let ratio: u8 = tx.attr("ratio").and_then(|v| v.parse().ok()).unwrap_or(8);
            let distance: i32 = tx
                .attr("distance")
                .and_then(|v| v.parse().ok())
                .unwrap_or(50);
            let at = t.apply((uu("x"), uu("y")));
            for w in &font.decompose(&crate::eagle::vfont::TextPlacement {
                text: &tx.text(),
                size: uu("size"),
                ratio,
                rotation: rot,
                at,
                align,
                distance,
            }) {
                let shape = crate::outline::WireShape {
                    start: w.start,
                    end: w.end,
                    width: w.width,
                    curve: (w.curve * 1e6).round() as i32,
                    styles: crate::outline::CapStyles {
                        end_cap: 1,
                        join: 1,
                        setting: 16,
                    },
                };
                let caps = crate::outline::wire_caps(1, 1, 16, None, w.curve);
                add(
                    clip,
                    outline::wire_outline(
                        &shape,
                        off,
                        (if w.curve != 0.0 {
                            outline::ARC_BY_COUNT
                        } else {
                            0
                        }) | flags,
                        caps,
                    ),
                    false,
                );
            }
        }
        for w in pkg.children_named("wire").filter(|e| pon(e)) {
            let curve = w
                .attr("curve")
                .and_then(|v| v.parse::<f64>().ok())
                .unwrap_or(0.0);
            let shape = crate::outline::WireShape {
                start: t.apply((
                    w.attr("x1").and_then(u).unwrap_or(0),
                    w.attr("y1").and_then(u).unwrap_or(0),
                )),
                end: t.apply((
                    w.attr("x2").and_then(u).unwrap_or(0),
                    w.attr("y2").and_then(u).unwrap_or(0),
                )),
                width: w.attr("width").and_then(u).unwrap_or(0),
                curve: (curve * 1e6).round() as i32,
                styles: crate::outline::CapStyles {
                    end_cap: 1,
                    join: 1,
                    setting: 16,
                },
            };
            let caps = crate::outline::wire_caps(1, 1, 16, None, curve);
            add(
                clip,
                outline::wire_outline(
                    &shape,
                    off,
                    (if curve != 0.0 {
                        outline::ARC_BY_COUNT
                    } else {
                        0
                    }) | flags,
                    caps,
                ),
                false,
            );
        }
    }
    n
}

pub fn text_wires(
    font: &crate::eagle::vfont::VectorFont,
    t: &E,
    _parent: Option<&Transform>,
) -> Vec<crate::eagle::vfont::Stroke> {
    let uu = |k: &str| t.attr(k).and_then(u).unwrap_or(0);
    let align = match t.attr("align").unwrap_or("bottom-left") {
        "bottom-left" => 0,
        "bottom-center" => 1,
        "bottom-right" => 2,
        "center-left" => 3,
        "center" => 4,
        "center-right" => 5,
        "top-left" => 6,
        "top-center" => 7,
        "top-right" => 8,
        _ => 0,
    };
    let rot = rot_flags(t.attr("rot"))
        | if t.attr("rot").is_some_and(|r| r.contains('S')) {
            0x4000
        } else {
            0
        };
    let ratio: u8 = t.attr("ratio").and_then(|v| v.parse().ok()).unwrap_or(8);
    let distance: i32 = t
        .attr("distance")
        .and_then(|v| v.parse().ok())
        .unwrap_or(50);
    font.decompose(&crate::eagle::vfont::TextPlacement {
        text: &t.text(),
        size: uu("size"),
        ratio,
        rotation: rot,
        at: (uu("x"), uu("y")),
        align,
        distance,
    })
}

pub fn pads_copper(doc: &XmlDocument, layer: i32) -> Paths {
    let mut clip = Clipper::new(0);
    contacts(doc, layer, &mut clip, None);

    clip.execute(
        ClipType::Union,
        PolyFillType::Positive,
        PolyFillType::Positive,
    )
    .unwrap()
    .unwrap_or_default()
}

pub fn contact_signals(doc: &XmlDocument) -> std::collections::HashMap<(String, String), String> {
    let board = doc.root.child("drawing").unwrap().child("board").unwrap();
    let mut m = std::collections::HashMap::new();
    if let Some(sigs) = board.child("signals") {
        for s in sigs.children_named("signal") {
            for c in s.children_named("contactref") {
                if let (Some(e), Some(p)) = (c.attr("element"), c.attr("pad")) {
                    m.insert(
                        (e.to_string(), p.to_string()),
                        s.attr("name").unwrap_or_default().to_string(),
                    );
                }
            }
        }
    }
    m
}

/// Adds the contacts on `layer` whose signal is `want` (None: no signal).
pub fn contacts(doc: &XmlDocument, layer: i32, clip: &mut Clipper, want: Option<&str>) -> usize {
    contacts_off(doc, layer, clip, want, 0, 0, &mut Contacts::default())
}

/// As [`contacts`], each outline grown by `off` (SMDs by `off_smd`); pushes each contact's centre and its half size.
pub fn contacts_off(
    doc: &XmlDocument,
    layer: i32,
    clip: &mut Clipper,
    want: Option<&str>,
    off: i32,
    off_smd: i32,
    info: &mut Contacts,
) -> usize {
    let sigmap = contact_signals(doc);
    let mut added = 0;
    let board = doc.root.child("drawing").unwrap().child("board").unwrap();
    let p = params(board);
    let rules = PadShapeRules::default();
    for el in board
        .child("elements")
        .into_iter()
        .flat_map(|e| e.children_named("element"))
    {
        let ename = el.attr("name").unwrap_or_default();
        let ok = |c: &E| {
            sigmap
                .get(&(
                    ename.to_string(),
                    c.attr("name").unwrap_or_default().to_string(),
                ))
                .map(String::as_str)
                == want
        };
        let Some(pkg) = package(board, el) else {
            continue;
        };
        let ef = rot_flags(el.attr("rot"));
        let t = Transform::new(
            ef,
            (
                el.attr("x").and_then(u).unwrap_or(0),
                el.attr("y").and_then(u).unwrap_or(0),
            ),
            None,
        );
        let rr = crate::outline::SmdRoundness {
            fraction: p
                .get("srRoundness")
                .and_then(|v| v.parse().ok())
                .unwrap_or(0.0),
            minimum: len(&p, "srMinRoundness", 0.0),
            maximum: len(&p, "srMaxRoundness", 0.0),
        };
        for smd in pkg.children_named("smd") {
            let sl: i32 = smd.attr("layer").and_then(|v| v.parse().ok()).unwrap_or(1);
            let on = if ef & 0x1000 != 0 {
                if sl == 1 { 16 } else { 1 }
            } else {
                sl
            };
            if on != layer || !ok(smd) {
                continue;
            }
            let pos = (
                smd.attr("x").and_then(u).unwrap_or(0),
                smd.attr("y").and_then(u).unwrap_or(0),
            );
            let (dx, dy) = (
                smd.attr("dx").and_then(u).unwrap_or(0),
                smd.attr("dy").and_then(u).unwrap_or(0),
            );
            let own: u8 = smd
                .attr("roundness")
                .and_then(|v| v.parse().ok())
                .unwrap_or(0);
            let g = crate::outline::SmdGeometry {
                at: t.apply(pos),
                dx,
                dy,
                roundness: crate::outline::smd_roundness(&rr, false, dx, dy, own),
                flags: contact_flags(smd.attr("rot"), el.attr("rot")),
            };
            let quarter = (g.flags & 0xfff) % 2048 == 1024;
            info.centres.push((
                g.at,
                if quarter { dy / 2 } else { dx / 2 },
                if quarter { dx / 2 } else { dy / 2 },
            ));
            info.angles.push((g.flags & 0xfff, dx / 2, dy / 2));
            info.outlines.push(Vec::new());
            for piece in outline::smd_outline(
                &g,
                ContactLayer::Copper,
                off_smd,
                if off_smd != 0 { OBSTACLE_FLAGS } else { 0 },
            ) {
                if let Piece::Contour(c) = piece {
                    info.outlines.last_mut().unwrap().push(path_of(&c));
                    clip.add_path(&path_of(&c), PolyType::Subject, true)
                        .unwrap();
                    added += 1;
                }
            }
        }
        for pad in pkg.children_named("pad") {
            if !ok(pad) {
                continue;
            }
            let pos = (
                pad.attr("x").and_then(u).unwrap_or(0),
                pad.attr("y").and_then(u).unwrap_or(0),
            );
            let drill = pad.attr("drill").and_then(u).unwrap_or(0);
            let own = pad.attr("diameter").and_then(u).unwrap_or(0);
            let shape = match pad.attr("shape").unwrap_or("round") {
                "square" => 0,
                "round" => 1,
                "octagon" => 2,
                "long" => 3,
                "offset" => 4,
                "slot" => 5,
                _ => 1,
            };
            let slot_length = pad.attr("slotLength").and_then(u).unwrap_or(0);
            let d = ring(&p, if layer == 1 { "PadTop" } else { "PadBottom" }, drill).max(own);
            let flags = contact_flags(pad.attr("rot"), el.attr("rot"));
            let g = PadGeometry {
                at: t.apply(pos),
                drill,
                shape,
                slot_length,
                flags,
            };
            let e = if shape == 5 {
                slot_length.wrapping_sub(drill)
            } else {
                outline::pad_elongation(&rules, shape, d)
            };
            let quarter = (flags & 0xfff) % 2048 == 1024;
            let (lx, sy) = (d / 2 + e / 2, d / 2);
            if shape == 3 || shape == 5 {
                info.centres.push((
                    g.at,
                    if quarter { sy } else { lx },
                    if quarter { lx } else { sy },
                ));
            } else {
                info.centres.push((g.at, d / 2, d / 2));
            }
            if shape == 3 || shape == 5 {
                info.angles.push((flags & 0xfff, lx, sy));
            } else {
                info.angles.push((0, d / 2, d / 2));
            }
            info.outlines.push(Vec::new());
            for piece in outline::pad_outline(
                &g,
                &rules,
                ContactLayer::Copper,
                d,
                shape,
                off,
                if off != 0 { OBSTACLE_FLAGS } else { 0 },
            ) {
                if let Piece::Contour(c) = piece {
                    info.outlines.last_mut().unwrap().push(path_of(&c));
                    clip.add_path(&path_of(&c), PolyType::Subject, true)
                        .unwrap();
                    added += 1;
                }
            }
        }
    }
    added
}

/// A pour outline grown by half the pour width, the outer edge of its copper.
pub(crate) fn grown_outline(ring: &Path, width: i32) -> Paths {
    let mut co = crate::clipper::ClipperOffset::new(2.0, 0.25);
    co.arc_tolerance = 0.02 * f64::from(width) / 2.0;
    co.add_path(
        ring,
        crate::clipper::JoinType::Round,
        crate::clipper::EndType::ClosedPolygon,
    );
    co.execute(f64::from(width) / 2.0).unwrap()
}

/// The holes of `area` to keep: each hole belongs to the smallest island of `area` that
/// contains it, and stays only when that island is among the kept `islands`.
pub(crate) fn kept_holes(area: &Paths, islands: &Paths) -> Paths {
    let sarea = |p: &Path| {
        let mut a = 0i128;
        for i in 0..p.len() {
            let (q, r) = (p[i], p[(i + 1) % p.len()]);
            a += i128::from(q.x) * i128::from(r.y) - i128::from(r.x) * i128::from(q.y);
        }
        a.abs()
    };
    let mut out = Paths::new();
    for hole in area.iter().filter(|q| !crate::clipper::orientation(q)) {
        let owner = area
            .iter()
            .filter(|q| {
                crate::clipper::orientation(q) && crate::clipper::point_in_polygon(hole[0], q) != 0
            })
            .min_by_key(|q| sarea(q));
        if owner.is_some_and(|o| islands.contains(o)) {
            out.push(hole.clone());
        }
    }
    out
}

/// The kept thermal spoke pen lines of signal `name`'s contacts on `layer`.
///
/// Every such contact has spokes, inside the pour or not. A spoke is kept when, cut by
/// the outline and the obstacles, it reaches strictly past the contact's half size plus
/// the thermal gap plus half the pour width. The copper drawn (`drawn`) then runs from
/// the contact's centre to a quarter of the pour width past the gap; the orphan test
/// takes the spokes whole.
#[allow(clippy::too_many_arguments)]
pub(crate) fn spokes(
    doc: &XmlDocument,
    layer: i32,
    name: Option<&str>,
    ti: i32,
    width: i32,
    ring: &Path,
    obstacles: &Paths,
    drawn: bool,
) -> Paths {
    let mut out = Paths::new();
    let mut bare = Contacts::default();
    contacts_off(doc, layer, &mut Clipper::new(0), name, 0, 0, &mut bare);
    let mut gap = Contacts::default();
    contacts_off(doc, layer, &mut Clipper::new(0), name, ti, ti, &mut gap);
    let (c2, angs, gapped) = (bare.centres, bare.angles, gap.outlines);
    let grown = grown_outline(ring, width);
    for (ci, ((x, y), hx, hy)) in c2.into_iter().enumerate() {
        let (lx, ly) = { (i64::from(hx + ti + width), i64::from(hy + ti + width)) };
        let (x, y) = (i64::from(x), i64::from(y));
        let (a12, ux, uy) = angs[ci];
        let general = a12 % 1024 != 0;
        let rays: Vec<Ray> = if general {
            let th = f64::from(a12) / 4096.0 * std::f64::consts::TAU;
            let (c, s) = (th.cos(), th.sin());
            let (lu, lv) = { (f64::from(ux + ti + width), f64::from(uy + ti + width)) };
            let mut v = Vec::new();
            for (dxl, dyl, l, h) in [
                (1.0, 0.0, lu, f64::from(ux)),
                (-1.0, 0.0, lu, f64::from(ux)),
                (0.0, 1.0, lv, f64::from(uy)),
                (0.0, -1.0, lv, f64::from(uy)),
            ] {
                let (ex, ey) = (dxl * c - dyl * s, dxl * s + dyl * c);
                let rr = |v: f64| v.round() as i64;
                v.push((
                    [(x, y), (x + rr(ex * l), y + rr(ey * l))],
                    (x + rr(ex * h), y + rr(ey * h)),
                ));
            }
            v
        } else {
            vec![
                ([(x, y), (x + lx, y)], (x + lx - i64::from(ti + width), y)),
                ([(x, y), (x - lx, y)], (x - lx + i64::from(ti + width), y)),
                ([(x, y), (x, y + ly)], (x, y + ly - i64::from(ti + width))),
                ([(x, y), (x, y - ly)], (x, y - ly + i64::from(ti + width))),
            ]
        };
        for (ri, (seg, start)) in rays.into_iter().enumerate() {
            {
                let mut k = Clipper::new(0);
                let piece: Path = {
                    let (ddx, ddy) = ((seg[1].0 - seg[0].0) as f64, (seg[1].1 - seg[0].1) as f64);
                    let dl = ddx.hypot(ddy);
                    let o = f64::from(ti);
                    let s2 = (
                        start.0 + (ddx / dl * o).round() as i64,
                        start.1 + (ddy / dl * o).round() as i64,
                    );
                    vec![IntPoint::new(s2.0, s2.1), IntPoint::new(seg[1].0, seg[1].1)]
                };
                k.add_path(&piece, PolyType::Subject, false).unwrap();
                for (j, q) in gapped.iter().enumerate() {
                    if j != ci {
                        k.add_paths(q, PolyType::Clip, true).unwrap();
                    }
                }
                let hit = {
                    !k.execute_tree(
                        ClipType::Intersection,
                        PolyFillType::NonZero,
                        PolyFillType::NonZero,
                    )
                    .map(|t| t.open_paths())
                    .unwrap_or_default()
                    .is_empty()
                };
                if hit {
                    continue;
                }
            }

            // The spoke within the pour's outline, less the other signals' obstacles.
            let line: Path = seg.iter().map(|&(a, b)| IntPoint::new(a, b)).collect();
            let mut k = Clipper::new(0);
            k.add_path(&line, PolyType::Subject, false).unwrap();
            k.add_paths(&grown, PolyType::Clip, true).unwrap();
            let inside = k
                .execute_tree(
                    ClipType::Intersection,
                    PolyFillType::NonZero,
                    PolyFillType::NonZero,
                )
                .map(|t| t.open_paths())
                .unwrap_or_default();
            // A spoke lying along the grown outline does not count as inside it.
            let inside: Paths = inside
                .into_iter()
                .filter(|q| {
                    q.len() != 2
                        || crate::clipper::point_in_polygon(
                            IntPoint::new((q[0].x + q[1].x) / 2, (q[0].y + q[1].y) / 2),
                            &grown[0],
                        ) != -1
                })
                .collect();
            let pieces: Paths = {
                let mut k = Clipper::new(0);
                k.add_paths(&inside, PolyType::Subject, false).unwrap();
                k.add_paths(obstacles, PolyType::Clip, true).unwrap();

                k.execute_tree(
                    ClipType::Difference,
                    PolyFillType::NonZero,
                    PolyFillType::NonZero,
                )
                .map(|t| t.open_paths())
                .unwrap_or_default()
            };
            for pc in pieces {
                {
                    let horiz = seg[0].1 == seg[1].1;
                    let along_x = if general { ri < 2 } else { horiz };
                    let reach = if general {
                        pc.iter()
                            .map(|q| (((q.x - x) as f64).hypot((q.y - y) as f64)).round() as i64)
                            .max()
                            .unwrap_or(0)
                    } else {
                        pc.iter()
                            .map(|q| {
                                if horiz {
                                    (q.x - x).abs()
                                } else {
                                    (q.y - y).abs()
                                }
                            })
                            .max()
                            .unwrap_or(0)
                    };
                    let need = if general {
                        i64::from(if along_x { ux } else { uy } + ti + width / 2)
                    } else {
                        i64::from(if horiz { hx } else { hy } + ti + width / 2)
                    };
                    if reach <= need {
                        continue;
                    }
                }
                // The drawn spoke reaches a quarter of the pour width past the gap.
                let lim = if general {
                    f64::from(if ri < 2 { ux } else { uy } + ti + width / 4)
                } else {
                    f64::from(if seg[0].1 == seg[1].1 { hx } else { hy } + ti + width / 4)
                };
                let (ddx, ddy) = ((seg[1].0 - seg[0].0) as f64, (seg[1].1 - seg[0].1) as f64);
                let dl = ddx.hypot(ddy);
                let along = |q: &IntPoint| ((q.x - x) as f64 * ddx + (q.y - y) as f64 * ddy) / dl;
                let end = IntPoint::new(
                    x + (ddx / dl * lim).round() as i64,
                    y + (ddy / dl * lim).round() as i64,
                );
                let mut pc = pc;
                if drawn && pc.len() == 2 {
                    let far = usize::from(along(&pc[1]) > along(&pc[0]));
                    if along(&pc[far]) > lim {
                        pc[far] = end;
                    }
                    if along(&pc[1 - far]) >= lim {
                        continue;
                    }
                    // The drawn spoke starts at the contact's centre, so it reaches the
                    // contact even where the contact lies outside the pour.
                    pc[1 - far] = IntPoint::new(x, y);
                }
                out.push(pc);
            }
        }
    }
    out
}

/// Each signal's copper on `layer`, in board order (signals with none left out).
///
/// `pours` holds every pour filled so far; a pour is cut back from the finished copper
/// of other signals' pours of lower rank on the same layer, and replaces its own entry.
pub fn per_signal_copper(
    doc: &XmlDocument,
    layer: i32,
    pours: &mut Vec<PourEntry>,
) -> Vec<(String, Paths)> {
    signal_copper(doc, layer, pours, None)
}

/// A polygon's poured copper on one layer: its signal, its place among the signal's
/// polygons, and the copper's contours (islands counter-clockwise, holes clockwise).
pub(crate) type PourIslands = (String, usize, Paths);

/// As [`per_signal_copper`], each polygon's own poured copper also pushed to `islands`.
pub(crate) fn signal_copper(
    doc: &XmlDocument,
    layer: i32,
    pours: &mut Vec<PourEntry>,
    mut islands: Option<&mut Vec<PourIslands>>,
) -> Vec<(String, Paths)> {
    let board = doc.root.child("drawing").unwrap().child("board").unwrap();
    let p = params(board);
    let mut all = Vec::new();
    let Some(sigs) = board.child("signals") else {
        return all;
    };
    for sig in sigs.children_named("signal") {
        let mut clip = Clipper::new(0);
        let mut n = 0;
        let on: Vec<&E> = sig
            .children_named("wire")
            .filter(|w| w.attr("layer").and_then(|v| v.parse::<i32>().ok()) == Some(layer))
            .collect();
        let ends = |w: &E| {
            (
                (
                    w.attr("x1").and_then(u).unwrap_or(0),
                    w.attr("y1").and_then(u).unwrap_or(0),
                ),
                (
                    w.attr("x2").and_then(u).unwrap_or(0),
                    w.attr("y2").and_then(u).unwrap_or(0),
                ),
            )
        };
        for (wi, w) in on.iter().enumerate() {
            let (a, b) = ends(w);
            let meets = |q: (i32, i32)| {
                on.iter().enumerate().any(|(k, o)| {
                    k != wi && {
                        let (c, d) = ends(o);
                        c == q || d == q
                    }
                })
            };
            let joined = (meets(a), meets(b));
            let curve = w
                .attr("curve")
                .and_then(|v| v.parse::<f64>().ok())
                .unwrap_or(0.0);
            let cap = if w.attr("cap") == Some("flat") { 0 } else { 1 };
            let shape = crate::outline::WireShape {
                start: (
                    w.attr("x1").and_then(u).unwrap_or(0),
                    w.attr("y1").and_then(u).unwrap_or(0),
                ),
                end: (
                    w.attr("x2").and_then(u).unwrap_or(0),
                    w.attr("y2").and_then(u).unwrap_or(0),
                ),
                width: w.attr("width").and_then(u).unwrap_or(0),
                curve: (curve * 1e6).round() as i32,
                styles: crate::outline::CapStyles {
                    end_cap: cap,
                    join: 1,
                    setting: 16,
                },
            };
            let caps = crate::outline::wire_caps(cap, 1, 16, Some(joined), curve);
            for piece in outline::wire_outline(
                &shape,
                0,
                if curve != 0.0 {
                    outline::ARC_BY_COUNT
                } else {
                    0
                },
                caps,
            ) {
                if let Piece::Contour(c) = piece {
                    clip.add_path(&path_of(&c), PolyType::Subject, true)
                        .unwrap();
                    n += 1;
                }
            }
        }
        for v in sig.children_named("via") {
            let Some(d) = via_diameter(&p, v, layer) else {
                continue;
            };
            let drill = v.attr("drill").and_then(u).unwrap_or(0);
            let shape = match v.attr("shape").unwrap_or("round") {
                "square" => 0,
                "octagon" => 2,
                _ => 1,
            };
            let at = (
                v.attr("x").and_then(u).unwrap_or(0),
                v.attr("y").and_then(u).unwrap_or(0),
            );
            for piece in outline::via_outline(at, drill, ContactLayer::Copper, d, shape, 0, 0) {
                if let Piece::Contour(c) = piece {
                    clip.add_path(&path_of(&c), PolyType::Subject, true)
                        .unwrap();
                    n += 1;
                }
            }
        }
        for (pi, poly) in sig
            .children_named("polygon")
            .enumerate()
            .filter(|(_, g)| g.attr("layer").and_then(|v| v.parse::<i32>().ok()) == Some(layer))
        {
            let vs: Vec<((i32, i32), i32)> = poly
                .children_named("vertex")
                .map(|v| {
                    (
                        (
                            v.attr("x").and_then(u).unwrap_or(0),
                            v.attr("y").and_then(u).unwrap_or(0),
                        ),
                        v.attr("curve")
                            .and_then(|c| c.parse::<f64>().ok())
                            .map_or(0, |c| (c * 1e6).round() as i32),
                    )
                })
                .collect();
            let width = poly.attr("width").and_then(u).unwrap_or(0);
            let mut ring = pour_contour(&vs);
            // An outline that crosses itself is not poured.
            if self_crossing(&ring) {
                continue;
            }
            if !crate::clipper::orientation(&ring) {
                ring.reverse();
            }
            let hatch = poly.attr("pour") == Some("hatch");
            // The pour starts from its contour closed by half its width: grown with
            // mitred corners, then shrunk with round corners at a 1 um tolerance;
            // then it is kept inside the board outline.
            let d = f64::from(width) / 2.0;
            let mut area = closing(&ring, d);
            let (outs, _) = dimension_loops(doc);
            if !outs.is_empty() {
                let mut c = Clipper::new(0);
                c.add_paths(&area, PolyType::Subject, true).unwrap();
                for o in &outs {
                    let q: Path = o.iter().map(|&(x, y)| IntPoint::new(x, y)).collect();
                    c.add_path(&q, PolyType::Clip, true).unwrap();
                }
                area = c
                    .execute(
                        ClipType::Intersection,
                        PolyFillType::NonZero,
                        PolyFillType::NonZero,
                    )
                    .unwrap()
                    .unwrap_or_default();
            }
            let iso = poly.attr("isolate").and_then(u).unwrap_or(0);
            let ww = len(&p, "mdWireWire", 0.0);
            let wv = len(&p, "mdWireVia", 0.0);
            let mut obs = Clipper::new(0);
            let me = sig.attr("name");
            for other in sigs
                .children_named("signal")
                .filter(|t| t.attr("name") != me)
            {
                for w in other
                    .children_named("wire")
                    .filter(|w| w.attr("layer").and_then(|v| v.parse::<i32>().ok()) == Some(layer))
                {
                    let curve = w
                        .attr("curve")
                        .and_then(|v| v.parse::<f64>().ok())
                        .unwrap_or(0.0);
                    let shape = crate::outline::WireShape {
                        start: (
                            w.attr("x1").and_then(u).unwrap_or(0),
                            w.attr("y1").and_then(u).unwrap_or(0),
                        ),
                        end: (
                            w.attr("x2").and_then(u).unwrap_or(0),
                            w.attr("y2").and_then(u).unwrap_or(0),
                        ),
                        width: w.attr("width").and_then(u).unwrap_or(0),
                        curve: (curve * 1e6).round() as i32,
                        styles: crate::outline::CapStyles {
                            end_cap: 1,
                            join: 1,
                            setting: 16,
                        },
                    };
                    let caps = crate::outline::wire_caps(1, 1, 16, None, curve);
                    for piece in outline::wire_outline(
                        &shape,
                        iso.max(ww) + width / 2,
                        (if curve != 0.0 {
                            outline::ARC_BY_COUNT
                        } else {
                            0
                        }) | OBSTACLE_FLAGS,
                        caps,
                    ) {
                        if let Piece::Contour(cc) = piece {
                            obs.add_path(&path_of(&cc), PolyType::Subject, true)
                                .unwrap();
                        }
                    }
                }
                for v in other.children_named("via") {
                    let Some(d) = via_diameter(&p, v, layer) else {
                        continue;
                    };
                    let drill = v.attr("drill").and_then(u).unwrap_or(0);
                    let at = (
                        v.attr("x").and_then(u).unwrap_or(0),
                        v.attr("y").and_then(u).unwrap_or(0),
                    );
                    let vshape = {
                        match v.attr("shape").unwrap_or("round") {
                            "square" => 0,
                            "octagon" => 2,
                            _ => 1,
                        }
                    };
                    for piece in outline::via_outline(
                        at,
                        drill,
                        ContactLayer::Copper,
                        d,
                        vshape,
                        iso.max(wv) + width / 2,
                        OBSTACLE_FLAGS,
                    ) {
                        if let Piece::Contour(cc) = piece {
                            obs.add_path(&path_of(&cc), PolyType::Subject, true)
                                .unwrap();
                        }
                    }
                }
            }
            let w2 = width / 2;
            let wp = len(&p, "mdWirePad", 0.0);
            for other in sigs
                .children_named("signal")
                .filter(|t| t.attr("name") != me)
            {
                contacts_off(
                    doc,
                    layer,
                    &mut obs,
                    other.attr("name"),
                    iso.max(wp) + w2,
                    iso.max(wp) + w2,
                    &mut Contacts::default(),
                );
            }
            contacts_off(
                doc,
                layer,
                &mut obs,
                None,
                iso.max(wp) + w2,
                iso.max(wp) + w2,
                &mut Contacts::default(),
            );
            let cd = len(&p, "mdCopperDimension", 1.016);
            if let Some(plain) = board.child("plain") {
                for w in plain
                    .children_named("wire")
                    .filter(|w| w.attr("layer") == Some("20"))
                {
                    let curve = w
                        .attr("curve")
                        .and_then(|v| v.parse::<f64>().ok())
                        .unwrap_or(0.0);
                    let shape = crate::outline::WireShape {
                        start: (
                            w.attr("x1").and_then(u).unwrap_or(0),
                            w.attr("y1").and_then(u).unwrap_or(0),
                        ),
                        end: (
                            w.attr("x2").and_then(u).unwrap_or(0),
                            w.attr("y2").and_then(u).unwrap_or(0),
                        ),
                        width: w.attr("width").and_then(u).unwrap_or(0),
                        curve: (curve * 1e6).round() as i32,
                        styles: crate::outline::CapStyles {
                            end_cap: 1,
                            join: 1,
                            setting: 16,
                        },
                    };
                    let caps = crate::outline::wire_caps(1, 1, 16, None, curve);
                    for piece in outline::wire_outline(
                        &shape,
                        cd + w2,
                        (if curve != 0.0 {
                            outline::ARC_BY_COUNT
                        } else {
                            0
                        }) | OBSTACLE_FLAGS,
                        caps,
                    ) {
                        if let Piece::Contour(cc) = piece {
                            obs.add_path(&path_of(&cc), PolyType::Subject, true)
                                .unwrap();
                        }
                    }
                }
            }
            plain_copper(doc, layer, &mut obs, iso.max(ww) + w2, OBSTACLE_FLAGS);
            let cd = len(&p, "mdCopperDimension", 1.016);
            let mut hs: Vec<((i32, i32), i32)> = Vec::new();
            for h in board
                .child("plain")
                .into_iter()
                .flat_map(|p| p.elements())
                .filter(|e| e.name == "hole")
            {
                hs.push((
                    (
                        h.attr("x").and_then(u).unwrap_or(0),
                        h.attr("y").and_then(u).unwrap_or(0),
                    ),
                    h.attr("drill").and_then(u).unwrap_or(0),
                ));
            }
            for el in board
                .child("elements")
                .into_iter()
                .flat_map(|e| e.elements())
                .filter(|e| e.name == "element")
            {
                let Some(pkg) = package(board, el) else {
                    continue;
                };
                let t = Transform::new(
                    rot_flags(el.attr("rot")),
                    (
                        el.attr("x").and_then(u).unwrap_or(0),
                        el.attr("y").and_then(u).unwrap_or(0),
                    ),
                    None,
                );
                for h in pkg.elements().filter(|e| e.name == "hole") {
                    hs.push((
                        t.apply((
                            h.attr("x").and_then(u).unwrap_or(0),
                            h.attr("y").and_then(u).unwrap_or(0),
                        )),
                        h.attr("drill").and_then(u).unwrap_or(0),
                    ));
                }
            }
            for (at, d) in hs {
                for piece in outline::hole_outline(at, d, cd + w2, OBSTACLE_FLAGS) {
                    if let Piece::Contour(cc) = piece {
                        obs.add_path(&path_of(&cc), PolyType::Subject, true)
                            .unwrap();
                    }
                }
            }
            let ti = len(&p, "slThermalIsolate", 0.254);
            // The other signals' obstacles, before this signal's thermal gaps.
            let others = obs
                .clone()
                .execute(
                    ClipType::Union,
                    PolyFillType::NonZero,
                    PolyFillType::NonZero,
                )
                .unwrap()
                .unwrap_or_default();
            if poly.attr("thermals") != Some("no") {
                contacts_off(
                    doc,
                    layer,
                    &mut obs,
                    me,
                    ti + w2,
                    ti + w2,
                    &mut Contacts::default(),
                );
            }
            let rank: i32 = poly.attr("rank").and_then(|v| v.parse().ok()).unwrap_or(1);
            let cl = 320.0;
            for (s2, l2, r2, out, w_o) in pours.iter() {
                let extra = w_o / 2;
                if Some(s2.as_str()) != me && *l2 == layer && *r2 < rank {
                    let mut g = crate::clipper::ClipperOffset::new(2.0, 0.25);
                    g.arc_tolerance = cl;
                    let base: Paths = if extra > 0 {
                        let mut m = crate::clipper::ClipperOffset::new(2.0, 0.25);
                        m.add_paths(
                            out,
                            crate::clipper::JoinType::Miter,
                            crate::clipper::EndType::ClosedPolygon,
                        );
                        m.execute(f64::from(extra)).unwrap()
                    } else {
                        out.clone()
                    };
                    g.add_paths(
                        &base,
                        crate::clipper::JoinType::Round,
                        crate::clipper::EndType::ClosedPolygon,
                    );
                    for q in g.execute(f64::from(iso.max(ww) + w2)).unwrap() {
                        obs.add_path(&q, PolyType::Subject, true).unwrap();
                    }
                }
            }
            let ob = obs
                .execute(
                    ClipType::Union,
                    PolyFillType::NonZero,
                    PolyFillType::NonZero,
                )
                .unwrap()
                .unwrap_or_default();
            let mut cut = Clipper::new(0);
            cut.add_paths(&area, PolyType::Subject, true).unwrap();
            cut.add_paths(&ob, PolyType::Clip, true).unwrap();
            area = cut
                .execute(
                    ClipType::Difference,
                    PolyFillType::NonZero,
                    PolyFillType::NonZero,
                )
                .unwrap()
                .unwrap_or_default();
            if poly.attr("orphans") != Some("yes") {
                // Own copper on this layer: everything but the polygon itself.
                let mut own = Clipper::new(0);
                let mut any = false;
                for w in sig
                    .children_named("wire")
                    .filter(|w| w.attr("layer").and_then(|v| v.parse::<i32>().ok()) == Some(layer))
                {
                    let (a, b) = ends(w);
                    let shape = crate::outline::WireShape {
                        start: a,
                        end: b,
                        width: w.attr("width").and_then(u).unwrap_or(0),
                        curve: 0,
                        styles: crate::outline::CapStyles {
                            end_cap: 1,
                            join: 1,
                            setting: 16,
                        },
                    };
                    for piece in outline::wire_outline(
                        &shape,
                        0,
                        0,
                        crate::outline::wire_caps(1, 1, 16, None, 0.0),
                    ) {
                        if let Piece::Contour(cc) = piece {
                            own.add_path(&path_of(&cc), PolyType::Clip, true).unwrap();
                            any = true;
                        }
                    }
                }
                for v in sig.children_named("via") {
                    let Some(d) = via_diameter(&p, v, layer) else {
                        continue;
                    };
                    let drill = v.attr("drill").and_then(u).unwrap_or(0);
                    let at = (
                        v.attr("x").and_then(u).unwrap_or(0),
                        v.attr("y").and_then(u).unwrap_or(0),
                    );
                    for piece in outline::via_outline(at, drill, ContactLayer::Copper, d, 1, 0, 0) {
                        if let Piece::Contour(cc) = piece {
                            own.add_path(&path_of(&cc), PolyType::Clip, true).unwrap();
                            any = true;
                        }
                    }
                }
                let mut pads = Clipper::new(0);
                if contacts(doc, layer, &mut pads, me) > 0 {
                    for q in pads
                        .execute(
                            ClipType::Union,
                            PolyFillType::NonZero,
                            PolyFillType::NonZero,
                        )
                        .unwrap()
                        .unwrap_or_default()
                    {
                        own.add_path(&q, PolyType::Clip, true).unwrap();
                        any = true;
                    }
                }
                if poly.attr("thermals") != Some("no") {
                    let mut t = crate::clipper::ClipperOffset::new(2.0, 0.25);
                    for pc in spokes(
                        doc,
                        layer,
                        me,
                        len(&p, "slThermalIsolate", 0.254),
                        width,
                        &ring,
                        &others,
                        false,
                    ) {
                        t.add_path(
                            &pc,
                            crate::clipper::JoinType::Square,
                            crate::clipper::EndType::OpenButt,
                        );
                    }
                    for q in t.execute(2.0).unwrap() {
                        own.add_path(&q, PolyType::Clip, true).unwrap();
                        any = true;
                    }
                }
                if any {
                    let mut keep = Paths::new();
                    for island in area.iter().filter(|q| crate::clipper::orientation(q)) {
                        let mut t = own.clone();
                        t.add_path(island, PolyType::Subject, true).unwrap();
                        let hit = t
                            .execute(
                                ClipType::Intersection,
                                PolyFillType::NonZero,
                                PolyFillType::NonZero,
                            )
                            .unwrap()
                            .unwrap_or_default();

                        if !hit.is_empty() {
                            keep.push(island.clone());
                        }
                    }
                    let holes = kept_holes(&area, &keep);
                    keep.extend(holes);
                    area = keep;
                }
            }
            if hatch {
                // A hatched pour is written as the area its pen may cover, grown by
                // one unit, without the stroke or thermal spokes.
                let mut co = crate::clipper::ClipperOffset::new(2.0, 0.25);
                co.add_paths(
                    &area,
                    crate::clipper::JoinType::Round,
                    crate::clipper::EndType::ClosedPolygon,
                );
                let rank: i32 = poly.attr("rank").and_then(|v| v.parse().ok()).unwrap_or(1);
                pours.retain(|e| !(Some(e.0.as_str()) == sig.attr("name") && e.1 == layer));
                pours.push((
                    sig.attr("name").unwrap_or_default().to_string(),
                    layer,
                    rank,
                    area.clone(),
                    width,
                ));
                let grown = co.execute(1.0).unwrap();
                if let Some(s) = islands.as_deref_mut() {
                    s.push((
                        sig.attr("name").unwrap_or_default().to_string(),
                        pi,
                        grown.clone(),
                    ));
                }
                for q in grown {
                    clip.add_path(&q, PolyType::Subject, true).unwrap();
                    n += 1;
                }
                continue;
            }
            let mut co = crate::clipper::ClipperOffset::new(2.0, 0.25);
            co.arc_tolerance = 0.02 * f64::from(width) / 2.0;
            co.add_paths(
                &area,
                crate::clipper::JoinType::Round,
                crate::clipper::EndType::ClosedPolygon,
            );
            if poly.attr("thermals") != Some("no") {
                let et = crate::clipper::EndType::OpenButt;
                for pc in spokes(
                    doc,
                    layer,
                    sig.attr("name"),
                    len(&p, "slThermalIsolate", 0.254),
                    width,
                    &ring,
                    &others,
                    true,
                ) {
                    co.add_path(&pc, crate::clipper::JoinType::Round, et);
                }
            }
            let outp = co.execute(f64::from(width) / 2.0).unwrap();
            let rank: i32 = poly.attr("rank").and_then(|v| v.parse().ok()).unwrap_or(1);
            let keep = area.clone();
            pours.retain(|e| !(Some(e.0.as_str()) == sig.attr("name") && e.1 == layer));
            pours.push((
                sig.attr("name").unwrap_or_default().to_string(),
                layer,
                rank,
                keep,
                width,
            ));
            if let Some(s) = islands.as_deref_mut() {
                s.push((
                    sig.attr("name").unwrap_or_default().to_string(),
                    pi,
                    outp.clone(),
                ));
            }
            for q in outp {
                clip.add_path(&q, PolyType::Subject, true).unwrap();
                n += 1;
            }
            continue;
        }
        n += contacts(doc, layer, &mut clip, sig.attr("name"));
        if n == 0 {
            continue;
        }
        let sol = clip
            .execute(
                ClipType::Union,
                PolyFillType::Positive,
                PolyFillType::Positive,
            )
            .unwrap()
            .unwrap_or_default();

        all.push((sig.attr("name").unwrap_or_default().to_owned(), sol));
    }
    all
}

/// A via's copper diameter on `layer`, or `None` when its span does not reach it.
///
/// A via that is not the full outer-to-outer span, spans at most two of the
/// board's copper layers and is drilled smaller than `msMicroVia` is a micro via
/// and takes the micro-via ring rules.
pub(crate) fn via_diameter(
    p: &std::collections::HashMap<String, String>,
    v: &E,
    layer: i32,
) -> Option<i32> {
    let (a, b) = v.attr("extent").unwrap_or("1-16").split_once('-')?;
    let (a, b): (i32, i32) = (a.parse().ok()?, b.parse().ok()?);
    if layer < a || layer > b {
        return None;
    }
    let drill = u(v.attr("drill")?)?;
    let used: Vec<i32> =
        crate::stackup::layer_setup_layers(p.get("layerSetup").map_or("(1*16)", String::as_str))
            .into_iter()
            .filter_map(|l| i32::try_from(l).ok())
            .collect();
    let (top, bottom) = (
        used.first().copied().unwrap_or(1),
        used.last().copied().unwrap_or(16),
    );
    let spanned = used.iter().filter(|l| (a..=b).contains(*l)).count();
    let micro = (a, b) != (top, bottom) && spanned < 3 && drill < len(p, "msMicroVia", 9.99);
    let outer = layer == top || layer == bottom;
    let group = match (micro, outer) {
        (false, true) => "ViaOuter",
        (false, false) => "ViaInner",
        (true, true) => "MicroViaOuter",
        (true, false) => "MicroViaInner",
    };
    Some(ring_via(p, group, drill).max(v.attr("diameter").and_then(u).unwrap_or(0)))
}

pub(crate) fn ring_via(
    p: &std::collections::HashMap<String, String>,
    group: &str,
    drill: i32,
) -> i32 {
    let rv: f64 = p
        .get(&format!("rv{group}"))
        .and_then(|v| v.parse().ok())
        .unwrap_or(0.25);
    let lo = len(p, &format!("rlMin{group}"), 0.2032);
    let hi = len(p, &format!("rlMax{group}"), 0.508);
    let r = ((f64::from(drill) * rv).round() as i32).max(lo).min(hi);
    drill + 2 * r
}

pub(crate) type Pt = (i64, i64);

/// Points of a dimension wire from `p` to `q` (curve in micro-degrees), as the
/// board-shape flattener makes them: fixed 5 degree steps about an integer centre.
/// A pour contour closed by `d`: grown with mitred corners (limit 2), then shrunk
/// with round corners at an arc tolerance of 320 units (1 um).
pub(crate) fn closing(ring: &Path, d: f64) -> Paths {
    let off = |r: &Path, jt: crate::clipper::JoinType, by: f64| {
        let mut c = crate::clipper::ClipperOffset::new(2.0, 320.0);
        c.add_path(r, jt, crate::clipper::EndType::ClosedPolygon);
        c.execute(by).unwrap()
    };
    off(ring, crate::clipper::JoinType::Miter, d)
        .iter()
        .flat_map(|g| off(g, crate::clipper::JoinType::Round, -d))
        .collect()
}

/// Whether a closed contour has two non-adjacent edges that properly cross.
pub(crate) fn self_crossing(c: &Path) -> bool {
    let n = c.len();
    let o = |p: IntPoint, q: IntPoint, r: IntPoint| -> i128 {
        i128::from(q.x - p.x) * i128::from(r.y - p.y)
            - i128::from(q.y - p.y) * i128::from(r.x - p.x)
    };
    for i in 0..n {
        let (a, b) = (c[i], c[(i + 1) % n]);
        for j in i + 2..n {
            if i == 0 && j == n - 1 {
                continue;
            }
            let (e, f) = (c[j], c[(j + 1) % n]);
            if o(a, b, e).signum() * o(a, b, f).signum() < 0
                && o(e, f, a).signum() * o(e, f, b).signum() < 0
            {
                return true;
            }
        }
    }
    false
}

/// The centre of the arc from `p` to `q` turning `cu` micro-degrees, kept unrounded: a
/// polygon's curved edge is stepped about it.
fn arc_centre(p: Pt, q: Pt, cu: i64) -> (f64, f64) {
    let (x1, y1) = (p.0 as f64, p.1 as f64);
    let (x2, y2) = (q.0 as f64, q.1 as f64);
    let dx = x2 - x1;
    let d = (dx * dx + (y2 - y1) * (y2 - y1)).sqrt();
    let mut h = cu as f64 * 1.745_329_251_994_329_5e-8 * 0.5;
    let (mut n9, mut n6) = ((y1 - y2) / d, dx / d);
    if h < 0.0 {
        h = -h;
        n9 = -n9;
        n6 = -n6;
    }
    let hd = d * 0.5;
    let r = hd / h.sin();
    let mut t = (r * r - hd * hd).sqrt();
    if std::f64::consts::FRAC_PI_2 < h {
        t = -t;
    }
    ((x2 + x1) * 0.5 + t * n9, (y2 + y1) * 0.5 + t * n6)
}

/// The points of the arc from `p` to `q` turning `cu` micro-degrees (positive
/// counter-clockwise), in the edge's direction, both computed end points included.
/// The arc is stepped by the tolerance code `floor(sqrt(r / 32))`: its points run
/// from the start angle by equal steps of the sweep.
pub(crate) fn arc_points(p: (i32, i32), q: (i32, i32), cu: i32) -> Vec<IntPoint> {
    let ((x, y), (qx, qy)) = (p, q);
    let (cx, cy) = arc_centre(
        (i64::from(x), i64::from(y)),
        (i64::from(qx), i64::from(qy)),
        i64::from(cu),
    );
    let (x1, y1, x2, y2) = (f64::from(x), f64::from(y), f64::from(qx), f64::from(qy));
    let r = ((cy - y1) * (cy - y1) + (cx - x1) * (cx - x1)).sqrt();
    let (mut st, mut en) = (
        crate::eagle::vfont::angle(x1 - cx, y1 - cy),
        crate::eagle::vfont::angle(x2 - cx, y2 - cy),
    );
    let ccw = cu >= 0;
    if !ccw {
        std::mem::swap(&mut st, &mut en);
    }
    if en <= st {
        en += std::f64::consts::TAU;
    }
    let sweep = en - st;
    #[allow(clippy::cast_possible_truncation)]
    let code = (r * 0.03125).sqrt() as i32;
    let segs = outline::segment_count(r, code, Some(sweep));
    let mut pts = Vec::new();
    let mut t = st;
    for _ in 0..=segs {
        pts.push(IntPoint::new(
            i64::from(outline::round(cw_math::libm::cos(t) * r + cx)),
            i64::from(outline::round(cw_math::libm::sin(t) * r + cy)),
        ));
        t += sweep / f64::from(segs);
    }
    if !ccw {
        pts.reverse();
    }
    pts
}

/// The contour of a polygon from its vertices (each with the curve, in micro-degrees,
/// of the edge it starts): a curved edge gives the inner points of its
/// [`arc_points`], in the edge's own direction.
pub(crate) fn pour_contour(vs: &[((i32, i32), i32)]) -> Path {
    let mut out = Path::new();
    for (i, &((x, y), cu)) in vs.iter().enumerate() {
        out.push(IntPoint::new(i64::from(x), i64::from(y)));
        if cu == 0 {
            continue;
        }
        let (q, _) = vs[(i + 1) % vs.len()];
        let pts = arc_points((x, y), q, cu);
        out.extend_from_slice(&pts[1..pts.len().saturating_sub(1).max(1)]);
    }
    out
}

pub(crate) fn arc72(p: Pt, q: Pt, cu: i64) -> Vec<Pt> {
    let (x1, y1) = (p.0 as f64, p.1 as f64);
    let (x2, y2) = (q.0 as f64, q.1 as f64);
    let dx = x2 - x1;
    let d = (dx * dx + (y2 - y1) * (y2 - y1)).sqrt();
    let mut h = cu as f64 * 1.745_329_251_994_329_5e-8 * 0.5;
    let (mut n9, mut n6) = ((y1 - y2) / d, dx / d);
    if h < 0.0 {
        h = -h;
        n9 = -n9;
        n6 = -n6;
    }
    let hd = d * 0.5;
    let r = hd / h.sin();
    let mut t = (r * r - hd * hd).sqrt();
    if std::f64::consts::FRAC_PI_2 < h {
        t = -t;
    }
    let cx = ((x2 + x1) * 0.5 + t * n9) as i64;
    let cy = ((y2 + y1) * 0.5 + t * n6) as i64;
    let st = std::f64::consts::TAU / 72.0;
    let tot = cu as f64 * 1.745_329_251_994_329_5e-8;
    let n = (tot.abs() / st).ceil() as i64;
    let mut out = vec![p];
    for k in 1..n {
        let a = if tot > 0.0 {
            (k as f64 * st).min(tot)
        } else {
            (-(k as f64) * st).max(tot)
        };
        let (c, s) = (a.cos(), a.sin());
        let px = i64::from(outline::round(
            c * (p.0 - cx) as f64 - s * (p.1 - cy) as f64,
        )) + cx;
        let py = i64::from(outline::round(
            s * (p.0 - cx) as f64 + c * (p.1 - cy) as f64,
        )) + cy;
        let far = |a: Pt| {
            ((((a.0 - px) * (a.0 - px) + (a.1 - py) * (a.1 - py)) as f64).sqrt() as i64) > 1
        };
        if far(p) && far(q) {
            out.push((px, py));
        }
    }
    out.push(q);
    out
}

pub(crate) fn area2(p: &[Pt]) -> i128 {
    (0..p.len())
        .map(|i| {
            let (a, b) = (p[i], p[(i + 1) % p.len()]);
            i128::from(a.0) * i128::from(b.1) - i128::from(b.0) * i128::from(a.1)
        })
        .sum()
}

/// Loops of the dimension wires, found as the board-shape graph finds them: vertices
/// are added in file order (first point, then second), each search starts from the
/// latest-added vertex not yet in a loop and follows edges in the order they were added;
/// the cycle starts at its smallest point, and the walk reverses a wire whenever it does
/// not continue from where the previous one ended.
pub(crate) fn graph_loops(wires: &[(Pt, Pt, i64)]) -> Vec<Vec<Pt>> {
    graph_chains(wires)
        .iter()
        .map(|ch| walk(wires, ch))
        .collect()
}

/// The wire chains of [`graph_loops`], in its order.
fn graph_chains(wires: &[(Pt, Pt, i64)]) -> Vec<Vec<usize>> {
    let mut verts: Vec<Pt> = Vec::new();
    let mut edges: std::collections::HashMap<Pt, Vec<usize>> = std::collections::HashMap::new();
    for (i, w) in wires.iter().enumerate() {
        for v in [w.0, w.1] {
            if let std::collections::hash_map::Entry::Vacant(e) = edges.entry(v) {
                e.insert(Vec::new());
                verts.push(v);
            }
        }
        for v in [w.0, w.1] {
            edges.get_mut(&v).unwrap().push(i);
        }
    }
    let mut done: std::collections::HashSet<Pt> = std::collections::HashSet::new();
    let mut taken = vec![false; wires.len()];
    // Which wires the current walk used and which points its path holds, cleared after
    // each walk.
    let mut in_used = vec![false; wires.len()];
    let mut on_path: std::collections::HashSet<Pt> = std::collections::HashSet::new();
    let mut out = Vec::new();
    let order: Vec<Pt> = { msvc_order(&verts) };
    for &s in &order {
        if done.contains(&s) {
            continue;
        }
        let mut path = vec![s];
        on_path.clear();
        on_path.insert(s);
        let mut used: Vec<usize> = Vec::new();
        let mut cur = s;
        let mut closed = false;
        loop {
            let mut next = None;
            for &e in &edges[&cur] {
                if in_used[e] || taken[e] {
                    continue;
                }
                let o = if wires[e].0 == cur {
                    wires[e].1
                } else {
                    wires[e].0
                };
                if o == s && path.len() > 2 {
                    closed = true;
                    used.push(e);
                    in_used[e] = true;
                    break;
                }
                if !on_path.contains(&o) {
                    next = Some((o, e));
                    break;
                }
            }
            if closed {
                break;
            }
            let Some((o, e)) = next else { break };
            used.push(e);
            in_used[e] = true;
            path.push(o);
            on_path.insert(o);
            cur = o;
        }
        for &e in &used {
            in_used[e] = false;
        }
        if !closed {
            // Two vertices joined by two wires: keep both wires in file order.
            if path.len() <= 2 {
                let two: Vec<usize> = edges[&s].iter().copied().filter(|&e| !taken[e]).collect();
                if two.len() == 2 {
                    let o = |e: usize| {
                        if wires[e].0 == s {
                            wires[e].1
                        } else {
                            wires[e].0
                        }
                    };
                    if o(two[0]) == o(two[1]) {
                        let mut ch = two.clone();
                        ch.sort_unstable();
                        for &e in &ch {
                            taken[e] = true;
                        }
                        done.insert(s);
                        done.insert(o(two[0]));
                        out.push(ch);
                    }
                }
            }
            continue;
        }
        for &v in &path {
            done.insert(v);
        }
        // The walk used one wire from each path point to the next, the last one back to
        // the start; started at the smallest point, the chain is those wires from there.
        let m = (0..path.len()).min_by_key(|&k| path[k]).unwrap();
        let n = path.len();
        let ch: Vec<usize> = (0..n).map(|k| used[(k + m) % n]).collect();
        for &e in &ch {
            taken[e] = true;
        }
        out.push(ch);
    }
    out
}

/// Closed point loops.
pub(crate) type Loops = Vec<Vec<Pt>>;

/// Every simple cycle of the dimension wires (at most 500), each as the board shape
/// walks it, ordered longest first and, between cycles of equal length, the one whose
/// first wire was drawn later first. This is the order in which the board shape offers
/// loops as the outline.
pub(crate) fn outline_candidates(wires: &[(Pt, Pt, i64)]) -> Vec<Vec<Pt>> {
    candidates(wires, true)
}

/// [`outline_candidates`], walking only from the vertices that can close a cycle when
/// `skip` is set, and from every vertex otherwise; both give the same cycles.
fn candidates(wires: &[(Pt, Pt, i64)], skip: bool) -> Vec<Vec<Pt>> {
    let mut verts: Vec<Pt> = Vec::new();
    let mut index: std::collections::HashMap<Pt, usize> = std::collections::HashMap::new();
    for w in wires {
        for v in [w.0, w.1] {
            index.entry(v).or_insert_with(|| {
                verts.push(v);
                verts.len() - 1
            });
        }
    }
    let ends: Vec<(usize, usize)> = wires.iter().map(|w| (index[&w.0], index[&w.1])).collect();
    // The wires at each vertex, in wire order: the order the walk tries them in.
    let mut at: Vec<Vec<usize>> = vec![Vec::new(); verts.len()];
    for (e, &(a, b)) in ends.iter().enumerate() {
        at[a].push(e);
        if b != a {
            at[b].push(e);
        }
    }
    /// The walk's state: cycles found so far (each also kept as its sorted wire set to
    /// drop repeats), and which vertices and wires the current path holds.
    struct Walk<'a> {
        ends: &'a [(usize, usize)],
        at: &'a [Vec<usize>],
        cycles: Vec<Vec<usize>>,
        seen: std::collections::HashSet<Vec<usize>>,
        on_path: Vec<bool>,
        in_chain: Vec<bool>,
        chain: Vec<usize>,
    }
    // Depth-first from each vertex over vertices listed after it, so each cycle is found
    // from its first-listed vertex only. Each frame is a vertex on the path and the next of
    // its wires to try; a vertex entered once 500 cycles are known is not explored.
    fn dfs(w: &mut Walk, s: usize) {
        let mut stack: Vec<(usize, usize)> = vec![(s, 0)];
        w.on_path[s] = true;
        while let Some(&(cur, k)) = stack.last() {
            let done = k >= w.at[cur].len() || (k == 0 && w.cycles.len() >= 500);
            if done {
                stack.pop();
                w.on_path[cur] = false;
                if !stack.is_empty() {
                    let e = w.chain.pop().unwrap();
                    w.in_chain[e] = false;
                }
                continue;
            }
            stack.last_mut().unwrap().1 = k + 1;
            let e = w.at[cur][k];
            if w.in_chain[e] {
                continue;
            }
            let (a, b) = w.ends[e];
            let o = if a == cur { b } else { a };
            if o == s {
                if !w.chain.is_empty() {
                    let mut c = w.chain.clone();
                    c.push(e);
                    let mut key = c.clone();
                    key.sort_unstable();
                    if w.seen.insert(key) {
                        w.cycles.push(c);
                    }
                }
                continue;
            }
            if o < s || w.on_path[o] {
                continue;
            }
            w.on_path[o] = true;
            w.in_chain[e] = true;
            w.chain.push(e);
            stack.push((o, 0));
        }
    }
    let mut f = Walk {
        ends: &ends,
        at: &at,
        cycles: Vec::new(),
        seen: std::collections::HashSet::new(),
        on_path: vec![false; verts.len()],
        in_chain: vec![false; wires.len()],
        chain: Vec::new(),
    };
    // A walk from `s` only closes a cycle when two of the wires at `s` lead into the same
    // connected piece of the graph of the vertices listed after `s`; any other walk ends
    // without a cycle, so it is skipped. The pieces are joined vertex by vertex from the
    // last one listed.
    let mut root: Vec<usize> = (0..verts.len()).collect();
    fn find(root: &mut [usize], mut v: usize) -> usize {
        while root[v] != v {
            root[v] = root[root[v]];
            v = root[v];
        }
        v
    }
    let mut closes = vec![false; verts.len()];
    for s in (0..verts.len()).rev() {
        let mut pieces: Vec<usize> = Vec::new();
        for &e in &at[s] {
            let (a, b) = ends[e];
            let o = if a == s { b } else { a };
            if o > s {
                let r = find(&mut root, o);
                if pieces.contains(&r) {
                    closes[s] = true;
                } else {
                    pieces.push(r);
                }
            }
        }
        for r in pieces {
            root[r] = s;
        }
    }
    for (s, &c) in closes.iter().enumerate() {
        if c || !skip {
            dfs(&mut f, s);
        }
    }
    let mut found = f.cycles;
    found.sort_by(|a, b| {
        b.len()
            .cmp(&a.len())
            .then_with(|| b.iter().min().cmp(&a.iter().min()))
    });
    // The board shape's own chains, by their wire sets.
    let known: std::collections::HashMap<Vec<usize>, Vec<usize>> = graph_chains(wires)
        .into_iter()
        .map(|k| {
            let mut key = k.clone();
            key.sort_unstable();
            (key, k)
        })
        .collect();
    found
        .into_iter()
        .map(|c| {
            let mut key = c.clone();
            key.sort_unstable();
            if let Some(k) = known.get(&key) {
                return walk(wires, k);
            }
            // Start the chain at the wire leaving the cycle's smallest point, as the loop
            // walk does.
            let n = c.len();
            let mut pts: Vec<Pt> = Vec::with_capacity(n);
            let mut cur = {
                let (w0, w1) = (wires[c[0]], wires[c[1 % n]]);
                if n > 1 && (w0.1 == w1.0 || w0.1 == w1.1) {
                    w0.0
                } else {
                    w0.1
                }
            };
            for &e in &c {
                pts.push(cur);
                cur = if wires[e].0 == cur {
                    wires[e].1
                } else {
                    wires[e].0
                };
            }
            let m = (0..n).min_by_key(|&k| pts[k]).unwrap();
            let mut ch = c.clone();
            ch.rotate_left(m);
            walk(wires, &ch)
        })
        .collect()
}

/// A walked loop (first vertex not repeated) as the board shape keeps it: the walk's first
/// two vertices stay, and each later vertex that lies on the line through the last kept
/// vertex and the next one is dropped, the last one tested against the first. Runs of collinear dimension wires so become one edge, except where the walk
/// starts; this happens before the loop is turned anticlockwise.
fn merge_collinear(v: &[Pt]) -> Vec<Pt> {
    let n = v.len();
    if n < 3 {
        return v.to_vec();
    }
    let mut out = vec![v[0], v[1]];
    for i in 2..n {
        let prev = out[out.len() - 1];
        let next = if i + 1 < n { v[i + 1] } else { v[0] };
        let (ax, ay) = (i128::from(v[i].0 - prev.0), i128::from(v[i].1 - prev.1));
        let (bx, by) = (i128::from(next.0 - v[i].0), i128::from(next.1 - v[i].1));
        if ax * by - ay * bx == 0 {
            continue;
        }
        out.push(v[i]);
    }
    out
}

/// Flattens a chain of wires the way the board shape walks it: the first wire is turned
/// round unless its end touches the next wire, each later one unless it starts where the
/// previous one ended; arcs are stepped from their (possibly swapped) first point.
pub(crate) fn walk(wires: &[(Pt, Pt, i64)], ch: &[usize]) -> Vec<Pt> {
    let mut cur: Vec<(Pt, Pt, i64)> = ch.iter().map(|&e| wires[e]).collect();
    for j in 0..cur.len() {
        let (p, q, c) = cur[j];
        let rev = if j == 0 {
            cur.len() > 1 && !(q == cur[1].0 || q == cur[1].1)
        } else {
            cur[j - 1].1 != p
        };
        if rev {
            cur[j] = (q, p, -c);
        }
    }
    let mut pts = Vec::new();
    for &(a, b, c) in &cur {
        let v = if c == 0 { vec![a, b] } else { arc72(a, b, c) };
        pts.extend_from_slice(&v[..v.len() - 1]);
    }
    // The board shape walks each loop the other way round from this chain order.
    pts[1..].reverse();
    let mut pts = merge_collinear(&pts);
    if area2(&pts) < 0 {
        pts[1..].reverse();
    }
    let f = pts[0];
    pts.push(f);
    pts
}

/// Closed loops of dimension wires (layer 20), plus dimension circles and closed splines.
pub fn dimension_loops(doc: &XmlDocument) -> (Vec<Vec<Pt>>, Vec<Vec<Pt>>) {
    let (l, c, _) = dimension_shape(doc);
    (l, c)
}

/// The dimension loops, the circles followed by the closed splines, and every cycle of
/// the dimension wires in the order the board shape offers them as the outline.
pub(crate) fn dimension_shape(doc: &XmlDocument) -> (Loops, Loops, Loops) {
    let board = doc.root.child("drawing").unwrap().child("board").unwrap();
    let mut wires: Vec<(Pt, Pt, i64)> = Vec::new();
    let mut circles = Vec::new();
    let mut splines = Vec::new();
    for e in board.child("plain").into_iter().flat_map(|p| p.elements()) {
        if e.attr("layer") != Some("20") {
            continue;
        }
        let g = |k: &str| i64::from(e.attr(k).and_then(u).unwrap_or(0));
        match e.name.as_str() {
            "wire" => {
                let cu = e
                    .attr("curve")
                    .and_then(|c| c.parse::<f64>().ok())
                    .map(|c| (c * 1e6).round() as i64)
                    .unwrap_or(0);
                wires.push(((g("x1"), g("y1")), (g("x2"), g("y2")), cu));
            }
            "circle" => {
                let c = outline::circle(
                    g("x") as i32,
                    g("y") as i32,
                    (2 * g("radius")) as i32,
                    -1,
                    0.0,
                    0,
                );
                let mut v: Vec<Pt> = c
                    .points
                    .iter()
                    .map(|&(x, y)| (x.into(), y.into()))
                    .collect();
                v[1..].reverse();
                let f = v[0];
                v.push(f);
                circles.push(v);
            }
            "spline" => splines.extend(spline_loop(e)),
            _ => {}
        }
    }
    circles.extend(splines);
    (graph_loops(&wires), circles, outline_candidates(&wires))
}

/// The loop a spline whose ends meet makes in the board shape: its samples taken as
/// the outline engine takes vertices, turned counter-clockwise; none when its ends
/// differ, it has too few distinct samples or it crosses itself.
fn spline_loop(e: &E) -> Option<Vec<Pt>> {
    let (first, last) = crate::eagle::spline::ends(e)?;
    if first != last {
        return None;
    }
    let curve = crate::eagle::spline::Curve::of(e)?;
    let mut pts = Vec::new();
    for q in curve.samples() {
        outline::push_point(&mut pts, q);
    }
    let c = outline::finish(pts)?;
    let path: Path = c
        .points
        .iter()
        .map(|&(x, y)| IntPoint::new(x.into(), y.into()))
        .collect();
    if self_crossing(&path) {
        return None;
    }
    let mut v: Vec<Pt> = c
        .points
        .iter()
        .map(|&(x, y)| (x.into(), y.into()))
        .collect();
    if c.clockwise {
        v[1..].reverse();
    }
    let f = v[0];
    v.push(f);
    Some(v)
}

/// Drilled holes (board holes, then element holes) as the holes layer has them.
pub fn drilled_holes(doc: &XmlDocument) -> Vec<Vec<Pt>> {
    let board = doc.root.child("drawing").unwrap().child("board").unwrap();
    let mut out = Vec::new();
    let push = |out: &mut Vec<Vec<Pt>>, at: (i32, i32), d: i32, start: f64| {
        let c = outline::circle(at.0, at.1, d, -1, start, 0);
        let mut v: Vec<Pt> = c
            .points
            .iter()
            .map(|&(x, y)| (x.into(), y.into()))
            .collect();
        let f = v[0];
        v.push(f);
        out.push(v);
    };
    for h in board
        .child("plain")
        .into_iter()
        .flat_map(|p| p.elements())
        .filter(|e| e.name == "hole")
    {
        push(
            &mut out,
            (
                h.attr("x").and_then(u).unwrap_or(0),
                h.attr("y").and_then(u).unwrap_or(0),
            ),
            h.attr("drill").and_then(u).unwrap_or(0),
            0.0,
        );
    }
    for el in board
        .child("elements")
        .into_iter()
        .flat_map(|e| e.elements())
        .filter(|e| e.name == "element")
    {
        let Some(pkg) = package(board, el) else {
            continue;
        };
        let t = Transform::new(
            rot_flags(el.attr("rot")),
            (
                el.attr("x").and_then(u).unwrap_or(0),
                el.attr("y").and_then(u).unwrap_or(0),
            ),
            None,
        );
        for h in pkg.elements().filter(|e| e.name == "hole") {
            let (hx, hy) = (
                f64::from(h.attr("x").and_then(u).unwrap_or(0)),
                f64::from(h.attr("y").and_then(u).unwrap_or(0)),
            );
            let (_ox, _oy) = (
                f64::from(el.attr("x").and_then(u).unwrap_or(0)),
                f64::from(el.attr("y").and_then(u).unwrap_or(0)),
            );
            let c = outline::circle(
                hx as i32,
                hy as i32,
                h.attr("drill").and_then(u).unwrap_or(0),
                -1,
                0.0,
                0,
            );
            let mut v: Vec<Pt> = c
                .points
                .iter()
                .map(|&(x, y)| {
                    let q = t.apply((x, y));
                    (i64::from(q.0), i64::from(q.1))
                })
                .collect();
            let f = v[0];
            v.push(f);
            out.push(v);
            continue;
        }
    }
    out
}

#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Drill {
    pub(crate) kind: &'static str,
    pub(crate) x: i64,
    pub(crate) y: i64,
    pub(crate) d: i64,
    pub(crate) from: u16,
    pub(crate) to: u16,
}

/// The contours of the plated slots, largest drill first (ties in element and pad
/// order): each a round-ended line as wide as the drill and as long as the slot, turned
/// by the pad and its element.
pub(crate) fn slot_contours(doc: &XmlDocument) -> Vec<Vec<Pt>> {
    let board = doc.root.child("drawing").unwrap().child("board").unwrap();
    let mut slots: Vec<(i32, Vec<Pt>)> = Vec::new();
    for el in board
        .child("elements")
        .into_iter()
        .flat_map(|e| e.elements())
        .filter(|e| e.name == "element")
    {
        let Some(pkg) = package(board, el) else {
            continue;
        };
        let ef = rot_flags(el.attr("rot"));
        let t = Transform::new(
            ef,
            (
                el.attr("x").and_then(u).unwrap_or(0),
                el.attr("y").and_then(u).unwrap_or(0),
            ),
            None,
        );
        for pad in pkg
            .children_named("pad")
            .filter(|e| e.attr("shape") == Some("slot"))
        {
            let drill = pad.attr("drill").and_then(u).unwrap_or(0);
            let flags = contact_flags(pad.attr("rot"), el.attr("rot"));
            let g = PadGeometry {
                at: t.apply((
                    pad.attr("x").and_then(u).unwrap_or(0),
                    pad.attr("y").and_then(u).unwrap_or(0),
                )),
                drill,
                shape: 5,
                slot_length: pad.attr("slotLength").and_then(u).unwrap_or(0),
                flags,
            };
            for piece in outline::pad_outline(
                &g,
                &PadShapeRules::default(),
                ContactLayer::Copper,
                drill,
                5,
                0,
                0,
            ) {
                if let Piece::Contour(c) = piece {
                    let mut v: Vec<Pt> = c
                        .points
                        .iter()
                        .map(|&(x, y)| (x.into(), y.into()))
                        .collect();
                    let f = v[0];
                    v.push(f);
                    slots.push((drill, v));
                }
            }
        }
    }
    crate::stdsort::sort_by(&mut slots, |a, b| a.0 > b.0);
    slots.into_iter().map(|(_, v)| v).collect()
}

pub(crate) fn drill_sources(doc: &XmlDocument) -> (Vec<Drill>, Vec<Drill>, Vec<Drill>, Vec<Drill>) {
    let board = doc.root.child("drawing").unwrap().child("board").unwrap();
    let mut plain_h = Vec::new();
    for h in board
        .child("plain")
        .into_iter()
        .flat_map(|p| p.elements())
        .filter(|e| e.name == "hole")
    {
        plain_h.push(Drill {
            kind: "NPTH",
            x: h.attr("x").and_then(u).unwrap_or(0).into(),
            y: h.attr("y").and_then(u).unwrap_or(0).into(),
            d: h.attr("drill").and_then(u).unwrap_or(0).into(),
            from: 1,
            to: 16,
        });
    }
    let (mut pads, mut pkg_h) = (Vec::new(), Vec::new());
    for el in board
        .child("elements")
        .into_iter()
        .flat_map(|e| e.elements())
        .filter(|e| e.name == "element")
    {
        let Some(pkg) = package(board, el) else {
            continue;
        };
        let t = Transform::new(
            rot_flags(el.attr("rot")),
            (
                el.attr("x").and_then(u).unwrap_or(0),
                el.attr("y").and_then(u).unwrap_or(0),
            ),
            None,
        );
        for e in pkg.elements() {
            let at = |e: &E| {
                let q = t.apply((
                    e.attr("x").and_then(u).unwrap_or(0),
                    e.attr("y").and_then(u).unwrap_or(0),
                ));
                (i64::from(q.0), i64::from(q.1))
            };
            if e.name == "pad" && e.attr("shape") != Some("slot") {
                let (x, y) = at(e);
                pads.push(Drill {
                    kind: "PTH",
                    x,
                    y,
                    d: e.attr("drill").and_then(u).unwrap_or(0).into(),
                    from: 1,
                    to: 16,
                });
            }
            if e.name == "hole" {
                let (x, y) = at(e);
                pkg_h.push(Drill {
                    kind: "NPTH",
                    x,
                    y,
                    d: e.attr("drill").and_then(u).unwrap_or(0).into(),
                    from: 1,
                    to: 16,
                });
            }
        }
    }
    let mut vias = Vec::new();
    if let Some(sigs) = board.child("signals") {
        for s in sigs.elements() {
            for v in s.elements().filter(|e| e.name == "via") {
                let (a, b) = v
                    .attr("extent")
                    .and_then(|e| e.split_once('-'))
                    .unwrap_or(("1", "16"));
                vias.push(Drill {
                    kind: "via",
                    x: v.attr("x").and_then(u).unwrap_or(0).into(),
                    y: v.attr("y").and_then(u).unwrap_or(0).into(),
                    d: v.attr("drill").and_then(u).unwrap_or(0).into(),
                    from: a.parse().unwrap_or(1),
                    to: b.parse().unwrap_or(16),
                });
            }
        }
    }
    (plain_h, pads, pkg_h, vias)
}

/// The list order of an MSVC `unordered_map` keyed by points with hash `(y * 2) ^ x`,
/// load factor 1, after inserting `keys` in turn: a key joins the front of its bucket's
/// run, or the end of the list when its bucket is empty; growing rehashes walk the list
/// and move each key to the front of its new bucket's run unless that bucket is new.
pub(crate) fn msvc_order(keys: &[Pt]) -> Vec<Pt> {
    msvc_order_by(keys, |p: Pt| ((p.1 * 2) ^ p.0) as u64, 0)
}

/// As [`msvc_order`], for any key with hash `h`, the table first reserved for `reserve`
/// keys (its buckets the power of two at least `reserve`, never fewer than eight).
pub(crate) fn msvc_order_by<K: Copy + Eq + std::hash::Hash>(
    keys: &[K],
    h: impl Fn(K) -> u64,
    reserve: usize,
) -> Vec<K> {
    const NONE: usize = usize::MAX;
    // The element list, linked both ways through node indices, and each bucket's first
    // node: a key joins its bucket in front of that node, or the list's end when the
    // bucket is empty.
    struct List<K> {
        key: Vec<K>,
        prev: Vec<usize>,
        next: Vec<usize>,
        head: usize,
        tail: usize,
        first: Vec<usize>,
    }
    impl<K> List<K> {
        fn place(&mut self, n: usize, b: usize) {
            let f = self.first[b];
            if f == NONE {
                self.prev[n] = self.tail;
                self.next[n] = NONE;
                if self.tail == NONE {
                    self.head = n;
                } else {
                    self.next[self.tail] = n;
                }
                self.tail = n;
            } else {
                let p = self.prev[f];
                self.prev[n] = p;
                self.next[n] = f;
                self.prev[f] = n;
                if p == NONE {
                    self.head = n;
                } else {
                    self.next[p] = n;
                }
            }
            self.first[b] = n;
        }
        fn order(&self) -> Vec<usize> {
            let mut out = Vec::with_capacity(self.key.len());
            let mut n = self.head;
            while n != NONE {
                out.push(n);
                n = self.next[n];
            }
            out
        }
    }
    let mut buckets: u64 = (reserve.max(8) as u64).next_power_of_two();
    let mut l = List {
        key: Vec::new(),
        prev: Vec::new(),
        next: Vec::new(),
        head: NONE,
        tail: NONE,
        first: vec![NONE; buckets as usize],
    };
    let mut seen: std::collections::HashSet<K> = std::collections::HashSet::new();
    for &k in keys {
        if !seen.insert(k) {
            continue;
        }
        let size = l.key.len() as u64;
        if ((size + 1) as f32) / (buckets as f32) > 1.0 {
            let desired = (((size + 1) as f32) / 1.0).ceil() as u64;
            let desired = desired.max(8);
            let mut nb = buckets;
            if buckets < desired {
                nb = if buckets <= 0x1ff && buckets * 8 >= desired {
                    buckets * 8
                } else {
                    desired
                };
            }
            let v = (nb - 1) | 1;
            let nb = 1u64 << (64 - v.leading_zeros());
            buckets = nb;
            // Every key is placed again, in the old list's order.
            let old = l.order();
            l.head = NONE;
            l.tail = NONE;
            l.first = vec![NONE; buckets as usize];
            for n in old {
                let b = (h(l.key[n]) & (buckets - 1)) as usize;
                l.place(n, b);
            }
        }
        let n = l.key.len();
        l.key.push(k);
        l.prev.push(NONE);
        l.next.push(NONE);
        l.place(n, (h(k) & (buckets - 1)) as usize);
    }
    l.order().into_iter().map(|n| l.key[n]).collect()
}

/// A ring's pour obstacle, built as two half-turn arc bands of segments, with its hole the
/// polygon of the inner half-arc count.
pub fn circle_arc_obstacle(at: (i32, i32), rr: i32, cw: i32, off: i32, flags: u32) -> Paths {
    let code = outline::flag_code(flags);
    let mut pcs = Vec::new();
    for st in [0.0, std::f64::consts::PI] {
        pcs.extend(
            outline::arc_band(
                (f64::from(at.0), f64::from(at.1)),
                f64::from(rr),
                cw / 2,
                off,
                st,
                std::f64::consts::PI,
                true,
                0,
                code,
                code,
            )
            .into_iter()
            .map(Piece::Contour),
        );
    }
    let mut k = Clipper::new(0);
    for pc in &pcs {
        if let Piece::Contour(c) = pc {
            k.add_path(&path_of(c), PolyType::Subject, true).unwrap();
        }
    }
    let uni = k
        .execute(
            ClipType::Union,
            PolyFillType::NonZero,
            PolyFillType::NonZero,
        )
        .unwrap()
        .unwrap_or_default();
    let area = |p: &Path| {
        let mut a = 0i128;
        for i in 0..p.len() {
            let (q, r) = (p[i], p[(i + 1) % p.len()]);
            a += i128::from(q.x) * i128::from(r.y) - i128::from(r.x) * i128::from(q.y);
        }
        a
    };
    let outer_area = uni.iter().map(|p| area(p).abs()).max().unwrap_or(0);
    let outers: Paths = uni
        .into_iter()
        .filter(|p| area(p).abs() == outer_area)
        .collect();
    let rho = (f64::from(rr) - f64::from(cw / 2)) - f64::from(off);
    let mut k2 = Clipper::new(0);
    k2.add_paths(&outers, PolyType::Subject, true).unwrap();
    if rho > 0.0 {
        let m = 2 * outline::segment_count(rho, code, Some(std::f64::consts::PI));
        let inner: Path = (0..m)
            .map(|j| {
                let a = f64::from(j) * (std::f64::consts::TAU / f64::from(m));
                IntPoint::new(
                    (a.cos() * rho).round() as i64 + i64::from(at.0),
                    (a.sin() * rho).round() as i64 + i64::from(at.1),
                )
            })
            .collect();
        k2.add_path(&inner, PolyType::Clip, true).unwrap();
    }
    k2.execute(
        ClipType::Difference,
        PolyFillType::NonZero,
        PolyFillType::NonZero,
    )
    .unwrap()
    .unwrap_or_default()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn square(x0: i64, y0: i64, s: i64, outer: bool) -> Path {
        let mut p = vec![
            IntPoint::new(x0, y0),
            IntPoint::new(x0 + s, y0),
            IntPoint::new(x0 + s, y0 + s),
            IntPoint::new(x0, y0 + s),
        ];
        if !outer {
            p.reverse();
        }
        p
    }

    #[test]
    fn a_hole_belongs_to_the_smallest_island_around_it() {
        // A kept pour island with a hole in it; inside that hole an orphan island, with
        // a hole of its own; and a second hole directly in the kept island.
        let big = square(0, 0, 1000, true);
        let big_hole = square(100, 100, 600, false);
        let orphan = square(200, 200, 400, true);
        let orphan_hole = square(300, 300, 100, false);
        let own_hole = square(800, 800, 100, false);
        let area = vec![
            big.clone(),
            big_hole.clone(),
            orphan,
            orphan_hole,
            own_hole.clone(),
        ];
        assert!(crate::clipper::orientation(&big));
        assert!(!crate::clipper::orientation(&own_hole));
        assert_eq!(kept_holes(&area, &vec![big]), vec![big_hole, own_hole]);
    }

    #[test]
    fn a_closed_spline_is_a_loop_of_the_board_shape_after_the_circles() {
        let doc = crate::eagle::EagleFile::parse(
            r#"<eagle version="9.7.0"><drawing><board><plain>
<spline width="0.1"><vertex x="0" y="0"/><vertex x="0" y="10"/><vertex x="10" y="10"/><vertex x="0" y="0"/></spline>
<spline width="0.1"><vertex x="0" y="0"/><vertex x="10" y="0"/><vertex x="10" y="10"/><vertex x="0" y="0"/></spline>
<spline width="0.1"><vertex x="0" y="0"/><vertex x="0" y="10"/><vertex x="10" y="10"/><vertex x="0.01" y="0"/></spline>
<spline width="0.1"><vertex x="0" y="0"/><vertex x="10" y="0"/><vertex x="0" y="10"/><vertex x="10" y="10"/><vertex x="0" y="0"/></spline>
<spline width="0.1" degree="1" knots="0 0 1 2 3 4 4"><vertex x="0" y="0"/><vertex x="10" y="10"/><vertex x="10" y="0"/><vertex x="0" y="10"/><vertex x="0" y="0"/></spline>
<spline width="0.1" degree="1" knots="0 0 1 2 3 3"><vertex x="0" y="0"/><vertex x="10" y="0"/><vertex x="10" y="10"/><vertex x="0" y="0"/></spline>
<spline width="0.1"><vertex x="1" y="1"/><vertex x="1" y="1"/><vertex x="1" y="1"/><vertex x="1" y="1"/></spline>
<circle x="50" y="50" radius="5" width="0.1" layer="20"/>
</plain></board></drawing></eagle>"#,
        )
        .unwrap();
        let (loops, closed, _) = dimension_shape(&doc.doc);
        assert!(loops.is_empty());
        // The circle first, then the two splines whose ends meet, either way round, both
        // counter-clockwise, and the closed triangle; the open one, the knotless one of
        // five vertices, the one that crosses itself and the one that is a point are left
        // out.
        assert_eq!(closed.len(), 4);
        assert!(closed[0][0].0 > 40 * 320_000);
        // The triangle of straight spans is sampled like any curve: its corners are cut
        // to within the tolerance, and its samples are on its sides.
        let t = &closed[3];
        assert_eq!((t[0], t[t.len() - 1]), ((0, 0), (0, 0)));
        assert!(area2(t) > 0);
        assert!(t.len() > 4);
        // Samples running on along one side are taken as one edge.
        assert_eq!(t[1], (3_196_875, 0));
        for &(x, y) in t {
            let on = y.abs() <= 3200 || (x - 3_200_000).abs() <= 3200 || (x - y).abs() <= 6400;
            assert!(on && (0..=3_200_000).contains(&x), "{x} {y}");
        }
        let first = |l: &Vec<Pt>| l[0];
        assert_eq!(first(&closed[1]), (0, 0));
        assert_eq!(first(&closed[2]), (0, 0));
        for l in &closed[1..3] {
            assert_eq!(l.first(), l.last());
            assert!(area2(l) > 0);
        }
        // One was sampled clockwise and turned round, keeping its first point.
        let mut a = closed[1].clone();
        let n = a.len();
        a[1..n - 1].reverse();
        let b = &closed[2];
        assert_eq!(a.len(), b.len());
        assert_eq!(
            &a[1..a.len() - 1]
                .iter()
                .map(|p| (p.1, p.0))
                .collect::<Vec<_>>()[..],
            &b[1..b.len() - 1]
        );
    }

    /// A perimeter of thousands of consecutive dimension wires is one cycle: the search
    /// finds it alone without rescanning every wire at each step or recursing per wire.
    #[test]
    fn a_dense_perimeter_is_one_candidate() {
        let n = 12_500;
        let mut pts = Vec::new();
        for i in 0..n {
            pts.push((i * 100, 0));
        }
        for i in 0..n {
            pts.push((n * 100, i * 100));
        }
        for i in 0..n {
            pts.push((n * 100 - i * 100, n * 100));
        }
        for i in 0..n {
            pts.push((0, n * 100 - i * 100));
        }
        let wires: Vec<(Pt, Pt, i64)> = (0..pts.len())
            .map(|i| (pts[i], pts[(i + 1) % pts.len()], 0))
            .collect();
        let started = std::time::Instant::now();
        let found = outline_candidates(&wires);
        assert!(started.elapsed().as_secs() < 5, "{:?}", started.elapsed());
        assert_eq!(found.len(), 1);
        // The walked loop repeats its first point at the end, and its collinear runs are
        // merged: the four corners remain, plus the walk's second vertex.
        let walked = &found[0];
        assert_eq!(walked.first(), walked.last());
        let got = &walked[..walked.len() - 1];
        assert_eq!(got.len(), 5, "{got:?}");
        for c in [(0, 0), (n * 100, 0), (n * 100, n * 100), (0, n * 100)] {
            assert!(got.contains(&c), "{c:?} missing from {got:?}");
        }
        assert!(got.iter().all(|p| pts.contains(p)));
    }

    #[test]
    fn skipped_walks_never_change_the_cycles() {
        let mut seed = 0x9e37_79b9_7f4a_7c15_u64;
        let mut next = |m: u64| {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            (seed % m) as i64
        };
        let mut with_cycles = 0;
        for _ in 0..300 {
            // Wires between a few grid points, repeats and self-loops included.
            let points = 3 + next(8);
            let pt = |k: i64| ((k % 3) * 10, (k / 3) * 10);
            let wires: Vec<(Pt, Pt, i64)> = (0..2 + next(12))
                .map(|_| (pt(next(points as u64)), pt(next(points as u64)), 0))
                .collect();
            let all = candidates(&wires, false);
            assert_eq!(candidates(&wires, true), all, "{wires:?}");
            if !all.is_empty() {
                with_cycles += 1;
            }
        }
        assert!(with_cycles > 100, "{with_cycles}");
    }

    /// The list-scanning form of [`msvc_order`]: each key goes in front of the first
    /// listed key of its bucket, or at the end.
    fn msvc_order_by_scanning(keys: &[Pt]) -> Vec<Pt> {
        let h = |p: Pt| ((p.1 * 2) ^ p.0) as u64;
        let mut buckets: u64 = 8;
        let mut list: Vec<Pt> = Vec::new();
        let place = |list: &mut Vec<Pt>, p: Pt, mask: u64| {
            let b = h(p) & mask;
            match list.iter().position(|&q| h(q) & mask == b) {
                Some(k) => list.insert(k, p),
                None => list.push(p),
            }
        };
        for &k in keys {
            if list.contains(&k) {
                continue;
            }
            let size = list.len() as u64;
            if ((size + 1) as f32) / (buckets as f32) > 1.0 {
                let desired = (((size + 1) as f32) / 1.0).ceil() as u64;
                let desired = desired.max(8);
                let mut nb = buckets;
                if buckets < desired {
                    nb = if buckets <= 0x1ff && buckets * 8 >= desired {
                        buckets * 8
                    } else {
                        desired
                    };
                }
                let v = (nb - 1) | 1;
                let nb = 1u64 << (64 - v.leading_zeros());
                buckets = nb;
                let old = std::mem::take(&mut list);
                for p in old {
                    place(&mut list, p, buckets - 1);
                }
            }
            place(&mut list, k, buckets - 1);
        }
        list
    }

    #[test]
    fn hash_order_matches_the_scanning_form() {
        let mut seed = 0x1234_5678_9abc_def1_u64;
        let mut next = |m: u64| {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            (seed % m) as i64
        };
        for case in 0..200 {
            let n = 1 + next(if case % 10 == 0 { 3000 } else { 200 }) as usize;
            let spread = 1 + next(5000) as u64;
            let keys: Vec<Pt> = (0..n)
                .map(|_| (next(spread) * 320, next(spread) * 320))
                .collect();
            assert_eq!(
                msvc_order(&keys),
                msvc_order_by_scanning(&keys),
                "case {case}"
            );
        }
    }
}
