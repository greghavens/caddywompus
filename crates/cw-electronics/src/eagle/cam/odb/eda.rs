//! Package, placement and electrical indices for the PCB step.
use super::*;
use crate::eagle::plot::{mirror, named, rot, transform, xy};

fn token(s: &str) -> String {
    let mut result: String = s
        .chars()
        .take(100)
        .map(|c| {
            if c.is_ascii_graphic() && c != ';' {
                c
            } else {
                '_'
            }
        })
        .collect();
    if result.is_empty() {
        result.push('_')
    }
    result
}
fn properties(s: &mut String, e: &E, prefix: &str) {
    for a in e.children_named("attribute") {
        if let (Some(k), Some(v)) = (a.attr("name"), a.attr("value")) {
            let v = v.replace(['\r', '\n', '\''], " ");
            writeln!(s, "PRP {prefix}{} '{v}'", token(k)).unwrap();
        }
    }
}
fn size(e: &E) -> Point {
    if e.name == "smd" {
        return (n(e, "dx"), n(e, "dy"));
    }
    let d = n(e, "diameter").max(n(e, "drill") * 1.5);
    (d, d)
}
fn package(s: &mut String, h: &OdbHeader, name: &str, pads: &[&E]) {
    let (mut x, mut y, mut u, mut v) = (
        f64::INFINITY,
        f64::INFINITY,
        f64::NEG_INFINITY,
        f64::NEG_INFINITY,
    );
    for p in pads {
        let (a, b) = xy(p);
        let (w, d) = size(p);
        let (sin, cos) = rot(p).sin_cos();
        let (rx, ry) = (
            (cos.abs() * w + sin.abs() * d) / 2.,
            (sin.abs() * w + cos.abs() * d) / 2.,
        );
        x = x.min(a - rx);
        u = u.max(a + rx);
        y = y.min(b - ry);
        v = v.max(b + ry);
    }
    if pads.is_empty() {
        (x, y, u, v) = (0., 0., 0., 0.)
    }
    let origin = h.point((x, y));
    writeln!(
        s,
        "PKG {name} 0 {origin} {}\nRC {origin} {}",
        h.point((u, v)),
        h.point((u - x, v - y))
    )
    .unwrap();
    for pad in pads {
        let (a, b) = xy(pad);
        let (w, d) = size(pad);
        let id = token(pad.attr("name").unwrap_or_default());
        let t = if pad.name == "pad" { 'T' } else { 'S' };
        writeln!(s, "PIN {id} {t} {} 0 E {t}", h.point((a, b))).unwrap();
        if t == 'T' {
            writeln!(s, "CR {} {:.7}", h.point((a, b)), h.measure(w / 2.)).unwrap()
        } else {
            writeln!(
                s,
                "RC {} {}",
                h.point((a - w / 2., b - d / 2.)),
                h.point((w, d))
            )
            .unwrap()
        }
    }
}

#[derive(Default)]
struct Net {
    name: String,
    body: String,
    count: usize,
}
impl Net {
    fn add(&mut self, s: &str) -> usize {
        let index = self.count;
        self.count += 1;
        writeln!(self.body, "SNT {s}").unwrap();
        index
    }
}

pub(super) fn write(board: &E, j: &OdbJob, files: &mut Files) -> Result<()> {
    let h = &j.header;
    let mut nets = vec![Net {
        name: "$NONE$".into(),
        ..Net::default()
    }];
    let mut connections = BTreeMap::new();
    let mut points = String::new();
    for signal in board
        .child("signals")
        .into_iter()
        .flat_map(|s| s.children_named("signal"))
    {
        let id = nets.len();
        let name = if h.neutral_net_names {
            format!("NET{id}")
        } else {
            token(signal.attr("name").unwrap_or_default())
        };
        let mut net = Net {
            name,
            ..Net::default()
        };
        if h.eda_net_attributes {
            properties(
                &mut net.body,
                signal,
                if h.prepend_net_attributes_with_number_sign {
                    "#"
                } else {
                    ""
                },
            )
        }
        for c in signal.children_named("contactref") {
            let key = (
                c.attr("element").unwrap_or_default(),
                c.attr("pad").unwrap_or_default(),
            );
            if let Some(old) = connections.insert(key, id)
                && old != id
            {
                return Err(err("contact assigned to multiple nets"));
            }
        }
        for via in signal.children_named("via") {
            net.add("VIA");
            writeln!(
                points,
                "{id} {:.7} {} B e e",
                h.measure(n(via, "drill") / 2.),
                h.point(xy(via))
            )
            .unwrap();
        }
        nets.push(net);
    }
    let mut packages = BTreeMap::new();
    let mut descriptions = String::new();
    let mut components = [h.units_line(), h.units_line()];
    let mut counts = [0usize; 2];
    for part in board
        .child("elements")
        .into_iter()
        .flat_map(|x| x.children_named("element"))
    {
        let key = (part.attr("library"), part.attr("package"));
        let Some(pkg) =
            named(board, "libraries", key.0).and_then(|lib| named(lib, "packages", key.1))
        else {
            return Err(err("unresolved ODB package"));
        };
        let pads = pkg
            .elements()
            .filter(|e| matches!(e.name.as_str(), "smd" | "pad"))
            .collect::<Vec<_>>();
        let next = packages.len();
        let pkgid = *packages.entry(key).or_insert_with(|| {
            let name = if h.eda_footprint_names {
                token(key.1.unwrap_or_default())
            } else {
                format!("PKG{next}")
            };
            package(&mut descriptions, h, &name, &pads);
            next
        });
        let back = mirror(part);
        let side = if back { 'B' } else { 'T' };
        let m = if back { 'M' } else { 'N' };
        let i = usize::from(back);
        let num = counts[i];
        counts[i] += 1;
        let angle = (-rot(part).to_degrees()).rem_euclid(360.);
        let reference = part.attr("name").unwrap_or_default();
        let cmp = &mut components[i];
        writeln!(
            cmp,
            "CMP {pkgid} {} {angle:.6} {m} {} {}",
            h.point(xy(part)),
            token(reference),
            token(part.attr("value").unwrap_or_default())
        )
        .unwrap();
        if h.eda_component_attributes {
            properties(cmp, part, "")
        }
        for (index, pad) in pads.iter().enumerate() {
            let name = pad.attr("name").unwrap_or_default();
            let net = connections.get(&(reference, name)).copied().unwrap_or(0);
            let subnet = nets[net].add(&format!("TOP {side} {num} {index}"));
            let pos = h.point(transform(xy(pad), xy(part), rot(part), back));
            let rotation = (angle - rot(pad).to_degrees()).rem_euclid(360.);
            writeln!(
                cmp,
                "TOP {index} {pos} {rotation:.6} {m} {net} {subnet} {}",
                token(name)
            )
            .unwrap();
            let (r, access) = if pad.name == "pad" {
                (h.measure(n(pad, "drill") / 2.), 'B')
            } else {
                (
                    0.002,
                    if back ^ (n(pad, "layer") == 16.) {
                        'D'
                    } else {
                        'T'
                    },
                )
            };
            writeln!(points, "{net} {r:.7} {pos} {access} e e").unwrap();
        }
    }
    for layer in j.layers.iter().filter(|r| r.layer_type == Kind::Component) {
        let i = usize::from(layer.side == Side::Bottom || layer.name == "comp_+_bot");
        files.insert(
            format!("steps/pcb/layers/{}/components", layer.name),
            components[i].clone(),
        );
    }
    let mut data = h.units_line();
    data.push_str("LYR");
    for layer in &j.layers {
        write!(data, " {}", layer.name).unwrap()
    }
    data.push('\n');
    let mut cad = h.units_line();
    cad.push_str("H optimize n\n");
    for (index, net) in nets.into_iter().enumerate() {
        writeln!(cad, "${index} {}", net.name).unwrap();
        writeln!(data, "NET {}", net.name).unwrap();
        data.push_str(&net.body)
    }
    if h.eda_data {
        data.push_str(&descriptions);
        files.insert("steps/pcb/eda/data".into(), data);
    }
    if h.cad_netlist {
        cad.push_str(&points);
        files.insert("steps/pcb/netlists/cadnet/netlist".into(), cad);
    }
    Ok(())
}
