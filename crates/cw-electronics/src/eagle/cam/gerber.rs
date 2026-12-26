//! Gerber image generation in absolute coordinates.
use super::super::{
    dotnet::parse_length_mm,
    plot::{Plot, Shape, n},
};
mod pour;
use super::*;
use serde_json::json;
use std::fmt::Write;

fn rule<'a>(board: &'a E, key: &str) -> Option<&'a str> {
    board
        .child("designrules")?
        .children_named("param")
        .find(|p| p.attr("name") == Some(key))?
        .attr("value")
}
fn length(board: &E, key: &str, default: f64) -> f64 {
    rule(board, key)
        .and_then(parse_length_mm)
        .unwrap_or(default)
}
pub(super) fn job(board: &E, name: &str, plot: &Plot) -> Result<String> {
    let layers = rule(board, "layerSetup")
        .unwrap_or("(1*16)")
        .split(|c: char| !c.is_ascii_digit())
        .filter(|s| !s.is_empty())
        .count();
    let mut min = (f64::INFINITY, f64::INFINITY);
    let mut max = (f64::NEG_INFINITY, f64::NEG_INFINITY);
    for (l, s) in plot {
        if *l == 20
            && let Shape::Path(points, ..) = s
        {
            for &(x, y) in points {
                min = (min.0.min(x), min.1.min(y));
                max = (max.0.max(x), max.1.max(y))
            }
        }
    }
    let sum = |k, count| {
        rule(board, k)
            .unwrap_or_default()
            .split_whitespace()
            .take(count)
            .filter_map(parse_length_mm)
            .sum::<f64>()
    };
    let thickness = sum("mtCopper", layers) + sum("mtIsolate", layers.saturating_sub(1));
    let size = |n: f64| (n.max(0.) * 1000000.).round() / 1000000.;
    serde_json::to_string_pretty(&json!({"Header":{"CreationDate":timestamp(),"Part":"Single","GenerationSoftware":{"Application":"cw-electronics","Version":env!("CARGO_PKG_VERSION")}},"Overall":{"BoardThickness":size(thickness),"LayerNumber":layers,"Name":{"ProjectId":name},"Size":{"X":size(max.0-min.0),"Y":size(max.1-min.1)}}})).map_err(err)
}
fn shapes(board: &E, layer: usize) -> Result<(Plot, crate::clipper::Paths)> {
    let mut copy = board.clone();
    let mask = matches!(layer, 29..=32);
    let paste = layer >= 31;
    let side = if matches!(layer, 16 | 30 | 32) {
        "Bottom"
    } else if matches!(layer, 2..=15) {
        "Inner"
    } else {
        "Top"
    };
    let frame = |d: f64| {
        let kind = if paste { "CreamFrame" } else { "StopFrame" };
        let low = length(board, &format!("mlMin{kind}"), 0.);
        let high = length(
            board,
            &format!("mlMax{kind}"),
            if paste { 0. } else { 0.1016 },
        );
        let ratio = length(board, &format!("mv{kind}"), if paste { 0. } else { 1. });
        (ratio * d).max(low).min(high) * if paste { -1. } else { 1. }
    };
    fn visit(e: &mut E, f: &impl Fn(&mut E)) {
        f(e);
        for c in e.elements_mut() {
            visit(c, f)
        }
    }
    visit(&mut copy, &|e| {
        let via = e.name == "via";
        if e.name == "smd" && mask {
            if e.attr(if paste { "cream" } else { "stop" }) == Some("no") {
                e.name.clear();
                return;
            }
            let delta = 2. * frame(n(e, "dx").min(n(e, "dy")));
            for key in ["dx", "dy"] {
                let d = n(e, key) + delta;
                if d <= 0. {
                    e.name.clear();
                    return;
                }
                e.set_attr(key, d.to_string())
            }
        }
        if e.name != "pad" && !via {
            return;
        }
        let drill = n(e, "drill");
        if mask
            && (paste
                || e.attr("stop") == Some("no")
                || (via
                    && drill <= length(board, "mlViaStopLimit", 0.)
                    && e.attr("alwaysstop") != Some("yes")))
        {
            e.name.clear();
            return;
        }
        let group = if via {
            if side == "Inner" {
                "ViaInner".into()
            } else {
                "ViaOuter".into()
            }
        } else {
            format!("Pad{side}")
        };
        let ring = (drill * length(board, &format!("rv{group}"), 0.25))
            .max(length(
                board,
                &format!("rlMin{group}"),
                if via { 0.2032 } else { 0.254 },
            ))
            .min(length(board, &format!("rlMax{group}"), 0.508));
        let mut d = n(e, "diameter").max(drill + 2. * ring);
        if mask {
            d += 2. * frame(d)
        }
        e.set_attr("diameter", d.to_string());
    });
    if mask && let Some(els) = copy.child_mut("libraries") {
        visit(els, &|e| {
            if e.name == "smd" {
                e.set_attr(
                    "layer",
                    if n(e, "layer") == 16. {
                        layer + (layer % 2)
                    } else {
                        layer - 1 + (layer % 2)
                    }
                    .to_string(),
                )
            }
        })
    }
    let pours = if mask {
        Vec::new()
    } else {
        pour::resolve(&mut copy, layer)?
    };
    let mut plot = flatten(&copy, &copy, &copy);
    if mask {
        for (l, _) in &mut plot {
            if matches!(*l, 17 | 18) {
                *l = layer
            }
        }
    }
    Ok((plot, pours))
}
struct Writer<'a> {
    format: &'a Format,
    output: &'a Value,
    apertures: Vec<String>,
    active: usize,
    body: String,
}
impl Writer<'_> {
    fn select(&mut self, d: f64) {
        let a = format!("C,{:.6}", d.max(0.001) / self.format.unit());
        let id = 10
            + self
                .apertures
                .iter()
                .position(|v| v == &a)
                .unwrap_or_else(|| {
                    self.apertures.push(a);
                    self.apertures.len() - 1
                });
        if self.active != id {
            writeln!(self.body, "D{id}*").unwrap();
            self.active = id
        }
    }
    fn coord(&mut self, p: Point, code: u8) {
        writeln!(self.body, "{}D0{code}*", self.format.coord(p, self.output)).unwrap()
    }
    fn path(&mut self, v: &[Point], width: f64, fill: bool) {
        let Some(&first) = v.first() else { return };
        self.select(width);
        if fill {
            self.body.push_str("G36*\n")
        }
        self.coord(first, 2);
        for &p in &v[1..] {
            self.coord(p, 1)
        }
        if fill {
            if v.last() != Some(&first) {
                self.coord(first, 1)
            }
            self.body.push_str("G37*\n");
            if width > 0. {
                self.path(v, width, false)
            }
        }
    }
    fn draw(&mut self, s: &Shape) {
        match s {
            Shape::Path(v, w, fill) => self.path(v, *w, *fill),
            Shape::Disk((x, y), r, w) if *w > 0. => {
                let points: Vec<_> = (0..=128)
                    .map(|i| {
                        let (s, c) = (std::f64::consts::TAU * i as f64 / 128.).sin_cos();
                        (x + c * r, y + s * r)
                    })
                    .collect();
                self.path(&points, *w, false)
            }
            Shape::Disk(p, r, _) => {
                self.select(2. * r);
                self.coord(*p, 3)
            }
            Shape::Text(p, h, a, t) => self.text(*p, *h, *a, t),
            Shape::Drill(..) => {}
        }
    }
}
pub(super) fn render(
    board: &E,
    plot: &Plot,
    format: &Format,
    o: &Value,
    x2: bool,
) -> Result<String> {
    let mut layers: Vec<_> = o["layers"]
        .as_array()
        .ok_or_else(|| err("missing Gerber layers"))?
        .iter()
        .filter_map(|x| x.as_u64().map(|n| n as usize))
        .collect();
    if o["board_outline"] == true {
        layers.push(20)
    }
    if o["milling"] == true {
        layers.push(46)
    }
    let primary = layers.first().copied().unwrap_or_default();
    let custom;
    let mut pours = Vec::new();
    let plot = if matches!(primary,1..=16|29..=32) {
        (custom, pours) = shapes(board, primary)?;
        &custom
    } else {
        plot
    };
    let mut writer = Writer {
        format,
        output: o,
        apertures: Vec::new(),
        active: 0,
        body: String::new(),
    };
    pour::draw(&mut writer, pours);
    for (l, s) in plot {
        if layers.contains(l) {
            if matches!(*l, 20 | 46)
                && let Shape::Path(v, 0., false) = s
            {
                writer.path(v, 0.254, false);
            } else {
                writer.draw(s)
            }
        }
    }
    let mut result = String::new();
    if x2 {
        let config = &o["config"];
        let side = match config["layer_type"].as_str() {
            Some("top") => "Top",
            Some("bottom") => "Bot",
            _ => "Inr",
        };
        let function = match config["file_function"].as_str() {
            Some("Copper") => format!(
                "Copper,L{},{side},Mixed",
                config["layer"].as_u64().unwrap_or(1)
            ),
            Some("Profile") => "Profile,NP".into(),
            Some("Paste") => format!("Paste,{side}"),
            Some("Legend") => format!("Legend,{side}"),
            Some("Soldermask") => format!("Soldermask,{side}"),
            _ => "Other,Drawing".into(),
        };
        writeln!(result,"%TF.Part,Single*%\n%TF.FileFunction,{function}*%\n%TF.FilePolarity,{}*%\n%TF.CreationDate,{}*%",if o["polarity"]=="negative"{"Negative"}else{"Positive"},timestamp()).unwrap()
    }
    let (i, d) = (format.integer, format.decimal);
    writeln!(
        result,
        "G75*\n%MO{}*%\n%FSLAX{i}{d}Y{i}{d}*%\n%LPD*%\nG01*",
        if format.inch { "IN" } else { "MM" }
    )
    .unwrap();
    for (i, a) in writer.apertures.iter().enumerate() {
        writeln!(result, "%ADD{}{a}*%", 10 + i).unwrap()
    }
    result.push_str(&writer.body);
    result.push_str("M02*\n");
    Ok(result)
}

// Compact single-stroke lettering on a three-column, five-row grid.
impl Writer<'_> {
    fn text(&mut self, p: Point, h: f64, angle: f64, text: &str) {
        for (row, line) in text.lines().rev().enumerate() {
            for (col, ch) in line.chars().enumerate() {
                let strokes = match ch.to_ascii_uppercase() {
                    'A' => "AJNLC GI",
                    'B' => "AMNLHFBA GH",
                    'C' => "ONJDBC",
                    'D' => "AMNLFBA",
                    'E' => "OMAC GH",
                    'F' => "AMO GH",
                    'G' => "ONJDBC IHF",
                    'H' => "MA OC GI",
                    'I' => "MO NB AC",
                    'J' => "MOFBA",
                    'K' => "MA GO GC",
                    'L' => "MAC",
                    'M' => "AMHOC",
                    'N' => "AMCO",
                    'O' => "DBFLNJD",
                    'P' => "AMNLHG",
                    'Q' => "DBFLNJD HC",
                    'R' => "AMNLHG HC",
                    'S' => "OMGICA",
                    'T' => "MO NB",
                    'U' => "MDBFLO",
                    'V' => "MBO",
                    'W' => "MAHCO",
                    'X' => "MC AO",
                    'Y' => "MHO HB",
                    'Z' => "MOAC",
                    '0' => "AMOCA AO",
                    '1' => "JNB AC",
                    '2' => "MOIGAC",
                    '3' => "MOCA HI",
                    '4' => "MGI OC",
                    '5' => "OMGICA",
                    '6' => "OMACIG",
                    '7' => "MOA",
                    '8' => "AMOCA GI",
                    '9' => "GMOC GI",
                    '-' => "GI",
                    '_' => "AC",
                    '.' => "BE",
                    '/' => "AL",
                    '+' => "GI EK",
                    ':' => "HK BE",
                    ' ' => "",
                    _ => "AJLCA JC",
                };
                for stroke in strokes.split_whitespace() {
                    let points: Vec<_> = stroke
                        .bytes()
                        .map(|b| {
                            let i = b - b'A';
                            let x = col as f64 * 0.8 + f64::from(i % 3) * 0.3;
                            let y = row as f64 * 1.5 + f64::from(i / 3) * 0.25;
                            super::super::plot::transform((x * h, y * h), p, angle, false)
                        })
                        .collect();
                    self.path(&points, h * 0.1, false)
                }
            }
        }
    }
}
