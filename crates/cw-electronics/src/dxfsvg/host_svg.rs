//! Translate SVG drawing nodes to mirrored electronics loader records.
use super::records::{Nurbs2, SvgRecord as R};
use kurbo::{Affine, BezPath, Ellipse, PathEl, Point, Rect, Shape, flatten};
use roxmltree::Node;

fn numbers(v: &str) -> Option<Vec<f64>> {
    v.split(|c: char| c == ',' || c.is_whitespace())
        .filter(|s| !s.is_empty())
        .map(|s| s.parse::<f64>().ok().filter(|n| n.is_finite()))
        .collect()
}
fn transform(mut text: &str) -> Option<Affine> {
    let mut t = Affine::IDENTITY;
    while !text.trim().is_empty() {
        let (name, args) = text.split_once('(')?;
        let (args, rest) = args.split_once(')')?;
        text = rest.trim_start_matches([',', ' ']);
        t *= match (name.trim(), numbers(args)?.as_slice()) {
            ("translate", [x]) => Affine::translate((*x, 0.)),
            ("translate", [x, y]) => Affine::translate((*x, *y)),
            ("scale", [x]) => Affine::scale(*x),
            ("scale", [x, y]) => Affine::scale_non_uniform(*x, *y),
            ("rotate", [v]) => Affine::rotate(v.to_radians()),
            ("rotate", [v, x, y]) => Affine::rotate_about(v.to_radians(), (*x, *y)),
            ("matrix", values) => Affine::new(values.try_into().ok()?),
            ("skewX", [a]) => Affine::skew(a.to_radians().tan(), 0.),
            ("skewY", [a]) => Affine::skew(0., a.to_radians().tan()),
            _ => return None,
        };
    }
    t.is_finite().then_some(t)
}
fn value<'a>(node: Node<'a, '_>, key: &str) -> Option<&'a str> {
    node.attribute("style")
        .and_then(|s| {
            s.split(';')
                .rev()
                .filter_map(|p| p.split_once(':'))
                .find(|(k, _)| k.trim() == key)
                .map(|(_, v)| v.trim())
        })
        .or_else(|| node.attribute(key))
}
fn length(s: &str) -> Option<f64> {
    for (unit, f) in [
        ("px", 1.),
        ("mm", 96. / 25.4),
        ("cm", 96. / 2.54),
        ("in", 96.),
        ("pt", 96. / 72.),
        ("", 1.),
    ] {
        if let Some(t) = s.trim().strip_suffix(unit) {
            return t
                .parse::<f64>()
                .ok()
                .filter(|n| n.is_finite())
                .map(|n| n * f);
        }
    }
    None
}
fn geometry(n: Node<'_, '_>) -> Option<BezPath> {
    let num = |k: &str| length(n.attribute(k).unwrap_or("0"));
    let mut p = BezPath::new();
    match n.tag_name().name() {
        "line" => {
            p.move_to((num("x1")?, num("y1")?));
            p.line_to((num("x2")?, num("y2")?))
        }
        "rect" => {
            let (x, y, w, h) = (num("x")?, num("y")?, num("width")?, num("height")?);
            if w <= 0. || h <= 0. {
                return None;
            }
            let r = num("rx")?.max(num("ry")?);
            p = Rect::new(x, y, x + w, y + h)
                .to_rounded_rect(r)
                .to_path(0.0002)
        }
        "polygon" | "polyline" => {
            let v = numbers(n.attribute("points")?)?;
            if v.len() < 4 || v.len() % 2 != 0 {
                return None;
            }
            p.move_to((v[0], v[1]));
            for q in v[2..].as_chunks::<2>().0 {
                p.line_to((q[0], q[1]))
            }
            if n.has_tag_name("polygon") {
                p.close_path()
            }
        }
        "circle" | "ellipse" => {
            let (rx, ry) = if n.has_tag_name("circle") {
                (num("r")?, num("r")?)
            } else {
                (num("rx")?, num("ry")?)
            };
            if rx <= 0. || ry <= 0. {
                return None;
            }
            p = Ellipse::new((num("cx")?, num("cy")?), (rx, ry), 0.)
                .to_path(0.0002_f64.max(rx.max(ry) * 1e-6))
        }
        "path" => p = BezPath::from_svg(n.attribute("d")?).ok()?,
        _ => return None,
    }
    (!p.elements().is_empty()).then_some(p)
}
fn xy(p: Point) -> [f64; 2] {
    [p.x, p.y]
}
fn spline(points: &[Point]) -> R {
    R::NurbsCurve(Nurbs2 {
        degree: points.len() as u32 - 1,
        rational: false,
        periodic: false,
        knots: [vec![0.; points.len()], vec![1.; points.len()]].concat(),
        control_points: points.iter().copied().map(xy).collect(),
        weights: vec![],
    })
}
fn strokes(p: &BezPath, out: &mut Vec<R>, tol: Option<f64>) {
    let (mut start, mut cur) = (Point::ZERO, Point::ZERO);
    let mut emit = |el| {
        let end = match el {
            PathEl::MoveTo(q) => {
                start = q;
                cur = q;
                return;
            }
            PathEl::LineTo(q) => q,
            PathEl::ClosePath => start,
            PathEl::QuadTo(a, q) => {
                out.push(spline(&[cur, a, q]));
                cur = q;
                return;
            }
            PathEl::CurveTo(a, b, q) => {
                out.push(spline(&[cur, a, b, q]));
                cur = q;
                return;
            }
        };
        if cur != end {
            out.push(R::LineSeg {
                start: xy(cur),
                end: xy(end),
            })
        }
        cur = end;
    };
    if let Some(t) = tol {
        flatten(p.iter(), t, emit)
    } else {
        for el in p.iter() {
            emit(el)
        }
    }
}
fn fill(p: &BezPath, t: f64, out: &mut Vec<R>) {
    let mut loops = Vec::<Vec<[f64; 2]>>::new();
    flatten(p.iter(), t, |el| match el {
        PathEl::MoveTo(q) => loops.push(vec![xy(q)]),
        PathEl::LineTo(q) => {
            if let Some(v) = loops.last_mut() {
                v.push(xy(q))
            }
        }
        _ => {}
    });
    loops.retain(|v| v.len() >= 3);
    for v in &mut loops {
        if v.first() != v.last() {
            v.push(v[0])
        }
    }
    let contains = |v: &Vec<[f64; 2]>, [x, y]: [f64; 2]| {
        v.windows(2)
            .filter(|w| {
                let [[a, b], [c, d]] = [w[0], w[1]];
                (b > y) != (d > y) && x < (c - a) * (y - b) / (d - b) + a
            })
            .count()
            % 2
            == 1
    };
    let depth: Vec<_> = loops
        .iter()
        .enumerate()
        .map(|(i, v)| {
            loops
                .iter()
                .enumerate()
                .filter(|(j, w)| i != *j && contains(w, v[0]))
                .count()
        })
        .collect();
    for (i, v) in loops.iter().enumerate() {
        if depth[i] % 2 == 1 {
            continue;
        }
        let mut points = v.clone();
        for (j, hole) in loops.iter().enumerate() {
            if depth[j] == depth[i] + 1 && contains(v, hole[0]) {
                points.extend(hole);
                points.push(v[0])
            }
        }
        out.push(R::PolyShapePoints {
            points,
            solid: true,
        })
    }
}
/// Load a drawing in SVG user units. External files and scripts are never loaded.
pub fn load_svg(path: &str, text: &str) -> Option<Vec<R>> {
    let doc = roxmltree::Document::parse(text).ok()?;
    let root = doc.root_element();
    if !root.has_tag_name("svg") {
        return None;
    }
    let mut shapes = Vec::new();
    let mut bounds: Option<Rect> = None;
    for node in root.descendants().filter(|n| n.is_element()) {
        let Some(mut p) = geometry(node) else {
            continue;
        };
        let mut matrix = Affine::IDENTITY;
        let (mut stroke, mut paint, mut width) = ("none", "black", 1.);
        let mut visible = true;
        for n in node
            .ancestors()
            .filter(|n| n.is_element())
            .collect::<Vec<_>>()
            .into_iter()
            .rev()
        {
            if matches!(n.tag_name().name(), "defs" | "mask" | "clipPath" | "symbol")
                || value(n, "display") == Some("none")
                || value(n, "visibility") == Some("hidden")
            {
                visible = false;
                break;
            }
            matrix *= transform(n.attribute("transform").unwrap_or(""))?;
            stroke = value(n, "stroke").unwrap_or(stroke);
            paint = value(n, "fill").unwrap_or(paint);
            if let Some(s) = value(n, "stroke-width") {
                width = length(s)?
            }
        }
        if !visible {
            continue;
        }
        p.apply_affine(matrix);
        if !p.is_finite() {
            return None;
        }
        let b = p.bounding_box();
        bounds = Some(bounds.map_or(b, |old| old.union(b)));
        p.apply_affine(Affine::scale_non_uniform(1., -1.));
        shapes.push((p, stroke, paint, width, node.has_tag_name("circle")));
    }
    let b = bounds?;
    let (width, height) = (b.width(), b.height());
    let tol = 0.0002_f64.max(2e-6 * width.max(height));
    let mut out = vec![
        R::Header {
            path: path.into(),
            min: [b.x0, b.y0],
            width,
            height,
        },
        R::BeginLayer {
            name: "0".into(),
            transform: [
                1., 0., 0., 0., 0., -1., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1.,
            ],
        },
    ];
    for (p, stroke, paint, w, circle) in shapes {
        if paint != "none" {
            fill(&p, tol, &mut out)
        }
        out.push(R::SetStyle {
            first: stroke.into(),
            second: paint.into(),
            width: w,
        });
        if stroke != "none" && w > 0. {
            strokes(&p, &mut out, circle.then_some(tol))
        }
        out.push(R::SetStyle {
            first: String::new(),
            second: String::new(),
            width: 1.,
        });
        out.push(R::EndLayer);
    }
    Some(out)
}
