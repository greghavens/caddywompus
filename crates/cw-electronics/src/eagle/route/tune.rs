//! Add length to an isolated straight trace using 45-degree meanders.
use super::*;

fn length(v: &[Coord]) -> f64 {
    v.windows(2)
        .map(|pair| {
            let (a, b) = (mm(pair[0]), mm(pair[1]));
            (b.0 - a.0).hypot(b.1 - a.1)
        })
        .sum()
}
fn bends(a: Coord, b: Coord, count: i32, extra: f64, pitch: f64, side: i32) -> Option<Vec<Coord>> {
    let dx = (b.0 - a.0).signum();
    let dy = (b.1 - a.1).signum();
    let span = (b.0 - a.0).abs().max((b.1 - a.1).abs());
    let period = span / count;
    let gap = units(pitch);
    // Four equal chamfers on a rectangular excursion. Each replaces
    // two axis-aligned legs of length c with a diagonal of length sqrt(2)c.
    let per = extra * SCALE / f64::from(count);
    let loss = 4. * (2. - std::f64::consts::SQRT_2);
    let corner = ((period - 2 * gap) / 4).min((per / (4. - loss)).floor() as i32);
    if corner <= 0 {
        return None;
    }
    let base = 0.5 * (per + loss * f64::from(corner));
    if base > crate::units::COORD_LIMIT_U as f64 {
        return None;
    }
    let mut v = vec![a];
    let mut previous = 0;
    for i in 0..count {
        let total = (base * f64::from(i + 1)).round() as i64;
        let height = (total - previous) as i32;
        previous = total;
        if height < 2 * corner {
            return None;
        }
        let start = i * period + gap / 2;
        let end = (i + 1) * period - (gap - gap / 2);
        for (s, h) in [
            (start, 0),
            (start + corner, corner),
            (start + corner, height - corner),
            (start + 2 * corner, height),
            (end - 2 * corner, height),
            (end - corner, height - corner),
            (end - corner, corner),
            (end, 0),
        ] {
            let q = (a.0 + dx * s - dy * h * side, a.1 + dy * s + dx * h * side);
            if !valid(q) {
                return None;
            }
            if v.last() != Some(&q) {
                v.push(q)
            }
        }
    }
    if v.last() != Some(&b) {
        v.push(b)
    }
    Some(v)
}
fn avoids_own(net: &E, selected: &E, path: &[Coord], gap: f64) -> bool {
    for other in net.elements() {
        if std::ptr::eq(other, selected) {
            continue;
        }
        let (a, b, r) = match other.name.as_str() {
            "wire" if other.attr("layer") == selected.attr("layer") => {
                let [a, b] = connect::ends(other);
                (mm(a), mm(b), n(other, "width") / 2.)
            }
            "via" => (
                xy(other),
                xy(other),
                n(other, "diameter").max(n(other, "drill")) / 2.,
            ),
            _ => continue,
        };
        for p in path.windows(2) {
            let c = mm(p[0]);
            let d = mm(p[1]);
            if (p[0] == path[0] && (c == a || c == b))
                || (Some(&p[1]) == path.last() && (d == a || d == b))
            {
                continue;
            }
            if space::separation(a, b, c, d) < gap + r - 1e-8 {
                return false;
            }
        }
    }
    true
}
impl EagleFile {
    /// Lengthen the specified horizontal or vertical exterior wire in a
    /// signal. The index counts wire elements in document order, starting at
    /// zero. Length and clearance are in mm. Returns the realised wire length.
    pub fn tune_wire(
        &mut self,
        name: &str,
        index: usize,
        target: f64,
        clearance: f64,
    ) -> Result<f64> {
        let board = self.board().ok_or_else(|| err("expected a board"))?;
        let signal = named(board, "signals", Some(name)).ok_or_else(|| err("unknown signal"))?;
        let w = signal
            .children_named("wire")
            .nth(index)
            .ok_or_else(|| err("missing wire"))?;
        let [a, b] = connect::ends(w);
        let layer = n(w, "layer") as u8;
        let width = n(w, "width");
        if !valid(a)
            || !valid(b)
            || !matches!(layer, 1 | 16)
            || n(w, "curve") != 0.
            || a == b
            || a.0 != b.0 && a.1 != b.1
            || w.attr("locked") == Some("yes")
            || width <= 0.
            || width > 200.
        {
            return Err(err(
                "expected an unlocked straight exterior axis-aligned trace",
            ));
        }
        let original = length(&[a, b]);
        if !target.is_finite()
            || target < original
            || !clearance.is_finite()
            || !(0.0..=200.).contains(&clearance)
        {
            return Err(err("invalid tuning length or clearance"));
        }
        if target - original < 1. / SCALE {
            return Ok(original);
        }
        let space = Space::new(board, signal, clearance);
        let gap = clearance.max(space::rule(board, "mdWireWire"));
        let pitch = width + gap;
        let max = ((original / (2. * pitch)) as i32).min(256);
        for count in 1..=max {
            for side in [1, -1] {
                let Some(path) = bends(a, b, count, target - original, pitch, side) else {
                    continue;
                };
                if !path
                    .windows(2)
                    .all(|p| space.wire(layer, mm(p[0]), mm(p[1]), width))
                    || !avoids_own(signal, w, &path, width / 2. + gap)
                {
                    continue;
                }
                let actual = length(&path);
                if (target - actual).abs() > 1.1 / SCALE {
                    continue;
                }
                let nodes = path
                    .windows(2)
                    .map(|p| {
                        let mut segment = w.clone();
                        for (key, value) in [
                            ("x1", p[0].0),
                            ("y1", p[0].1),
                            ("x2", p[1].0),
                            ("y2", p[1].1),
                        ] {
                            segment.set_attr(key, units_to_mm_text(value))
                        }
                        Node::Element(segment)
                    })
                    .collect::<Vec<_>>();
                let pos = signal
                    .children
                    .iter()
                    .position(|x| matches!(x,Node::Element(e) if std::ptr::eq(e,w)))
                    .unwrap();
                let net = self
                    .drawing_mut()
                    .unwrap()
                    .path_mut(&["board", "signals"])
                    .unwrap()
                    .elements_mut()
                    .find(|e| e.attr("name") == Some(name))
                    .unwrap();
                net.children.splice(pos..=pos, nodes);
                return Ok(actual);
            }
        }
        Err(err("no clear meander reaches the target length"))
    }
}
