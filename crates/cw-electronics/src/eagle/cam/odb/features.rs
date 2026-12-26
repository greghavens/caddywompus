//! ODB layer images, with local aperture numbers and clockwise island contours.
use super::*;
use std::collections::BTreeMap;
fn area(v: &[Point]) -> f64 {
    v.iter()
        .zip(v.iter().cycle().skip(1))
        .map(|(a, b)| a.0 * b.1 - a.1 * b.0)
        .sum()
}
fn circle((x, y): Point, r: f64) -> Vec<Point> {
    let mut v: Vec<_> = (0..128)
        .map(|i| {
            let (s, c) = (i as f64 * std::f64::consts::TAU / 128.).sin_cos();
            (x + r * c, y + r * s)
        })
        .collect();
    v.push(v[0]);
    v
}

struct Image<'a> {
    h: &'a OdbHeader,
    symbols: BTreeMap<String, usize>,
    count: usize,
    body: String,
    uid: &'a mut u64,
}
impl<'a> Image<'a> {
    fn new(h: &'a OdbHeader, uid: &'a mut u64) -> Self {
        Self {
            h,
            uid,
            count: 0,
            symbols: BTreeMap::new(),
            body: String::new(),
        }
    }
    fn symbol(&mut self, d: f64) -> usize {
        let size = self.h.measure(d) * 1000.;
        let next = self.symbols.len();
        *self.symbols.entry(format!("r{size:.5}")).or_insert(next)
    }
    fn end(&mut self) {
        self.count += 1;
        if self.h.unique_id {
            *self.uid += 1;
            write!(self.body, ";;ID={}", self.uid).unwrap();
        }
        self.body.push('\n');
    }
    fn disk(&mut self, p: Point, d: f64) {
        let a = self.symbol(d);
        write!(self.body, "P {} {a} P 0 0", self.h.point(p)).unwrap();
        self.end()
    }
    fn lines(&mut self, v: &[Point], d: f64) {
        let a = self.symbol(d);
        for pair in v.windows(2).filter(|p| p[0] != p[1]) {
            write!(
                self.body,
                "L {} {} {a} P 0",
                self.h.point(pair[0]),
                self.h.point(pair[1])
            )
            .unwrap();
            self.end()
        }
    }
    fn contour(&mut self, v: &[Point], hole: bool) {
        let mut pts = v.to_vec();
        if (area(v) > 0.) != hole {
            pts.reverse()
        }
        let first = pts[0];
        if pts.last() != Some(&first) {
            pts.push(first)
        }
        writeln!(
            self.body,
            "OB {} {}",
            self.h.point(first),
            if hole { 'H' } else { 'I' }
        )
        .unwrap();
        for p in &pts[1..] {
            writeln!(self.body, "OS {}", self.h.point(*p)).unwrap()
        }
        self.body.push_str("OE\n");
    }
    fn surface(&mut self, v: &[Point], clear: bool) {
        if v.len() < 3 || area(v) == 0. {
            return;
        }
        write!(self.body, "S {} 0", if clear { 'N' } else { 'P' }).unwrap();
        self.end();
        self.contour(v, false);
        self.body.push_str("SE\n")
    }
    fn draw(&mut self, s: &Shape) {
        match s {
            Shape::Path(v, w, fill) => {
                if *fill {
                    self.surface(v, false)
                }
                if *w > 0. || !*fill {
                    self.lines(v, *w)
                }
            }
            Shape::Disk(p, r, w) if *w > 0. => self.lines(&circle(*p, *r), *w),
            Shape::Disk(p, r, _) => self.disk(*p, 2. * r),
            Shape::Text(p, h, a, t) => gerber::text_paths(*p, *h, *a, t, |v, w| self.lines(v, w)),
            Shape::Drill(..) => {}
        }
    }
    fn finish(self) -> String {
        let mut out = self.h.units_line();
        if self.h.layer_features_count {
            writeln!(out, "F {}", self.count).unwrap()
        }
        let mut symbols: Vec<_> = self.symbols.into_iter().collect();
        symbols.sort_by_key(|x| x.1);
        for (name, id) in symbols {
            writeln!(out, "${id} {name}").unwrap()
        }
        out.push_str(&self.body);
        out
    }
}

pub(super) fn layer(
    board: &E,
    plot: &Plot,
    h: &OdbHeader,
    row: &OdbLayerConfig,
    uid: &mut u64,
) -> Result<String> {
    let mut image = Image::new(h, uid);
    match row.layer_type {
        Kind::Component | Kind::Dielectric => {}
        Kind::Drill => {
            let d = row.drills;
            drill::visit(board, |e, p| {
                let selected = match e.name.as_str() {
                    "pad" => d.pth,
                    "via" => d.via,
                    "hole" => d.npth,
                    _ => false,
                };
                if !selected {
                    return;
                }
                let extent = e.attr("extent").unwrap_or("1-16");
                if let [a, b] = row.layers.as_slice()
                    && extent != format!("{a}-{b}")
                {
                    return;
                }
                let diameter = n(e, "drill");
                if diameter > 0. {
                    image.disk(p, diameter)
                }
            });
        }
        Kind::Rout => {
            for (l, s) in plot {
                if *l == 46 {
                    image.draw(s)
                }
            }
        }
        _ => {
            let primary = row.layers.first().copied().unwrap_or_default() as usize;
            let custom;
            let source = if matches!(primary,1..=16|29..=32) {
                let mut pours;
                (custom, pours) = gerber::shapes(board, primary)?;
                pours.sort_by(|a, b| {
                    crate::clipper::area(b)
                        .abs()
                        .total_cmp(&crate::clipper::area(a).abs())
                });
                for path in pours {
                    let clear = !crate::clipper::orientation(&path);
                    let v = path
                        .iter()
                        .map(|p| (p.x as f64 / 320000., p.y as f64 / 320000.))
                        .collect::<Vec<_>>();
                    image.surface(&v, clear);
                }
                &custom
            } else {
                plot
            };
            for (l, s) in source {
                if row.layers.contains(&(*l as i32)) {
                    image.draw(s)
                }
            }
        }
    }
    Ok(image.finish())
}

fn close(a: Point, b: Point) -> bool {
    (a.0 - b.0).hypot(a.1 - b.1) < 0.00001
}
pub(super) fn profile(plot: &Plot, h: &OdbHeader, uid: &mut u64) -> Result<String> {
    let mut segments = Vec::new();
    for (l, s) in plot {
        if *l != 20 {
            continue;
        }
        match s {
            Shape::Path(v, _, filled) if v.len() > 1 => {
                let mut path = v.clone();
                if *filled && path.first() != path.last() {
                    path.push(path[0])
                }
                segments.push(path)
            }
            Shape::Disk(p, r, _) => segments.push(circle(*p, *r)),
            _ => {}
        }
    }
    if segments.is_empty() {
        return Err(err("board profile has no outline"));
    }
    let mut rings = Vec::new();
    while let Some(mut v) = segments.pop() {
        loop {
            let end = *v.last().unwrap();
            if close(v[0], end) {
                break;
            }
            let Some(i) = segments
                .iter()
                .position(|s| close(s[0], end) || close(*s.last().unwrap(), end))
            else {
                return Err(err("open board profile"));
            };
            let mut part = segments.swap_remove(i);
            if !close(part[0], end) {
                part.reverse()
            }
            v.extend_from_slice(&part[1..]);
        }
        if area(&v) != 0. {
            rings.push(v)
        }
    }
    rings.sort_by(|a, b| area(b).abs().total_cmp(&area(a).abs()));
    let outer = rings.first().ok_or_else(|| err("empty board profile"))?;
    let mut image = Image::new(h, uid);
    image.body.push_str("S P 0");
    image.end();
    if h.step_profile_from_board_shape {
        image.contour(outer, false);
        if h.step_profile_board_cutouts {
            for ring in &rings[1..] {
                image.contour(ring, true)
            }
        }
    } else {
        let (mut x, mut y, mut u, mut v) = (outer[0].0, outer[0].1, outer[0].0, outer[0].1);
        for &(a, b) in outer {
            x = x.min(a);
            y = y.min(b);
            u = u.max(a);
            v = v.max(b)
        }
        image.contour(&[(x, y), (x, v), (u, v), (u, y)], false)
    }
    image.body.push_str("SE\n");
    Ok(image.finish())
}
