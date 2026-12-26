//! Deterministic sheet placement by polygon contact in integer micrometres.
use super::model::{NestSource, PackagingEntry};
use cw_clipper::clipper::{
    ClipType, Clipper, ClipperOffset, EndType, IntPoint, JoinType, Path, PolyFillType, PolyType,
    area,
};
use cw_render::arrange::rectnest::RectPart;
use std::collections::BTreeSet;

pub(super) struct Placement {
    pub part: usize,
    pub x: f64,
    pub y: f64,
    pub angle: f64,
}
pub(super) struct Layout {
    pub placements: Vec<Placement>,
    pub repeats: i32,
}

fn grid(x: f64) -> Result<i64, String> {
    if !x.is_finite() || x.abs() > 1e9 {
        return Err("nesting dimension outside grid".into());
    }
    Ok((x * 1000.).round() as i64)
}
fn translate(poly: &Path, x: i64, y: i64) -> Path {
    poly.iter()
        .map(|p| IntPoint::new(p.x + x, p.y + y))
        .collect()
}
fn overlap(a: &Path, b: &Path) -> Result<bool, String> {
    let mut clip = Clipper::new(0);
    clip.add_path(a, PolyType::Subject, true).map_err(|e| e.0)?;
    clip.add_path(b, PolyType::Clip, true).map_err(|e| e.0)?;
    let result = clip
        .execute(
            ClipType::Intersection,
            PolyFillType::NonZero,
            PolyFillType::NonZero,
        )
        .map_err(|e| e.0)?
        .ok_or("polygon intersection failed")?;
    Ok(!result.is_empty())
}
struct Tray {
    length: i64,
    width: i64,
    frame: i64,
    gap: i64,
    corner: i32,
}
impl Tray {
    fn place(
        &self,
        part: usize,
        outline: &Path,
        occupied: &[Path],
    ) -> Result<Option<(Placement, Path)>, String> {
        let mut poly = outline.clone();
        for rotation in 0..4 {
            let min_x = poly.iter().map(|p| p.x).min().unwrap();
            let min_y = poly.iter().map(|p| p.y).min().unwrap();
            let max_x = poly.iter().map(|p| p.x).max().unwrap();
            let max_y = poly.iter().map(|p| p.y).max().unwrap();
            let (left, right) = (self.frame - min_x, self.length - self.frame - max_x);
            let (bottom, top) = (self.frame - min_y, self.width - self.frame - max_y);
            if left <= right && bottom <= top {
                let mut candidates = BTreeSet::new();
                let mut add = |x: i64, y: i64| {
                    if (left..=right).contains(&x) && (bottom..=top).contains(&y) {
                        let dx = if self.corner & 1 == 0 {
                            x - left
                        } else {
                            right - x
                        };
                        let dy = if self.corner & 2 == 0 {
                            y - bottom
                        } else {
                            top - y
                        };
                        candidates.insert((dy, dx, x, y));
                    }
                };
                for x in [left, right] {
                    for y in [bottom, top] {
                        add(x, y)
                    }
                }
                for body in occupied {
                    for p in body {
                        for q in &poly {
                            let (x, y) = (p.x - q.x, p.y - q.y);
                            add(x, y);
                            add(x, bottom);
                            add(x, top);
                            add(left, y);
                            add(right, y);
                        }
                    }
                }
                'candidate: for (_, _, x, y) in candidates {
                    let path = translate(&poly, x, y);
                    for body in occupied {
                        if overlap(&path, body)? {
                            continue 'candidate;
                        }
                    }
                    let clearance = if self.gap > 0 {
                        let mut offset = ClipperOffset::new(2., 0.25);
                        offset.add_path(&path, JoinType::Miter, EndType::ClosedPolygon);
                        let mut regions = offset.execute(self.gap as f64).map_err(|e| e.0)?;
                        if regions.len() != 1 {
                            return Err("invalid part clearance".into());
                        }
                        regions.remove(0)
                    } else {
                        path
                    };
                    let placement = Placement {
                        part,
                        x: x as f64 / 1000.,
                        y: y as f64 / 1000.,
                        angle: -(rotation as f64) * std::f64::consts::FRAC_PI_2,
                    };
                    return Ok(Some((placement, clearance)));
                }
            }
            for p in &mut poly {
                *p = IntPoint::new(p.y, -p.x)
            }
        }
        Ok(None)
    }
}

pub(super) fn pack(
    parts: &mut [RectPart],
    sources: &[&NestSource],
    package: &PackagingEntry,
    frame: f64,
    gap: f64,
    corner: i32,
) -> Result<Vec<Layout>, String> {
    let tray = Tray {
        length: grid(package.length)?,
        width: grid(package.width)?,
        frame: grid(frame)?,
        gap: grid(gap)?,
        corner,
    };
    let mut shapes = Vec::new();
    for s in sources {
        let mut path = Vec::new();
        for &(x, y) in &s.outline {
            path.push(IntPoint::new(grid(x)?, grid(y)?));
        }
        path.dedup();
        if path.first() == path.last() {
            path.pop();
        }
        if path.len() < 3 || area(&path) == 0. {
            return Err("degenerate nesting polygon".into());
        }
        if area(&path) < 0. {
            path.reverse()
        }
        shapes.push(path);
    }
    let mut order: Vec<_> = (0..parts.len()).collect();
    order.sort_by(|&a, &b| parts[b].area.total_cmp(&parts[a].area));
    let mut remaining = package.inventory;
    let mut layouts = Vec::new();
    while remaining > 0 {
        let mut occupied = Vec::new();
        let mut placements = Vec::new();
        let mut used = vec![0; parts.len()];
        for &i in &order {
            while used[i] < parts[i].quantity {
                let Some((item, path)) = tray.place(i, &shapes[i], &occupied)? else {
                    break;
                };
                occupied.push(path);
                placements.push(item);
                used[i] += 1;
            }
        }
        if placements.is_empty() {
            break;
        }
        let repeats = parts
            .iter()
            .zip(&used)
            .filter(|(_, n)| **n > 0)
            .fold(remaining, |n, (p, q)| n.min(p.quantity / q));
        for (p, n) in parts.iter_mut().zip(used) {
            p.quantity -= n * repeats
        }
        remaining -= repeats;
        layouts.push(Layout {
            placements,
            repeats,
        });
    }
    Ok(layouts)
}
