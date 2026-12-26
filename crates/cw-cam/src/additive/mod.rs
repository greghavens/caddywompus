//! Additive manufacturing: the build platform, part placement and arrangement, removal of
//! parts outside the build room, and support generation (factory defaults, support scripts,
//! overhang supports), and Additive FEA (process simulation) decks.

pub mod fea;
pub mod fea_input;
pub mod fff;
pub mod orientation;
pub mod print_setting;
pub mod print_setting_doc;
pub mod print_setting_library;
pub mod process;
pub mod script;
pub mod slice;
pub mod support;
pub mod support_mesh;
pub mod tmf;
pub mod warp;

use cw_math::{BoundingBox3, Point3};

use crate::selection::ArrangeSelection;

/// A build platform (`AdditivePlatformMachineElement`), in cm.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Platform {
    /// Usable platform size (x, y, z).
    pub size: [f64; 3],
    /// Platform coordinates of the platform mesh origin.
    pub origin: [f64; 3],
    /// Clearance between parts when arranging.
    pub clearance: f64,
    /// Edge clearance.
    pub frame_width: f64,
    /// Clearance below the ceiling.
    pub ceiling_clearance: f64,
    /// Corner radius.
    pub corner_radius: f64,
}

impl Platform {
    /// The generic FFF machine's build room: 300 × 300 × 300 mm.
    #[must_use]
    pub fn generic_fff() -> Self {
        Platform {
            size: [30.0, 30.0, 30.0],
            origin: [0.0; 3],
            clearance: 0.5,
            frame_width: 0.0,
            ceiling_clearance: 0.0,
            corner_radius: 0.0,
        }
    }

    /// The usable build room as a box (platform at z = 0 of the origin, minus frame and
    /// ceiling clearances).
    #[must_use]
    pub fn build_room(&self) -> BoundingBox3 {
        let o = self.origin;
        BoundingBox3::new(
            Point3::new(o[0] + self.frame_width, o[1] + self.frame_width, o[2]),
            Point3::new(
                o[0] + self.size[0] - self.frame_width,
                o[1] + self.size[1] - self.frame_width,
                o[2] + self.size[2] - self.ceiling_clearance,
            ),
        )
    }

    /// True when the box lies inside the build room.
    #[must_use]
    pub fn contains(&self, b: &BoundingBox3) -> bool {
        let r = self.build_room();
        let eps = 1e-9;
        b.min.x >= r.min.x - eps
            && b.min.y >= r.min.y - eps
            && b.min.z >= r.min.z - eps
            && b.max.x <= r.max.x + eps
            && b.max.y <= r.max.y + eps
            && b.max.z <= r.max.z + eps
    }
}

/// A part on the platform: its id and current bounding box.
#[derive(Clone, Debug, PartialEq)]
pub struct Part {
    /// Identity.
    pub id: String,
    /// Bounding box (cm).
    pub bounds: BoundingBox3,
}

/// `AdditiveSetupUtility.removeExcessParts`: removes parts outside the build room and returns
/// how many were removed.
pub fn remove_excess_parts(platform: &Platform, parts: &mut Vec<Part>) -> usize {
    let before = parts.len();
    parts.retain(|p| platform.contains(&p.bounds));
    before - parts.len()
}

/// A placed part instance after arranging.
#[derive(Clone, Debug, PartialEq)]
pub struct Placement {
    /// Part id.
    pub part: String,
    /// Instance number (0-based).
    pub instance: usize,
    /// Translation applied to the part.
    pub translation: [f64; 3],
}

/// Arranges parts on the platform in rows (largest footprint first), keeping `clearance`
/// between parts and the frame width from the edges; every part sits on the platform. Each
/// part is placed `quantity` times (its arrange selection's quantity, or `global_quantity`).
/// Returns the placements and the parts that did not fit.
#[must_use]
pub fn arrange(
    platform: &Platform,
    parts: &[(Part, Option<&ArrangeSelection>)],
    global_quantity: usize,
) -> (Vec<Placement>, Vec<String>) {
    let room = platform.build_room();
    let mut items: Vec<(&Part, usize)> = Vec::new();
    for (p, sel) in parts {
        let q = match sel {
            Some(s) if s.is_using_custom_quantity() => s.custom_quantity(),
            _ => global_quantity,
        };
        for i in 0..q {
            items.push((p, i));
        }
    }
    let area = |p: &Part| (p.bounds.max.x - p.bounds.min.x) * (p.bounds.max.y - p.bounds.min.y);
    items.sort_by(|a, b| area(b.0).total_cmp(&area(a.0)));
    let c = platform.clearance;
    let (mut x, mut y, mut row_h) = (room.min.x, room.min.y, 0.0f64);
    let mut placed = Vec::new();
    let mut failed = Vec::new();
    for (p, inst) in items {
        let w = p.bounds.max.x - p.bounds.min.x;
        let d = p.bounds.max.y - p.bounds.min.y;
        let h = p.bounds.max.z - p.bounds.min.z;
        if h > room.max.z - room.min.z + 1e-9 {
            failed.push(p.id.clone());
            continue;
        }
        if x + w > room.max.x + 1e-9 {
            x = room.min.x;
            y += row_h + c;
            row_h = 0.0;
        }
        if x + w > room.max.x + 1e-9 || y + d > room.max.y + 1e-9 {
            failed.push(p.id.clone());
            continue;
        }
        placed.push(Placement {
            part: p.id.clone(),
            instance: inst,
            translation: [
                x - p.bounds.min.x,
                y - p.bounds.min.y,
                room.min.z - p.bounds.min.z,
            ],
        });
        x += w + c;
        row_h = row_h.max(d);
    }
    (placed, failed)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn part(id: &str, w: f64, d: f64, h: f64) -> Part {
        Part {
            id: id.into(),
            bounds: BoundingBox3::new(
                Point3::new(5.0, 5.0, 2.0),
                Point3::new(5.0 + w, 5.0 + d, 2.0 + h),
            ),
        }
    }

    #[test]
    fn build_room_and_excess_parts() {
        let p = Platform::generic_fff();
        assert_eq!(p.build_room().max.z, 30.0);
        let mut parts = vec![part("a", 1.0, 1.0, 1.0), part("b", 40.0, 1.0, 1.0)];
        assert_eq!(remove_excess_parts(&p, &mut parts), 1);
        assert_eq!(parts[0].id, "a");
    }

    #[test]
    fn arranging_in_rows() {
        let p = Platform::generic_fff();
        let big = part("big", 20.0, 10.0, 5.0);
        let small = part("small", 8.0, 8.0, 1.0);
        let tall = part("tall", 1.0, 1.0, 31.0);
        let mut sels = crate::selection::ArrangeSelections::default();
        let sel = sels.create_new_arrange_selection();
        sel.set_custom_quantity(3);
        let sel = sel.clone();
        let (placed, failed) = arrange(
            &p,
            &[
                (big.clone(), None),
                (small.clone(), Some(&sel)),
                (tall, None),
            ],
            1,
        );
        assert_eq!(failed, vec!["tall".to_string()]);
        assert_eq!(placed.len(), 4);
        assert_eq!(placed[0].part, "big");
        assert_eq!(placed[0].translation, [-5.0, -5.0, -2.0]);
        // The second small part goes to the next row after the first fills the row.
        let small_y: Vec<f64> = placed
            .iter()
            .filter(|q| q.part == "small")
            .map(|q| q.translation[1] + 5.0)
            .collect();
        assert_eq!(small_y[0], 0.0);
        assert!((small_y[1] - 10.5).abs() < 1e-12);
        for q in &placed {
            assert_eq!(q.translation[2], -2.0);
        }
    }
}
