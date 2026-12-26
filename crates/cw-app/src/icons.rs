//! The application's own icon set, drawn with vector strokes at the reference sizes (16 px
//! for the application bar, browser, navigation bar and timeline controls; 32 px for
//! toolbar commands). Commands without a drawing of their own get a tile with the initials
//! of their label.

use eframe::egui::{self, Color32, Painter, Pos2, Rect, Shape, Stroke, pos2, vec2};

/// A drawn icon.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Icon {
    /// A house.
    Home,
    /// A 3 × 3 grid of squares.
    DataPanel,
    /// A page with a folded corner.
    File,
    /// An open folder.
    Open,
    /// A floppy disk.
    Save,
    /// An arrow curving back to the left.
    Undo,
    /// An arrow curving forward to the right.
    Redo,
    /// A plus sign.
    Plus,
    /// A cross.
    Close,
    /// A cloud with a slash.
    Offline,
    /// A cloud.
    Cloud,
    /// A clock face.
    Jobs,
    /// A bell.
    Bell,
    /// A question mark in a circle.
    Help,
    /// A head and shoulders.
    User,
    /// An open eye.
    Eye,
    /// An eye with a slash.
    EyeOff,
    /// A closed folder.
    Folder,
    /// A gear.
    Gear,
    /// A cube outline.
    Component,
    /// An orange cube: a design document.
    Design,
    /// A shaded solid.
    Body,
    /// A pencil over a square.
    Sketch,
    /// A parallelogram.
    Plane,
    /// A line with end marks.
    Axis,
    /// A dot with a ring.
    Point,
    /// A camera.
    NamedView,
    /// A caret pointing right.
    CaretRight,
    /// A caret pointing down.
    CaretDown,
    /// Two chevrons pointing left.
    CollapseLeft,
    /// Three vertical dots.
    Dots,
    /// A minus sign.
    Minus,
    /// An orbit ellipse with an arrow.
    Orbit,
    /// An eye-line toward a face.
    LookAt,
    /// Four arrows.
    Pan,
    /// A magnifier.
    Zoom,
    /// Corner brackets.
    Fit,
    /// A monitor.
    Display,
    /// A grid.
    Grid,
    /// Four viewports.
    Viewports,
    /// Bar and double left triangles.
    ToBeginning,
    /// Bar and left triangle.
    StepBack,
    /// A right triangle.
    Play,
    /// A square.
    Stop,
    /// Right triangle and bar.
    StepForward,
    /// Double right triangles and bar.
    ToEnd,
    /// A warning triangle.
    Alert,
    /// A filled circle in a ring: the active component marker.
    Active,
    /// A pin.
    Pin,
    /// A timeline feature tile.
    Feature,
    /// A small down-pointing triangle.
    DropArrow,
    /// A check mark.
    Check,
}

fn s(w: f32, c: Color32) -> Stroke {
    Stroke::new(w, c)
}

/// Draws `icon` filling `rect` (square) in `color`.
#[allow(clippy::too_many_lines)]
pub fn paint(p: &Painter, rect: Rect, icon: Icon, color: Color32) {
    let r = rect.shrink(rect.width() * 0.06);
    let u = r.width() / 16.0;
    let at = |x: f32, y: f32| pos2(r.min.x + x * u, r.min.y + y * u);
    let line = |pts: &[(f32, f32)], w: f32| {
        p.add(Shape::line(
            pts.iter().map(|&(x, y)| at(x, y)).collect(),
            s(w * u, color),
        ));
    };
    let closed = |pts: &[(f32, f32)], w: f32| {
        p.add(Shape::closed_line(
            pts.iter().map(|&(x, y)| at(x, y)).collect(),
            s(w * u, color),
        ));
    };
    let fill = |pts: &[(f32, f32)], c: Color32| {
        p.add(Shape::convex_polygon(
            pts.iter().map(|&(x, y)| at(x, y)).collect(),
            c,
            Stroke::NONE,
        ));
    };
    let circle = |x: f32, y: f32, rad: f32, w: f32| {
        p.circle_stroke(at(x, y), rad * u, s(w * u, color));
    };
    let dot = |x: f32, y: f32, rad: f32| p.circle_filled(at(x, y), rad * u, color);
    let arc = |cx: f32, cy: f32, rad: f32, a0: f32, a1: f32, w: f32| {
        let n = 16;
        let pts: Vec<Pos2> = (0..=n)
            .map(|i| {
                #[allow(clippy::cast_precision_loss)]
                let t = a0 + (a1 - a0) * (i as f32) / (n as f32);
                at(cx + rad * t.cos(), cy + rad * t.sin())
            })
            .collect();
        p.add(Shape::line(pts, s(w * u, color)));
    };
    let pi = std::f32::consts::PI;
    match icon {
        Icon::Home => {
            closed(&[(2.0, 8.0), (8.0, 2.5), (14.0, 8.0)], 1.3);
            closed(&[(4.0, 7.0), (4.0, 14.0), (12.0, 14.0), (12.0, 7.0)], 1.3);
            closed(&[(7.0, 14.0), (7.0, 10.0), (9.0, 10.0), (9.0, 14.0)], 1.0);
        }
        Icon::DataPanel => {
            for i in 0..3 {
                for j in 0..3 {
                    #[allow(clippy::cast_precision_loss)]
                    let (x, y) = (2.5 + 4.0 * i as f32, 2.5 + 4.0 * j as f32);
                    fill(
                        &[(x, y), (x + 3.0, y), (x + 3.0, y + 3.0), (x, y + 3.0)],
                        color,
                    );
                }
            }
        }
        Icon::File => {
            closed(
                &[
                    (3.5, 1.5),
                    (9.5, 1.5),
                    (12.5, 4.5),
                    (12.5, 14.5),
                    (3.5, 14.5),
                ],
                1.2,
            );
            line(&[(9.5, 1.5), (9.5, 4.5), (12.5, 4.5)], 1.0);
            line(&[(5.5, 8.0), (10.5, 8.0)], 1.0);
            line(&[(5.5, 11.0), (10.5, 11.0)], 1.0);
        }
        Icon::Open => {
            closed(
                &[
                    (1.5, 4.0),
                    (6.0, 4.0),
                    (7.5, 5.5),
                    (13.0, 5.5),
                    (13.0, 13.5),
                    (1.5, 13.5),
                ],
                1.2,
            );
            closed(&[(3.5, 8.0), (15.0, 8.0), (13.0, 13.5), (1.5, 13.5)], 1.2);
        }
        Icon::Save => {
            closed(
                &[
                    (2.0, 2.0),
                    (12.0, 2.0),
                    (14.0, 4.0),
                    (14.0, 14.0),
                    (2.0, 14.0),
                ],
                1.2,
            );
            closed(&[(5.0, 2.0), (11.0, 2.0), (11.0, 6.0), (5.0, 6.0)], 1.0);
            closed(&[(4.5, 9.0), (11.5, 9.0), (11.5, 14.0), (4.5, 14.0)], 1.0);
        }
        Icon::Undo | Icon::Redo => {
            let (sx, dir) = if icon == Icon::Undo {
                (0.0, 1.0)
            } else {
                (16.0, -1.0)
            };
            let x = |v: f32| (sx - v).mul_add(-dir, 0.0).abs();
            line(
                &[
                    (x(4.0), 6.0),
                    (x(10.0), 6.0),
                    (x(13.0), 8.5),
                    (x(13.0), 10.5),
                    (x(10.0), 13.0),
                    (x(6.0), 13.0),
                ],
                1.4,
            );
            fill(&[(x(1.5), 6.0), (x(5.5), 2.5), (x(5.5), 9.5)], color);
        }
        Icon::Plus => {
            line(&[(8.0, 3.0), (8.0, 13.0)], 1.4);
            line(&[(3.0, 8.0), (13.0, 8.0)], 1.4);
        }
        Icon::Close => {
            line(&[(4.0, 4.0), (12.0, 12.0)], 1.3);
            line(&[(12.0, 4.0), (4.0, 12.0)], 1.3);
        }
        Icon::Cloud | Icon::Offline => {
            arc(5.5, 9.5, 3.0, pi * 0.5, pi * 1.5, 1.2);
            arc(8.5, 7.0, 3.5, pi * 1.05, pi * 1.95, 1.2);
            arc(11.0, 9.5, 3.0, -pi * 0.5, pi * 0.5, 1.2);
            line(&[(5.5, 12.5), (11.0, 12.5)], 1.2);
            if icon == Icon::Offline {
                line(&[(2.5, 2.5), (13.5, 14.0)], 1.3);
            }
        }
        Icon::Jobs => {
            circle(8.0, 8.0, 6.0, 1.2);
            line(&[(8.0, 4.5), (8.0, 8.0), (11.0, 9.5)], 1.2);
        }
        Icon::Bell => {
            arc(8.0, 7.5, 4.0, pi, pi * 2.0, 1.2);
            line(
                &[
                    (4.0, 7.5),
                    (4.0, 11.0),
                    (2.5, 12.5),
                    (13.5, 12.5),
                    (12.0, 11.0),
                    (12.0, 7.5),
                ],
                1.2,
            );
            dot(8.0, 14.0, 1.2);
        }
        Icon::Help => {
            circle(8.0, 8.0, 6.5, 1.2);
            arc(8.0, 6.5, 2.2, pi * 1.0, pi * 2.3, 1.3);
            line(&[(8.6, 8.6), (8.0, 9.5), (8.0, 10.2)], 1.3);
            dot(8.0, 12.2, 0.9);
        }
        Icon::User => {
            circle(8.0, 5.5, 3.0, 1.2);
            arc(8.0, 15.0, 6.0, pi * 1.0, pi * 2.0, 1.2);
        }
        Icon::Eye | Icon::EyeOff => {
            arc(8.0, 13.0, 8.0, pi * 1.2, pi * 1.8, 1.2);
            arc(8.0, 3.0, 8.0, pi * 0.2, pi * 0.8, 1.2);
            circle(8.0, 8.0, 2.0, 1.2);
            if icon == Icon::EyeOff {
                line(&[(2.5, 13.5), (13.5, 2.5)], 1.3);
            }
        }
        Icon::Folder => {
            closed(
                &[
                    (1.5, 3.5),
                    (6.0, 3.5),
                    (7.5, 5.0),
                    (14.5, 5.0),
                    (14.5, 13.0),
                    (1.5, 13.0),
                ],
                1.1,
            );
        }
        Icon::Gear => {
            circle(8.0, 8.0, 2.2, 1.2);
            circle(8.0, 8.0, 4.8, 1.2);
            for i in 0..8 {
                #[allow(clippy::cast_precision_loss)]
                let a = pi / 4.0 * i as f32;
                line(
                    &[
                        (8.0 + 4.8 * a.cos(), 8.0 + 4.8 * a.sin()),
                        (8.0 + 6.8 * a.cos(), 8.0 + 6.8 * a.sin()),
                    ],
                    1.6,
                );
            }
        }
        Icon::Component | Icon::Design => {
            let (face, top, side) = if icon == Icon::Design {
                (
                    Color32::from_rgb(0xF2, 0x8C, 0x28),
                    Color32::from_rgb(0xF8, 0xB0, 0x60),
                    Color32::from_rgb(0xC8, 0x6A, 0x14),
                )
            } else {
                let c = color.gamma_multiply(0.35);
                (c, color.gamma_multiply(0.2), color.gamma_multiply(0.5))
            };
            fill(&[(2.0, 5.0), (8.0, 8.0), (8.0, 15.0), (2.0, 12.0)], face);
            fill(&[(8.0, 8.0), (14.0, 5.0), (14.0, 12.0), (8.0, 15.0)], side);
            fill(&[(2.0, 5.0), (8.0, 2.0), (14.0, 5.0), (8.0, 8.0)], top);
            closed(
                &[
                    (2.0, 5.0),
                    (8.0, 2.0),
                    (14.0, 5.0),
                    (14.0, 12.0),
                    (8.0, 15.0),
                    (2.0, 12.0),
                ],
                1.0,
            );
            line(&[(2.0, 5.0), (8.0, 8.0), (14.0, 5.0)], 1.0);
            line(&[(8.0, 8.0), (8.0, 15.0)], 1.0);
        }
        Icon::Body => {
            fill(
                &[
                    (2.0, 5.0),
                    (8.0, 2.0),
                    (14.0, 5.0),
                    (14.0, 12.0),
                    (8.0, 15.0),
                    (2.0, 12.0),
                ],
                color.gamma_multiply(0.6),
            );
            line(&[(2.0, 5.0), (8.0, 8.0), (14.0, 5.0)], 1.0);
            line(&[(8.0, 8.0), (8.0, 15.0)], 1.0);
        }
        Icon::Sketch => {
            closed(&[(2.0, 4.0), (12.0, 4.0), (12.0, 14.0), (2.0, 14.0)], 1.0);
            line(&[(6.0, 11.0), (14.0, 3.0)], 1.6);
            line(&[(5.5, 11.5), (6.0, 11.0)], 2.2);
        }
        Icon::Plane => {
            closed(&[(1.5, 11.5), (5.5, 4.5), (14.5, 4.5), (10.5, 11.5)], 1.2);
        }
        Icon::Axis => {
            line(&[(2.5, 13.5), (13.5, 2.5)], 1.3);
            dot(2.5, 13.5, 1.3);
            dot(13.5, 2.5, 1.3);
        }
        Icon::Point => {
            circle(8.0, 8.0, 4.0, 1.0);
            dot(8.0, 8.0, 1.8);
        }
        Icon::NamedView => {
            closed(&[(1.5, 5.0), (11.0, 5.0), (11.0, 12.5), (1.5, 12.5)], 1.2);
            closed(&[(11.0, 7.5), (14.5, 5.5), (14.5, 12.0), (11.0, 10.0)], 1.0);
        }
        Icon::CaretRight => fill(&[(5.5, 3.5), (11.0, 8.0), (5.5, 12.5)], color),
        Icon::CaretDown => fill(&[(3.5, 5.5), (12.5, 5.5), (8.0, 11.0)], color),
        Icon::DropArrow => fill(&[(4.0, 6.5), (12.0, 6.5), (8.0, 10.5)], color),
        Icon::CollapseLeft => {
            line(&[(8.0, 3.5), (3.5, 8.0), (8.0, 12.5)], 1.3);
            line(&[(13.0, 3.5), (8.5, 8.0), (13.0, 12.5)], 1.3);
        }
        Icon::Dots => {
            dot(8.0, 3.5, 1.2);
            dot(8.0, 8.0, 1.2);
            dot(8.0, 12.5, 1.2);
        }
        Icon::Minus => line(&[(3.5, 8.0), (12.5, 8.0)], 1.3),
        Icon::Orbit => {
            arc(8.0, 8.0, 6.0, pi * 0.2, pi * 1.8, 1.3);
            fill(&[(13.5, 4.0), (14.5, 8.5), (10.5, 7.0)], color);
            dot(8.0, 8.0, 1.5);
        }
        Icon::LookAt => {
            closed(&[(8.0, 2.5), (14.0, 2.5), (14.0, 13.5), (8.0, 13.5)], 1.2);
            line(&[(1.5, 8.0), (7.0, 8.0)], 1.2);
            fill(&[(7.5, 8.0), (4.5, 6.0), (4.5, 10.0)], color);
        }
        Icon::Pan => {
            line(&[(8.0, 1.5), (8.0, 14.5)], 1.2);
            line(&[(1.5, 8.0), (14.5, 8.0)], 1.2);
            fill(&[(8.0, 1.0), (6.0, 3.5), (10.0, 3.5)], color);
            fill(&[(8.0, 15.0), (6.0, 12.5), (10.0, 12.5)], color);
            fill(&[(1.0, 8.0), (3.5, 6.0), (3.5, 10.0)], color);
            fill(&[(15.0, 8.0), (12.5, 6.0), (12.5, 10.0)], color);
        }
        Icon::Zoom => {
            circle(6.5, 6.5, 4.5, 1.3);
            line(&[(9.8, 9.8), (14.0, 14.0)], 2.0);
        }
        Icon::Fit => {
            line(&[(1.5, 5.0), (1.5, 1.5), (5.0, 1.5)], 1.3);
            line(&[(11.0, 1.5), (14.5, 1.5), (14.5, 5.0)], 1.3);
            line(&[(14.5, 11.0), (14.5, 14.5), (11.0, 14.5)], 1.3);
            line(&[(5.0, 14.5), (1.5, 14.5), (1.5, 11.0)], 1.3);
            closed(&[(5.0, 5.0), (11.0, 5.0), (11.0, 11.0), (5.0, 11.0)], 1.0);
        }
        Icon::Display => {
            closed(&[(1.5, 2.5), (14.5, 2.5), (14.5, 11.0), (1.5, 11.0)], 1.2);
            line(&[(8.0, 11.0), (8.0, 13.5)], 1.2);
            line(&[(4.5, 14.0), (11.5, 14.0)], 1.2);
        }
        Icon::Grid => {
            for v in [2.0_f32, 6.0, 10.0, 14.0] {
                line(&[(v, 2.0), (v, 14.0)], 1.0);
                line(&[(2.0, v), (14.0, v)], 1.0);
            }
        }
        Icon::Viewports => {
            closed(&[(1.5, 1.5), (14.5, 1.5), (14.5, 14.5), (1.5, 14.5)], 1.2);
            line(&[(8.0, 1.5), (8.0, 14.5)], 1.0);
            line(&[(1.5, 8.0), (14.5, 8.0)], 1.0);
        }
        Icon::ToBeginning => {
            line(&[(3.0, 3.5), (3.0, 12.5)], 1.5);
            fill(&[(3.5, 8.0), (8.5, 3.5), (8.5, 12.5)], color);
            fill(&[(8.5, 8.0), (13.5, 3.5), (13.5, 12.5)], color);
        }
        Icon::StepBack => {
            line(&[(4.0, 3.5), (4.0, 12.5)], 1.5);
            fill(&[(5.0, 8.0), (12.0, 3.5), (12.0, 12.5)], color);
        }
        Icon::Play => fill(&[(4.5, 3.0), (13.0, 8.0), (4.5, 13.0)], color),
        Icon::Stop => fill(&[(4.0, 4.0), (12.0, 4.0), (12.0, 12.0), (4.0, 12.0)], color),
        Icon::StepForward => {
            fill(&[(4.0, 3.5), (11.0, 8.0), (4.0, 12.5)], color);
            line(&[(12.0, 3.5), (12.0, 12.5)], 1.5);
        }
        Icon::ToEnd => {
            fill(&[(2.5, 3.5), (7.5, 8.0), (2.5, 12.5)], color);
            fill(&[(7.5, 3.5), (12.5, 8.0), (7.5, 12.5)], color);
            line(&[(13.0, 3.5), (13.0, 12.5)], 1.5);
        }
        Icon::Alert => {
            closed(&[(8.0, 2.0), (14.5, 14.0), (1.5, 14.0)], 1.2);
            line(&[(8.0, 6.0), (8.0, 10.0)], 1.4);
            dot(8.0, 12.0, 0.9);
        }
        Icon::Active => {
            circle(8.0, 8.0, 4.5, 1.0);
            dot(8.0, 8.0, 2.5);
        }
        Icon::Pin => {
            circle(8.0, 5.0, 3.0, 1.2);
            line(&[(8.0, 8.0), (8.0, 14.5)], 1.3);
        }
        Icon::Feature => {
            closed(&[(2.5, 2.5), (13.5, 2.5), (13.5, 13.5), (2.5, 13.5)], 1.2);
        }
        Icon::Check => line(&[(3.0, 8.5), (6.5, 12.0), (13.0, 4.5)], 1.6),
    }
}

/// The initials shown on the tile of a command without a drawing: the first letter of the
/// first two words of its label (one letter for a one-word label).
#[must_use]
pub fn initials(label: &str) -> String {
    let words: Vec<&str> = label
        .split(|c: char| !c.is_alphanumeric())
        .filter(|w| !w.is_empty())
        .collect();
    match words.as_slice() {
        [] => String::new(),
        [one] => one.chars().take(2).collect(),
        [a, b, ..] => a.chars().take(1).chain(b.chars().take(1)).collect(),
    }
}

/// Draws the tile of a command: a rounded square holding the initials of its label.
pub fn paint_command(p: &Painter, rect: Rect, label: &str, color: Color32) {
    let r = rect.shrink(rect.width() * 0.1);
    p.rect_stroke(
        r,
        rect.width() * 0.12,
        s((rect.width() / 16.0).max(1.0), color),
        egui::StrokeKind::Inside,
    );
    p.text(
        r.center(),
        egui::Align2::CENTER_CENTER,
        initials(label),
        egui::FontId::proportional(r.height() * 0.42),
        color,
    );
}

/// A square of `size` centred in `rect`.
#[must_use]
pub fn centred(rect: Rect, size: f32) -> Rect {
    Rect::from_center_size(rect.center(), vec2(size, size))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn initials_of_labels() {
        assert_eq!(initials("Extrude"), "Ex");
        assert_eq!(initials("Create Sketch"), "CS");
        assert_eq!(initials("Move/Copy"), "MC");
        assert_eq!(initials(""), "");
    }

    #[test]
    fn every_icon_draws() {
        let ctx = egui::Context::default();
        let p = Painter::new(ctx, egui::LayerId::background(), Rect::EVERYTHING);
        let r = Rect::from_min_size(Pos2::ZERO, vec2(16.0, 16.0));
        for icon in [
            Icon::Home,
            Icon::DataPanel,
            Icon::File,
            Icon::Open,
            Icon::Save,
            Icon::Undo,
            Icon::Redo,
            Icon::Plus,
            Icon::Close,
            Icon::Offline,
            Icon::Cloud,
            Icon::Jobs,
            Icon::Bell,
            Icon::Help,
            Icon::User,
            Icon::Eye,
            Icon::EyeOff,
            Icon::Folder,
            Icon::Gear,
            Icon::Component,
            Icon::Design,
            Icon::Body,
            Icon::Sketch,
            Icon::Plane,
            Icon::Axis,
            Icon::Point,
            Icon::NamedView,
            Icon::CaretRight,
            Icon::CaretDown,
            Icon::CollapseLeft,
            Icon::Dots,
            Icon::Minus,
            Icon::Orbit,
            Icon::LookAt,
            Icon::Pan,
            Icon::Zoom,
            Icon::Fit,
            Icon::Display,
            Icon::Grid,
            Icon::Viewports,
            Icon::ToBeginning,
            Icon::StepBack,
            Icon::Play,
            Icon::Stop,
            Icon::StepForward,
            Icon::ToEnd,
            Icon::Alert,
            Icon::Active,
            Icon::Pin,
            Icon::Feature,
            Icon::DropArrow,
            Icon::Check,
        ] {
            paint(&p, r, icon, Color32::WHITE);
        }
        paint_command(&p, centred(r, 32.0), "Extrude", Color32::WHITE);
    }
}
