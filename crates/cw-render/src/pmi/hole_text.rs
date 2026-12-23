//! The default text of hole/thread notes.
//!
//! The generator emits a template: HTML-escaped tokens such as `&lt;HDIA&gt;` stay in the
//! text and are replaced by measured or overridden values when the note is displayed, so no
//! number formatting happens here. Lines are separated by `<br/>`. Text the user typed
//! around the tokens is carried in a map keyed by token name (and by the `START` and
//! `EOL_<line>` keys) and re-inserted at fixed places.

use std::collections::BTreeMap;

use crate::enums::PmiStandardType;

/// User-typed text keyed by token.
pub type UserText = BTreeMap<String, String>;

/// Model hole type of a counterbore hole.
pub const MODEL_COUNTERBORE: i32 = 2;
/// Model hole type of a countersink hole.
pub const MODEL_COUNTERSINK: i32 = 3;

/// The facts the generator reads from a note.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[allow(clippy::struct_excessive_bools)]
pub struct HoleNoteTextParameters {
    /// Model hole type (2 counterbore, 3 countersink, anything else simple).
    pub hole_type: i32,
    /// Quantity prefix wanted.
    pub want_quantity: bool,
    /// Nominal diameter present.
    pub has_nominal_diameter: bool,
    /// Diameter tolerances present.
    pub has_tolerances: bool,
    /// Through hole.
    pub is_through: bool,
    /// Depth present.
    pub has_depth: bool,
    /// Depth tolerances present.
    pub has_depth_tolerances: bool,
    /// Radius present.
    pub has_radius: bool,
    /// Radius tolerances present.
    pub has_radius_tolerances: bool,
    /// Counterbore diameter present.
    pub has_counterbore_diameter: bool,
    /// Counterbore depth present.
    pub has_counterbore_depth: bool,
    /// Counterbore radius present.
    pub has_counterbore_radius: bool,
    /// Counterbore radius tolerances present.
    pub has_counterbore_radius_tolerances: bool,
    /// Countersink angle present.
    pub has_countersink_angle: bool,
    /// Countersink diameter present.
    pub has_countersink_diameter: bool,
    /// Threaded.
    pub is_threaded: bool,
    /// Threaded through.
    pub is_threaded_through: bool,
    /// Thread depth present.
    pub has_thread_depth: bool,
    /// Thread depth tolerances present.
    pub has_thread_depth_tolerances: bool,
    /// Conical part of a complex hole.
    pub is_conical_part: bool,
}

/// The line break tag.
pub const BR: &str = "<br/>";
const QTY_PREFIX: &str = "&lt;QTYNOTE&gt; ";

fn tok(name: &str) -> String {
    format!("&lt;{name}&gt;")
}

/// Removes a trailing run of `<br>` / `<br/>` tags (with whitespace around them); reports
/// whether anything was removed.
fn strip_trailing_breaks(s: &str) -> (String, bool) {
    let mut t = s;
    let mut removed = false;
    loop {
        let trimmed = t.trim_end();
        if let Some(r) = trimmed
            .strip_suffix("<br/>")
            .or_else(|| trimmed.strip_suffix("<br>"))
        {
            t = r;
            removed = true;
        } else {
            break;
        }
    }
    if removed {
        (t.trim_end().to_owned(), true)
    } else {
        (s.to_owned(), false)
    }
}

fn ends_with_break(s: &str) -> bool {
    s.trim_end().ends_with("<br/>")
}

struct Gen<'a> {
    user: &'a UserText,
    out: String,
    any_user: bool,
}

impl<'a> Gen<'a> {
    fn new(user: &'a UserText) -> Self {
        let (start, removed) = strip_trailing_breaks(user.get("START").map_or("", String::as_str));
        let mut out = start;
        if removed {
            out.push_str(BR);
        }
        Self {
            user,
            out,
            any_user: user.values().any(|v| !v.is_empty()),
        }
    }

    fn u(&self, key: &str) -> &str {
        self.user.get(key).map_or("", String::as_str)
    }

    fn present(&mut self, mut line: String, eol: &str) {
        if line.is_empty() {
            return;
        }
        line.push_str(self.u(eol));
        let skip_break = self.any_user && ends_with_break(&line);
        self.out.push_str(&line);
        if !skip_break {
            self.out.push_str(BR);
        }
    }

    fn absent(&mut self, keys: &[&str]) {
        let joined: String = keys.iter().map(|k| self.u(k)).collect();
        let (s, _) = strip_trailing_breaks(&joined);
        self.out.push_str(&s);
    }

    fn finish(self) -> String {
        let trimmed = self.out.trim_end();
        match trimmed.strip_suffix(BR) {
            Some(r) => r.trim_end().to_owned(),
            None => self.out,
        }
    }
}

fn countersink_like(p: &HoleNoteTextParameters) -> bool {
    p.hole_type == MODEL_COUNTERSINK || p.is_conical_part
}

fn counterbore_iso(g: &mut Gen<'_>, p: &HoleNoteTextParameters, asme: bool) {
    if p.hole_type != MODEL_COUNTERBORE {
        g.absent(&["CBDIA", "CBDPT", "CBRAD", "EOL_CBORE"]);
        return;
    }
    let mut line = String::new();
    if p.has_counterbore_diameter {
        line.push_str(if asme {
            "\u{2334} \u{2300}"
        } else {
            "\u{2300}"
        });
        line.push_str(&tok("CBDIA"));
    }
    line.push_str(g.u("CBDIA"));
    if p.has_counterbore_depth {
        if asme {
            line.push_str(&format!(" \u{21A7} {}", tok("CBDPT")));
        } else {
            line.push_str(&format!(" x {} U", tok("CBDPT")));
        }
    }
    line.push_str(g.u("CBDPT"));
    if p.has_counterbore_radius {
        line.push_str(&format!(" R{}", tok("CBRAD")));
    }
    line.push_str(g.u("CBRAD"));
    g.present(line, "EOL_CBORE");
}

fn countersink(g: &mut Gen<'_>, p: &HoleNoteTextParameters, prefix: bool, asme: bool) {
    if !countersink_like(p) {
        g.absent(&["CSDIA", "CSANG", "EOL_CSINK"]);
        return;
    }
    let mut line = String::new();
    if p.is_conical_part && prefix {
        line.push_str(QTY_PREFIX);
    }
    if p.has_countersink_diameter {
        line.push_str(if asme { "\u{2335}\u{2300}" } else { "\u{2300}" });
        line.push_str(&tok("CSDIA"));
    }
    line.push_str(g.u("CSDIA"));
    if p.has_countersink_angle {
        line.push_str(&format!(
            " {} {}",
            if asme { "X" } else { "x" },
            tok("CSANG")
        ));
    }
    line.push_str(g.u("CSANG"));
    g.present(line, "EOL_CSINK");
}

fn generate_iso(p: &HoleNoteTextParameters, user: &UserText) -> String {
    let mut g = Gen::new(user);
    counterbore_iso(&mut g, p, false);
    countersink(&mut g, p, p.want_quantity, false);
    if p.is_threaded {
        let mut line = String::new();
        if !p.has_nominal_diameter {
            if p.want_quantity {
                line.push_str(QTY_PREFIX);
            }
            line.push_str(g.u("QTYNOTE"));
        }
        line.push_str(&format!("{} {}", tok("THDCD"), tok("THRC")));
        line.push_str(g.u("THDCD"));
        if p.has_thread_depth && !p.is_threaded_through {
            line.push_str(&format!(" x {}", tok("THRD")));
        }
        line.push_str(g.u("THRD"));
        if p.has_depth && p.has_thread_depth && !p.has_nominal_diameter && !p.is_threaded_through {
            line.push('/');
            line.push_str(&tok("HDPT"));
        }
        g.present(line, "EOL_THREAD");
    } else {
        g.absent(&["THDCD", "THRD", "EOL_THREAD"]);
    }
    if p.has_nominal_diameter {
        let mut line = String::new();
        if p.want_quantity {
            line.push_str(QTY_PREFIX);
        }
        line.push_str(g.u("QTYNOTE"));
        line.push('\u{2300}');
        line.push_str(&tok("HDIA"));
        line.push_str(g.u("HDIA"));
        if p.has_depth && !p.is_through {
            line.push_str(&format!(" x {}", tok("HDPT")));
        }
        line.push_str(g.u("HDPT"));
        if p.has_radius && !p.is_through {
            line.push_str(&format!(" R{}", tok("RAD")));
        }
        line.push_str(g.u("RAD"));
        g.present(line, "EOL_DIAMETER");
    } else if p.is_threaded {
        g.absent(&["HDIA", "HDPT", "RAD", "EOL_DIAMETER"]);
    } else {
        g.absent(&["QTYNOTE", "HDIA", "HDPT", "RAD", "EOL_DIAMETER"]);
    }
    g.finish()
}

fn generate_asme(p: &HoleNoteTextParameters, user: &UserText) -> String {
    let mut g = Gen::new(user);
    let mut qty = p.want_quantity;
    if p.has_nominal_diameter {
        let mut line = String::new();
        if qty {
            line.push_str(QTY_PREFIX);
            qty = false;
        }
        line.push_str(g.u("QTYNOTE"));
        line.push('\u{2300}');
        line.push_str(&tok("HDIA"));
        line.push_str(g.u("HDIA"));
        if p.is_through {
            line.push(' ');
            line.push_str(&tok("THRU"));
            line.push_str(g.u("THRU"));
            line.push_str(g.u("HDPT"));
            line.push_str(g.u("RAD"));
        } else {
            if p.has_depth {
                line.push_str(&format!(" \u{21A7} {}", tok("HDPT")));
            }
            line.push_str(g.u("HDPT"));
            if p.has_radius {
                line.push_str(&format!(" R{}", tok("RAD")));
            }
            line.push_str(g.u(&format!(" R{}", tok("RAD"))));
            line.push_str(g.u("THRU"));
        }
        g.present(line, "EOL_DIAMETER");
    } else {
        g.absent(&["HDIA", "THRU", "HDPT", "RAD", "EOL_DIAMETER"]);
    }
    if p.is_threaded {
        let mut line = String::new();
        if qty {
            line.push_str(QTY_PREFIX);
        }
        if !p.has_nominal_diameter {
            let q = g.u("QTYNOTE").to_owned();
            g.out.push_str(&q);
        }
        line.push_str(&format!("{} - {}", tok("THDCD"), tok("THRC")));
        if !p.is_threaded_through && p.has_thread_depth {
            line.push_str(&format!(" \u{21A7} {}", tok("THRD")));
        }
        if p.is_threaded_through {
            line.push(' ');
            line.push_str(&tok("THRU"));
        }
        line.push_str(g.u("THRU"));
        line.push_str(g.u("THRD"));
        g.present(line, "EOL_THREAD");
    } else if p.has_nominal_diameter {
        g.absent(&["THDCD", "THRU", "THRD", "EOL_THREAD"]);
    } else {
        g.absent(&["QTYNOTE", "THDCD", "THRU", "THRD", "EOL_THREAD"]);
    }
    counterbore_iso(&mut g, p, true);
    countersink(&mut g, p, qty, true);
    g.finish()
}

/// The default text template of a hole/thread note for a drawing standard.
#[must_use]
pub fn generate_hole_note(
    standard: PmiStandardType,
    p: &HoleNoteTextParameters,
    user: &UserText,
) -> String {
    match standard {
        PmiStandardType::Iso => generate_iso(p, user),
        PmiStandardType::Asme => generate_asme(p, user),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn simple() -> HoleNoteTextParameters {
        HoleNoteTextParameters {
            has_nominal_diameter: true,
            has_depth: true,
            ..HoleNoteTextParameters::default()
        }
    }

    #[test]
    fn iso_simple_and_through() {
        let u = UserText::new();
        assert_eq!(
            generate_hole_note(PmiStandardType::Iso, &simple(), &u),
            "\u{2300}&lt;HDIA&gt; x &lt;HDPT&gt;"
        );
        let mut p = simple();
        p.is_through = true;
        p.want_quantity = true;
        assert_eq!(
            generate_hole_note(PmiStandardType::Iso, &p, &u),
            "&lt;QTYNOTE&gt; \u{2300}&lt;HDIA&gt;"
        );
    }

    #[test]
    fn iso_counterbore_line_order() {
        let mut p = simple();
        p.hole_type = MODEL_COUNTERBORE;
        p.has_counterbore_diameter = true;
        p.has_counterbore_depth = true;
        let t = generate_hole_note(PmiStandardType::Iso, &p, &UserText::new());
        assert_eq!(
            t,
            "\u{2300}&lt;CBDIA&gt; x &lt;CBDPT&gt; U<br/>\u{2300}&lt;HDIA&gt; x &lt;HDPT&gt;"
        );
    }

    #[test]
    fn iso_thread_without_diameter() {
        let p = HoleNoteTextParameters {
            is_threaded: true,
            has_thread_depth: true,
            has_depth: true,
            want_quantity: true,
            ..HoleNoteTextParameters::default()
        };
        let t = generate_hole_note(PmiStandardType::Iso, &p, &UserText::new());
        assert_eq!(
            t,
            "&lt;QTYNOTE&gt; &lt;THDCD&gt; &lt;THRC&gt; x &lt;THRD&gt;/&lt;HDPT&gt;"
        );
    }

    #[test]
    fn asme_lines_and_double_prefix() {
        let mut p = simple();
        p.has_radius = true;
        p.want_quantity = true;
        p.hole_type = MODEL_COUNTERSINK;
        p.has_countersink_diameter = true;
        p.has_countersink_angle = true;
        let t = generate_hole_note(PmiStandardType::Asme, &p, &UserText::new());
        assert_eq!(
            t,
            "&lt;QTYNOTE&gt; \u{2300}&lt;HDIA&gt; \u{21A7} &lt;HDPT&gt; R&lt;RAD&gt;<br/>\u{2335}\u{2300}&lt;CSDIA&gt; X &lt;CSANG&gt;"
        );
        let q = HoleNoteTextParameters {
            is_threaded: true,
            is_conical_part: true,
            want_quantity: true,
            ..HoleNoteTextParameters::default()
        };
        let t = generate_hole_note(PmiStandardType::Asme, &q, &UserText::new());
        assert_eq!(
            t,
            "&lt;QTYNOTE&gt; &lt;THDCD&gt; - &lt;THRC&gt;<br/>&lt;QTYNOTE&gt;"
        );
        let mut r = simple();
        r.is_through = true;
        assert_eq!(
            generate_hole_note(PmiStandardType::Asme, &r, &UserText::new()),
            "\u{2300}&lt;HDIA&gt; &lt;THRU&gt;"
        );
    }

    #[test]
    fn user_text_is_kept() {
        let mut u = UserText::new();
        u.insert("START".into(), "NOTE:<br/><br>".into());
        u.insert("HDIA".into(), " (ream)".into());
        u.insert("EOL_DIAMETER".into(), "<br/>".into());
        u.insert("CBDIA".into(), "x".into());
        let t = generate_hole_note(PmiStandardType::Iso, &simple(), &u);
        // START keeps one break; the absent counterbore line contributes its user text; the
        // diameter line already ends with a break, so none is added; the final break goes.
        assert_eq!(t, "NOTE:<br/>x\u{2300}&lt;HDIA&gt; (ream) x &lt;HDPT&gt;");
    }
}
