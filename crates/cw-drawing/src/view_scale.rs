//! View scales as the drawing view editor reads and offers them.
//!
//! [`parse_view_scale`] turns the text of the editor's scale field into a scale. It takes a
//! plain number (`0.5`), a ratio with `:` or `=` (`1:2`, `1/4" = 1'-0"`), or a single
//! fraction (`1/2`). A value followed by [`FROM_PARENT`] in parentheses asks a dependent view
//! to take its parent's scale. Zero and negative scales are refused.
//!
//! The two halves of a ratio are read as distances, in a unit style chosen from the whole
//! text: feet and inches when it holds `'` or `"`, fractional when it holds `/`, decimal
//! otherwise. [`read_distance`] is that reader.
//!
//! [`available_view_scales`] is the stock list: the named scales stored in the drawing
//! template of each standard, in their stored order. A drawing offers its own list
//! ([`Drawing::view_scales`]): the stock list followed by the scales added to it, such as
//! an automatic scale that is not in the stock list ([`automatic_scale_text`]).

use crate::drawing::{Drawing, ViewId};
use crate::enums::DrawingStandardTypes;
use crate::error::DrawingResult;

/// The suffix, in parentheses, that marks the parent's scale on a dependent view.
pub const FROM_PARENT: &str = "From parent";

/// The named scales of the ISO drawing template, in stored order.
pub const ISO_TEMPLATE_SCALES: [&str; 17] = [
    "1:1", "1:2", "1:4", "1:5", "1:8", "1:10", "1:16", "1:20", "1:30", "1:40", "1:50", "1:100",
    "2:1", "4:1", "8:1", "10:1", "100:1",
];

/// The named scales of the ASME drawing template, in stored order: the ISO list followed by
/// the architectural scales.
pub const ASME_TEMPLATE_SCALES: [&str; 33] = [
    "1:1",
    "1:2",
    "1:4",
    "1:5",
    "1:8",
    "1:10",
    "1:16",
    "1:20",
    "1:30",
    "1:40",
    "1:50",
    "1:100",
    "2:1",
    "4:1",
    "8:1",
    "10:1",
    "100:1",
    "1/128\" = 1'-0\"",
    "1/64\" = 1'-0\"",
    "1/32\" = 1'-0\"",
    "1/16\" = 1'-0\"",
    "3/32\" = 1'-0\"",
    "1/8\" = 1'-0\"",
    "3/16\" = 1'-0\"",
    "1/4\" = 1'-0\"",
    "3/8\" = 1'-0\"",
    "1/2\" = 1'-0\"",
    "3/4\" = 1'-0\"",
    "1\" = 1'-0\"",
    "1-1/2\" = 1'-0\"",
    "3\" = 1'-0\"",
    "6\" = 1'-0\"",
    "1'-0\" = 1'-0\"",
];

/// The named scales a drawing of `standard` offers, in the order its template stores them.
#[must_use]
pub fn available_view_scales(standard: DrawingStandardTypes) -> &'static [&'static str] {
    match standard {
        DrawingStandardTypes::Iso => &ISO_TEMPLATE_SCALES,
        DrawingStandardTypes::Asme => &ASME_TEMPLATE_SCALES,
    }
}

/// The name of the automatic scale `value` (as [`crate::view::auto_scale`] picks it): its
/// ratio among the scales the automatic scale snaps to (the longer list when `ansi_list`),
/// else the value as C's `%f` writes it, with six decimals. Only an exact match counts.
#[must_use]
pub fn automatic_scale_text(value: f64, ansi_list: bool) -> String {
    const ISO: [(f64, &str); 13] = [
        (0.01, "1:100"),
        (0.02, "1:50"),
        (0.05, "1:20"),
        (0.1, "1:10"),
        (0.2, "1:5"),
        (0.5, "1:2"),
        (1.0, "1:1"),
        (2.0, "2:1"),
        (5.0, "5:1"),
        (10.0, "10:1"),
        (20.0, "20:1"),
        (50.0, "50:1"),
        (100.0, "100:1"),
    ];
    const ANSI: [(f64, &str); 8] = [
        (0.025, "1:40"),
        // 0.0333 in the reference table; crate::view::auto_scale snaps to the exact third of
        // a tenth, which no table value other than 1:30 can be
        (1.0 / 30.0, "1:30"),
        (0.0625, "1:16"),
        (0.125, "1:8"),
        (0.25, "1:4"),
        (4.0, "4:1"),
        (8.0, "8:1"),
        (16.0, "16:1"),
    ];
    let extra: &[(f64, &str)] = if ansi_list { &ANSI } else { &[] };
    #[allow(clippy::float_cmp)] // the names are looked up by exact value
    let named = ISO.iter().chain(extra).find(|(v, _)| *v == value);
    match named {
        Some((_, name)) => (*name).to_owned(),
        None => format!("{value:.6}"),
    }
}

/// Whether the scale menu draws a separator after an entry, when another entry follows:
/// after `100:1` unless the annotations are formatted to ANSI, and always after the last
/// architectural scale.
#[must_use]
pub fn scale_menu_divider_after(name: &str, ansi_annotations: bool) -> bool {
    (name == "100:1" && !ansi_annotations) || name == "1'-0\" = 1'-0\""
}

/// One entry of the view editor's scale list.
#[derive(Clone, Debug, PartialEq)]
pub struct EditorScale {
    /// The text the entry shows and is picked by.
    pub name: String,
    /// The scale, or -1 for the parent's.
    pub value: f64,
    /// The named scale the entry stands for: an index into
    /// [`available_view_scales`].
    pub id: Option<u16>,
}

/// A value as the drawing writes a real number in its own units: decimal with four places,
/// trailing zeros and a bare point dropped, as the drawing templates set the linear units,
/// their precision and the zero suppression.
#[must_use]
pub fn format_drawing_real(value: f64) -> String {
    let text = format!("{value:.4}");
    let text = text.trim_end_matches('0').trim_end_matches('.');
    if text == "-0" {
        "0".to_owned()
    } else {
        text.to_owned()
    }
}

/// Whether a view takes its parent's scale: a view with a parent whose setting is 0.
fn inherits(d: &Drawing, id: ViewId) -> DrawingResult<bool> {
    let v = d.view(id)?;
    Ok(v.parent().is_some() && v.scale_setting() <= 0.0)
}

/// The named scale a view's scale came from, following the parents a view takes its scale
/// from.
fn resolved_id(d: &Drawing, mut id: ViewId) -> DrawingResult<Option<u16>> {
    while inherits(d, id)? {
        match d.view(id)?.parent() {
            Some(p) => id = p,
            None => return Ok(None),
        }
    }
    Ok(d.view(id)?.scale_id())
}

/// The view editor's scale list for a view. A view with a parent starts with the parent's
/// scale: its name in the list, or its value in drawing units, followed by
/// `(`[`FROM_PARENT`]`)`. The drawing template's named scales follow in stored order.
pub fn editor_scale_list(d: &Drawing, id: ViewId) -> DrawingResult<Vec<EditorScale>> {
    let named = d.view_scales();
    let mut list = Vec::with_capacity(named.len() + 1);
    if let Some(parent) = d.view(id)?.parent() {
        let parent_id = resolved_id(d, parent)?;
        let name = match parent_id.and_then(|i| named.get(usize::from(i))) {
            Some((name, _)) => name.clone(),
            None => format_drawing_real(d.view(parent)?.effective_scale()),
        };
        list.push(EditorScale {
            name: format!("{name} ({FROM_PARENT})"),
            value: -1.0,
            id: parent_id.filter(|i| usize::from(*i) < named.len()),
        });
    }
    for (i, (name, value)) in named.into_iter().enumerate() {
        if Drawing::listed_scale_name(&name) {
            list.push(EditorScale {
                name,
                value,
                id: u16::try_from(i).ok(),
            });
        }
    }
    Ok(list)
}

/// The scale list of the base view command, which has no parent: the drawing's named
/// scales ([`Drawing::view_scales`]) in order, an external reference's left out.
#[must_use]
pub fn placement_scale_list(d: &Drawing) -> Vec<EditorScale> {
    d.view_scales()
        .into_iter()
        .enumerate()
        .filter(|(_, (name, _))| Drawing::listed_scale_name(name))
        .map(|(i, (name, value))| EditorScale {
            name,
            value,
            id: u16::try_from(i).ok(),
        })
        .collect()
}

/// The text a scale field shows for a scale of a view's own: the name of the named scale it
/// was set from, else its value in drawing units.
#[must_use]
pub fn own_scale_text(d: &Drawing, value: f64, named: Option<u16>) -> String {
    match named.and_then(|i| d.view_scales().into_iter().nth(usize::from(i))) {
        Some((name, _)) => name,
        None => format_drawing_real(value),
    }
}

/// The text the editor's scale field shows for a view: the parent's entry when the view
/// takes its parent's scale, the name of the named scale it was set from, or else its value
/// in drawing units.
pub fn view_scale_text(d: &Drawing, id: ViewId) -> DrawingResult<String> {
    let list = editor_scale_list(d, id)?;
    if inherits(d, id)?
        && let Some(first) = list.first().filter(|e| e.value < 0.0)
    {
        return Ok(first.name.clone());
    }
    let view = d.view(id)?;
    if let Some(entry) = view
        .scale_id()
        .and_then(|i| list.iter().find(|e| e.value >= 0.0 && e.id == Some(i)))
    {
        return Ok(entry.name.clone());
    }
    Ok(format_drawing_real(view.effective_scale()))
}

/// The scale the editor reads from accepted text: an entry of the list whose name is exactly
/// the text, else the text read by [`parse_view_scale`]; a scale for the parent's is
/// negative. `None` when the text is not a scale.
pub fn read_editor_scale(
    d: &Drawing,
    id: ViewId,
    text: &str,
) -> DrawingResult<Option<(f64, Option<u16>)>> {
    if let Some(entry) = editor_scale_list(d, id)?
        .into_iter()
        .find(|e| e.name == text)
    {
        return Ok(Some((entry.value, entry.id)));
    }
    Ok(match parse_view_scale(text) {
        Some(ScaleEntry::Explicit(v)) => Some((v, None)),
        Some(ScaleEntry::FromParent(v)) => Some((-v, None)),
        None => None,
    })
}

impl Drawing {
    /// The drawing's named scales, in order: its template's ([`available_view_scales`]),
    /// then those added to the drawing, as names and scales. A view's named scale is an
    /// index into this list.
    #[must_use]
    pub fn view_scales(&self) -> Vec<(String, f64)> {
        available_view_scales(self.standard())
            .iter()
            .filter_map(|name| match parse_view_scale(name) {
                Some(ScaleEntry::Explicit(v)) => Some(((*name).to_owned(), v)),
                _ => None,
            })
            .chain(self.added_scales.iter().cloned())
            .collect()
    }

    /// Whether a scale name is one the drawing's scale menus list: not one of an external
    /// reference's scales, whose names end in `_XREF` (a file may hold some; they keep
    /// their place in [`view_scales`](Self::view_scales), so stored scale indices hold).
    #[must_use]
    pub fn listed_scale_name(name: &str) -> bool {
        !name.ends_with("_XREF")
    }

    /// Adds a named scale to the drawing, as the base view command adds the name of an
    /// automatic scale: nothing when a scale of that name (case aside) is in the list, or
    /// when the name is not a scale above zero. Returns the index of the scale of that name.
    pub fn add_view_scale(&mut self, name: &str) -> Option<u16> {
        let scales = self.view_scales();
        let lower = name.to_lowercase();
        if let Some(i) = scales.iter().position(|(n, _)| n.to_lowercase() == lower) {
            return u16::try_from(i).ok();
        }
        if !Self::listed_scale_name(name) {
            return None;
        }
        let value = match parse_view_scale(name) {
            Some(ScaleEntry::Explicit(v)) if v > 0.0 && v.is_finite() => v,
            _ => return None,
        };
        let id = u16::try_from(scales.len()).ok()?;
        self.added_scales.push((name.to_owned(), value));
        Some(id)
    }

    /// Records the named scale a view's scale was set from, without changing the scale.
    /// An index that is not in the drawing's list records none.
    pub fn set_view_named_scale(&mut self, id: ViewId, named: Option<u16>) -> DrawingResult<()> {
        let count = self.view_scales().len();
        self.view_mut(id)?.scale_id = named.filter(|i| usize::from(*i) < count);
        Ok(())
    }

    /// Sets a view's scale as the view editor does. A value within 1e-6 of the current scale
    /// from the same named scale changes nothing (0, Automatic, only on an automatic view) (a view taking its parent's scale counts as
    /// -1, with the named scale its parent's resolved to when it began taking it). A value
    /// of 0 or more becomes the view's own scale, from `named`; a
    /// negative (or NaN) value makes a view with a parent take its parent's scale. Returns
    /// whether the view changed; such a value on a view without a parent changes nothing.
    pub fn set_view_scale_from_editor(
        &mut self,
        id: ViewId,
        value: f64,
        named: Option<u16>,
    ) -> DrawingResult<bool> {
        let (current, current_id) = if inherits(self, id)? {
            (-1.0, self.view(id)?.scale_id())
        } else {
            let v = self.view(id)?;
            (v.effective_scale(), v.scale_id())
        };
        // Automatic (0, offered on a template's base view) is a setting, not a value: it is
        // unchanged only on a view already automatic, never because a preview's scale lies
        // near 0
        let unchanged = if value == 0.0 {
            self.view(id)?.scale_setting() <= 0.0 && !inherits(self, id)?
        } else {
            let d = current - value;
            d < 1e-6 && -1e-6 < d
        };
        if unchanged && current_id == named {
            return Ok(false);
        }
        let named = named.filter(|i| usize::from(*i) < self.view_scales().len());
        self.or_restored(|d| d.apply_editor_scale(id, value, named))
    }

    fn apply_editor_scale(
        &mut self,
        id: ViewId,
        value: f64,
        named: Option<u16>,
    ) -> DrawingResult<bool> {
        if value >= 0.0 {
            let view = self.view_mut(id)?;
            view.scale = value;
            view.scale_id = named;
        } else {
            let Some(parent) = self.view(id)?.parent() else {
                return Ok(false);
            };
            // the view keeps the named scale its parent's scale resolves to
            let parent_id =
                resolved_id(self, parent)?.filter(|i| usize::from(*i) < self.view_scales().len());
            let view = self.view_mut(id)?;
            view.scale = 0.0;
            view.scale_id = parent_id;
        }
        self.regenerate_view(id)?;
        Ok(true)
    }
}

/// A scale read from the editor's scale field.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ScaleEntry {
    /// A scale of its own: the ratio, always above zero.
    Explicit(f64),
    /// The parent's scale, followed by the value the text showed for it.
    FromParent(f64),
}

/// The unit style a distance is read in.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DistanceStyle {
    /// Scientific.
    Scientific = 1,
    /// Decimal.
    Decimal = 2,
    /// Feet and decimal inches.
    Engineering = 3,
    /// Feet and fractional inches.
    Architectural = 4,
    /// Fractional.
    Fractional = 5,
}

/// Reads the text of the scale field. `None` when the text is not a scale above zero.
#[must_use]
pub fn parse_view_scale(text: &str) -> Option<ScaleEntry> {
    let mut s: Vec<char> = trim(&text.chars().collect::<Vec<_>>()).to_vec();
    let tag: Vec<char> = format!("({FROM_PARENT})").chars().collect();
    let mut from_parent = false;
    if let Some(at) = find(&s, &tag) {
        s.truncate(at);
        from_parent = true;
    }
    let wrap = |v: f64| {
        if from_parent {
            ScaleEntry::FromParent(v)
        } else {
            ScaleEntry::Explicit(v)
        }
    };
    let split = s.iter().position(|&c| c == ':' || c == '=').or_else(|| {
        let first = s.iter().position(|&c| c == '/')?;
        (s.iter().rposition(|&c| c == '/') == Some(first)).then_some(first)
    });
    let Some(at) = split else {
        if s.contains(&'/') {
            return None;
        }
        // as the editor compares: only a value at or below zero is refused
        let (v, _) = scan_float(&s)?;
        return (v > 0.0 || v.is_nan()).then(|| wrap(v));
    };
    let style = if s.contains(&'\'') || s.contains(&'"') {
        DistanceStyle::Engineering
    } else if s.contains(&'/') {
        DistanceStyle::Fractional
    } else {
        DistanceStyle::Decimal
    };
    let side = |part: &[char]| {
        let text: String = trim(part).iter().collect();
        read_distance(&text, style).unwrap_or(0.0)
    };
    let (left, right) = (side(&s[..at]), side(&s[at + 1..]));
    if right.abs() <= 1e-10 {
        return None;
    }
    let ratio = left / right;
    (ratio > 1e-10 || ratio.is_nan()).then(|| wrap(ratio))
}

/// Reads a distance in a unit style, in inches for the feet-and-inch styles: `2'` is 24,
/// `1'-6"` 18, `1 1/2` 1.5. Trailing white space is ignored; anything else after the value
/// fails, but for a closing `'` or `"` in the feet-and-inch styles, which may also stand in
/// parentheses.
#[must_use]
pub fn read_distance(text: &str, style: DistanceStyle) -> Option<f64> {
    let s: Vec<char> = text.trim_end_matches(char::is_whitespace).chars().collect();
    let feet_allowed = matches!(
        style,
        DistanceStyle::Engineering | DistanceStyle::Architectural
    );
    let at = |i: usize| s.get(i).copied().unwrap_or('\0');
    let mut start = 0;
    let mut sign = '\0';
    let mut feet = None;
    if feet_allowed {
        let mut p = 0;
        if matches!(at(0), '-' | '+') {
            sign = at(0);
            p = 1;
        }
        let f = scan_natural(&s, &mut p);
        if f >= 0.0 && at(p) == '\'' {
            p += if matches!(at(p + 1), '-' | ' ') { 2 } else { 1 };
            if at(p) == '.' || is_digit(at(p)) {
                feet = Some(f);
                start = p;
            }
        }
        if feet.is_none() {
            sign = '\0';
        }
    }
    let (mut value, used) = scan_real(&s[start..], feet_allowed)?;
    let mut rest: Vec<char> = s[(start + used).min(s.len())..].to_vec();
    if let Some(f) = feet {
        if rest.is_empty() {
            rest = vec!['"'];
        } else if rest[0] != '"' {
            return None;
        }
        if value >= 12.0 {
            return None;
        }
        value += f * 12.0;
    }
    if sign == '-' {
        value = -value;
    }
    let mut suffix: &[char] = &rest;
    if suffix.first() == Some(&'(') {
        let inner = &suffix[1..];
        suffix = if !inner.is_empty() && suffix.last() == Some(&')') {
            &inner[..inner.len() - 1]
        } else {
            inner
        };
    }
    let suffix = &suffix[..suffix.len().min(0x83)];
    match suffix {
        [] => Some(value),
        ['\''] if feet_allowed => Some(value * 12.0),
        ['"'] if feet_allowed => Some(value),
        _ => None,
    }
}

fn trim(s: &[char]) -> &[char] {
    let start = s.iter().position(|c| !c.is_whitespace()).unwrap_or(s.len());
    let end = s
        .iter()
        .rposition(|c| !c.is_whitespace())
        .map_or(start, |e| e + 1);
    &s[start..end]
}

fn find(s: &[char], needle: &[char]) -> Option<usize> {
    (needle.len() <= s.len())
        .then(|| s.windows(needle.len()).position(|w| w == needle))
        .flatten()
}

fn is_digit(c: char) -> bool {
    c.is_ascii_digit()
}

/// The digits at `p` as a whole number, `p` moved past them; -1 when there are none.
fn scan_natural(s: &[char], p: &mut usize) -> f64 {
    let mut value = 0.0;
    let mut any = false;
    while let Some(&c) = s.get(*p) {
        if !is_digit(c) || value >= 1.797_693_134_862_315_8e307 {
            break;
        }
        value = value * 10.0 + f64::from(c.to_digit(10).unwrap_or(0));
        *p += 1;
        any = true;
    }
    if any { value } else { -1.0 }
}

/// A real value at the start of `s`, with the number of characters it used: one optional
/// sign, then a fraction `n/d`, a mixed number `w n/d` or `w-n/d` with `n < d`, or a floating
/// point number. With `trailing`, characters may follow the value.
fn scan_real(s: &[char], trailing: bool) -> Option<(f64, usize)> {
    let at = |i: usize| s.get(i).copied().unwrap_or('\0');
    let mut sign = '\0';
    let mut p = 0;
    while matches!(at(p), '-' | '+') {
        if sign != '\0' {
            return None;
        }
        sign = at(p);
        p += 1;
    }
    let digits = p;
    let mut result = None;
    if at(digits) != '\0' {
        let mut q = digits;
        let whole = scan_natural(s, &mut q);
        if whole >= 0.0 {
            let c = at(q);
            q += 1;
            let mut mixed = None;
            let mut numerator = whole;
            let mut fraction = c == '/';
            if !fraction && matches!(c, '-' | ' ') {
                let n = scan_natural(s, &mut q);
                if n < 0.0 {
                    return None;
                }
                let c = at(q);
                q += 1;
                if c != '/' {
                    return None;
                }
                mixed = Some(whole);
                numerator = n;
                fraction = true;
            }
            if fraction {
                let d = scan_natural(s, &mut q);
                if d < 1.0 || (mixed.is_some() && d <= numerator) {
                    return None;
                }
                if at(q) != '\0' && !trailing {
                    return None;
                }
                result = Some((mixed.unwrap_or(0.0) + numerator / d, q));
            }
        }
    }
    let (value, used) = match result {
        Some(r) => r,
        None => {
            let (v, n, more) = scan_cad_float(&s[digits..])?;
            if more && !trailing {
                return None;
            }
            (v, n + usize::from(sign != '\0'))
        }
    };
    Some((if sign == '-' { -value } else { value }, used))
}

/// A floating point number as the CAD library's own `%le%n%c` scan reads it, with the
/// characters it used and whether a character follows them. Leading white space is skipped,
/// one sign must be followed by a digit or a point, and at least one digit must follow.
/// Digits build the value one at a time (accumulation stops once it passes 1.797e307, leaving
/// the remaining digits unread); a single point starts the fraction. An `e` or `E` is taken
/// even with no digits after it; its sign is optional and its digits are read while the
/// exponent is at most 9, so at most two significant digits. The value is then scaled by ten
/// to the combined exponent, multiplying or dividing by 10, 100, 10^4, ... for each set bit.
/// There are no infinities, NaNs or hexadecimal numbers. The field is 65535 characters wide.
fn scan_cad_float(s: &[char]) -> Option<(f64, usize, bool)> {
    // the end of the text, and a NUL in it, read as the end of input
    let at = |i: usize| s.get(i).copied().filter(|&c| c != '\0');
    let digit = |c: Option<char>| c.and_then(|c| c.to_digit(10));
    let mut i = 0;
    while at(i).is_some_and(char::is_whitespace) {
        i += 1;
    }
    let mut width: u32 = 0xffff;
    let mut negative = false;
    if let Some(c @ ('+' | '-')) = at(i) {
        negative = c == '-';
        i += 1;
        if digit(at(i)).is_none() && at(i) != Some('.') {
            return None;
        }
        width -= 1;
        if width == 0 {
            return None;
        }
    }
    let mut value = 0.0f64;
    let mut any = false;
    let mut point = false;
    let mut count: i32 = 0;
    // what the exponent may still use: the width left at a stop, or all of it when the
    // width ran out
    let left = loop {
        width = width.wrapping_sub(1);
        match at(i) {
            c if digit(c).is_some() => {
                if value > 1.797_693_134_862_315_8e307 {
                    break width;
                }
                value = value * 10.0 + f64::from(digit(c).unwrap_or(0));
                any = true;
            }
            Some('.') if !point => {
                point = true;
                count = 0;
            }
            _ => break width,
        }
        i += 1;
        count -= 1;
        if width == 0 {
            break u32::MAX;
        }
    };
    let mut exponent = if point { count + 1 } else { 0 };
    if negative {
        value = -value;
    }
    let mut scale = true;
    if at(i).is_some_and(|c| c.eq_ignore_ascii_case(&'e')) && left != 0 {
        i += 1;
        let mut rest = left.wrapping_sub(1);
        if rest == 0 {
            scale = false;
        } else {
            let mut down = false;
            match at(i) {
                Some('-') => {
                    down = true;
                    i += 1;
                    rest = left.wrapping_sub(2);
                }
                Some('+') => {
                    i += 1;
                    rest = left.wrapping_sub(2);
                }
                _ => {}
            }
            let mut e: i64 = 0;
            while rest != 0 {
                let Some(d) = digit(at(i)) else { break };
                if e > 9 {
                    break;
                }
                e = e * 10 + i64::from(d);
                i += 1;
                rest -= 1;
            }
            let e = e as i32;
            exponent = if down { exponent - e } else { exponent + e };
        }
    }
    if scale {
        let mut bits = exponent.unsigned_abs();
        let mut power = 10.0f64;
        while bits != 0 {
            if bits & 1 != 0 {
                if exponent < 0 {
                    value /= power;
                } else {
                    value *= power;
                }
            }
            power *= power;
            bits >>= 1;
        }
    }
    if !any {
        return None;
    }
    Some((value, i, at(i).is_some()))
}

/// A floating point number as the C runtime's `%lf` conversion reads it: leading white space,
/// a sign, then decimal digits with an optional point and exponent, a hexadecimal number, or
/// an infinity or NaN. Returns it with the characters used.
fn scan_float(s: &[char]) -> Option<(f64, usize)> {
    let at = |i: usize| s.get(i).copied().unwrap_or('\0');
    let mut p = 0;
    while at(p).is_whitespace() {
        p += 1;
    }
    let begin = p;
    if matches!(at(p), '+' | '-') {
        p += 1;
    }
    let word = |p: usize, w: &str| {
        w.chars()
            .enumerate()
            .all(|(i, c)| at(p + i).eq_ignore_ascii_case(&c))
    };
    let negative = at(begin) == '-';
    let signed = |v: f64| if negative { -v } else { v };
    if word(p, "infinity") {
        return Some((signed(f64::INFINITY), p + 8));
    }
    if word(p, "inf") {
        return Some((signed(f64::INFINITY), p + 3));
    }
    if word(p, "nan") {
        let mut q = p + 3;
        if at(q) == '(' {
            let mut r = q + 1;
            while at(r).is_ascii_alphanumeric() || at(r) == '_' {
                r += 1;
            }
            if at(r) == ')' {
                q = r + 1;
            }
        }
        return Some((f64::NAN, q));
    }
    if at(p) == '0' && matches!(at(p + 1), 'x' | 'X') {
        let mut q = p + 2;
        let mut mantissa = 0.0f64;
        let mut any = false;
        while let Some(d) = at(q).to_digit(16) {
            mantissa = mantissa * 16.0 + f64::from(d);
            q += 1;
            any = true;
        }
        let mut scale = 0i32;
        if at(q) == '.' {
            q += 1;
            while let Some(d) = at(q).to_digit(16) {
                mantissa = mantissa * 16.0 + f64::from(d);
                scale -= 4;
                q += 1;
                any = true;
            }
        }
        if !any {
            // only the leading zero is a number
            return Some((signed(0.0), p + 1));
        }
        if matches!(at(q), 'p' | 'P') {
            let mut r = q + 1;
            let neg = at(r) == '-';
            if matches!(at(r), '+' | '-') {
                r += 1;
            }
            let mut e = 0i32;
            let mut digits = false;
            while let Some(d) = at(r).to_digit(10) {
                e = e.saturating_mul(10).saturating_add(d as i32);
                r += 1;
                digits = true;
            }
            if digits {
                scale = scale.saturating_add(if neg { -e } else { e });
                q = r;
            }
        }
        return Some((signed(mantissa * 2f64.powi(scale)), q));
    }
    let mut q = p;
    let mut any = false;
    while is_digit(at(q)) {
        q += 1;
        any = true;
    }
    if at(q) == '.' {
        q += 1;
        while is_digit(at(q)) {
            q += 1;
            any = true;
        }
    }
    if !any {
        return None;
    }
    if matches!(at(q), 'e' | 'E') {
        let mut r = q + 1;
        if matches!(at(r), '+' | '-') {
            r += 1;
        }
        if is_digit(at(r)) {
            while is_digit(at(r)) {
                r += 1;
            }
            q = r;
        }
    }
    let text: String = s[begin..q].iter().collect();
    Some((text.parse().ok()?, q))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn automatic_scales_are_named_from_the_table_or_as_c_writes_them() {
        assert_eq!(automatic_scale_text(0.5, false), "1:2");
        assert_eq!(automatic_scale_text(100.0, false), "100:1");
        // the longer list's scales have names only on its sheets
        assert_eq!(automatic_scale_text(0.25, true), "1:4");
        assert_eq!(automatic_scale_text(0.25, false), "0.250000");
        assert_eq!(automatic_scale_text(1.0 / 30.0, true), "1:30");
        assert_eq!(automatic_scale_text(16.0, true), "16:1");
        // below every scale of the table: six decimals
        assert_eq!(automatic_scale_text(0.00115, false), "0.001150");
        assert_eq!(automatic_scale_text(0.008, true), "0.008000");
        // each name reads back as its scale
        for v in [
            0.01, 0.02, 0.05, 0.1, 0.2, 0.5, 1.0, 2.0, 5.0, 10.0, 20.0, 50.0, 100.0,
        ] {
            assert_eq!(explicit(&automatic_scale_text(v, false)), Some(v));
        }
    }

    #[test]
    fn an_external_references_scale_held_by_a_file_is_listed_nowhere_but_keeps_its_place() {
        use crate::enums::DrawingUnitTypes;
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        let stock = ISO_TEMPLATE_SCALES.len();
        // as an older file can hold one
        d.added_scales.push(("1:3_XREF".to_owned(), 1.0 / 3.0));
        assert_eq!(d.add_view_scale("0.001150"), u16::try_from(stock + 1).ok());
        let names = |l: Vec<EditorScale>| l.into_iter().map(|e| (e.name, e.id)).collect::<Vec<_>>();
        let placement = names(placement_scale_list(&d));
        assert!(placement.iter().all(|(n, _)| !n.ends_with("_XREF")));
        // the entry after it keeps its own index
        assert_eq!(
            placement.last(),
            Some(&("0.001150".to_owned(), u16::try_from(stock + 1).ok()))
        );
        assert_eq!(d.view_scales().len(), stock + 2);
    }

    #[test]
    fn a_scale_is_added_to_a_drawing_once_by_name() {
        use crate::enums::DrawingUnitTypes;
        let mut d = Drawing::new(DrawingStandardTypes::Iso, DrawingUnitTypes::Millimeter);
        let stock = ISO_TEMPLATE_SCALES.len();
        assert_eq!(d.view_scales().len(), stock);
        // a stock name, case aside: its index, nothing added
        assert_eq!(d.add_view_scale("1:2"), Some(1));
        assert_eq!(d.add_view_scale("100:1"), u16::try_from(stock - 1).ok());
        assert_eq!(d.view_scales().len(), stock);
        // a new name is appended with its scale
        assert_eq!(d.add_view_scale("0.001150"), u16::try_from(stock).ok());
        assert_eq!(d.view_scales()[stock], ("0.001150".to_owned(), 0.00115));
        // a name of the same scale but other text is another scale
        assert_eq!(d.add_view_scale("1:2.0"), u16::try_from(stock + 1).ok());
        assert_eq!(d.add_view_scale("0.001150"), u16::try_from(stock).ok());
        // nor is an external reference's scale
        assert_eq!(d.add_view_scale("1_XREF"), None);
        // text that is no scale is not added, nor a scale that cannot be saved
        assert_eq!(d.add_view_scale("nonsense"), None);
        assert_eq!(d.add_view_scale("inf"), None);
        assert_eq!(d.add_view_scale("0"), None);
        assert_eq!(d.view_scales().len(), stock + 2);
        // the added scales are offered after the template's, and kept through a save
        let back = Drawing::from_bytes(&d.to_bytes(crate::persistence::FileKind::Drawing).unwrap())
            .unwrap()
            .0;
        assert_eq!(back.view_scales(), d.view_scales());
    }

    fn explicit(text: &str) -> Option<f64> {
        match parse_view_scale(text)? {
            ScaleEntry::Explicit(v) => Some(v),
            ScaleEntry::FromParent(_) => None,
        }
    }

    #[test]
    fn drawing_reals_have_four_places_without_trailing_zeros() {
        // decimal units, four places, trailing zeros (and a bare point) suppressed
        assert_eq!(format_drawing_real(0.3), "0.3");
        assert_eq!(format_drawing_real(1.0 / 3.0), "0.3333");
        assert_eq!(format_drawing_real(2.0 / 3.0), "0.6667");
        assert_eq!(format_drawing_real(1.0), "1");
        assert_eq!(format_drawing_real(12.5), "12.5");
        assert_eq!(format_drawing_real(0.00004), "0");
    }

    #[test]
    fn the_menu_divides_after_100_to_1_unless_ansi_and_after_unity() {
        assert!(scale_menu_divider_after("100:1", false));
        assert!(!scale_menu_divider_after("100:1", true));
        for ansi in [false, true] {
            assert!(scale_menu_divider_after("1'-0\" = 1'-0\"", ansi));
            assert!(!scale_menu_divider_after("1:1", ansi));
        }
    }

    #[test]
    fn ratios_fractions_and_numbers() {
        assert_eq!(explicit("1:2"), Some(0.5));
        assert_eq!(explicit("  4:1  "), Some(4.0));
        assert_eq!(explicit("2 = 1"), Some(2.0));
        assert_eq!(explicit("1/2"), Some(0.5));
        assert_eq!(explicit("0.25"), Some(0.25));
        assert_eq!(explicit("3abc"), Some(3.0));
        assert_eq!(explicit("1.5:3"), Some(0.5));
        assert_eq!(explicit("1:1/2"), Some(2.0));
        assert_eq!(explicit("1 1/2:3"), Some(0.5));
    }

    #[test]
    fn zero_negative_and_malformed_scales_are_refused() {
        for text in [
            "", "0", "0:1", "1:0", "-1", "-1:2", "1/2/3", "abc", "1:x", "1:2:3x", "x:1", "1 :",
            "/2",
        ] {
            assert_eq!(parse_view_scale(text), None, "{text:?}");
        }
        // a ratio below 1e-10 is refused
        assert_eq!(parse_view_scale("1:100000000000"), None);
    }

    #[test]
    fn architectural_scales_read_feet_and_inches() {
        for (text, value) in [
            ("1/4\" = 1'-0\"", 0.25 / 12.0),
            ("3/32\" = 1'-0\"", 3.0 / 32.0 / 12.0),
            ("1-1/2\" = 1'-0\"", 1.5 / 12.0),
            ("1\" = 1'-0\"", 1.0 / 12.0),
            ("1'-0\" = 1'-0\"", 1.0),
            ("6\" = 1'", 0.5),
        ] {
            let v = explicit(text).unwrap();
            assert!((v - value).abs() < 1e-15, "{text}: {v}");
        }
    }

    #[test]
    fn the_parent_tag_marks_the_parents_scale() {
        assert_eq!(
            parse_view_scale("1:2 (From parent)"),
            Some(ScaleEntry::FromParent(0.5))
        );
        assert_eq!(
            parse_view_scale("2(From parent)"),
            Some(ScaleEntry::FromParent(2.0))
        );
        assert_eq!(parse_view_scale("(From parent)"), None);
    }

    #[test]
    fn every_template_scale_reads_back() {
        for name in ASME_TEMPLATE_SCALES {
            assert!(explicit(name).is_some_and(|v| v > 0.0), "{name}");
        }
        assert!(ASME_TEMPLATE_SCALES.starts_with(&ISO_TEMPLATE_SCALES));
    }

    #[test]
    fn ratio_operands_use_the_cad_scanner() {
        use DistanceStyle::Decimal;
        // digits accumulate one at a time, then scale by powers of ten
        for (text, bits) in [
            ("1.23456789012345678", 0x3FF3_C0CA_428C_59FC_u64),
            ("9.007199254740993", 0x4022_03AF_9EE7_5615),
            ("0.1", 0x3FB9_9999_9999_999A),
            ("123.456e-7", 0x3EE9_E3FE_580F_5494),
        ] {
            assert_eq!(
                read_distance(text, Decimal).map(f64::to_bits),
                Some(bits),
                "{text}"
            );
        }
        // an exponent keeps reading only while it is at most 9: "308" stops after "30"
        assert_eq!(read_distance("1.7976931348623157e308", Decimal), None);
        assert_eq!(
            scan_cad_float(&"1.7976931348623157e308".chars().collect::<Vec<_>>())
                .map(|(v, n, more)| (v.to_bits(), n, more)),
            Some((0x4636_B0A8_E891_FFFE, 21, true))
        );
        assert_eq!(read_distance("1e05", Decimal), Some(1e5));
        // a bare `e` is taken with no digits after it
        assert_eq!(read_distance("1e", Decimal), Some(1.0));
        assert_eq!(read_distance("2E+", Decimal), Some(2.0));
        assert_eq!(explicit("1e:2"), Some(0.5));
        // no infinities, NaNs or hexadecimal numbers in a ratio
        for text in ["inf", "nan", "infinity", "0x1p1", "1.2.3", "e5", ".", "+"] {
            assert_eq!(read_distance(text, Decimal), None, "{text:?}");
        }
        for text in ["0x1p1:1", "nan:1", "inf:1", "1:nan", "nan:1 (From parent)"] {
            assert_eq!(parse_view_scale(text), None, "{text:?}");
        }
        assert_eq!(read_distance(" .5", Decimal), Some(0.5));
        // the sign is taken before the scan, which then skips white space
        assert_eq!(read_distance("- 1", Decimal), Some(-1.0));
        // a bare number still reads as the runtime's `%lf` does
        assert_eq!(explicit("0x1p1"), Some(2.0));
        assert!(explicit("nan").is_some_and(f64::is_nan));
    }

    #[test]
    fn distances_in_each_style() {
        use DistanceStyle::*;
        assert_eq!(read_distance("2", Decimal), Some(2.0));
        assert_eq!(read_distance("2  ", Decimal), Some(2.0));
        assert_eq!(read_distance("2mm", Decimal), None);
        assert_eq!(read_distance("2'", Decimal), None);
        assert_eq!(read_distance("2'", Engineering), Some(24.0));
        assert_eq!(read_distance("2\"", Engineering), Some(2.0));
        assert_eq!(read_distance("1'-6\"", Engineering), Some(18.0));
        assert_eq!(read_distance("1' 6", Engineering), Some(18.0));
        assert_eq!(read_distance("-1'6\"", Engineering), Some(-18.0));
        assert_eq!(read_distance("1'-12\"", Engineering), None);
        assert_eq!(read_distance("2(\")", Engineering), Some(2.0));
        assert_eq!(read_distance("1 1/2", Fractional), Some(1.5));
        assert_eq!(read_distance("1-1/2", Fractional), Some(1.5));
        assert_eq!(read_distance("1 3/2", Fractional), None);
        assert_eq!(read_distance("1/0", Fractional), None);
        assert_eq!(read_distance("--1", Decimal), None);
        assert_eq!(read_distance("-.5", Decimal), Some(-0.5));
        assert_eq!(read_distance("1e2", Decimal), Some(100.0));
    }
}
