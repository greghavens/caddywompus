//! Material browser and editor host behaviours that change data: the unique-name rule of the
//! browser's create and duplicate commands, creating, duplicating and renaming favourites
//! entries, removing a preset, and deleting a sub-asset in the appearance editor.

use super::asset::ApiAsset;
use super::wide::{Unit, Wide};

/// The longest name the browser produces, in UTF-16 units.
pub const MAX_NAME_UNITS: usize = 255;

/// The word appended (after a space) to a copy made by the clone-before-add path.
pub const DUPLICATE_WORD: &str = "Duplicate";

fn fold(u: Unit) -> Unit {
    match u {
        Unit::Char(c) => {
            let mut lower = c.to_lowercase();
            match (lower.next(), lower.next()) {
                (Some(l), None) => Unit::Char(l),
                _ => u,
            }
        }
        Unit::Lone(_) => u,
    }
}

/// Case-insensitive equality with simple per-character case folding.
#[must_use]
pub fn eq_ci(a: &Wide, b: &Wide) -> bool {
    a.decode().map(fold).eq(b.decode().map(fold))
}

fn contains(list: &[Wide], s: &Wide) -> bool {
    list.iter().any(|l| eq_ci(l, s))
}

/// Parse decimal text the way the browser does: surrounding whitespace and a sign allowed,
/// leading zeros fine, ASCII digits only, within `i32`.
#[must_use]
pub fn parse_int(text: &Wide) -> Option<i32> {
    let t = text.trimmed().to_string_exact()?;
    let digits = t.strip_prefix(['+', '-']).unwrap_or(&t);
    if digits.is_empty() || !digits.bytes().all(|b| b.is_ascii_digit()) {
        return None;
    }
    t.parse::<i32>().ok()
}

const PERCENT: u16 = b'%' as u16;

fn lowest_placeholder(s: &Wide) -> Option<u16> {
    let u = s.units();
    let mut best: Option<u16> = None;
    for i in 0..u.len().saturating_sub(1) {
        if u[i] == PERCENT && (u16::from(b'0')..=u16::from(b'9')).contains(&u[i + 1]) {
            let n = u[i + 1] - u16::from(b'0');
            if best.is_none_or(|b| n < b) {
                best = Some(n);
            }
        }
    }
    best.filter(|n| *n <= 1)
}

fn candidate(base: &Wide, n: i32, width: usize) -> Wide {
    let number = Wide::from(format!("{n:0width$}"));
    match lowest_placeholder(base) {
        // The number lands in the base's own placeholder and the suffix keeps a literal %1.
        Some(digit) => {
            let u = base.units();
            let mut out = Vec::new();
            let mut i = 0;
            while i < u.len() {
                if i + 1 < u.len() && u[i] == PERCENT && u[i + 1] == u16::from(b'0') + digit {
                    out.extend_from_slice(number.units());
                    i += 2;
                } else {
                    out.push(u[i]);
                    i += 1;
                }
            }
            let mut w = Wide::from_units(out);
            w.push_str("(%1)");
            w
        }
        None => {
            let mut w = base.clone();
            w.push_str("(");
            w.push_wide(&number);
            w.push_str(")");
            w
        }
    }
}

/// The unique name for a new or duplicated favourites entry. `existing` are the names to
/// avoid, compared case-insensitively as given. Names are UTF-16; shortening may leave a
/// lone surrogate, which is kept.
#[must_use]
pub fn unique_name_in(existing: &[Wide], name: impl Into<Wide>) -> Wide {
    let name: Wide = name.into();
    let trimmed = name.trimmed();
    if !contains(existing, &name) && !contains(existing, &trimmed) {
        return trimmed;
    }
    let mut base = trimmed;
    let mut n: i32 = 1;
    let mut width = 0usize;
    if name.ends_with_char(b')')
        && let Some(p) = name.units().iter().rposition(|u| *u == u16::from(b'('))
        && p > 0
    {
        {
            let inside: Vec<u16> = name
                .mid(p + 1)
                .units()
                .iter()
                .copied()
                .filter(|u| *u != u16::from(b')'))
                .collect();
            let d = Wide::from_units(inside);
            if let Some(value) = parse_int(&d).filter(|v| *v >= 1) {
                base = name.left(p);
                if value == i32::MAX {
                    n = 1;
                } else {
                    width = d.len();
                    n = value + 1;
                }
            }
        }
    }
    let start = n;
    let mut wrapped = false;
    loop {
        let mut c = candidate(&base, n, width);
        while c.len() > MAX_NAME_UNITS && !base.is_empty() {
            base.pop_unit();
            c = candidate(&base, n, width);
        }
        if !contains(existing, &c) {
            return c;
        }
        if n == i32::MAX {
            // Past the largest counter: wrap once to 1 and go up to the start.
            if wrapped || start == 1 {
                return Wide::new();
            }
            wrapped = true;
            n = 1;
        } else {
            n += 1;
        }
        if wrapped && n >= start {
            return Wide::new();
        }
    }
}

/// The unique name against the display names of the favourites entries of one schema; the
/// names are trimmed before comparing.
#[must_use]
pub fn unique_name(favourite_names: &[Wide], name: impl Into<Wide>) -> Wide {
    let trimmed: Vec<Wide> = favourite_names.iter().map(Wide::trimmed).collect();
    unique_name_in(&trimmed, name)
}

/// Create: an instance of the definition under `name`, made unique against favourites when
/// favourites are available (`favourite_names` is `Some`). The favourites library itself is
/// not written.
#[must_use]
pub fn create(
    definition: Option<&ApiAsset>,
    name: impl Into<Wide>,
    favourite_names: Option<&[Wide]>,
) -> Option<ApiAsset> {
    let name: Wide = name.into();
    let mut a = definition?.clone();
    a.name = match favourite_names {
        Some(names) => unique_name(names, name),
        None => name,
    };
    Some(a)
}

/// What to do when a duplicate's name is already used in favourites.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DuplicateChoice {
    /// Delete the same-name and same-id entries, then add.
    Replace,
    /// Keep both: unique name, new id on a clash.
    KeepBoth,
    /// Do nothing.
    Cancel,
}

/// Duplicate an instance into favourites (`favourites` is changed in place). An entry with
/// the same name is handled by `choice`; the id is renewed with `new_id` when it is empty or
/// already used. Returns the added entry.
pub fn duplicate(
    favourites: &mut Vec<ApiAsset>,
    instance: &ApiAsset,
    choice: DuplicateChoice,
    new_id: &mut dyn FnMut() -> String,
) -> Option<ApiAsset> {
    let mut copy = instance.clone();
    let name_used = favourites.iter().any(|f| f.name == copy.name);
    if name_used {
        match choice {
            DuplicateChoice::Cancel => return None,
            DuplicateChoice::Replace => {
                favourites.retain(|f| f.name != copy.name && f.id != copy.id);
            }
            DuplicateChoice::KeepBoth => {
                let names: Vec<Wide> = favourites.iter().map(|f| f.name.clone()).collect();
                copy.name = unique_name(&names, copy.name.clone());
            }
        }
    }
    if copy.id.is_empty() || favourites.iter().any(|f| f.id == copy.id) {
        copy.id = new_id();
    }
    favourites.push(copy.clone());
    Some(copy)
}

/// The library-side duplicate command: always keeps both (`Name(1)`, `Name(2)`, …).
pub fn duplicate_in_library(
    favourites: &mut Vec<ApiAsset>,
    instance: &ApiAsset,
    new_id: &mut dyn FnMut() -> String,
) -> Option<ApiAsset> {
    duplicate(favourites, instance, DuplicateChoice::KeepBoth, new_id)
}

/// The name of a copy made by the clone-before-add path.
#[must_use]
pub fn clone_name(original: &Wide) -> Wide {
    let mut w = original.clone();
    w.push_str(" ");
    w.push_str(DUPLICATE_WORD);
    w
}

/// One recorded rename.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct RenameRecord {
    /// Name before.
    pub old_name: Wide,
    /// Name after.
    pub new_name: Wide,
    /// The renamed asset's id.
    pub id: String,
}

/// Rename an instance exactly as given (no trimming, no uniqueness) and record the undo.
pub fn rename(
    instance: &mut ApiAsset,
    new_name: impl Into<Wide>,
    undo: &mut Vec<RenameRecord>,
) -> bool {
    let new_name: Wide = new_name.into();
    undo.push(RenameRecord {
        old_name: instance.name.clone(),
        new_name: new_name.clone(),
        id: instance.id.clone(),
    });
    instance.name = new_name;
    true
}

/// Remove a preset: the library entry with the same id and version is removed. Always true.
pub fn remove_asset_preset(library: &mut Vec<ApiAsset>, definition: &ApiAsset) -> bool {
    if let Some(pos) = library
        .iter()
        .position(|a| a.id == definition.id && a.version == definition.version)
    {
        library.remove(pos);
    }
    true
}

/// Delete the sub-asset with `id` attached to the asset being edited. False without an asset,
/// with an empty id, or when no such sub-asset is attached.
pub fn delete_asset(edited: Option<&mut ApiAsset>, id: &str) -> bool {
    let Some(asset) = edited else {
        return false;
    };
    if id.is_empty() {
        return false;
    }
    let mut removed = false;
    for p in &mut asset.properties {
        if let Some(c) = &mut p.connection {
            let before = c.assets.len();
            c.assets.retain(|a| a.id != id);
            removed |= c.assets.len() != before;
        }
    }
    removed
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::api::asset::{ApiProperty, AssetKind, Connection, PropKind, PropValue};

    fn names(list: &[&str]) -> Vec<Wide> {
        list.iter().map(|s| Wide::from(*s)).collect()
    }

    #[test]
    fn examples() {
        let l = names(&[
            "Steel",
            "Steel(1)",
            "Steel (2)",
            "Steel(007)",
            "Steel(+5)",
            "Steel(0)",
            "Steel(-3)",
            "(5)",
            "Steel(2147483647)",
            "Steel(2)",
        ]);
        assert_eq!(unique_name(&names(&["Steel"]), "Steel"), "Steel(1)");
        assert_eq!(unique_name(&l, "Steel(1)"), "Steel(3)");
        assert_eq!(unique_name(&names(&["Steel(1)"]), "Steel(1)"), "Steel(2)");
        assert_eq!(unique_name(&l, "Steel (2)"), "Steel (3)");
        assert_eq!(unique_name(&l, "Steel(007)"), "Steel(008)");
        assert_eq!(unique_name(&l, "Steel(+5)"), "Steel(06)");
        assert_eq!(unique_name(&l, "Steel(0)"), "Steel(0)(1)");
        assert_eq!(unique_name(&l, "Steel(-3)"), "Steel(-3)(1)");
        assert_eq!(unique_name(&l, "(5)"), "(5)(1)");
        assert_eq!(
            unique_name(&names(&["Steel(2147483647)"]), "Steel(2147483647)"),
            "Steel(1)"
        );
        assert_eq!(unique_name(&names(&["Steel"]), "  steel "), "steel(1)");
        assert_eq!(unique_name(&l, "Steel(2) "), "Steel(2)(1)");
        assert_eq!(unique_name(&l, ""), "");
        assert_eq!(unique_name(&names(&[""]), ""), "(1)");
        assert_eq!(unique_name(&names(&["Other"]), "  New  "), "New");
        assert_eq!(unique_name(&names(&["\u{a0}Steel"]), "Steel"), "Steel(1)");
    }

    #[test]
    fn long_names_are_shortened() {
        let long = "x".repeat(255);
        let got = unique_name(&names(&[&long]), &long);
        assert_eq!(got.len(), 255);
        assert!(got.to_string_lossy().ends_with("(1)"));
    }

    #[test]
    fn a_cut_surrogate_pair_keeps_its_first_half() {
        // 252 units of base + "(1)" = 255; the emoji's pair straddles the cut.
        let mut base = "x".repeat(251);
        base.push('\u{1F600}');
        let got = unique_name(&names(&[&base]), base.as_str());
        assert_eq!(got.len(), 255);
        assert_eq!(got.units()[251], 0xD83D);
        assert_eq!(got.to_string_exact(), None);
    }

    #[test]
    fn placeholders_take_the_number() {
        assert_eq!(unique_name(&names(&["a%1"]), "a%1"), "a1(%1)");
    }

    #[test]
    fn int_parsing() {
        for (t, v) in [
            (" 7 ", Some(7)),
            ("+05", Some(5)),
            ("1 2", None),
            ("９", None),
            ("3000000000", None),
        ] {
            assert_eq!(parse_int(&Wide::from(t)), v);
        }
    }

    fn asset(id: &str, name: &str) -> ApiAsset {
        ApiAsset::new(AssetKind::Appearance, "PrismOpaque", id, name)
    }

    #[test]
    fn host_operations() {
        let favs = names(&["Paint"]);
        let made = create(Some(&asset("P", "x")), "Paint", Some(&favs)).unwrap();
        assert_eq!(made.name, "Paint(1)");
        assert_eq!(
            create(Some(&asset("P", "x")), "Paint", None).unwrap().name,
            "Paint"
        );
        assert!(create(None, "Paint", Some(&favs)).is_none());

        let mut list = vec![asset("A", "Paint")];
        let mut n = 0;
        let mut ids = || {
            n += 1;
            format!("ID{n}")
        };
        assert!(
            duplicate(
                &mut list,
                &asset("A", "Paint"),
                DuplicateChoice::Cancel,
                &mut ids
            )
            .is_none()
        );
        let kept = duplicate(
            &mut list,
            &asset("A", "Paint"),
            DuplicateChoice::KeepBoth,
            &mut ids,
        )
        .unwrap();
        assert_eq!(kept.name, "Paint(1)");
        assert_eq!(kept.id, "ID1");
        let replaced = duplicate(
            &mut list,
            &asset("A", "Paint"),
            DuplicateChoice::Replace,
            &mut ids,
        )
        .unwrap();
        assert_eq!(replaced.id, "A");
        assert_eq!(list.len(), 2);
        let again = duplicate_in_library(&mut list, &asset("A", "Paint"), &mut ids).unwrap();
        assert_eq!(again.name, "Paint(2)");
        assert_eq!(clone_name(&Wide::from("Paint")), "Paint Duplicate");

        let mut undo = Vec::new();
        let mut a = asset("A", "Old");
        assert!(rename(&mut a, " New ", &mut undo));
        assert_eq!(a.name, " New ");
        assert_eq!(undo[0].old_name, "Old");

        let mut lib = vec![asset("A", "x"), asset("B", "y")];
        let mut other_version = asset("A", "x");
        other_version.version = 9;
        assert!(remove_asset_preset(&mut lib, &other_version));
        assert_eq!(lib.len(), 2);
        assert!(remove_asset_preset(&mut lib, &asset("A", "x")));
        assert_eq!(lib.len(), 1);
    }

    #[test]
    fn delete_sub_asset() {
        let mut a = asset("A", "x");
        let mut p = ApiProperty::new("surface_normal", PropKind::Texture, PropValue::None);
        p.connection = Some(Connection {
            enabled: true,
            assets: vec![ApiAsset::new(AssetKind::Texture, "BumpMap", "T1", "T1")],
        });
        a.properties.push(p);
        assert!(!delete_asset(None, "T1"));
        assert!(!delete_asset(Some(&mut a), ""));
        assert!(!delete_asset(Some(&mut a), "T2"));
        assert!(delete_asset(Some(&mut a), "T1"));
    }
}
