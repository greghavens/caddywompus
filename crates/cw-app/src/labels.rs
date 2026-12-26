//! The English text the window shows for tab, panel, command, drop-down and workspace ids
//! (`data/labels.txt`: `id<TAB>label`, or `id<TAB>label | menu: <menu text>` when a menu
//! shows other text). An id missing from the table shows its words split from the id.

use std::collections::HashMap;
use std::sync::OnceLock;

use crate::shell::display_label;

const DATA: &str = include_str!("../data/labels.txt");

/// (toolbar label, menu label) by id.
fn table() -> &'static HashMap<&'static str, (&'static str, &'static str)> {
    static TABLE: OnceLock<HashMap<&'static str, (&'static str, &'static str)>> = OnceLock::new();
    TABLE.get_or_init(|| {
        DATA.lines()
            .filter(|l| !l.starts_with('#'))
            .filter_map(|l| l.split_once('\t'))
            .filter(|(_, text)| *text != "-" && !text.is_empty())
            .map(|(id, text)| match text.split_once(" | menu: ") {
                Some((bar, menu)) => (id, (bar, menu)),
                None => (id, (text, text)),
            })
            .collect()
    })
}

/// The text shown for `id` on a toolbar, tab or panel.
#[must_use]
pub fn label(id: &str) -> String {
    table()
        .get(id)
        .map_or_else(|| display_label(id), |(bar, _)| (*bar).to_owned())
}

/// The text shown for `id` in a menu.
#[must_use]
pub fn menu_label(id: &str) -> String {
    table()
        .get(id)
        .map_or_else(|| display_label(id), |(_, menu)| (*menu).to_owned())
}

/// Whether the table holds `id`.
#[must_use]
pub fn is_known(id: &str) -> bool {
    table().contains_key(id)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn unknown_ids_show_their_words() {
        assert_eq!(label("NoSuchThingCommand"), "No Such Thing");
        assert_eq!(menu_label("NoSuchThingCommand"), "No Such Thing");
        assert!(!is_known("NoSuchThingCommand"));
    }
}
