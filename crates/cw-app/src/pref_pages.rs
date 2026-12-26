//! The Preferences pages described by data (`data/preference-pages.txt`): each page's
//! options in the product's order with their type, default, range and choices. Their
//! values live in [`Preferences::pages`](crate::preferences::Preferences) by option id and
//! are saved with the other preferences.
//!
//! File format, one item per line (`#` starts a comment line):
//! - `page <page name>` starts a page (the name as the category tree shows it; a page
//!   under a parent is written `Parent/Page`).
//! - `bool <id> <default 0|1> <label>`
//! - `int <id> <default> <min> <max> <label>`
//! - `double <id> <default> <min> <max> <step> <label>`
//! - `text <id> <default or -> <label>`
//! - `choice <id> <default value> <label>` followed by `item <value> <label>` lines.
//! - `heading <text>`: a group caption.
//! - `tab <name>`: starts a tab; the page then shows a tab strip and only the items of the
//!   chosen tab.
//! - `color <id> <AARRGGBB> <label>`: a colour with its alpha, stored as the hex text.
//! - `label <id> <text> <label>`: a read-only row showing `text`.
//! - `itemif <option>=<value> <value> <label>`: a list item offered only while another
//!   option of the page holds `value`.
//! - `when <option> <value>[|<value>...]` or `unless <option> <value>[|<value>...]` before
//!   an item: the item shows only while that option holds (or does not hold) one of the
//!   values.
//! - An item line starting with `> ` belongs to the check box above it that is not itself
//!   nested: it can be changed only while that box is on, and turning the box off restores
//!   it to its default.
//!
//! In defaults, texts and item values, `_` stands for a space.

use std::collections::BTreeMap;
use std::sync::OnceLock;

use eframe::egui::{self, Ui};
use serde_json::{Value, json};

const DATA: &str = include_str!("../data/preference-pages.txt");

/// The kind of one option.
#[derive(Clone, Debug, PartialEq)]
pub enum Kind {
    /// A check box.
    Bool(bool),
    /// A whole number in a range.
    Int(i64, i64, i64),
    /// A number in a range with a step.
    Double(f64, f64, f64, f64),
    /// A text field.
    Text(String),
    /// A list: the default value and its items.
    Choice(String, Vec<ChoiceItem>),
    /// A read-only text.
    Label(String),
    /// A group caption.
    Heading,
    /// The start of a tab.
    Tab,
    /// A colour with alpha: the default `AARRGGBB` text.
    Color(String),
    /// A list filled from the material libraries: the default value and the list
    /// (`material-category`, `material-name`, `appearance-category`, `appearance-name`).
    Catalog(String, String),
}

/// One list item: its stored value, its text, and the (option, value) it is offered with.
#[derive(Clone, Debug, PartialEq)]
pub struct ChoiceItem {
    /// The value stored.
    pub value: String,
    /// The text shown.
    pub label: String,
    /// Offered only while this option holds this value.
    pub only_when: Option<(String, String)>,
}

/// A condition on another option of the page.
#[derive(Clone, Debug, PartialEq)]
pub struct Condition {
    /// The option tested.
    pub option: String,
    /// Whether the item shows when the option holds none of the values.
    pub negate: bool,
    /// The values tested.
    pub values: Vec<String>,
}

/// One option of a page.
#[derive(Clone, Debug, PartialEq)]
pub struct Item {
    /// The option id (empty for a heading).
    pub id: String,
    /// The label shown.
    pub label: String,
    /// Its kind and default.
    pub kind: Kind,
    /// The check box this item belongs to, if any.
    pub parent: Option<String>,
    /// When the item shows.
    pub when: Option<Condition>,
}

impl Item {
    /// The default value as stored.
    #[must_use]
    pub fn default_value(&self) -> Value {
        match &self.kind {
            Kind::Bool(b) => json!(b),
            Kind::Int(v, _, _) => json!(v),
            Kind::Double(v, _, _, _) => json!(v),
            Kind::Text(t)
            | Kind::Choice(t, _)
            | Kind::Label(t)
            | Kind::Color(t)
            | Kind::Catalog(t, _) => json!(t),
            Kind::Heading | Kind::Tab => Value::Null,
        }
    }
}

/// The pages, in file order: (page name, items).
#[must_use]
pub fn pages() -> &'static [(String, Vec<Item>)] {
    static PAGES: OnceLock<Vec<(String, Vec<Item>)>> = OnceLock::new();
    PAGES.get_or_init(|| parse(DATA))
}

/// The items of the page `name`, if the data describes it.
#[must_use]
pub fn page(name: &str) -> Option<&'static [Item]> {
    pages()
        .iter()
        .find(|(n, _)| n == name)
        .map(|(_, items)| items.as_slice())
}

fn parse(text: &str) -> Vec<(String, Vec<Item>)> {
    let mut out: Vec<(String, Vec<Item>)> = Vec::new();
    let mut pending_when: Option<Condition> = None;
    let mut owner: Option<String> = None;
    for line in text.lines() {
        let line = line.trim_end();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        let (nested, line) = match line.strip_prefix("> ") {
            Some(l) => (true, l),
            None => (false, line),
        };
        let (word, rest) = line.split_once(' ').unwrap_or((line, ""));
        if word == "page" {
            out.push((rest.to_owned(), Vec::new()));
            owner = None;
            continue;
        }
        let Some((_, items)) = out.last_mut() else {
            continue;
        };
        if word == "when" || word == "unless" {
            let (option, values) = split1(rest);
            pending_when = Some(Condition {
                option,
                negate: word == "unless",
                values: values.split('|').map(|v| v.replace('_', " ")).collect(),
            });
            continue;
        }
        let mut f = rest.splitn(2, ' ');
        let mut next = || f.next().unwrap_or("").to_owned();
        let item = match word {
            "heading" => Some(Item {
                id: String::new(),
                label: rest.to_owned(),
                kind: Kind::Heading,
                parent: None,
                when: None,
            }),
            "tab" => Some(Item {
                id: String::new(),
                label: rest.to_owned(),
                kind: Kind::Tab,
                parent: None,
                when: None,
            }),
            "color" => {
                let id = next();
                let (d, label) = split1(&next());
                Some(Item {
                    id,
                    label,
                    kind: Kind::Color(d),
                    parent: None,
                    when: None,
                })
            }
            "label" => {
                let id = next();
                let (t, label) = split1(&next());
                Some(Item {
                    id,
                    label,
                    kind: Kind::Label(t.replace('_', " ")),
                    parent: None,
                    when: None,
                })
            }
            "bool" => {
                let id = next();
                let (d, label) = split1(&next());
                Some(Item {
                    id,
                    label,
                    kind: Kind::Bool(d == "1"),
                    parent: None,
                    when: None,
                })
            }
            "int" => {
                let id = next();
                let (nums, label) = split_n(&next(), 3);
                let n = |i: usize| nums.get(i).and_then(|s| s.parse().ok()).unwrap_or(0);
                Some(Item {
                    id,
                    label,
                    kind: Kind::Int(n(0), n(1), n(2)),
                    parent: None,
                    when: None,
                })
            }
            "double" => {
                let id = next();
                let (nums, label) = split_n(&next(), 4);
                let n = |i: usize| nums.get(i).and_then(|s| s.parse().ok()).unwrap_or(0.0);
                Some(Item {
                    id,
                    label,
                    kind: Kind::Double(n(0), n(1), n(2), n(3)),
                    parent: None,
                    when: None,
                })
            }
            "catalog" => {
                let id = next();
                let (head, label) = split_n(&next(), 2);
                let d = if head[1] == "-" {
                    String::new()
                } else {
                    head[1].replace('_', " ")
                };
                Some(Item {
                    id,
                    label,
                    kind: Kind::Catalog(d, head[0].clone()),
                    parent: None,
                    when: None,
                })
            }
            "text" => {
                let id = next();
                let (d, label) = split1(&next());
                let d = if d == "-" {
                    String::new()
                } else {
                    d.replace('_', " ")
                };
                Some(Item {
                    id,
                    label,
                    kind: Kind::Text(d),
                    parent: None,
                    when: None,
                })
            }
            "choice" => {
                let id = next();
                let (d, label) = split1(&next());
                let d = if d == "-" {
                    String::new()
                } else {
                    d.replace('_', " ")
                };
                Some(Item {
                    id,
                    label,
                    kind: Kind::Choice(d, Vec::new()),
                    parent: None,
                    when: None,
                })
            }
            "item" => {
                if let Some(Item {
                    kind: Kind::Choice(_, list),
                    ..
                }) = items.last_mut()
                {
                    let (v, label) = split1(rest);
                    list.push(ChoiceItem {
                        value: v.replace('_', " "),
                        label,
                        only_when: None,
                    });
                }
                None
            }
            "itemif" => {
                if let Some(Item {
                    kind: Kind::Choice(_, list),
                    ..
                }) = items.last_mut()
                {
                    let (cond, rest) = split1(rest);
                    let (v, label) = split1(&rest);
                    let only_when = cond
                        .split_once('=')
                        .map(|(o, w)| (o.to_owned(), w.replace('_', " ")));
                    list.push(ChoiceItem {
                        value: v.replace('_', " "),
                        label,
                        only_when,
                    });
                }
                None
            }
            _ => None,
        };
        if let Some(mut i) = item {
            i.when = pending_when.take();
            if nested {
                i.parent.clone_from(&owner);
            } else if matches!(i.kind, Kind::Bool(_)) {
                owner = Some(i.id.clone());
            } else {
                owner = None;
            }
            items.push(i);
        }
    }
    out
}

fn split1(s: &str) -> (String, String) {
    let (a, b) = s.split_once(' ').unwrap_or((s, ""));
    (a.to_owned(), b.to_owned())
}

fn split_n(s: &str, n: usize) -> (Vec<String>, String) {
    let mut parts: Vec<&str> = s.splitn(n + 1, ' ').collect();
    let label = if parts.len() > n {
        parts.pop().unwrap_or("").to_owned()
    } else {
        String::new()
    };
    (parts.into_iter().map(str::to_owned).collect(), label)
}

/// Draws the page `items` with the stored values `values` (missing values show their
/// defaults). Returns whether anything changed.
pub fn draw(ui: &mut Ui, items: &[Item], values: &mut BTreeMap<String, Value>) -> bool {
    let mut changed = false;
    let tabs: Vec<&str> = items
        .iter()
        .filter(|i| i.kind == Kind::Tab)
        .map(|i| i.label.as_str())
        .collect();
    let tab_id = ui
        .scope_id()
        .with(("pref-tab", tabs.first().copied().unwrap_or("")));
    let mut chosen: usize = ui.ctx().data(|d| d.get_temp(tab_id)).unwrap_or(0);
    if !tabs.is_empty() {
        ui.horizontal(|ui| {
            for (i, t) in tabs.iter().enumerate() {
                if ui.selectable_label(i == chosen, *t).clicked() {
                    chosen = i;
                }
            }
        });
        ui.end_row();
        ui.ctx().data_mut(|d| d.insert_temp(tab_id, chosen));
    }
    let mut tab: Option<usize> = None;
    for item in items {
        if item.kind == Kind::Tab {
            tab = Some(tab.map_or(0, |t| t + 1));
            continue;
        }
        if tab.is_some_and(|t| t != chosen) || !shows(item, items, values) {
            continue;
        }
        if item.kind == Kind::Heading {
            ui.label(egui::RichText::new(&item.label).strong());
            ui.end_row();
            continue;
        }
        let current = values
            .get(&item.id)
            .cloned()
            .unwrap_or_else(|| item.default_value());
        let enabled = item
            .parent
            .as_deref()
            .is_none_or(|p| value_of(p, items, values).as_bool().unwrap_or(false));
        ui.label(&item.label);
        let new = ui
            .add_enabled_ui(enabled, |ui| match &item.kind {
                Kind::Bool(_) => {
                    let mut on = current.as_bool().unwrap_or(false);
                    ui.checkbox(&mut on, "").changed().then(|| json!(on))
                }
                Kind::Int(_, lo, hi) => {
                    let mut v = current.as_i64().unwrap_or(*lo);
                    ui.add(egui::DragValue::new(&mut v).range(*lo..=*hi))
                        .changed()
                        .then(|| json!(v))
                }
                Kind::Double(_, lo, hi, step) => {
                    let mut v = current.as_f64().unwrap_or(*lo);
                    ui.add(
                        egui::DragValue::new(&mut v)
                            .range(*lo..=*hi)
                            .speed(if *step > 0.0 { *step } else { 0.1 }),
                    )
                    .changed()
                    .then(|| json!(v))
                }
                Kind::Text(_) => {
                    let mut t = current.as_str().unwrap_or("").to_owned();
                    ui.text_edit_singleline(&mut t).changed().then(|| json!(t))
                }
                Kind::Choice(_, list) => {
                    let value = current.as_str().unwrap_or("").to_owned();
                    let offered: Vec<&ChoiceItem> = list
                        .iter()
                        .filter(|c| {
                            c.only_when.as_ref().is_none_or(|(o, w)| {
                                value_of(o, items, values).as_str() == Some(w.as_str())
                            })
                        })
                        .collect();
                    // A value matching no item shows the first item, as the product's lists do.
                    let shown = offered
                        .iter()
                        .find(|c| c.value == value)
                        .or_else(|| offered.first())
                        .map_or("", |c| c.label.as_str());
                    let mut picked = None;
                    egui::ComboBox::from_id_salt(("pref", &item.id))
                        .width(250.0)
                        .selected_text(shown)
                        .show_ui(ui, |ui| {
                            for c in &offered {
                                if ui.selectable_label(c.value == value, &c.label).clicked() {
                                    picked = Some(json!(c.value));
                                }
                            }
                        });
                    picked
                }
                Kind::Label(_) => {
                    ui.label(current.as_str().unwrap_or(""));
                    None
                }
                Kind::Catalog(_, list) => catalog_list(ui, &item.id, list, &current, items, values),
                Kind::Color(_) => {
                    let argb = u32::from_str_radix(current.as_str().unwrap_or(""), 16).unwrap_or(0);
                    let [a, r, g, b] = argb.to_be_bytes();
                    let mut c = [r, g, b, a];
                    ui.color_edit_button_srgba_unmultiplied(&mut c)
                        .changed()
                        .then(|| json!(format!("{:02X}{:02X}{:02X}{:02X}", c[3], c[0], c[1], c[2])))
                }
                Kind::Heading | Kind::Tab => None,
            })
            .inner;
        ui.end_row();
        if let Some(v) = new {
            if v == json!(false) && matches!(item.kind, Kind::Bool(_)) {
                // Turning a box off restores the options that belong to it.
                for child in items.iter().filter(|c| c.parent.as_ref() == Some(&item.id)) {
                    values.remove(&child.id);
                }
            }
            values.insert(item.id.clone(), v);
            changed = true;
        }
    }
    changed
}

/// The material-library list `list` of option `id`: categories list the library's
/// categories; names list the entries of the category option beside them (all entries
/// while it is empty), storing the asset id. Returns the newly picked value.
fn catalog_list(
    ui: &mut Ui,
    id: &str,
    list: &str,
    current: &Value,
    items: &[Item],
    values: &BTreeMap<String, Value>,
) -> Option<Value> {
    let libs = crate::materials::libraries();
    let (entries, category_option) = if list.starts_with("material") {
        (&libs.materials, "PhysicalMaterialCategoryID")
    } else {
        (&libs.appearances, "VisualMaterialCategoryID")
    };
    let value = current.as_str().unwrap_or("").to_owned();
    // Only the Fusion libraries ship with the application; another library lists nothing.
    let library = value_of(
        if list.starts_with("material") {
            "PhysicalMaterialLibraryID"
        } else {
            "VisualMaterialLibraryID"
        },
        items,
        values,
    );
    let shipped = matches!(
        library.as_str(),
        Some(crate::materials::MATERIAL_LIBRARY | crate::materials::APPEARANCE_LIBRARY)
    );
    let offered: Vec<(String, String)> = if !shipped {
        Vec::new()
    } else if list.ends_with("category") {
        crate::materials::categories(entries)
            .into_iter()
            .map(|c| (c.to_owned(), c.to_owned()))
            .collect()
    } else {
        let category = value_of(category_option, items, values)
            .as_str()
            .unwrap_or("")
            .to_owned();
        entries
            .iter()
            .filter(|e| category.is_empty() || e.category == category)
            .map(|e| (e.id.clone(), e.name.clone()))
            .collect()
    };
    let shown = offered
        .iter()
        .find(|(v, _)| *v == value)
        .map_or(value.as_str(), |(_, l)| l.as_str());
    let mut picked = None;
    egui::ComboBox::from_id_salt(("pref", id))
        .width(250.0)
        .selected_text(shown)
        .show_ui(ui, |ui| {
            egui::ScrollArea::vertical()
                .max_height(300.0)
                .show(ui, |ui| {
                    for (v, l) in &offered {
                        if ui.selectable_label(*v == value, l).clicked() {
                            picked = Some(json!(v));
                        }
                    }
                });
        });
    picked
}

/// The stored value of the page option `id`, or its default.
fn value_of(id: &str, items: &[Item], values: &BTreeMap<String, Value>) -> Value {
    values.get(id).cloned().unwrap_or_else(|| {
        items
            .iter()
            .find(|i| i.id == id)
            .map_or(Value::Null, Item::default_value)
    })
}

/// Whether `item` shows under its condition.
fn shows(item: &Item, items: &[Item], values: &BTreeMap<String, Value>) -> bool {
    item.when.as_ref().is_none_or(|c| {
        let v = value_of(&c.option, items, values);
        let text = match &v {
            Value::String(s) => s.clone(),
            Value::Bool(b) => if *b { "1" } else { "0" }.to_owned(),
            other => other.to_string(),
        };
        c.values.contains(&text) != c.negate
    })
}

/// Resets the options of `items` to their defaults.
pub fn restore(items: &[Item], values: &mut BTreeMap<String, Value>) {
    for i in items {
        values.remove(&i.id);
    }
}
