//! The list controls every list query reads from its arguments: `offset`, `limit`,
//! `sortBy`, `sortOrder`, `filterProperty` and the range bounds, checked in that order,
//! and the filter, sort and paging they drive.
//!
//! Each query names the properties it can filter and sort on in its own registry. A
//! `sortBy` or `filterProperty` outside that registry leaves the list unsorted or
//! unfiltered; it is not an error.

use serde_json::Value;

/// The default page size.
pub const DEFAULT_LIMIT: i32 = 100;
/// The largest page a caller may ask for.
pub const MAX_LIMIT: i32 = 10_000;
/// The longest `sortBy`, `sortOrder` or `filterProperty` string accepted.
const MAX_STRING_LENGTH: usize = 100;

/// A property a list can be filtered or sorted on.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Property {
    /// No property, or a name that is not one of the others.
    None,
    /// `length`.
    Length,
    /// `area`.
    Area,
    /// `volume`.
    Volume,
    /// `index`.
    Index,
    /// `timelineIndex`.
    TimelineIndex,
}

impl Property {
    /// Reads a property name. The match is exact and case-sensitive; any other text is
    /// [`Property::None`].
    #[must_use]
    pub fn from_name(name: &str) -> Self {
        match name {
            "length" => Self::Length,
            "area" => Self::Area,
            "volume" => Self::Volume,
            "index" => Self::Index,
            "timelineIndex" => Self::TimelineIndex,
            _ => Self::None,
        }
    }
}

/// The list controls read from a query's arguments.
#[derive(Debug, Clone, PartialEq)]
pub struct FilterOptions {
    /// Items skipped before the page; default 0.
    pub offset: i32,
    /// The page size; default 100.
    pub limit: i32,
    /// The property sorted on.
    pub sort_by: Property,
    /// Sort largest first.
    pub descending: bool,
    /// The property the range bounds apply to.
    pub filter_property: Property,
    /// The inclusive lower bound.
    pub min: Option<f64>,
    /// The inclusive upper bound.
    pub max: Option<f64>,
}

impl Default for FilterOptions {
    fn default() -> Self {
        Self {
            offset: 0,
            limit: DEFAULT_LIMIT,
            sort_by: Property::None,
            descending: false,
            filter_property: Property::None,
            min: None,
            max: None,
        }
    }
}

/// The range bounds in the order they are read, each with the slot it fills and the
/// property it implies. A later key overwrites an earlier one's slot; the implied
/// property only applies when no filter property is set yet.
const RANGE_KEYS: [(&str, bool, Property); 8] = [
    ("minValue", true, Property::None),
    ("maxValue", false, Property::None),
    ("minArea", true, Property::Area),
    ("maxArea", false, Property::Area),
    ("minVolume", true, Property::Volume),
    ("maxVolume", false, Property::Volume),
    ("minLength", true, Property::Length),
    ("maxLength", false, Property::Length),
];

fn integer(args: &Value, key: &str, min: i32, max: i32) -> Result<i32, String> {
    let value = &args[key];
    // Integers only; the value is taken as a 32-bit integer before the range check.
    let read = if let Some(v) = value.as_i64() {
        v as i32
    } else if let Some(v) = value.as_u64() {
        v as i32
    } else {
        return Err(format!("'{key}' has to be a whole number"));
    };
    if read < min || read > max {
        return Err(format!(
            "'{key}' is {read}, outside the allowed range {min} to {max}"
        ));
    }
    Ok(read)
}

fn string<'a>(args: &'a Value, key: &str) -> Result<&'a str, String> {
    let Some(text) = args[key].as_str() else {
        return Err(format!("'{key}' has to be text"));
    };
    if text.is_empty() {
        return Err(format!("'{key}' may not be empty"));
    }
    if text.len() > MAX_STRING_LENGTH {
        return Err(format!(
            "'{key}' is {} characters long; at most {MAX_STRING_LENGTH} are allowed",
            text.len()
        ));
    }
    Ok(text)
}

fn number(args: &Value, key: &str) -> Result<f64, String> {
    args[key]
        .as_f64()
        .ok_or_else(|| format!("'{key}' has to be a number"))
}

impl FilterOptions {
    /// Reads and checks the list controls. The first failing check is reported.
    ///
    /// # Errors
    /// A control of the wrong type or outside its range, a `sortOrder` other than
    /// `ascending` or `descending` in any case, or a minimum above the maximum.
    pub fn from_args(args: &Value) -> Result<Self, String> {
        let mut options = Self::default();
        let has = |key: &str| args.get(key).is_some();
        if has("offset") {
            options.offset = integer(args, "offset", 0, i32::MAX)?;
        }
        if has("limit") {
            options.limit = integer(args, "limit", 1, MAX_LIMIT)?;
        }
        if has("sortBy") {
            options.sort_by = Property::from_name(string(args, "sortBy")?);
        }
        if has("sortOrder") {
            let text = string(args, "sortOrder")?;
            if !text.is_ascii() {
                return Err("'sortOrder' may only hold ASCII characters".to_owned());
            }
            match text.to_ascii_lowercase().as_str() {
                "ascending" => options.descending = false,
                "descending" => options.descending = true,
                _ => {
                    return Err(format!(
                        "'sortOrder' is {text}; it has to be ascending or descending"
                    ));
                }
            }
        }
        if has("filterProperty") {
            options.filter_property = Property::from_name(string(args, "filterProperty")?);
        }
        for (key, is_min, implied) in RANGE_KEYS {
            if !has(key) {
                continue;
            }
            let value = number(args, key)?;
            if is_min {
                options.min = Some(value);
            } else {
                options.max = Some(value);
            }
            if implied != Property::None && options.filter_property == Property::None {
                options.filter_property = implied;
            }
        }
        if let (Some(min), Some(max)) = (options.min, options.max)
            && min > max
        {
            return Err("the minimum is greater than the maximum".to_owned());
        }
        Ok(options)
    }

    /// Whether a value passes the range bounds.
    #[must_use]
    pub fn in_range(&self, value: f64) -> bool {
        self.min.is_none_or(|min| min <= value) && self.max.is_none_or(|max| value <= max)
    }

    /// The sort order's strict comparison of two property values: `a` goes before `b`
    /// when it is not on the wrong side of `b` and differs from it, so an incomparable
    /// value counts as going first.
    #[must_use]
    pub fn before(&self, a: f64, b: f64) -> bool {
        let wrong_side = if self.descending { a < b } else { b < a };
        !wrong_side && a != b
    }
}

/// A page of a filtered and sorted list.
#[derive(Debug, Clone, PartialEq)]
pub struct Page<T> {
    /// The items on the page.
    pub items: Vec<T>,
    /// The number of items after filtering, before paging.
    pub total: usize,
    /// The page's offset.
    pub offset: usize,
    /// The page's size limit.
    pub limit: usize,
    /// Items follow the page.
    pub has_more: bool,
    /// The list was paged because it was long and no paging was asked for.
    pub auto_paginated: bool,
    /// `limit` or `offset` was given.
    pub has_pagination: bool,
    /// One of `sortBy`, `sortOrder`, `filterProperty`, `minValue` or `maxValue` was
    /// given.
    pub has_filters: bool,
}

/// A list of at most this many items comes back whole when no list control is given;
/// a longer one is paged.
pub const AUTO_PAGE_THRESHOLD: usize = 500;
/// The page size of an automatically paged list.
pub const AUTO_PAGE_LIMIT: usize = 100;

/// How one query's list is paged.
#[derive(Debug, Clone, Copy)]
pub struct ListRules<'a> {
    /// The properties the query can filter and sort on.
    pub registry: &'a [Property],
    /// A list longer than this, asked for without `limit` or `offset`, is paged
    /// automatically.
    pub auto_page_threshold: usize,
    /// Keys beyond the shared ones that also count as filters.
    pub filter_keys: &'a [&'a str],
}

/// The feature query's rules: paged on `timelineIndex`, automatically past 500.
pub const FEATURE_RULES: ListRules<'static> = ListRules {
    registry: &[Property::TimelineIndex],
    auto_page_threshold: AUTO_PAGE_THRESHOLD,
    filter_keys: &[],
};
/// The face list's rules: filtered and sorted on `area`, never paged automatically.
pub const FACE_RULES: ListRules<'static> = ListRules {
    registry: &[Property::Area],
    auto_page_threshold: usize::MAX,
    filter_keys: &["minArea", "maxArea"],
};
/// The edge list's rules: filtered and sorted on `length`, never paged automatically.
pub const EDGE_RULES: ListRules<'static> = ListRules {
    registry: &[Property::Length],
    auto_page_threshold: usize::MAX,
    filter_keys: &["minLength", "maxLength"],
};
/// The body list's rules: filtered and sorted on `volume`, never paged automatically.
pub const BODY_RULES: ListRules<'static> = ListRules {
    registry: &[Property::Volume],
    auto_page_threshold: usize::MAX,
    filter_keys: &["minVolume", "maxVolume"],
};

/// Filters, sorts and pages `items` by `rules`; `value` reads an item's value for a
/// property in the rules' registry.
///
/// # Errors
/// The list controls fail [`FilterOptions::from_args`].
pub fn filter_and_paginate<T>(
    mut items: Vec<T>,
    args: &Value,
    rules: ListRules<'_>,
    value: impl Fn(Property, &T) -> f64,
) -> Result<Page<T>, String> {
    let has = |key: &str| args.get(key).is_some();
    let has_pagination = has("limit") || has("offset");
    let has_filters = [
        "sortBy",
        "sortOrder",
        "filterProperty",
        "minValue",
        "maxValue",
    ]
    .iter()
    .chain(rules.filter_keys)
    .any(|key| has(key));
    let registry = rules.registry;
    let threshold = rules.auto_page_threshold;
    if items.len() <= threshold && !has_pagination && !has_filters {
        let total = items.len();
        return Ok(Page {
            items,
            total,
            offset: 0,
            limit: total,
            has_more: false,
            auto_paginated: false,
            has_pagination,
            has_filters,
        });
    }
    let options = FilterOptions::from_args(args)?;
    let filter = options.filter_property;
    if filter != Property::None && registry.contains(&filter) {
        items.retain(|item| options.in_range(value(filter, item)));
    }
    let sort = options.sort_by;
    if sort != Property::None && registry.contains(&sort) {
        crate::stl_sort::sort(&mut items, |a, b| {
            options.before(value(sort, a), value(sort, b))
        });
    }
    let total = items.len();
    let (offset, limit, auto_paginated) = if has_pagination {
        (options.offset as usize, options.limit as usize, false)
    } else if total <= threshold {
        (0, total, false)
    } else {
        (0, AUTO_PAGE_LIMIT, true)
    };
    let start = offset.min(total);
    let end = start.saturating_add(limit).min(total);
    let items: Vec<T> = items.drain(start..end).collect();
    Ok(Page {
        items,
        total,
        offset,
        limit,
        has_more: end < total,
        auto_paginated,
        has_pagination,
        has_filters,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    fn index_of(_: Property, item: &i64) -> f64 {
        *item as f64
    }

    #[test]
    fn controls_are_checked_in_order_and_out_of_range_values_fail() {
        assert!(FilterOptions::from_args(&json!({"limit": 99_999})).is_err());
        assert!(FilterOptions::from_args(&json!({"limit": 0})).is_err());
        assert!(FilterOptions::from_args(&json!({"offset": -1})).is_err());
        assert!(FilterOptions::from_args(&json!({"limit": 5.0})).is_err());
        let both = FilterOptions::from_args(&json!({"offset": -1, "limit": 0})).unwrap_err();
        assert!(both.contains("offset"));
        assert!(FilterOptions::from_args(&json!({"minValue": 3, "maxValue": 1})).is_err());
        assert!(FilterOptions::from_args(&json!({"sortOrder": "desc"})).is_err());
        let options = FilterOptions::from_args(&json!({"sortOrder": "DESCENDING"})).unwrap();
        assert!(options.descending);
    }

    #[test]
    fn a_range_key_implies_its_property_only_when_none_is_set() {
        let options = FilterOptions::from_args(&json!({"minArea": 1})).unwrap();
        assert_eq!(options.filter_property, Property::Area);
        let options =
            FilterOptions::from_args(&json!({"filterProperty": "length", "minArea": 1})).unwrap();
        assert_eq!(options.filter_property, Property::Length);
        // minValue implies nothing; later keys overwrite the same bound.
        let options = FilterOptions::from_args(&json!({"minValue": 1, "minVolume": 4})).unwrap();
        assert_eq!(options.min, Some(4.0));
        assert_eq!(options.filter_property, Property::Volume);
    }

    #[test]
    fn short_lists_without_controls_come_back_whole_and_long_ones_auto_page() {
        let page = filter_and_paginate(
            (0..500).collect::<Vec<i64>>(),
            &json!({}),
            FEATURE_RULES,
            index_of,
        )
        .unwrap();
        assert_eq!((page.items.len(), page.auto_paginated), (500, false));
        let page = filter_and_paginate(
            (0..501).collect::<Vec<i64>>(),
            &json!({}),
            FEATURE_RULES,
            index_of,
        )
        .unwrap();
        assert_eq!(
            (page.items.len(), page.limit, page.auto_paginated),
            (100, 100, true)
        );
        assert!(page.has_more);
        // A filter key alone keeps the whole short list in one page.
        let page = filter_and_paginate(
            (0..10).collect::<Vec<i64>>(),
            &json!({"sortBy": "timelineIndex", "sortOrder": "descending"}),
            FEATURE_RULES,
            index_of,
        )
        .unwrap();
        assert_eq!(page.items[0], 9);
        assert_eq!(
            (page.limit, page.auto_paginated, page.has_filters),
            (10, false, true)
        );
    }

    #[test]
    fn properties_outside_the_registry_neither_filter_nor_sort() {
        let page = filter_and_paginate(
            vec![3_i64, 1, 2],
            &json!({"sortBy": "area", "filterProperty": "area", "minValue": 10}),
            FEATURE_RULES,
            index_of,
        )
        .unwrap();
        assert_eq!(page.items, [3, 1, 2]);
        let page = filter_and_paginate(
            vec![3_i64, 1, 2],
            &json!({"filterProperty": "timelineIndex", "minValue": 2, "limit": 1, "offset": 1}),
            FEATURE_RULES,
            index_of,
        )
        .unwrap();
        assert_eq!(
            (page.items.clone(), page.total, page.has_more),
            (vec![2], 2, false)
        );
    }
}
