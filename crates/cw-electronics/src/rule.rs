//! Design rules as objects: the rule kinds the rule command names, a rule's
//! identity, priority, flags and scopes, how a rule decides whether it applies to
//! one object or to a pair, and the targets of the delete-rule command.
//!
//! # Rule kinds
//!
//! The rule command names a rule by a kind keyword ([`RuleKind::from_keyword`]): at
//! least three characters, lower-cased, matched as the start of the first keyword
//! in alphabetical order that begins with them. `all` is a keyword too but names no
//! single kind. Each kind has a display name ([`RuleKind::name`]).
//!
//! # Matching
//!
//! A rule between two objects tries the pair in the given order first: the first
//! object must suit the rule's first side and its first scope, the second the
//! second side and second scope. When that fails it tries the pair the other way
//! round. A rule about one object tests only the first side and first scope. Every
//! object tested must also pass the rule's net-class scope when the rule is a
//! two-object rule that has one. An absent object passes its scopes.

use crate::scope::{ScopeContext, ScopeObject, Term, scope_holds};

/// A rule kind as the rule command names it.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct RuleKind(pub i32);

/// The kind keywords in the order they are searched, with the kind each names.
const KIND_KEYWORDS: [(&str, i32); 17] = [
    ("acuteangle", 8),
    ("airwire", 9),
    ("all", 0xffff),
    ("copper", 0),
    ("dimension", 3),
    ("distdrill", 4),
    ("drillsize", 6),
    ("keepout", 1),
    ("matchedlengths", 12),
    ("restrict", 5),
    ("smallgap", 10),
    ("soldermask", 2),
    ("stopmask", 2),
    ("teardrop", 14),
    ("viarestrict", 13),
    ("width", 7),
    ("wirestub", 11),
];

/// The display names of the kinds, by number.
const KIND_NAMES: [&str; 18] = [
    "Copper Clearance",
    "Keepout Clearance",
    "Solder-Mask Clearance",
    "Dimension Clearance",
    "Drill Distance",
    "Restrict Clearance",
    "Minimum Drill Size",
    "Minimum Copper Width",
    "Acute Angle",
    "Air-Wire",
    "Small Gap",
    "Wire Stub",
    "Matched Lengths",
    "Via Restrict Clearance",
    "Teardrop",
    "Annular Ring",
    "Solder Mask",
    "Stencil",
];

impl RuleKind {
    /// Every kind, the `all` keyword's value.
    pub const ALL: Self = Self(0xffff);
    /// The kind that exists only as its built-in instance.
    pub const SMALL_GAP: Self = Self(10);

    /// The kind a keyword names: `None` for text shorter than three characters or
    /// beginning no keyword; [`RuleKind::ALL`] for `all`.
    #[must_use]
    pub fn from_keyword(text: &str) -> Option<Self> {
        if text.encode_utf16().count() < 3 {
            return None;
        }
        let lower = text.to_lowercase();
        KIND_KEYWORDS
            .iter()
            .find(|(k, _)| k.starts_with(lower.as_str()))
            .map(|&(_, n)| Self(n))
    }

    /// The display name; empty for a number that names no kind.
    #[must_use]
    pub fn name(self) -> &'static str {
        usize::try_from(self.0)
            .ok()
            .and_then(|i| KIND_NAMES.get(i))
            .copied()
            .unwrap_or("")
    }

    /// Whether the kind exists only as its built-in instance.
    #[must_use]
    pub fn builtin_only(self) -> bool {
        self == Self::SMALL_GAP
    }
}

/// Messages of the rule command.
pub mod messages {
    /// A kind keyword that names no kind.
    pub const INVALID_KIND: &str = "Invalid rule type abbreviated string.";
    /// Adding a rule of no single kind.
    pub const UNDEFINED_KIND: &str = "Undefined rule type is not allwed when adding new rule.";
}

/// Why a rule cannot be added.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RuleError(pub String);

/// The kind a new rule may be added as: refuses a keyword that names no kind, the
/// `all` keyword, and the built-in-only kind (naming it).
pub fn kind_to_add(keyword: &str) -> Result<RuleKind, RuleError> {
    match RuleKind::from_keyword(keyword) {
        None => Err(RuleError(messages::INVALID_KIND.to_owned())),
        Some(k) if k.builtin_only() => Err(RuleError(
            crate::rules::messages::BUILTIN_ONLY_ADD.replace("%1", k.name()),
        )),
        Some(RuleKind::ALL) => Err(RuleError(messages::UNDEFINED_KIND.to_owned())),
        Some(k) => Ok(k),
    }
}

/// What the delete-rule command removes.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum DeleteTarget {
    /// Every rule.
    All,
    /// The first rule.
    First,
    /// The last rule.
    Last,
    /// The rule of this priority.
    Priority(i32),
    /// The rule of this name, as given.
    Name(String),
}

/// Reads a delete-rule target: empty (after trimming) is refused; `ALL`, `FIRST`
/// and `LAST` are matched like kind keywords (three characters at least, upper-cased,
/// the start of a keyword); then a whole number, spaces around it allowed, is a
/// priority; anything else is a rule name.
pub fn parse_delete_target(text: &str) -> Result<DeleteTarget, RuleError> {
    if text.trim().is_empty() {
        return Err(RuleError(crate::rules::messages::INVALID_DELETE.to_owned()));
    }
    if text.encode_utf16().count() >= 3 {
        let upper = text.to_uppercase();
        for (k, t) in [
            ("ALL", DeleteTarget::All),
            ("FIRST", DeleteTarget::First),
            ("LAST", DeleteTarget::Last),
        ] {
            if k.starts_with(upper.as_str()) {
                return Ok(t);
            }
        }
    }
    Ok(match text.trim().parse::<i32>() {
        Ok(n) => DeleteTarget::Priority(n),
        Err(_) => DeleteTarget::Name(text.to_owned()),
    })
}

/// A rule's sides: which objects each side of the rule accepts.
pub trait RuleSides {
    /// Whether the rule's first side accepts the object.
    fn accepts_first(&self, obj: Option<&ScopeObject>) -> bool;
    /// Whether the rule's second side accepts the object.
    fn accepts_second(&self, obj: Option<&ScopeObject>) -> bool;
}

/// A design rule.
#[derive(Clone, Debug, PartialEq)]
pub struct Rule {
    /// The identity, unique among the rules made in one session.
    pub id: i32,
    /// The kind.
    pub kind: RuleKind,
    /// The name.
    pub name: String,
    /// The priority, -1 before one is given.
    pub priority: i32,
    /// The option bits ([`crate::rules::RuleOption`]); a new rule is enabled.
    pub options: u32,
    /// Whether the rule is about one object.
    pub unary: bool,
    /// The first scope.
    pub scope1: Option<Vec<Term>>,
    /// The second scope.
    pub scope2: Option<Vec<Term>>,
    /// The net-class scope.
    pub class_scope: Option<Vec<Term>>,
}

/// The next rule identity.
static NEXT_RULE_ID: std::sync::atomic::AtomicI32 = std::sync::atomic::AtomicI32::new(0);

impl Rule {
    /// A new rule of a kind: the next identity, no name, priority -1, enabled, no
    /// scopes.
    #[must_use]
    pub fn new(kind: RuleKind, unary: bool) -> Self {
        let id = NEXT_RULE_ID.fetch_add(1, std::sync::atomic::Ordering::Relaxed) + 1;
        Self {
            id,
            kind,
            name: String::new(),
            priority: -1,
            options: 1,
            unary,
            scope1: None,
            scope2: None,
            class_scope: None,
        }
    }

    fn class_ok(&self, obj: &ScopeObject, ctx: &ScopeContext) -> bool {
        match &self.class_scope {
            Some(s) if !self.unary => scope_holds(s, obj, ctx),
            _ => true,
        }
    }

    fn side_ok(
        &self,
        scope: Option<&Vec<Term>>,
        obj: Option<&ScopeObject>,
        ctx: &ScopeContext,
    ) -> bool {
        match obj {
            None => true,
            Some(o) => self.class_ok(o, ctx) && scope.is_none_or(|s| scope_holds(s, o, ctx)),
        }
    }

    /// Whether the rule applies to one object, testing the first side too when
    /// `check_side` is set.
    pub fn applies_to(
        &self,
        sides: &impl RuleSides,
        obj: Option<&ScopeObject>,
        check_side: bool,
        ctx: &ScopeContext,
    ) -> bool {
        (!check_side || sides.accepts_first(obj)) && self.side_ok(self.scope1.as_ref(), obj, ctx)
    }

    /// Whether the rule applies to a pair: `Some(false)` when it applies in the given
    /// order, `Some(true)` when only the other way round, `None` when not at all.
    pub fn applies_to_pair(
        &self,
        sides: &impl RuleSides,
        a: Option<&ScopeObject>,
        b: Option<&ScopeObject>,
        ctx: &ScopeContext,
    ) -> Option<bool> {
        let fits = |x, y| {
            sides.accepts_first(x)
                && self.side_ok(self.scope1.as_ref(), x, ctx)
                && sides.accepts_second(y)
                && self.side_ok(self.scope2.as_ref(), y, ctx)
        };
        if fits(a, b) {
            Some(false)
        } else if fits(b, a) {
            Some(true)
        } else {
            None
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scope::{ObjectKind, parse_scope};

    #[test]
    fn kind_keywords_match_their_start_in_alphabetical_order() {
        assert_eq!(RuleKind::from_keyword("air"), Some(RuleKind(9)));
        assert_eq!(RuleKind::from_keyword("ACU"), Some(RuleKind(8)));
        assert_eq!(RuleKind::from_keyword("all"), Some(RuleKind::ALL));
        assert_eq!(RuleKind::from_keyword("sol"), Some(RuleKind(2)));
        assert_eq!(RuleKind::from_keyword("sto"), Some(RuleKind(2)));
        assert_eq!(RuleKind::from_keyword("wi"), None);
        assert_eq!(RuleKind::from_keyword("wid"), Some(RuleKind(7)));
        assert_eq!(RuleKind::from_keyword("wir"), Some(RuleKind(11)));
        assert_eq!(RuleKind::from_keyword("copperx"), None);
        assert_eq!(RuleKind(17).name(), "Stencil");
        assert_eq!(RuleKind(18).name(), "");
    }

    #[test]
    fn adding_refuses_unknown_all_and_builtin_only_kinds() {
        assert_eq!(kind_to_add("cop"), Ok(RuleKind(0)));
        assert_eq!(kind_to_add("zzz").unwrap_err().0, messages::INVALID_KIND);
        assert_eq!(kind_to_add("all").unwrap_err().0, messages::UNDEFINED_KIND);
        assert_eq!(
            kind_to_add("smallgap").unwrap_err().0,
            "Unable to add 'Small Gap' rule, only the built-in instance is allowed."
        );
    }

    #[test]
    fn delete_targets_are_keywords_then_numbers_then_names() {
        assert!(parse_delete_target("  ").is_err());
        assert_eq!(parse_delete_target("fir"), Ok(DeleteTarget::First));
        assert_eq!(parse_delete_target("LAS"), Ok(DeleteTarget::Last));
        assert_eq!(parse_delete_target("all"), Ok(DeleteTarget::All));
        // Two characters are too few for a keyword, so this is a name.
        assert_eq!(
            parse_delete_target("fi"),
            Ok(DeleteTarget::Name("fi".into()))
        );
        // A space in front stops the keyword but not the number.
        assert_eq!(
            parse_delete_target(" fir"),
            Ok(DeleteTarget::Name(" fir".into()))
        );
        assert_eq!(parse_delete_target(" 3 "), Ok(DeleteTarget::Priority(3)));
        assert_eq!(parse_delete_target("-2"), Ok(DeleteTarget::Priority(-2)));
        assert_eq!(
            parse_delete_target("firsts"),
            Ok(DeleteTarget::Name("firsts".into()))
        );
    }

    struct Sides;
    impl RuleSides for Sides {
        fn accepts_first(&self, obj: Option<&ScopeObject>) -> bool {
            obj.is_some_and(|o| o.kind == ObjectKind::Via)
        }
        fn accepts_second(&self, obj: Option<&ScopeObject>) -> bool {
            obj.is_some()
        }
    }

    fn obj(kind: ObjectKind, class: i32) -> ScopeObject {
        ScopeObject {
            kind,
            object_type: 0,
            layer: Some(1),
            on_layers: vec![1],
            span: None,
            signal: Some(("S".into(), class)),
            element: None,
            element_attribute: None,
            via: None,
            ringless_layers: Vec::new(),
            bounds: (0, 0, 0, 0),
        }
    }

    #[test]
    fn pairs_are_tried_in_order_then_reversed() {
        let ctx = ScopeContext {
            classes: vec![0, 1, 2],
            has_document: true,
            ..ScopeContext::default()
        };
        let mut r = Rule::new(RuleKind(0), false);
        let via = obj(ObjectKind::Via, 1);
        let pad = obj(ObjectKind::Pad, 2);
        assert_eq!(
            r.applies_to_pair(&Sides, Some(&via), Some(&pad), &ctx),
            Some(false)
        );
        assert_eq!(
            r.applies_to_pair(&Sides, Some(&pad), Some(&via), &ctx),
            Some(true)
        );
        assert_eq!(
            r.applies_to_pair(&Sides, Some(&pad), Some(&pad), &ctx),
            None
        );
        // The net-class scope applies to both objects of a two-object rule.
        r.class_scope = parse_scope("class=1");
        assert_eq!(
            r.applies_to_pair(&Sides, Some(&via), Some(&pad), &ctx),
            None
        );
        // ... but not to a one-object rule.
        r.unary = true;
        assert!(r.applies_to(&Sides, Some(&pad), false, &ctx));
        assert!(!r.applies_to(&Sides, Some(&pad), true, &ctx));
        r.scope1 = parse_scope("is_via");
        assert!(!r.applies_to(&Sides, Some(&pad), false, &ctx));
        assert!(r.applies_to(&Sides, None, false, &ctx));
    }

    #[test]
    fn new_rules_take_rising_identities_and_start_enabled() {
        let a = Rule::new(RuleKind(0), true);
        let b = Rule::new(RuleKind(0), true);
        assert!(b.id > a.id);
        assert_eq!(a.priority, -1);
        assert_eq!(a.options, 1);
    }
}
