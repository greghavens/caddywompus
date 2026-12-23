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

use crate::scope::{ScopeContext, ScopeObject, Term, class_scope, scope_holds};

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
    /// For a built-in rule, its built-in identity; a user rule has none.
    pub builtin: Option<u8>,
    /// The rule's main value: the minimum clearance, width or size, when it has
    /// one.
    pub value: Option<i32>,
    /// The preferred value of the clearance, size and width kinds; never left
    /// below the main value by an add or change.
    pub preferred: Option<i32>,
    /// The matched-lengths gap factor, a double as the original reads it from
    /// text.
    pub gap_factor: Option<f64>,
    /// The teardrop ratios, doubles: length and width for a pad or via, then
    /// length and width for a trace. The built-in teardrop rule of identity 24 keeps its
    /// ratios in the trace pair; every other teardrop rule in the first pair.
    pub teardrop: [Option<f64>; 4],
    /// The sizing of the annular ring, solder mask and stencil kinds.
    pub sizing: Option<Sizing>,
}

/// How an annular ring, solder mask or stencil rule sizes its result: either an
/// absolute length, or a fraction of the reference size clamped to a minimum and
/// maximum.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Sizing {
    /// How the size is given.
    pub parameter_type: SizingType,
    /// The absolute length.
    pub absolute: i32,
    /// The fraction of the reference size.
    pub percentage: f64,
    /// The smallest calculated length.
    pub minimum: i32,
    /// The largest calculated length.
    pub maximum: i32,
    /// Whether sizes are adjusted automatically.
    pub auto_resize: bool,
    /// Solder mask: whether vias are tented automatically.
    pub auto_tent: bool,
    /// Solder mask: vias with a drill up to this length are tented.
    pub tent_vias: Option<i32>,
    /// Inner annular rings: whether the inner ring follows the outer one.
    pub match_outer: Option<bool>,
    /// Non-functional pads: whether they are removed.
    pub remove_nf_pads: Option<bool>,
    /// Annular rings: which pads or vias the rule sizes.
    pub variant: Option<RingVariant>,
}

impl Sizing {
    /// The sizing a new rule of `kind` starts with, as the engine constructs it:
    /// an annular ring absolute 8 mil (a quarter of the drill, 8 to 20 mil when
    /// calculated); a solder mask of undefined type, all of the size clamped to
    /// 4 mil, tenting below 9 999 mil; a stencil of undefined type and no size.
    /// Other kinds have no sizing.
    #[must_use]
    pub fn for_kind(kind: RuleKind) -> Option<Self> {
        const MIL: i32 = 8128;
        Some(match kind.0 {
            15 => Self {
                absolute: 8 * MIL,
                percentage: 0.25,
                minimum: 8 * MIL,
                maximum: 20 * MIL,
                ..Self::default()
            },
            16 => Self {
                parameter_type: SizingType::Undefined,
                percentage: 1.0,
                minimum: 4 * MIL,
                maximum: 4 * MIL,
                tent_vias: Some(9_999 * MIL),
                ..Self::default()
            },
            17 => Self {
                parameter_type: SizingType::Undefined,
                ..Self::default()
            },
            _ => return None,
        })
    }
}

/// How a sizing rule gives its size, numbered as the engine numbers it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum SizingType {
    /// An absolute length.
    #[default]
    Absolute = 0,
    /// A fraction of the reference size, clamped.
    Calculated = 1,
    /// Neither (a solder mask or stencil rule never given a type). Ring sizing
    /// counts it as calculated; mask sizing as no size at all.
    Undefined = 2,
}

/// The pads or vias an annular ring rule sizes, numbered as the engine numbers
/// them.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RingVariant {
    /// Plated pads on the top layer.
    TopPthPad = 0,
    /// Plated pads on the bottom layer.
    BottomPthPad = 1,
    /// Plated pads on inner layers.
    InnerPthPad = 2,
    /// Non-functional pads.
    NonFunctionalPad = 3,
    /// Vias on the outer layers.
    OuterVia = 4,
    /// Vias on inner layers.
    InnerVia = 5,
    /// Micro vias on the outer layers.
    OuterMicroVia = 6,
    /// Micro vias on inner layers.
    InnerMicroVia = 7,
}

impl RingVariant {
    /// The variant a rule file keyword names.
    #[must_use]
    pub fn from_keyword(text: &str) -> Option<Self> {
        Some(match text {
            "top_pth_pad" => Self::TopPthPad,
            "bottom_pth_pad" => Self::BottomPthPad,
            "inner_pth_pad" => Self::InnerPthPad,
            "non_functional_pad" => Self::NonFunctionalPad,
            "outer_via" => Self::OuterVia,
            "inner_via" => Self::InnerVia,
            "outer_micro_via" => Self::OuterMicroVia,
            "inner_micro_via" => Self::InnerMicroVia,
            _ => return None,
        })
    }

    /// Whether the variant sizes inner-layer rings, the ones that ignore the pad's
    /// own diameter unless they match the outer ring.
    #[must_use]
    pub fn is_inner(self) -> bool {
        matches!(
            self,
            Self::InnerPthPad | Self::InnerVia | Self::InnerMicroVia
        )
    }
}

/// The built-in identity of the teardrop rule whose ratios are the trace pair.
pub const TRACE_TEARDROP_BUILTIN: u8 = 24;

/// The fields a change-rule command sets; `None` leaves a field as it is.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct RuleChange {
    /// A new name.
    pub name: Option<String>,
    /// A new main value; ignored by the kinds 8 to 11, and by the teardrop kind,
    /// which takes [`RuleChange::teardrop_length`] instead.
    pub value: Option<i32>,
    /// A new teardrop length ratio (teardrop kind only).
    pub teardrop_length: Option<f64>,
    /// A new preferred value: used by the kinds below 8 and kind 13, and only when
    /// it is not negative.
    pub preferred: Option<i32>,
    /// A new gap factor (matched-lengths kind only).
    pub gap_factor: Option<f64>,
    /// A new teardrop width ratio (teardrop kind only).
    pub teardrop_width: Option<f64>,
    /// Enable or disable.
    pub enabled: Option<bool>,
    /// A new first scope.
    pub scope1: Option<Vec<Term>>,
    /// A new second scope; used only by two-object kinds.
    pub scope2: Option<Vec<Term>>,
    /// Options to add; options are only ever added, never cleared, by a change.
    pub options: Option<u32>,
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
            builtin: None,
            value: None,
            preferred: None,
            gap_factor: None,
            teardrop: [None; 4],
            sizing: Sizing::for_kind(kind),
        }
    }

    fn teardrop_slot(&self, second: bool) -> usize {
        let trace = self.builtin == Some(TRACE_TEARDROP_BUILTIN);
        usize::from(second) + if trace { 2 } else { 0 }
    }

    /// Raises the preferred value to the main value when it is below it (an unset
    /// main value counts as 0); a negative main value leaves it as it is.
    pub fn clamp_preferred(&mut self) {
        if let Some(p) = self.preferred {
            let v = self.value.unwrap_or(0);
            if p < v && v >= 0 {
                self.preferred = Some(v);
            }
        }
    }

    /// Applies a change-rule command's fields in the original's order: name; main
    /// value (teardrop length ratio for the teardrop kind); preferred value, gap
    /// factor or teardrop width ratio; enabled flag; first scope; second scope;
    /// then the net-class scope option is derived from the scopes, the given options
    /// are added (never cleared), and the preferred value is kept from falling
    /// below the main value. A change never touches the priority: only the
    /// legacy-parameter path clears it.
    pub fn apply_change(&mut self, c: &RuleChange) {
        let k = self.kind.0;
        if let Some(n) = &c.name {
            self.name.clone_from(n);
        }
        if !(8..=11).contains(&k) {
            if k == 14 {
                if let Some(v) = c.teardrop_length {
                    let i = self.teardrop_slot(false);
                    self.teardrop[i] = Some(v);
                }
            } else if let Some(v) = c.value {
                self.value = Some(v);
            }
        }
        if k < 8 || k == 13 {
            if let Some(v) = c.preferred
                && v >= 0
            {
                self.preferred = Some(v);
            }
        } else if k == 12 {
            if let Some(g) = c.gap_factor {
                self.gap_factor = Some(g);
            }
        } else if k == 14
            && let Some(v) = c.teardrop_width
        {
            let i = self.teardrop_slot(true);
            self.teardrop[i] = Some(v);
        }
        if let Some(e) = c.enabled {
            if e {
                self.options |= 1;
            } else {
                self.options &= !1;
            }
        }
        if let Some(s) = &c.scope1 {
            self.scope1 = Some(s.clone());
        }
        if let Some(s) = &c.scope2
            && !self.kind.is_unary()
        {
            self.scope2 = Some(s.clone());
        }
        self.derive_class_options();
        if let Some(o) = c.options {
            self.options |= o;
        }
        self.clamp_preferred();
    }

    /// Sets or clears the net-class scope option from the scopes, as every add and
    /// change does once the scopes are in place.
    ///
    /// A one-object rule takes [`RuleOption::NET_CLASS_SCOPE`] (or
    /// [`RuleOption::NET_CLASSES_SCOPE`] when its first scope names more than one
    /// class) exactly when its first scope is a class scope. A two-object rule takes
    /// it exactly when both scopes are class scopes, the plural option when either
    /// names more than one class. Only the chosen option is set or cleared.
    ///
    /// [`RuleOption::NET_CLASS_SCOPE`]: crate::rules::RuleOption::NET_CLASS_SCOPE
    /// [`RuleOption::NET_CLASSES_SCOPE`]: crate::rules::RuleOption::NET_CLASSES_SCOPE
    pub fn derive_class_options(&mut self) {
        let one = self.scope1.as_deref().and_then(class_scope);
        let multi1 = one.as_ref().is_some_and(|v| v.len() > 1);
        let (on, multi) = if self.unary {
            (one.is_some(), multi1)
        } else {
            let two = self.scope2.as_deref().and_then(class_scope);
            let multi2 = two.as_ref().is_some_and(|v| v.len() > 1);
            (one.is_some() && two.is_some(), multi1 || multi2)
        };
        let bit = if multi { 0x40 } else { 0x20 };
        if on {
            self.options |= bit;
        } else {
            self.options &= !bit;
        }
    }

    /// Whether every term of the scopes the rule uses names something the design
    /// has: the first scope, and for a two-object rule the net-class scope and the
    /// second scope.
    #[must_use]
    pub fn is_valid(&self, ctx: &ScopeContext) -> bool {
        let ok = |s: &Option<Vec<Term>>| {
            s.as_ref()
                .is_none_or(|t| t.iter().all(|t| crate::scope::term_counts(t, ctx)))
        };
        (self.unary || ok(&self.class_scope))
            && ok(&self.scope1)
            && (self.unary || ok(&self.scope2))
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

impl RuleKind {
    /// Whether the kind's rules are about one object; the others are about pairs.
    #[must_use]
    pub fn is_unary(self) -> bool {
        (0..18).contains(&self.0) && (0x3dbc0u32 >> self.0) & 1 != 0
    }
}

/// The prefixes of generated rule names, by kind.
const NAME_PREFIXES: [&str; 18] = [
    "copper-clearance",
    "keepout-clearance",
    "solder-mask-clearance",
    "dimension-clearance",
    "drill-distance",
    "restrict-clearance",
    "minimum-drill-size",
    "minimum-copper-width",
    "acute-angle",
    "air-wire",
    "small-gap",
    "wire-stub",
    "matched-lengths",
    "via-restrict-clearance",
    "teardrop",
    "annular-ring",
    "solder-mask",
    "stencil",
];

impl RuleKind {
    /// The prefix of a generated rule name; `undefined-rule` for a number that
    /// names no kind.
    #[must_use]
    pub fn name_prefix(self) -> &'static str {
        usize::try_from(self.0)
            .ok()
            .and_then(|i| NAME_PREFIXES.get(i))
            .copied()
            .unwrap_or("undefined-rule")
    }
}

/// Where the add-rule command puts a new rule in its kind's list.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Placement {
    /// At this priority; a negative one puts the rule first without a priority.
    Priority(i32),
    /// First, at priority 0.
    First,
    /// After the last rule.
    Last,
    /// After the last rule, then the list is put in its automatic order
    /// ([`auto_order`]).
    Auto,
}

/// The automatic order of a kind's rules: whether `a` goes before `b`.
///
/// For the clearance, size and width kinds (numbers below 8, and 12 and 13) a
/// larger value goes first (an unset value counts as 0); on equal values, for every
/// kind but copper clearance, a rule without the same-signal option goes before
/// one with it. Then, for every kind, user rules go before built-in ones and lower
/// built-in identities first; then a rule without a first scope goes first, then
/// (for two-object kinds) one without a second scope; the remaining ties go to the
/// newer rule. The original breaks the scope and final ties by where the objects
/// sit in memory; the order in which they were made stands in for that here.
#[must_use]
pub fn auto_order(a: &Rule, b: &Rule) -> bool {
    use std::cmp::Ordering::{Equal, Greater, Less};
    let k = a.kind.0;
    if (0..8).contains(&k) || k == 12 || k == 13 {
        let (va, vb) = (a.value.unwrap_or(0), b.value.unwrap_or(0));
        if va != vb {
            return vb < va;
        }
        if k != 0 {
            let (sa, sb) = (a.options & 0x10 != 0, b.options & 0x10 != 0);
            if sa != sb {
                return !sa && sb;
            }
        }
    }
    let bi = |r: &Rule| r.builtin.map_or(-1, i16::from);
    match bi(a).cmp(&bi(b)) {
        Less => return true,
        Greater => return false,
        Equal => {}
    }
    let scope_key = |s: &Option<Vec<Term>>, r: &Rule| s.as_ref().map(|_| r.id);
    match scope_key(&a.scope1, a).cmp(&scope_key(&b.scope1, b)) {
        Less => return true,
        Greater => return false,
        Equal => {}
    }
    if !a.unary {
        match scope_key(&a.scope2, a).cmp(&scope_key(&b.scope2, b)) {
            Less => return true,
            Greater => return false,
            Equal => {}
        }
    }
    b.id < a.id
}

/// How a delete-rule command ended.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DeleteResult {
    /// At least one rule was deleted.
    Deleted,
    /// Only a built-in rule matched; built-in rules are never deleted.
    BuiltinOnly,
    /// Nothing matched.
    NothingMatched,
    /// No user rule has the priority.
    PriorityNotFound,
    /// No user rule has the name.
    NameNotFound,
}

/// The rules of a design, one ordered list per kind. A list's order is its
/// priority order: after a deletion the remaining rules are numbered 0, 1, 2, ...
#[derive(Clone, Debug, Default, PartialEq)]
pub struct RuleSet {
    lists: std::collections::BTreeMap<i32, Vec<Rule>>,
}

impl RuleSet {
    /// The rules of a kind, in priority order.
    #[must_use]
    pub fn rules(&self, kind: RuleKind) -> &[Rule] {
        self.lists.get(&kind.0).map_or(&[], Vec::as_slice)
    }

    /// The built-in rule with an identity, for changing it.
    pub fn builtin_mut(&mut self, id: u8) -> Option<&mut Rule> {
        self.lists
            .values_mut()
            .flatten()
            .find(|r| r.builtin == Some(id))
    }

    /// The built-in rule with an identity.
    #[must_use]
    pub fn builtin(&self, id: u8) -> Option<&Rule> {
        self.lists
            .values()
            .flatten()
            .find(|r| r.builtin == Some(id))
    }

    /// Appends a rule to its kind's list.
    pub fn push(&mut self, rule: Rule) {
        self.lists.entry(rule.kind.0).or_default().push(rule);
    }

    /// The rule with an identity, for changing it.
    pub fn by_id_mut(&mut self, id: i32) -> Option<&mut Rule> {
        self.lists.values_mut().flatten().find(|r| r.id == id)
    }

    /// The rule with an identity.
    #[must_use]
    pub fn by_id(&self, id: i32) -> Option<&Rule> {
        self.lists.values().flatten().find(|r| r.id == id)
    }

    /// Removes the rule with an identity; whether there was one.
    pub fn remove_id(&mut self, id: i32) -> bool {
        for list in self.lists.values_mut() {
            if let Some(i) = list.iter().position(|r| r.id == id) {
                list.remove(i);
                return true;
            }
        }
        false
    }

    /// Re-sorts a kind's list the way the original does after a change: when any
    /// rule has no priority the list goes into the automatic order, otherwise into
    /// priority order (both sorts stable); the list is then numbered 0, 1, 2, ...
    pub fn resort(&mut self, kind: RuleKind) {
        let Some(list) = self.lists.get_mut(&kind.0) else {
            return;
        };
        if list.is_empty() {
            return;
        }
        if list.iter().any(|r| r.priority < 0) {
            list.sort_by(|a, b| {
                if auto_order(a, b) {
                    std::cmp::Ordering::Less
                } else if auto_order(b, a) {
                    std::cmp::Ordering::Greater
                } else {
                    std::cmp::Ordering::Equal
                }
            });
        } else {
            list.sort_by_key(|r| r.priority);
        }
        for (i, r) in list.iter_mut().enumerate() {
            r.priority = i32::try_from(i).unwrap_or(i32::MAX);
        }
    }

    /// Adds a rule to its kind's list at a placement, naming it: a given non-empty
    /// name is used; otherwise a rule with a priority and no name is named after
    /// its kind and its priority plus one (`copper-clearance-3`). The list is then
    /// renumbered.
    pub fn add(&mut self, mut rule: Rule, placement: Placement, name: Option<&str>) {
        let given = rule.options;
        rule.derive_class_options();
        rule.options |= given;
        let list = self.lists.entry(rule.kind.0).or_default();
        let after_last = list.last().map_or(0, |r| r.priority + 1);
        let index = match placement {
            Placement::Priority(p) if p < 0 => 0,
            Placement::Priority(p) => {
                rule.priority = p;
                p
            }
            Placement::First => {
                rule.priority = 0;
                0
            }
            Placement::Last | Placement::Auto => {
                rule.priority = after_last;
                after_last
            }
        };
        match name {
            Some(n) if !n.is_empty() => rule.name = n.to_owned(),
            _ => {
                if rule.priority >= 0 && rule.name.is_empty() {
                    rule.name = format!("{}-{}", rule.kind.name_prefix(), rule.priority + 1);
                }
            }
        }
        rule.clamp_preferred();
        let index = usize::try_from(index).unwrap_or(0).min(list.len());
        list.insert(index, rule);
        if placement == Placement::Auto {
            // A stable insertion sort, as the original uses for short lists; the
            // order has no ties, so any stable sort gives the same list.
            list.sort_by(|a, b| {
                if auto_order(a, b) {
                    std::cmp::Ordering::Less
                } else if auto_order(b, a) {
                    std::cmp::Ordering::Greater
                } else {
                    std::cmp::Ordering::Equal
                }
            });
        }
        for (i, r) in list.iter_mut().enumerate() {
            r.priority = i32::try_from(i).unwrap_or(i32::MAX);
        }
    }

    /// The rule of a kind that applies to one object: the first rule in priority
    /// order that is enabled, valid and whose first scope (with its net-class
    /// scope) holds; the rule's sides are not consulted here.
    #[must_use]
    pub fn select_one(
        &self,
        kind: RuleKind,
        obj: &ScopeObject,
        ctx: &ScopeContext,
    ) -> Option<&Rule> {
        self.rules(kind).iter().find(|r| {
            r.options & 1 != 0 && r.is_valid(ctx) && r.side_ok(r.scope1.as_ref(), Some(obj), ctx)
        })
    }

    /// The rule of a kind that applies to a pair: the first rule in priority order
    /// that is enabled, valid, whose scopes hold for the pair in either order (the
    /// given order tried first), and that `accepts` the pair (the rule's own
    /// check of the two objects, made in the given order).
    pub fn select_pair(
        &self,
        kind: RuleKind,
        a: &ScopeObject,
        b: &ScopeObject,
        ctx: &ScopeContext,
        accepts: impl Fn(&Rule, &ScopeObject, &ScopeObject) -> bool,
    ) -> Option<&Rule> {
        self.rules(kind).iter().find(|r| {
            let fits = |x, y| {
                r.side_ok(r.scope1.as_ref(), Some(x), ctx)
                    && r.side_ok(r.scope2.as_ref(), Some(y), ctx)
            };
            r.options & 1 != 0 && r.is_valid(ctx) && (fits(a, b) || fits(b, a)) && accepts(r, a, b)
        })
    }

    /// Moves one rule of a kind (by its identity) as the change-rule command does
    /// when it changes a single rule's priority: an explicit priority (a negative
    /// one counts as 0), first (0), or last and automatic (the last rule's
    /// priority). The rules in between shift by one and the list is put in
    /// priority order; with the automatic placement the list is put in its
    /// automatic order and renumbered instead. Returns false when no rule of the
    /// kind has the identity.
    pub fn change_priority(&mut self, kind: RuleKind, id: i32, placement: Placement) -> bool {
        let Some(list) = self.lists.get_mut(&kind.0) else {
            return false;
        };
        let Some(at) = list.iter().position(|r| r.id == id) else {
            return false;
        };
        let last = list.last().map_or(0, |r| r.priority);
        let new = match placement {
            Placement::Priority(p) => p.max(0),
            Placement::First => 0,
            Placement::Last | Placement::Auto => last,
        };
        let old = list[at].priority;
        if new == old {
            return true;
        }
        if placement == Placement::Auto {
            list[at].priority = new;
            list.sort_by(|a, b| {
                if auto_order(a, b) {
                    std::cmp::Ordering::Less
                } else if auto_order(b, a) {
                    std::cmp::Ordering::Greater
                } else {
                    std::cmp::Ordering::Equal
                }
            });
            for (i, r) in list.iter_mut().enumerate() {
                r.priority = i32::try_from(i).unwrap_or(i32::MAX);
            }
            return true;
        }
        let (lo, hi, step) = if old < new {
            (old + 1, new, -1)
        } else {
            (new, old - 1, 1)
        };
        for r in list.iter_mut() {
            if r.id != id && (lo..=hi).contains(&r.priority) {
                r.priority += step;
            }
        }
        list[at].priority = new;
        list.sort_by_key(|r| r.priority);
        true
    }

    /// Deletes the user rules of a kind that `matches` selects. A rule that is kept
    /// but `blocks` reports the deletion as built-in-only. With nothing deleted the
    /// result is `blocks`'s report, else `NothingMatched`; with anything deleted the
    /// kind's list is renumbered.
    fn delete_where(
        &mut self,
        kind: RuleKind,
        matches: impl Fn(&Rule) -> bool,
        blocks: impl Fn(&Rule) -> bool,
    ) -> DeleteResult {
        let Some(list) = self.lists.get_mut(&kind.0) else {
            return DeleteResult::NothingMatched;
        };
        let mut status = DeleteResult::NothingMatched;
        let before = list.len();
        list.retain(|r| {
            let delete = r.builtin.is_none() && matches(r);
            if !delete && blocks(r) {
                status = DeleteResult::BuiltinOnly;
            }
            !delete
        });
        if list.len() == before {
            return status;
        }
        for (i, r) in list.iter_mut().enumerate() {
            r.priority = i32::try_from(i).unwrap_or(i32::MAX);
        }
        DeleteResult::Deleted
    }

    /// Deletes the user rule of a kind with a name (exact match).
    pub fn delete_by_name(&mut self, kind: RuleKind, name: &str) -> DeleteResult {
        match self.delete_where(kind, |r| r.name == name, |r| r.name == name) {
            DeleteResult::NothingMatched => DeleteResult::NameNotFound,
            r => r,
        }
    }

    /// Deletes the user rule of a kind with a priority.
    pub fn delete_by_priority(&mut self, kind: RuleKind, priority: i32) -> DeleteResult {
        match self.delete_where(kind, |r| r.priority == priority, |r| r.priority == priority) {
            DeleteResult::NothingMatched => DeleteResult::PriorityNotFound,
            r => r,
        }
    }

    /// Deletes every user rule of a kind.
    pub fn delete_kind(&mut self, kind: RuleKind) -> DeleteResult {
        self.delete_where(kind, |_| true, |_| false)
    }

    /// Deletes the first (or, with `last`, the last) user rule of a kind, by its
    /// priority; with no user rule, the priority looked for is -1.
    pub fn delete_end(&mut self, kind: RuleKind, last: bool) -> DeleteResult {
        let list = self.rules(kind);
        let pick = if last {
            list.iter().rev().find(|r| r.builtin.is_none())
        } else {
            list.iter().find(|r| r.builtin.is_none())
        };
        let p = pick.map_or(-1, |r| r.priority);
        self.delete_by_priority(kind, p)
    }

    /// Deletes every user rule of every kind; succeeds unless a kind reports a
    /// failure other than having nothing to delete.
    pub fn delete_all(&mut self) -> bool {
        let kinds: Vec<i32> = self.lists.keys().copied().collect();
        let mut ok = true;
        for k in kinds {
            let r = self.delete_kind(RuleKind(k));
            if !matches!(r, DeleteResult::Deleted | DeleteResult::NothingMatched) {
                ok = false;
            }
        }
        ok
    }

    /// Disables every rule that is no longer valid ([`Rule::is_valid`]); a rule is
    /// never enabled again here.
    pub fn update_validity(&mut self, ctx: &ScopeContext) {
        for r in self.lists.values_mut().flatten() {
            if !r.is_valid(ctx) {
                r.options &= !1;
            }
        }
    }

    /// Runs a delete-rule command for a kind and target.
    pub fn delete(&mut self, kind: RuleKind, target: &DeleteTarget) -> DeleteResult {
        match target {
            DeleteTarget::All => self.delete_kind(kind),
            DeleteTarget::First => self.delete_end(kind, false),
            DeleteTarget::Last => self.delete_end(kind, true),
            DeleteTarget::Priority(p) => self.delete_by_priority(kind, *p),
            DeleteTarget::Name(n) => self.delete_by_name(kind, n),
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

    fn named(kind: i32, name: &str, priority: i32, builtin: Option<u8>) -> Rule {
        let mut r = Rule::new(RuleKind(kind), RuleKind(kind).is_unary());
        r.name = name.into();
        r.priority = priority;
        r.builtin = builtin;
        r
    }

    #[test]
    fn unary_kinds_follow_the_fixed_set() {
        let unary: Vec<i32> = (0..18).filter(|&k| RuleKind(k).is_unary()).collect();
        assert_eq!(unary, vec![6, 7, 8, 9, 11, 12, 14, 15, 16, 17]);
        assert!(!RuleKind(18).is_unary());
    }

    #[test]
    fn deleting_spares_built_in_rules_and_renumbers() {
        let mut set = RuleSet::default();
        set.push(named(0, "base", 0, Some(0)));
        set.push(named(0, "a", 1, None));
        set.push(named(0, "b", 2, None));
        set.push(named(0, "c", 3, None));
        assert_eq!(
            set.delete_by_name(RuleKind(0), "base"),
            DeleteResult::BuiltinOnly
        );
        assert_eq!(
            set.delete_by_name(RuleKind(0), "zz"),
            DeleteResult::NameNotFound
        );
        assert_eq!(
            set.delete_by_priority(RuleKind(0), 9),
            DeleteResult::PriorityNotFound
        );
        assert_eq!(
            set.delete_by_priority(RuleKind(0), 0),
            DeleteResult::BuiltinOnly
        );
        assert_eq!(set.delete_end(RuleKind(0), false), DeleteResult::Deleted);
        let names: Vec<(&str, i32)> = set
            .rules(RuleKind(0))
            .iter()
            .map(|r| (r.name.as_str(), r.priority))
            .collect();
        assert_eq!(names, vec![("base", 0), ("b", 1), ("c", 2)]);
        assert_eq!(set.delete_end(RuleKind(0), true), DeleteResult::Deleted);
        assert_eq!(set.rules(RuleKind(0)).len(), 2);
        assert_eq!(set.delete_kind(RuleKind(0)), DeleteResult::Deleted);
        assert_eq!(set.rules(RuleKind(0)).len(), 1);
        // With only the built-in rule left, FIRST looks for priority -1.
        assert_eq!(
            set.delete_end(RuleKind(0), false),
            DeleteResult::PriorityNotFound
        );
        assert_eq!(set.delete_kind(RuleKind(0)), DeleteResult::NothingMatched);
        assert!(set.delete_all());
    }

    #[test]
    fn rules_naming_missing_things_are_disabled() {
        let ctx = ScopeContext {
            classes: vec![0, 1],
            has_document: true,
            ..ScopeContext::default()
        };
        let mut set = RuleSet::default();
        let mut a = named(0, "a", 0, None);
        a.scope2 = parse_scope("class=7");
        let mut b = named(6, "b", 0, None);
        b.scope2 = parse_scope("class=7");
        set.push(a);
        set.push(b);
        set.update_validity(&ctx);
        assert_eq!(set.rules(RuleKind(0))[0].options & 1, 0);
        // A one-object rule ignores its second scope.
        assert_eq!(set.rules(RuleKind(6))[0].options & 1, 1);
    }

    #[test]
    fn adding_places_and_names_rules() {
        let mut set = RuleSet::default();
        set.push(named(0, "base", 0, Some(0)));
        set.add(Rule::new(RuleKind(0), false), Placement::Last, None);
        set.add(Rule::new(RuleKind(0), false), Placement::First, None);
        set.add(
            Rule::new(RuleKind(0), false),
            Placement::Priority(1),
            Some("mine"),
        );
        set.add(Rule::new(RuleKind(0), false), Placement::Priority(-5), None);
        let got: Vec<(&str, i32)> = set
            .rules(RuleKind(0))
            .iter()
            .map(|r| (r.name.as_str(), r.priority))
            .collect();
        assert_eq!(
            got,
            vec![
                ("", 0),
                ("copper-clearance-1", 1),
                ("mine", 2),
                ("base", 3),
                ("copper-clearance-2", 4),
            ]
        );
        assert_eq!(RuleKind(99).name_prefix(), "undefined-rule");
    }

    #[test]
    fn automatic_order_puts_larger_values_and_user_rules_first() {
        let mut set = RuleSet::default();
        let mut base = named(5, "base", 0, Some(5));
        base.value = Some(100);
        set.push(base);
        let mut small = Rule::new(RuleKind(5), false);
        small.value = Some(50);
        set.add(small, Placement::Auto, Some("small"));
        let mut big = Rule::new(RuleKind(5), false);
        big.value = Some(200);
        set.add(big, Placement::Auto, Some("big"));
        let mut same = Rule::new(RuleKind(5), false);
        same.value = Some(100);
        set.add(same.clone(), Placement::Auto, Some("same"));
        let mut same_sig = same;
        same_sig.id += 1000;
        same_sig.options |= 0x10;
        set.add(same_sig, Placement::Auto, Some("same-signal"));
        let got: Vec<&str> = set
            .rules(RuleKind(5))
            .iter()
            .map(|r| r.name.as_str())
            .collect();
        assert_eq!(got, vec!["big", "same", "base", "same-signal", "small"]);
    }

    #[test]
    fn changing_a_priority_shifts_the_rules_between() {
        let mut set = RuleSet::default();
        for n in ["a", "b", "c", "d"] {
            set.add(Rule::new(RuleKind(0), false), Placement::Last, Some(n));
        }
        let id_of = |set: &RuleSet, n: &str| {
            set.rules(RuleKind(0))
                .iter()
                .find(|r| r.name == n)
                .unwrap()
                .id
        };
        let order = |set: &RuleSet| {
            set.rules(RuleKind(0))
                .iter()
                .map(|r| (r.name.clone(), r.priority))
                .collect::<Vec<_>>()
        };
        let a = id_of(&set, "a");
        assert!(set.change_priority(RuleKind(0), a, Placement::Priority(2)));
        assert_eq!(
            order(&set),
            vec![
                ("b".into(), 0),
                ("c".into(), 1),
                ("a".into(), 2),
                ("d".into(), 3)
            ]
        );
        let d = id_of(&set, "d");
        assert!(set.change_priority(RuleKind(0), d, Placement::First));
        assert_eq!(
            order(&set),
            vec![
                ("d".into(), 0),
                ("b".into(), 1),
                ("c".into(), 2),
                ("a".into(), 3)
            ]
        );
        assert!(set.change_priority(RuleKind(0), d, Placement::Last));
        assert_eq!(order(&set)[3].0, "d");
        assert!(!set.change_priority(RuleKind(0), -7, Placement::First));
    }

    #[test]
    fn selection_takes_the_first_enabled_valid_applying_rule() {
        let ctx = ScopeContext {
            classes: vec![0, 1, 2],
            has_document: true,
            ..ScopeContext::default()
        };
        let mut set = RuleSet::default();
        let mut off = Rule::new(RuleKind(0), false);
        off.options = 0;
        set.add(off, Placement::Last, Some("off"));
        let mut vias = Rule::new(RuleKind(0), false);
        vias.scope1 = parse_scope("is_via");
        set.add(vias, Placement::Last, Some("vias"));
        set.add(Rule::new(RuleKind(0), false), Placement::Last, Some("any"));
        let via = obj(ObjectKind::Via, 1);
        let pad = obj(ObjectKind::Pad, 2);
        let pick = |a, b| {
            set.select_pair(RuleKind(0), a, b, &ctx, |_, _, _| true)
                .map(|r| r.name.clone())
        };
        assert_eq!(pick(&pad, &via).as_deref(), Some("vias"));
        assert_eq!(pick(&pad, &pad).as_deref(), Some("any"));
        let none = set.select_pair(RuleKind(0), &pad, &via, &ctx, |_, _, _| false);
        assert!(none.is_none());
        let mut one = RuleSet::default();
        let mut w = Rule::new(RuleKind(7), true);
        w.scope1 = parse_scope("is_pad");
        one.add(w, Placement::Last, Some("pads"));
        assert!(one.select_one(RuleKind(7), &via, &ctx).is_none());
        assert_eq!(
            one.select_one(RuleKind(7), &pad, &ctx).unwrap().name,
            "pads"
        );
    }

    #[test]
    fn class_scope_options_follow_the_scopes() {
        let mut u = Rule::new(RuleKind(6), true);
        u.scope1 = parse_scope("class=2");
        u.derive_class_options();
        assert_eq!(u.options & 0x60, 0x20);
        u.scope1 = parse_scope("classes=1,2");
        u.derive_class_options();
        // Only the chosen (plural) option is touched; the singular one stays.
        assert_eq!(u.options & 0x60, 0x60);
        u.scope1 = parse_scope("class=2 && is_via");
        u.derive_class_options();
        assert_eq!(u.options & 0x60, 0x40);
        let mut b = Rule::new(RuleKind(0), false);
        b.scope1 = parse_scope("class=1");
        b.derive_class_options();
        assert_eq!(b.options & 0x60, 0);
        b.scope2 = parse_scope("classes=3,4");
        b.derive_class_options();
        assert_eq!(b.options & 0x60, 0x40);
    }

    #[test]
    fn a_change_keeps_the_priority_and_only_adds_options() {
        let mut r = Rule::new(RuleKind(0), false);
        r.priority = 4;
        r.options = 0x11;
        r.apply_change(&RuleChange {
            value: Some(10),
            options: Some(0x200),
            ..RuleChange::default()
        });
        assert_eq!((r.priority, r.value, r.options), (4, Some(10), 0x211));
        r.apply_change(&RuleChange {
            scope1: parse_scope("class=1"),
            scope2: parse_scope("class=2"),
            ..RuleChange::default()
        });
        assert_eq!(r.options & 0x20, 0x20);
    }

    #[test]
    fn changes_apply_only_where_the_kind_takes_them() {
        let mut r = Rule::new(RuleKind(9), true);
        r.apply_change(&RuleChange {
            name: Some("aw".into()),
            value: Some(5),
            preferred: Some(7),
            enabled: Some(false),
            scope2: parse_scope("is_via"),
            ..RuleChange::default()
        });
        assert_eq!(r.name, "aw");
        assert_eq!((r.value, r.preferred, r.options & 1), (None, None, 0));
        assert!(r.scope2.is_none());
        let mut c = Rule::new(RuleKind(0), false);
        c.apply_change(&RuleChange {
            preferred: Some(-1),
            ..RuleChange::default()
        });
        assert_eq!(c.preferred, None);
        c.apply_change(&RuleChange {
            value: Some(100),
            preferred: Some(30),
            scope2: parse_scope("is_via"),
            ..RuleChange::default()
        });
        // The preferred value is raised to the minimum.
        assert_eq!((c.value, c.preferred), (Some(100), Some(100)));
        assert!(c.scope2.is_some());
        let mut m = Rule::new(RuleKind(12), true);
        m.apply_change(&RuleChange {
            gap_factor: Some(1.5),
            preferred: Some(9),
            ..RuleChange::default()
        });
        assert_eq!((m.gap_factor, m.preferred), (Some(1.5), None));
        let mut t = Rule::new(RuleKind(14), true);
        let ratios = RuleChange {
            value: Some(4),
            teardrop_length: Some(2.0),
            teardrop_width: Some(0.5),
            ..RuleChange::default()
        };
        t.apply_change(&ratios);
        assert_eq!(t.teardrop, [Some(2.0), Some(0.5), None, None]);
        assert_eq!(t.value, None);
        let mut tt = Rule::new(RuleKind(14), true);
        tt.builtin = Some(TRACE_TEARDROP_BUILTIN);
        tt.apply_change(&ratios);
        assert_eq!(tt.teardrop, [None, None, Some(2.0), Some(0.5)]);
    }
}
