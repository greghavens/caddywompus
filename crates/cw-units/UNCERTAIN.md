# Unconfirmed behavior in cw-units

Each item below records the most plausible choice where Fusion's exact behavior is not fully
confirmed, what the decoded reference establishes, and what remains open. Items are marked:

- **resolved** — the decoded reference matches the port; the test is a normal test.
- **open** — the port's choice stands until a differential run confirms it; the test carries
  `#[ignore = "needs differential confirmation"]` and states what to compare. A few open items
  record a settled divergence (the reference's behavior is decoded and differs from the port).

Each item is also tracked in the private consolidated registry under its `cw-units` section.

## Parameter unit system

1. **Spellings of seven units.** OPEN, pinned: `unconfirmed_unit_spellings`. The circular mil
   (`circularmil` / `cmil`), the nautical mile (`nauticalmile` / `nmi`), the ounce mass
   (`ouncemass`), the ton-force (`tonforce`) and the spelled-out names of the degree Fahrenheit
   (`fahrenheit`), the horsepower (`horsepower`) and the steradian (`steradian`); also the degree
   sign `°` as an alternative spelling of the degree. Decoded reference: corroborated only by a
   GNU substitution map (registry: cw-units r1 fix relocation); its scope of application is not
   decoded. Isolated in `simple::names` and the `°` row of `parse::SPELLINGS`.
2. **Which units accept magnitude prefixes.** OPEN, pinned: `magnitude_prefix_support_set`.
   SI-style units accept them (metre, gram, second, ampere, kelvin, mole, candela, radian,
   steradian, litre, pascal, newton, joule, watt, volt, ohm, coulomb, farad, siemens, weber,
   tesla, henry, hertz, lumen, lux); inch, foot, degree, bar and the other non-SI units do not.
   Decoded mechanism: `onSupportsMagnitude` is a per-class virtual hosted by export thunks that
   also host unrelated methods (thunk addresses in the registry), so the per-class true/false
   split is not readable from the export table. The expectation is SI-style units only, which is the set below; the exact split
   is an open question in the decoded reference. Isolated in the `supports_magnitude` column of
   `simple::SIMPLE_UNITS`.
3. **Prefix spelling combinations.** OPEN, pinned: `case_plural_and_juxtaposition_rules` (shared
   with item 4). A short prefix goes with a symbol (`mm`), a long prefix with a spelled-out name
   (`millimeter`); units whose name equals their symbol take either. Decoded reference: there is
   NO binding rule between a prefix form (long/short) and a unit form (name/symbol) — the search
   matches the complete input first, then feeds leading characters into the prefix table one at a
   time with the residual matched against the name/abbreviation/symbol/alternative tables,
   retrying the full input when the prefix lookup fails, and returns the scaled result otherwise
   (step order in the registry). So `kilom` (long prefix + symbol) and `kmeter` (short prefix + name) parse
   in the reference; the port rejects them via `parse::prefix_combination_allowed` — a settled
   divergence recorded by the pin. Micro has no short form of its own (its short slot repeats
   `micro`), so `microm` parses and is the canonical text of a micrometre, while `um` and `µm` do
   not parse — confirmed by the decoded prefix table. Isolated in
   `parse::prefix_combination_allowed`.
4. **Case, plurals and juxtaposed units.** OPEN, pinned: `case_plural_and_juxtaposition_rules`
   (shared with item 3). Unit names are case-sensitive, plurals (`inches`) are rejected, and two
   units side by side without an operator (`N m`) are rejected. Decoded contract: the main search
   is exact (no plural removal); juxtaposition fails at grammar level; a second fallback
   uppercases the whole spelling via a locale facet (registry), where a second distinct match
   fails as ambiguous and a unique match fails if the unit supports magnitudes. So the reference parses
   `INCH` and `FT` (units without magnitudes) but not `MM`; the port is fully case-sensitive
   (`parse::UNIT_NAMES_CASE_SENSITIVE`). The `MM`, `inches` and `N m` assertions are confirmed;
   the `kilom` assertion records the item 3 divergence. Isolated in
   `parse::UNIT_NAMES_CASE_SENSITIVE`, `parse::ACCEPTS_PLURALS` and the grammar in `parse.rs`.
5. **Canonical unit text spacing.** OPEN, pinned (narrowed):
   `canonical_spacing_matches_format_units`.
   `formatUnits` output uses ` * ` between factors, ` / ` before the denominator and parentheses
   around a denominator with several factors; an empty numerator prints `1 / s`; numerator and
   denominator factors of the same unit do not cancel (item 8). The ` * ` / ` / ` spacing, the
   `^n` power form with the exponent omitted when 1, and the recorded outputs (`cm^3 / s`,
   `m^3 / s`, `mm / s`, `in^2`, `m / s^2`) are confirmed by recorded runs (the reconstruction
   routine's step order is in the registry); the recorded outputs are asserted by the normal test
   `canonical_spacing_recorded_format_units_outputs` and `canonical_unit_text`. Unrecorded: the
   paren form `kg / (m * s)` and the empty-numerator form `1 / s` — what the pin keeps. Isolated in `complex::CANONICAL_MULTIPLY`,
   `complex::CANONICAL_DIVIDE` and `complex::write_canonical`.
6. **Temperature offsets in compound units.** RESOLVED. The offset of Celsius and Fahrenheit
   applies only when the numerator is a single factor to the first power and the denominator is
   empty; inside a compound (`C/s`) it acts as a difference. Decoded mechanism: the offset path
   is taken exactly under that condition; otherwise the conversion is a product chain of the
   no-offset factors starting at 1.0, then scaled by the value (operation order and power
   expansion in the registry) — no cancelling, and offset units are unprefixed. The port's `complex::offset_applies` is equivalent. Test
   `temperature_offset_in_compound_units` is a normal test.
7. **Independent dimensions.** OPEN, pinned: `independent_dimensions`. Plane angle, solid angle,
   currency, percentage and pieces are dimensions of their own (so `%` is not compatible with a
   plain number) — confirmed: they are separate unit types in the decoded class list (registry). The
   exposure value's quantity assignment is NOT confirmed (its class entry shows conversion 1.0 /
   offset 0 only, and its symbol sits next to cd in the spelling pool — pool layout in the
   registry); the port groups it with luminous intensity. Isolated in `dims::Quantity::dimensions`.
8. **Factor arithmetic of prefixed and powered units.** RESOLVED. A unit's base factor is the
   product of its conversion value raised to its power times the prefix factor (formula in the
   registry); the expression factor is a chain starting at 1.0 that multiplies numerator factors
   and divides denominator factors in written order (power expansion in the registry), without
   cancelling equal factors first (so an extreme unit such as `km^127/km^127` overflows to a NaN factor). The
   internal length unit is the centimetre, so 1 mm is bit-identical to 0.1 internal units.
   Isolated in `ComplexUnit::conversion_factor`; test `prefixed_factor_rounding` is a normal test.
9. **Default display preferences.** OPEN, pinned: `default_display_preferences_match_fusion`.
   General precision 3, angular precision 1, minimum precision 0, trailing and leading zeros
   shown, scientific notation off (precision 3, above 6 whole digits, below 4 zero decimals),
   full-stop decimal point, decimal degrees, decimal feet and inches, abbreviations on, symbols
   off. Decoded reference: the field list and the 0..9 precision range are confirmed, but no
   default values are recorded anywhere — the preferences header is an API wrapper only and the
   option-group defaults were not dumped. Isolated in `DisplaySettings::default`.
10. **Angles in `formatInternalValue`.** RESOLVED. With a unit string the call forces the general
    precision to 7 with trailing zeros hidden (an empty unit string prints the bare number with
    17 significant digits). Only the general, trailing-minimum and minimum fields of a copy of
    the settings are replaced (field list in the registry), so angle values keep the user's
    angular precision here. Isolated in `display::format_internal_value`; test
    `format_internal_value_angle_precision_matches_fusion` is a normal test.
11. **Scientific display.** OPEN, pinned: `scientific_layout_matches_fusion`. Thresholds (more
    whole digits than the "above" setting, or a value below `10^-below`) and the layout
    `1.235E+06`. The threshold FIELDS are confirmed, but the units-manager scientific display is
    a different engine from the decoded number formatter and its layout was never recorded.
    Isolated in `display::uses_scientific` and `display.rs::write_number`.
12. **Degree-minute-second, fractional and architectural layouts.** OPEN, pinned:
    `degree_minute_second_layout_matches_fusion` and
    `fractional_and_architectural_layout_matches_fusion`. `45° 30' 15.0"`, `1 1/2 in` and
    `5' 3 1/2"`, with the fraction denominator `2^precision`. The formatter roles are confirmed,
    but the exact rounding and the architectural/fractional denominators are an open question in
    the decoded reference. Isolated in `display::fraction_denominator` and the `write_dms` /
    `write_fractional` / `write_architectural` helpers. With `showUnits` false the
    degree-minute-second and architectural marks are kept (they are part of the value's
    layout); non-finite values skip these layouts and print as plain numbers.
13. **Explicit precision and angles in `formatValue`.** RESOLVED. An explicit `precision`
    replaces only the general, trailing-minimum and minimum fields of a copy of the display
    settings (field list in the registry); angle values are shown with the angular precision, so the explicit precision does
    not reach them (recorded proof: `formatValue` of pi/4 "deg" with general precision 4 and
    angular precision 1 gives `45.0 deg`, not `45.000 deg`). Precision is clamped to 9,
    minimum precision to 8, and -1 means "use the preference". Isolated in
    `display::EXPLICIT_PRECISION_APPLIES_TO_ANGLES`; test
    `explicit_precision_on_angles_matches_fusion` is a normal test.
14. **Unit display symbols.** RESOLVED. With symbols on, the inch shows `"` and the degree `°`,
    written without a space after the value. Isolated in `display::unit_display_symbol` and
    `display::unit_text_is_attached`; covered by
    `default_length_units_follow_display_preferences`.

## Material-property unit engine

15. **Converter tags of the carbon-per-energy units.** RESOLVED. The per-MWh, per-thousand-BTU
    and per-million-BTU units of both the kgCO2e and tCO2e variants (six units,
    0x4d002/004/005/007/009/00a) carry the tag 2,2,-2,0,0,0,0 — mass times energy — and do not
    convert to the four per-kWh and per-BTU units (0x4d001/003/006/008) with tag -2,0,2,0,0,0,0;
    conversion succeeds only between equal converter tags, so 0x4d005 → 0x4d001 fails with code
    4. The unit catalog is the authority (the prose section of the decoded reference says
    "five" but names the six categories — an internal inconsistency). Test
    `carbon_per_energy_tags_match_fusion` is a
    normal test; `carbon_per_energy_conversion_partition` covers all pairs.
16. **Symbols known only by catalog key.** OPEN, pinned: `missing_symbol_text_display`. 36 units
    have en-US symbols with a descriptive qualifier whose exact text is not built in: the
    reference shows the en-US translation of the catalog key (install-time lookup and the
    eS-prefix alias convention are in the registry). Four catalog keys have no en-US text at
    all (mil_sweden_norway kind 3 of 0x2036, degree_sym kind 2 of 0x8002, torr_sym kind 2 of
    0x21015, k_omega_one_char kind 3 of 0x26002 — native key names in the registry); the
    reference's display for these four is unconfirmed. This port displays and parses a
    crate-owned identifier for each key (vocabulary in the registry). Isolated in `material::SymText::{Key,
    Untranslated}`; the per-instance overrides (`set_symbol_formatting_string`,
    `set_symbol_parsing_string`) replace them.
17. **Kind-1 symbol display.** OPEN, pinned: `kind_one_symbol_display_matches_fusion`. When a
    unit has no default symbol, symbol kind 1 is used; for units whose catalog starts at kind 2
    this port displays the unit's global name. Decoded parse side: a bare number uses the default
    symbol else the kind-1 fallback (ID construction in the registry), and a symbol that does not
    implement the parse interface makes the parser return 1. The display fallback to the global
    name is not decoded. Isolated in `UnitsFormatter::format`.
18. **Number post-processing.** RESOLVED for the asserted case. After `printf`-style rendering:
    sign inclusion, exponent sign flags, exponent padding, digit grouping only for the `Number`
    format, native digit mapping (exact padding and grouping rules in the registry). The decoded defaults (precision 2, positive sign not included
    in the exponent, two-digit exponents allowed) fully determine `12345.678` → `1.23E04` in the
    Exponential format. The remaining sign and exponent edge cases are an open question in the
    decoded reference. Isolated in `material::number::{post_process, format_uses_grouping,
    minimum_exponent_digits}`; test `number_post_processing_matches_fusion` is a normal test.
19. **Fraction format and symbol patterns.** RESOLVED. Fractions use denominator `2^precision`
    (ties rounded up) and `whole num/den`; the feet-inch (`x′x″`, `x′–x″`, fractional forms),
    degree-minute-second (`x°x′x″`, `xdx′x″`) and bearing (`N x°x′x″ E`) layouts render as their
    pattern text shows. Isolated in `material/patterns.rs` and `UnitsFormatter::write_pattern`;
    covered by `pattern_formatting`.
20. **Value-symbol separator.** RESOLVED. One space between a formatted number and its symbol —
    confirmed by the decoded separator field and the recorded outputs (`0.5906 in`, `45.0 deg`,
    `15.00000000 mm`). The attached-symbol exception is item 14. Isolated in
    `material::formatter::VALUE_SYMBOL_SEPARATOR`.
21. **Parser details.** OPEN, pinned: `parse_edge_cases_match_fusion`. Ambiguous symbol texts
    (`″` for inch, arc second and second; `′` for foot, arc minute and minute; `g` for gram and
    grad) resolve to the unit whose dimension matches the target, else the first in table order;
    the stand-alone `°` is the degree; a negative or positive sign is only accepted at the start
    of the text; several `number unit` segments (feet-inch, degree-minute) are summed; leading
    and trailing whitespace is ignored; empty text fails. Confirmed: empty text fails with the
    parse error; a bare number uses the default symbol else the kind-1 fallback (ordering in the
    registry); ambiguous symbols resolve dimension-driven. Unconfirmed: the first-in-table-order fallback,
    sign-at-start-only, segment summing and whitespace trim. Isolated in
    `UnitsFormatter::{longest_unit, lookup_exact, tokenize}` and `evaluate`. For a bare number,
    an explicitly set default symbol must be a parse symbol (catalog text or override), while the
    kind-1 fallback is taken to stand for the unit itself and always parses
    (`UnitsFormatter::parse_core`).
22. **Generic and linear converter factors.** RESOLVED. A factor between a plain converter and an
    offset converter (kelvin and Celsius) is not available. Isolated in `Converter::factor_to`;
    covered by `tests/material.rs::factors`.
23. **Locale.** RESOLVED. Only en-US symbol texts are built in, so every locale name uses them —
    a scope decision: the decoded reference changes only the symbol strings by locale (via three
    translators; registry); the punctuation, sign and group-separator defaults are fixed
    constructor values regardless of the locale name. Surveyor bearings are formatted (item 19)
    but not parsed: the parser's feed list covers digits, `e`/`E`, separators and signs, and unit
    symbol parse strings, but not bearing text (full feed list in the registry), which the port
    agrees with.