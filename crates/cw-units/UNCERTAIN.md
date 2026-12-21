# Unconfirmed behavior in cw-units

Each item below is the most plausible choice where Fusion's exact behavior is not yet confirmed.
Every choice is isolated behind one named constant or function, and each has a test marked
`#[ignore = "needs differential confirmation"]` that states what to compare against Fusion.

## Parameter unit system

1. **Spellings of seven units.** The circular mil (`circularmil` / `cmil`), the nautical mile
   (`nauticalmile` / `nmi`), the ounce mass (`ouncemass`), the ton-force (`tonforce`) and the
   spelled-out names of the degree Fahrenheit (`fahrenheit`), the horsepower (`horsepower`)
   and the steradian (`steradian`); also the degree sign `°` as an alternative spelling of the
   degree. Isolated in `simple::names` and the `°` row of `parse::SPELLINGS`; test
   `tests/uncertain.rs::unconfirmed_unit_spellings`.
2. **Which units accept magnitude prefixes.** SI-style units accept them (metre, gram, second,
   ampere, kelvin, mole, candela, radian, steradian, litre, pascal, newton, joule, watt, volt,
   ohm, coulomb, farad, siemens, weber, tesla, henry, hertz, lumen, lux); inch, foot, degree, bar
   and the other non-SI units do not. Isolated in the `supports_magnitude` column of
   `simple::SIMPLE_UNITS`; test `magnitude_prefix_support_set`.
3. **Prefix spelling combinations.** A short prefix goes with a symbol (`mm`), a long prefix
   with a spelled-out name (`millimeter`); units whose name equals their symbol take either.
   Micro has no short form of its own (its short slot repeats `micro`), so `microm` parses
   and is the canonical text of a micrometre, while `um` and `µm` do not parse. Isolated in
   `parse::prefix_combination_allowed`; test `case_plural_and_juxtaposition_rules`.
4. **Case, plurals and juxtaposed units.** Unit names are case-sensitive, plurals (`inches`)
   are rejected, and two units side by side without an operator (`N m`) are rejected.
   Isolated in `parse::UNIT_NAMES_CASE_SENSITIVE`, `parse::ACCEPTS_PLURALS` and the grammar in
   `parse.rs`; same test as item 3.
5. **Canonical unit text spacing.** `formatUnits` output uses ` * ` between factors, ` / `
   before the denominator, parentheses around a denominator with several factors and `1 / s`
   for an empty numerator; numerator and denominator factors of the same unit do not cancel.
   Isolated in `complex::CANONICAL_MULTIPLY`, `complex::CANONICAL_DIVIDE` and
   `complex::write_canonical`; test `canonical_spacing_matches_format_units`.
6. **Temperature offsets in compound units.** The offset of Celsius and Fahrenheit applies only
   when the unit is a lone unprefixed unit to the first power; inside a compound (`C/s`) it acts
   as a difference. Isolated in `complex::offset_applies`; test
   `temperature_offset_in_compound_units`.
7. **Independent dimensions.** Plane angle, solid angle, currency, percentage and pieces are
   dimensions of their own (so `%` is not compatible with a plain number), and the exposure
   value is grouped with luminous intensity. Isolated in `dims::Quantity::dimensions`; test
   `independent_dimensions`.
8. **Factor arithmetic of prefixed and powered units.** A factor is `conversion * prefix`
   raised to its power by repeated multiplication, numerator factors multiplied in and
   denominator factors divided out in written order, without cancelling equal factors first
   (so an extreme unit such as `km^127/km^127` overflows to a NaN factor). Isolated in
   `ComplexUnit::conversion_factor`; test `prefixed_factor_rounding`.
9. **Default display preferences.** General precision 3, angular precision 1, minimum
   precision 0, trailing and leading zeros shown, scientific notation off (precision 3, above 6
   whole digits, below 4 zero decimals), full-stop decimal point, decimal degrees, decimal feet
   and inches, abbreviations on, symbols off. Isolated in `DisplaySettings::default`; test
   `tests/display.rs::default_display_preferences_match_fusion`.
10. **Angles in `formatInternalValue`.** With a unit string the call forces the general
    precision to 7 with trailing zeros hidden (an empty unit string prints the bare number with
    17 significant digits). Only the general precision is forced, so angle values keep the
    user's angular precision here. Isolated in `display::format_internal_value`; test
    `tests/display.rs::format_internal_value_angle_precision_matches_fusion`.
11. **Scientific display.** Thresholds (more whole digits than the "above" setting, or a value
    below `10^-below`) and the layout `1.235E+06`. Isolated in `display::uses_scientific` and
    `display.rs::write_number`; test `scientific_layout_matches_fusion`.
12. **Degree-minute-second, fractional and architectural layouts.** `45° 30' 15.0"`,
    `1 1/2 in` and `5' 3 1/2"`, with the fraction denominator `2^precision`. Isolated in
    `display::fraction_denominator` and the `write_dms` / `write_fractional` /
    `write_architectural` helpers; tests `degree_minute_second_layout_matches_fusion` and
    `fractional_and_architectural_layout_matches_fusion`. With `showUnits` false the
    degree-minute-second and architectural marks are kept (they are part of the value's
    layout); non-finite values skip these layouts and print as plain numbers.
13. **Explicit precision and angles in `formatValue`.** An explicit `precision` replaces the
    general precision of a copy of the display settings; angle values are shown with the
    angular precision, so the explicit precision does not reach them. Isolated in
    `display::EXPLICIT_PRECISION_APPLIES_TO_ANGLES`; test
    `tests/display.rs::explicit_precision_on_angles_matches_fusion`.
14. **Unit display symbols.** With symbols on, the inch shows `"` and the degree `°`, written
    without a space after the value. Isolated in `display::unit_display_symbol` and
    `display::unit_text_is_attached`; covered by `default_length_units_follow_display_preferences`.

## Material-property unit engine

15. **Converter tags of the carbon-per-energy units.** The per-MWh, per-thousand-BTU and
    per-million-BTU units (six units, judged from their factors) carry the tag of mass times
    energy and do not convert to the per-kWh and per-BTU units. Isolated in the generated table;
    test `tests/material.rs::carbon_per_energy_tags_match_fusion`.
16. **Symbols known only by catalog key.** 36 units have en-US symbols with a descriptive
    qualifier whose exact text is not built in, and four catalog keys have no en-US text; this
    port displays and parses the key itself. Isolated in `material::SymText::{Key,
    Untranslated}`; the per-instance overrides (`set_symbol_formatting_string`,
    `set_symbol_parsing_string`) replace them.
17. **Kind-1 symbol display.** When a unit has no default symbol, symbol kind 1 is used; for
    units whose catalog starts at kind 2 this port displays the unit's global name. Isolated in
    `UnitsFormatter::format`; test `kind_one_symbol_display_matches_fusion`.
18. **Number post-processing.** After `printf`-style rendering: sign inclusion, exponent sign
    flags, exponent padded to 2 digits (3 when two-digit exponents are not allowed), digit
    grouping only for the `Number` format (last group size repeats, 0 stops), native digit
    mapping. Isolated in `material::number::{post_process, format_uses_grouping,
    minimum_exponent_digits}`; test `number_post_processing_matches_fusion`.
19. **Fraction format and symbol patterns.** Fractions use denominator `2^precision` (ties
    rounded up) and `whole num/den`; the feet-inch (`x′x″`, `x′–x″`, fractional forms),
    degree-minute-second (`x°x′x″`, `xdx′x″`) and bearing (`N x°x′x″ E`) layouts render as their
    pattern text shows. Isolated in `material/patterns.rs` and `UnitsFormatter::write_pattern`;
    covered by `pattern_formatting`.
20. **Value-symbol separator.** One space between a formatted number and its symbol. Isolated in
    `material::formatter::VALUE_SYMBOL_SEPARATOR`.
21. **Parser details.** Ambiguous symbol texts (`″` for inch, arc second and second; `′` for foot,
    arc minute and minute; `g` for gram and grad) resolve to the unit whose dimension matches
    the target, else the first in table order; the stand-alone `°` is the degree; a negative or
    positive sign is only accepted at the start of the text; several `number unit` segments
    (feet-inch, degree-minute) are summed; leading and trailing whitespace is ignored; empty
    text fails.
    Isolated in `UnitsFormatter::{longest_unit, lookup_exact, tokenize}` and `evaluate`; test
    `parse_edge_cases_match_fusion`. For a bare number, an explicitly set default symbol must be
    a parse symbol (catalog text or override), while the kind-1 fallback is taken to stand for
    the unit itself and always parses (`UnitsFormatter::parse_core`).
22. **Generic and linear converter factors.** A factor between a plain converter and an offset
    converter (kelvin and Celsius) is not available. Isolated in `Converter::factor_to`;
    covered by `tests/material.rs::factors`.
23. **Locale.** Only en-US symbol texts are built in, so every locale name uses them; surveyor
    bearings are formatted but not parsed.
