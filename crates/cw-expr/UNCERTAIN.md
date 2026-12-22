# Unconfirmed behavior in cw-expr

Each item below is the most plausible choice where Fusion's exact behavior is not yet confirmed.
Every choice is isolated behind one named constant or function (almost all in `src/policy.rs`),
and each has a test in `tests/uncertain.rs` marked
`#[ignore = "needs differential confirmation"]` that states what to compare against Fusion.

## Grammar

1. **Precedence of unary minus.** Highest first: unary minus, `^` (left-associative),
   `* / %`, `+ -`, comparisons (one left-associative level), `and`, `or`. So `-2^2` is 4.
   `policy::UNARY_MINUS_ABOVE_POWER`; test `precedence_of_unary_minus_and_power`.
   RESOLVED: in Fusion unary minus binds tighter than `^`, and `^` is left-associative, so
   `2^3^2` is `(2^3)^2` = 64 (recorded at registry r2 item 1). The model was flipped to the
   left fold (parser `pow`) and the test is active, asserting 64.
2. **Unary plus** is accepted and dropped. `policy::UNARY_PLUS_ACCEPTED`; test
   `unary_plus_is_rejected`.
   RESOLVED WITH DIVERGENCE: Fusion REJECTS a leading `+`: `+2` reports FailedToParse without
   the operator flag (recorded at registry r2 item 2). The model
   was flipped (`UNARY_PLUS_ACCEPTED = false`) and the test is active: cw rejects `+2` and `+ 2 + 3`.
   The error kinds diverge: cw reports IncompleteExpression (an operator without an operand),
   Fusion reports plain FailedToParse; the rejection itself matches.
3. **Comma** is neither an argument separator nor a decimal separator (syntax error).
   `policy::COMMA_ACCEPTED`; test `comma_is_rejected`.
   RESOLVED WITH DIVERGENCE: a lone comma is not part of Fusion's language (recorded at
   registry r2 item 3), so `max(1, 2)` fails to parse in Fusion too — that half of the pin is
   confirmed. But Fusion reads `,` as a decimal separator beside `.` inside a number, so `1,5`
   reads as 1.5 in Fusion while cw rejects it. The pin stands (cw rejects both); the divergence
   is the decimal-comma form.
4. **Percent sign versus modulo.** `%` right after a number with no operand after it is the
   percent unit (`50%`, `50% + 1`); otherwise it is the modulo operator. A signed operand
   does not count, so `7 % -3` is `7% - 3`, not a modulo by -3 (write `7 % (-3)`).
   `policy::percent_sign_is_unit`; test `percent_sign_versus_modulo`.
   RESOLVED WITH DIVERGENCE: in Fusion `%` is always the modulo operator and is never a unit
   (recorded in the private registry) — so the percent reading of `50%` is cw-specific.
   `50%` has no value in Fusion. `50% + 1` has the same no value with no error, not 50.
   `7 % 3` is a genuine modulo and matches. `7 % -3` is 7 modulo (−3) in Fusion. Confirmed: `7 % 3` = 1 and
   `7 % (-3)` = 1 on both sides. The pin stands (ignored); three of its five assertions
   diverge.
5. **Double quote versus text.** `"` after a number is the inch; anywhere else it starts quoted
   text. `policy::double_quote_is_inch`; test `double_quote_versus_text`.
   RESOLVED WITH DIVERGENCE: Fusion text is single-quoted: it opens and closes with `'`, and a
   backslash escapes inside it (recorded at registry r2 item 5). `"` is the inch only when it
   directly follows a number. A bare `"` does not start text in Fusion (its exact outcome is
   unconfirmed; see registry r2 item 5). The
   `'`-text half and the `5"`-inch half of the pin are confirmed; cw's bare-`"`-starts-text
   reading (lexer) diverges. The pin stands (ignored).
6. **Quantities side by side** (`1 ft 2 in`) add; each one after the first needs its own unit.
   `policy::JUXTAPOSED_QUANTITIES_ADD`; test `side_by_side_quantities`.
   RESOLVED WITH DIVERGENCE: Fusion has no juxtaposition rule (recorded at registry r2
   item 6). `1 ft 2 in` has no value in Fusion and reports no error; `1 ft 2` reports
   FailedToParse at the trailing `2` — that half matches cw. Fusion's mixed foot/inch form is
   the QUOTE form (`1' 2"`), not the spelled-out form. The pin stands (ignored); only the
   first assertion diverges (cw gives 14 in, Fusion gives no value).
7. **Escape character** is the backslash, inside quoted text (`\'`, `\"`, `\\`) and in
   curly-brace text (`\{`, `\}`, `\\`). `policy::ESCAPE_CHAR`; test `escape_character`.
   RESOLVED IN PART, PIN STANDS: the escape character is the backslash, confirmed. In
   single-quoted text Fusion maps `\'`→`'`, `\\`→`\`, `\n`→LF, `\t`→tab and drops the backslash of any other escape. In
   curly-brace LITERAL text there is no escape handling at all: `{` always ends the literal;
   only control characters are replaced; Fusion's curly-brace escapes exist only inside quoted
   strings within `{...}`: `\"` `\'` `\\` `\b` `\f` `\n` `\r` `\t` `\v` map to their
   characters, an unknown escape keeps both characters, a trailing backslash is an error.
   cw's `\{`/`\}`
   unescaping is therefore a port convenience, not Fusion behaviour; the curly-brace half of
   the pin diverges. Remaining observable check: the curly-brace escape half (whether
   Fusion's curly-brace literal-text handling matches cw's port convenience on observable
   inputs) stays a differential target.
8. **Parameter names** start with a letter or `_` and continue with letters, digits or `_`
   (Unicode letters allowed); keywords, function names, constants and every unit spelling,
   prefixed ones included (`mm`, `min`, `s`), are refused. `policy::is_name_start`,
   `policy::is_name_continue`, `params::is_valid_parameter_name`; test `parameter_name_rules`.
   RESOLVED: Fusion refuses a name that is not a single name or that is a unit spelling
   (result 2), a function name, a numeric constant or an existing parameter, each with its own
   result code (recorded at registry r2 item 8). `not` is a function name but `and`, `or`,
   `xor`, `true` and `false` are not refused, so Fusion admits `and`, `or`, `true` and
   `false` as names. A name may not start with punctuation, whitespace or a digit, and may not
   continue with punctuation or whitespace; digits are allowed after the first character, and
   `_` is allowed anywhere. So `_x1` is a valid name and every assertion of the pin is
   confirmed; the test is active. Two divergences remain: Fusion would also admit `°$µ"`
   inside a name, while cw allows only letters, digits and `_` (untested by the pin); and
   Fusion admits `and`/`or`/`true`/`false` as names, which cw refuses as keywords (the pin
   asserts cw's side).
9. **Number literals.** `.5`, `5.`, exponents (`1e3`, `1E-3`); an `E` not followed by digits
   starts a unit (`1Em` is one exametre). Lexer `scan_number`; test `number_literal_forms`.
   RESOLVED WITH DIVERGENCE: `.5`, `5.`, `1e3` and `1E-3` all match — Fusion accepts `.` (and
   `,`) as the fraction separator and `E`/`e` with an optional sign, but an exponent marker
   with no digits after it is an error (recorded at registry r2 item 9). `1Em` fails to parse
   in Fusion: it reports FailedToParse, not AbruptTermination. cw reads
   `1Em` as Num(1) + Name("Em") = 1 exametre = 1e20 internal cm (cw's internal length
   unit is cm). The pin stands (ignored).
10. **A unit power binds to the unit**: `10 mm^2` is ten square millimetres; `^` followed by an
    optionally signed whole number right after a unit is the unit's power. Parser
    `unit_power`; test `unit_power_binds_to_unit`.
    RESOLVED: the unit power binds to the unit — after a unit, `^` requires a bare positive
    whole number (a signed, non-integral or non-numeric exponent fails to parse), which raises
    the unit to that power.
    `10 mm^2` is ten square millimetres on both sides. The test is active. Unpinned quirk: a
    second `^` after a consumed exponent is trailing input that is silently ignored
    (`10 mm^2^2` is still ten square millimetres natively, where cw reports UnitMismatch).
11. **Standalone unit names** are operands worth one of the unit (`10 m / s`, `mm`). Compiler
    `resolve_name` (parameters are looked up first); test `standalone_units`.
    RESOLVED: a standalone unit name is a value worth one of the unit (the resolution order is
    recorded in the private registry), and the expression evaluates. `mm` alone is 1 mm and
    `10 m / s` is 10 m/s on both sides. The test is active.
12. **Syntax error kinds.** An operator without operand is an incomplete expression; text that
    ends inside parentheses, a call or a quote is an abrupt termination; a wrong argument count
    fails to parse at the function name; an unknown name followed by `(` fails to parse; a
    function name without `(` is an unknown parameter. Positions are character indexes.
    Parser `unexpected` / `missing_operand`; test `error_kinds_of_syntax_errors`.
    RESOLVED: the error kinds are confirmed. Empty text is ExpressionIsEmpty. An operator left
    without an operand at the end of the text is FailedToParse with the operator flag — cw's
    IncompleteExpression (`1 +`). Text ending inside parentheses or a call is
    AbruptTermination (`(1 + 2`); a stray token is FailedToParse without the flag (`1 2`).
    `pow(2)` and `Sin(1)` fail to parse, and a bare `sin` is InvalidVariable. The test is
    active.

## Functions and units

13. **Trigonometric argument unit.** A dimensionless argument is read in the document's angle
    unit (degrees). The hyperbolic functions are treated as trigonometric (they take angles)
    and the inverse hyperbolic functions as inverse trigonometric (they return angles).
    `policy::trig_default_angle_unit`, `Function::is_trig`, `Function::is_inverse_trig`; test
    `trigonometric_argument_unit`.
    RESOLVED WITH DIVERGENCE: Fusion evaluates a function on the raw argument value, with no
    degree/radian conversion, no unit coercion and no use of the document angle unit. So
    Fusion evaluates `sin(30)` in radians (≈ -0.988) even in a
    degree document, while cw converts a dimensionless argument to the document angle unit
    first (`sin(30)` = 0.5 here) — the argument-value half diverges. The classification also
    diverges: cw treats the hyperbolic functions as angle-taking trigonometric and the inverse
    hyperbolic as angle-returning, which Fusion does not. Fusion's domain checks
    (acos/asin/atanh on [-1, 1], acosh ≥ 1) have no cw counterpart worth pinning. The pin stays
    ignored.
14. **Inverse trigonometric result unit** is radians (affects only display and the unit a
    bare sibling takes). `policy::inverse_trig_result_unit`; test
    `inverse_trigonometric_result_unit`.
    RESOLVED WITH DIVERGENCE (framing only): the value half is confirmed — asin/acos/atan yield
    the raw radians value with no unit metadata attached, so `asin(1) + 1` is π/2 + 1 in both
    implementations. But "returns an angle" is a cw construct: Fusion function results carry no
    unit at all, and the inverse hyperbolic functions are not angle-returning there. The pin
    stays ignored.
15. **`log` is base 10.** `policy::LOG_BASE`; test `log_base`.
    RESOLVED: in Fusion `log` is the base-10 logarithm and `ln` the natural logarithm. The
    test is active.
16. **Rounding.** `round` rounds halves away from zero; `floor`, `ceil`, `round` and `sign` act
    in the argument's own unit. `policy::round_half`, `policy::rounding_unit`; test
    `rounding_rules`.
    RESOLVED WITH DIVERGENCE: Fusion's rounding acts in the argument's own unit, with a small
    tolerance around exact halves, so `round(2.5)` = 3, `round(-2.5)` = −3 and
    `floor(1.5 in)` = 1 in match cw. `sign` diverges: Fusion's sign gives only 0 or 1 (a value
    above zero gives 1; zero, a negative value or not-a-number give 0), never −1, and Fusion
    function results carry no unit at all, so `sign(-2 in)` is 0 unitless in Fusion where cw
    gives −1 in (−2.54 cm). Version-sensitive case the pin does not test: `round(-0.5)` is 1
    below version 5 and -1 from version 5 on. The pin stays ignored.
17. **Modulo** takes the sign of the dividend and is computed in internal units.
    `policy::modulo`; test `modulo_rules`.
    RESOLVED WITH DIVERGENCE: the value half matches — Fusion's modulo works on the operands'
    internal values with no unit conversion and gives a unitless result, so `-7 % 3` is -1
    (sign of the dividend) in both. The unit half diverges: Fusion's modulo requires
    dimensionally equivalent operands and, unlike addition, a bare number does not take its
    sibling's unit. So `7 in % 2` reports UnitsDontEval (no value) in Fusion; cw's unify
    instead adopts `in` onto the bare `2` (2 in = 5.08 cm), giving fmod(17.78, 5.08) = 2.54 =
    1 in. The pin stays ignored.
18. **`max` / `min`** take one or more arguments; the result has the first dimensioned
    argument's unit. `policy::MIN_VARIADIC_ARGS`; test `max_min_arity_and_unit`.
    RESOLVED WITH DIVERGENCE: Fusion compares the arguments' raw values without unit
    conversion and gives a multi-argument `max`/`min` no unit (recorded at registry r2
    item 18); only a single argument comes through with its unit intact. cw instead returns the first dimensioned
    argument's unit (defaulting dimensionless siblings to it), so `max(1; 2 in; 3 mm)` carries
    inches in cw and no unit in Fusion. The pin stays ignored.
19. **`random()`** takes no argument and returns a uniform value in `[0, 1)`.
    `policy::RANDOM_ARITY`; test `random_form`.
    RESOLVED WITH DIVERGENCE: Fusion's `random` accepts any number of arguments and never
    evaluates them (recorded at registry r2 item 19), and its result lies in [0, 1]
    INCLUSIVE. cw enforces arity 0 at
    compile time and draws in [0, 1). Both halves of the pin diverge
    (the argument handling and the upper endpoint); the pin stands.
20. **Dimensionless results take the expected unit**, including ratios (`10 mm / 2 mm`
    expected in mm is 5 mm), and a product of bare numbers takes it once (`2 * 3` is 6 mm).
    `policy::DIMENSIONLESS_RESULT_TAKES_EXPECTED_UNIT`; test
    `dimensionless_result_takes_expected_unit`.
    RESOLVED: when a dimensioned expected unit is given and the result is unitless, Fusion
    reads the result in the expected unit (recorded at registry r2 item 20) — so `2 * 3`
    expected in mm is 6 mm read in mm = 0.6 cm internal, and
    `10 mm / 2 mm` expected in mm is 5 mm = 0.5 cm. cw's root check applies the same policy
    (apply_default pushes the unit to the bare literals, literal_value converts via the unit's
    to_internal). The test is active.
21. **Unitless parameters next to dimensioned values** are read in the sibling's unit like a
    bare number (`n + 1 mm`). Compiler `unify`; test `unitless_parameter_next_to_length`.
    RESOLVED WITH DIVERGENCE (corrects the earlier RESOLVED annotation): in Fusion a unitless
    number next to a dimensioned value in an addition takes the sibling's unit, so `3 + 1 mm`
    is 4 mm = 0.4 cm internal in both. A unitless parameter does not take it (recorded in the
    private registry): `n + 1 mm` (n unitless = 3) has no value in Fusion, where cw's unify
    adopts mm onto n and returns 4 mm = 0.4. Pin stays ignored.
22. **Booleans and conditions.** Booleans act as 1 and 0 in arithmetic; a dimensionless number
    is a condition (non-zero is true). `policy::BOOLEANS_AS_NUMBERS`,
    `policy::NUMBERS_AS_CONDITIONS`; test `booleans_and_conditions`.
    RESOLVED WITH DIVERGENCE: the condition half matches — a dimensionless number is a valid
    condition, so `if(2; 1; 0)` is 1 in both. The arithmetic half diverges: Fusion rejects a
    boolean operand of `+` with a unit/type-mismatch error and never reads a boolean as a
    number there (recorded at registry r2 item 22), so `true + 1` is an error in Fusion where
    cw's BOOLEANS_AS_NUMBERS reads it as 1 + 1 = 2. (A boolean whole result does read as 0/1,
    but that is the result, not an operand of `+`.) The pin stays ignored; one of its two assertions diverges.
23. **Equality** of numbers is exact. `policy::values_equal`; test `exact_equality`.
    RESOLVED IN PART, PIN STANDS: numeric equality is version-gated. Below version 6 the
    comparison is exact IEEE equality, so `0.1 + 0.2 == 0.3` is false (0.0) — matching cw.
    From version 6 it is a tolerance comparison (|difference| < 1e-8), and the 0.1+0.2 gap is
    ≈ 5.5e-17, so the same expression is true (1.0). The document version is injected by the
    caller and not derivable from the expression text (see Not implemented), so cw pins the
    exact branch; the tolerance branch is confirmed for version-6-and-later documents.
    Remaining observable check: the version-gated tolerance branch itself (a version-6-and-
    later document's equality behavior) stays a differential target.
24. **Non-finite values** (division by zero, a function outside its domain) are errors, and
    every intermediate value is checked, so `max(1; sqrt(-1))` and `if(sqrt(-1) > 0; 1; 2)`
    fail too; `if` evaluates only the chosen branch. `policy::NON_FINITE_IS_ERROR`,
    `policy::IF_EVALUATES_CHOSEN_BRANCH_ONLY`; tests `non_finite_results`,
    `non_finite_intermediate_values`.
    RESOLVED: Fusion checks every successful numeric result, intermediate ones included, and
    rejects not-a-number and both infinities as a compute error (recorded at registry r2
    item 24), so `sqrt(-1)` is a compute error, not a successful not-a-number. A failed operand
    fails the expression that uses it: `max(1; sqrt(-1))` fails, and `if(sqrt(-1) > 0; 1; 2)`
    fails because its condition fails. Division by zero is its own status (recorded at
    registry r2 item 24), which cw folds together with the compute-error status into the
    single non-finite-result kind, and `sign(1 / 0)` fails with that status. `if` evaluates
    only the chosen branch, so `if(true; 1; 1/0)` = 1 (the else branch's division by zero is
    never evaluated). Both tests un-ignored.
25. **Variable exponents of dimensioned values.** `(3 mm)^n` takes its unit from `n`'s value
    when compiled; evaluating after `n` changed is a units error until recompiled (the
    parameter table recompiles). Compiler `power`; test `variable_exponent_of_a_length`.
    RESOLVED IN PART: Fusion takes the unit of `(3 mm)^n` from n's value when the unit is
    evaluated (recorded at registry r2 item 25), and a non-number operand is a type-mismatch
    error. This matches cw's compile-time bake: `(3 mm)^n` with n = 2 is mm^2. Fusion's
    expression evaluation has no counterpart of cw's exponent guard (a runtime rejection when
    the exponent differs from the baked value). Rejecting a parameter change whose dependent
    fails is therefore a parameter-table policy, unconfirmed in Fusion, so the pin's
    `set_expression` error remains a differential-confirmation target. PIN STANDS. Remaining
    observable check: `set_expression` rejection of a broken dependent stays a
    differential-confirmation target.
26. **Temperatures.** Every literal with a temperature unit is an absolute temperature
    (`20 C + 5 C` is 571.3 K); a unary minus written before a number belongs to the number
    (`-20 C` is 253.15 K); an implicit Celsius or Fahrenheit unit applies once to a whole bare
    sub-expression (`20 + 5` expected in Celsius is 25 °C). Parser `negate`,
    `policy::offset_unit_reads_whole_value`; test `temperatures_are_absolute`.
    RESOLVED: in Fusion a temperature literal is an absolute temperature, so `20 C + 5 C` adds
    293.15 + 278.15 = 571.3 K. A unary minus written before a number in a simple unit with an
    offset reflects the value around the unit's offset, so "-20 C" is 253.15 K (both recorded
    in the private registry). The pin's two values match; the test is active. The remaining
    clause — an implicit Celsius or Fahrenheit unit applying once to a whole bare
    sub-expression — is cw policy, unconfirmed in Fusion (see registry r2 item 26); it is not
    pinned and stays a differential target.
26a. **Temperatures inside compound units.** A number written in Celsius or Fahrenheit that
    is multiplied or divided by a dimensioned operand is a temperature difference: `10 C / s`
    is 10 K/s, not 283.15 K/s (a compound unit carries no offset). A dimensionless factor
    keeps the offset (`2 * 10 C`). `policy::OFFSET_LITERAL_IN_COMPOUND_IS_DIFFERENCE`; test
    `offset_literal_in_a_compound_unit`.
    RESOLVED: in Fusion "10 C / s" is one quantity in the compound unit C/s, which converts
    without an offset, so the value stays 10 (a rate, not an absolute temperature); "-10 C / s"
    is -10. A dimensionless factor keeps the offset: "2 * 10 C" is 2 * 283.15 = 566.3 (all
    recorded at registry r2 item 26a). The pin's three values match; the test is active.
26b. **Rounding ignores conversion noise.** Before `floor`, `ceil` or `round` act in a unit
    other than the internal one, a value within 8 machine epsilons (relative) of a multiple of
    one half is snapped to it, so `floor(43 mm)` is 43 mm although 4.3 cm converts back to
    42.99999999999999 mm. `policy::snap_for_rounding`, `policy::ROUNDING_SNAP_EPSILONS`;
    test `rounding_ignores_conversion_noise`.
    RESOLVED WITH DIVERGENCE: Fusion's rounding acts on the value in the argument's own unit
    and absorbs noise with a fixed absolute tolerance instead of a relative snap (recorded at
    registry r2 item 26b); round treats a fractional part within that tolerance of one half as
    a tie and rounds away from zero. The pin's four values agree under
    both mechanisms — their noise distances are far below both windows and 2.5 is a tie in
    both — but the mechanisms diverge for values whose fractional part sits between the two
    windows: `ceil(5.0000000000001)` is 5 natively and 6 here (cw snaps only real unit
    conversions, and 5.0000000000001 is far outside its relative window),
    `floor(4.9999999999999)` is 5 and 4, `round(2.499999999)` is 3 and 2.
    Pin stays ignored (asserts cw's side).

## Text

27. **Text concatenation** of a number formats it in its unit with the display settings
    (`'w = ' + 10 mm` is `w = 10.000 mm` with default settings); a boolean gives `true` or
    `false`. `policy::TEXT_CONCAT_FORMATS_NUMBERS`; test `text_concatenation_of_numbers`.
    RESOLVED WITH DIVERGENCE: Fusion's `+` accepts only numeric and text operands; a boolean
    operand on either side is a type error (recorded at registry r2 item 27), while cw admits
    boolean operands and concatenates `true` or `false` — the boolean half of the documented
    contract diverges. Fusion formats the number in its unit with the standard display
    settings (recorded in the private registry), so the pin's forced-decimals expectation
    (`w = 10.000 mm`) is cw's default-settings behavior, unconfirmed in Fusion. Pin stays ignored (asserts cw's side).
28. **Text comparisons.** `==` and `<>` compare texts; ordering comparisons on text do not
    evaluate. Compiler `binary`; test `text_comparisons`.
    RESOLVED: Fusion's `==` compares two texts exactly and case-sensitively and yields a
    boolean; the ordering comparisons (and their inclusive variants)
    require both operands to be numbers, so a text operand is a type error. cw matches: `Eq`
    and `Ne` on texts yield a boolean without unit unification, and the ordering comparisons
    fail unit unification on the text operand (`UnitsDontEval` documents the wrong-type case).
    `if('a'=='a'; 1; 2)` is 1 (the boolean condition selects the first branch) and `'a' < 'b'`
    is rejected on both sides. The test is active.

## Results and formatting

29. **Result codes.** Success is 0, then the error kinds in the order `ErrorKind` declares
    them, from 1. `policy::result_code`; test `result_code_values`.
    RESOLVED: cw's codes match Fusion's result codes for the recorded kinds (the mapping is
    recorded in the private registry). The test is active.
30. **Canonical text layout** (Fusion's expression standardization): one space around binary operators,
    `; ` between arguments, numbers with 7 decimals and trailing zeros hidden, canonical unit
    abbreviations, the implicit unit attached to the first factor of a product that is a bare
    number (`2 mm * 3`, `PI * 2 mm`), ` = ` in equations, a unit with only a denominator
    written after its number as `5 / s`, and parentheses added where the plain text would read
    back differently (`(2 mm) ^ 2` for a power of a quantity, `7 m / s % (3 m / s)`).
    An implicit unit applied to a whole sub-expression rather than to a literal (an offset unit
    on `20 + 5`, a unit on a lone constant or function result such as `PI` or `sin(30)`
    expected in mm) is not written, so such text re-reads the same only with the same expected
    unit.
    `policy::binary_operator_spacing`, `policy::STANDARD_ARG_SEPARATOR`,
    `policy::STANDARD_PRECISION`, `policy::EQUATION_SEPARATOR`; test `standardized_layout`.
    RESOLVED IN PART, PIN STANDS: Fusion's standardization rebuilds the text rather than
    post-processing the input (recorded in the private registry). It writes the one-space
    operators, the argument separator, the implicit unit on the first factor of a product, the
    equation separator and the re-reading parentheses, so the layout contract matches; the
    exact strings it gives for the pin's standardizer assertions are unconfirmed (the pin's
    sixth assertion builds its text through the equation constructor, not the standardizer),
    so the pin stays a differential target. Remaining observable check: the exact standardization output strings
    for the pin's standardizer assertions stay differential targets.

## Parameters

31. **Bare numbers in a parameter.** Documented: creation reads them in the given unit and
    stores the standardized text (`"5"` in inches is stored as `5 in`); an edit reads them in
    the document's default unit of the parameter's unit type. Unconfirmed: the documented
    creation path standardizes with the document length unit when the unit string is empty,
    while here a unitless parameter reads bare numbers as plain numbers; and a unit type with
    no document default (a speed is built from the length and time defaults, a percentage or
    currency keeps the parameter's own unit). `policy::edited_bare_number_unit`; test
    `parameter_bare_number_unit`. RESOLVED IN PART, PIN STANDS: creating a user parameter
    validates the name and standardizes the value (real and string inputs alike); with no
    document unit of the parameter's type, a bare number stays unitless (recorded in the
    private registry, §9). The exact strings the pin's assertions read back are unconfirmed,
    so the pin stays a differential target. Remaining open differential checks: the
    empty-units route to the document length unit is confirmed for one creation case only; the
    open question is which case the public string call reaches (empty-units creation with a
    string value); the public call's numeric value and stored expression are open differential
    checks, not a demonstrated divergence — the pin's unitless-number assertion is a
    divergence candidate pending those checks.
32. **Expression written by the value setter**: the value in the parameter's unit with the
    shortest text that reads back exactly, a space and the canonical unit (`1 in`, `5 / s`,
    `25.4 mm`). `policy::value_expression`; test `value_setter_expression_text`.
    RESOLVED IN PART, PIN STANDS 2026-12-22 (corrects the earlier "not located" finding): in
    Fusion the parameter value is writable, except for a read-only or non-numeric parameter,
    which rejects the write. A write standardizes the value — a bare number is written at the
    standard fixed precision, a unit-bearing value is converted into the parameter's unit —
    and the resulting text replaces the parameter's expression (recorded in the private
    registry, §9). So the written text comes from fixed-precision standardization, NOT from a
    shortest-round-trip formatter. cw's shape (shortest read-back text, space, canonical unit)
    may coincide with Fusion for the pin's simple values, but the exact readback is
    unconfirmed, so agreement is not established; the shapes diverge in general — Fusion
    truncates at 7 significant digits while cw keeps full round-trip precision — so the pin is
    a divergence candidate, not a confirmed match; the exact unit interpretation and the
    precise strings are unconfirmed. Remaining observable
    checks: the exact readback strings stay differential targets, and the denominator case is
    creation coverage through `add_value`, not value-setter evidence — both remain open.

## Not implemented

- The expression format version stored with parameters (needs save-file inspection).
- The output layout of Fusion's expression debug text command.
- Re-formatting a value in the style the user typed (the per-literal precision and scientific
  hints are captured in `NumericDetails` but canonical text does not use them yet).
- The design-configuration name carried by a failed parse result.
- Parameter ownership: model parameters owned by features, deletion blocked by active
  configuration rules, and the user-parameter CSV import and export belong to the design layer.
