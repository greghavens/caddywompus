# Unconfirmed behavior in cw-expr

Each item below is the most plausible choice where Fusion's exact behavior is not yet confirmed.
Every choice is isolated behind one named constant or function (almost all in `src/policy.rs`),
and each has a test in `tests/uncertain.rs` marked
`#[ignore = "needs differential confirmation"]` that states what to compare against Fusion.

## Grammar

1. **Precedence of unary minus.** Highest first: unary minus, `^` (left-associative),
   `* / %`, `+ -`, comparisons (one left-associative level), `and`, `or`. So `-2^2` is 4.
   `policy::UNARY_MINUS_ABOVE_POWER`; test `precedence_of_unary_minus_and_power`.
   RESOLVED: unary minus binds tighter than `^` (the operand is parsed at atom level,
   `0x1801_32400`), and `^` folds LEFT: the power level is a do-while fold of
   `OpNode(accumulator, operand)` (`0x1801_336c0`), so `2^3^2` is `(2^3)^2` = 64. The model
   was flipped to the left fold (parser `pow`) and the test is active, asserting 64.
2. **Unary plus** is accepted and dropped. `policy::UNARY_PLUS_ACCEPTED`; test
   `unary_plus_is_rejected`.
   RESOLVED WITH DIVERGENCE: Fusion REJECTS a leading `+`. The atom-level dispatch has no
   unary-plus case and no grammar level consumes a leading `+`, so no root node is produced
   and the driver reports FailedToParse without the operator flag. The model was flipped
   (`UNARY_PLUS_ACCEPTED = false`) and the test is active: cw rejects `+2` and `+ 2 + 3`.
   The error kinds diverge: cw reports IncompleteExpression (an operator without an operand),
   Fusion reports plain FailedToParse; the rejection itself matches.
3. **Comma** is neither an argument separator nor a decimal separator (syntax error).
   `policy::COMMA_ACCEPTED`; test `comma_is_rejected`.
   RESOLVED WITH DIVERGENCE: a lone comma is not a token (the token-type table has no comma
   entry), so `max(1, 2)` fails to parse in Fusion too — that half of the pin is confirmed.
   But the plain-number tokenizer (`0x1801_3a9b0`) accepts `,` as a decimal separator beside
   `.` (test `(c - 0x2c) & 0xfffd == 0`), so `1,5` reads as 1.5 in Fusion while cw rejects
   it. The pin stands (cw rejects both); the divergence is the decimal-comma form.
4. **Percent sign versus modulo.** `%` right after a number with no operand after it is the
   percent unit (`50%`, `50% + 1`); otherwise it is the modulo operator. A signed operand
   does not count, so `7 % -3` is `7% - 3`, not a modulo by -3 (write `7 % (-3)`).
   `policy::percent_sign_is_unit`; test `percent_sign_versus_modulo`.
5. **Double quote versus text.** `"` after a number is the inch; anywhere else it starts quoted
   text. `policy::double_quote_is_inch`; test `double_quote_versus_text`.
6. **Quantities side by side** (`1 ft 2 in`) add; each one after the first needs its own unit.
   `policy::JUXTAPOSED_QUANTITIES_ADD`; test `side_by_side_quantities`.
7. **Escape character** is the backslash, inside quoted text (`\'`, `\"`, `\\`) and in
   curly-brace text (`\{`, `\}`, `\\`). `policy::ESCAPE_CHAR`; test `escape_character`.
   RESOLVED IN PART, PIN STANDS: the escape character is the backslash, confirmed. In
   single-quoted text the consumer (`0x1801_1f0f0`, called only from `0x1801_1fc00`) maps
   `\'`→`'`, `\\`→`\`, `\n`→LF, `\t`→tab and drops the backslash of any other escape. In
   curly-brace LITERAL text there is no escape handling at all (`0x1801_3c170`: `{` always
   ends the literal; only control characters are replaced); Fusion's curly-brace escapes
   exist only inside quoted strings within `{...}` (`0x1801_3cdd0` via `0x1801_3d130` in
   `0x1801_3bac0`): `\"` `\'` `\\` `\b` `\f` `\n` `\r` `\t` `\v` map to their characters, an
   unknown escape keeps both characters, a trailing backslash is an error. cw's `\{`/`\}`
   unescaping is therefore a port convenience, not Fusion behaviour; the curly-brace half of
   the pin diverges.
8. **Parameter names** start with a letter or `_` and continue with letters, digits or `_`
   (Unicode letters allowed); keywords, function names, constants and every unit spelling,
   prefixed ones included (`mm`, `min`, `s`), are refused. `policy::is_name_start`,
   `policy::is_name_continue`, `params::is_valid_parameter_name`; test `parameter_name_rules`.
9. **Number literals.** `.5`, `5.`, exponents (`1e3`, `1E-3`); an `E` not followed by digits
   starts a unit (`1Em` is one exametre). Lexer `scan_number`; test `number_literal_forms`.
10. **A unit power binds to the unit**: `10 mm^2` is ten square millimetres; `^` followed by an
    optionally signed whole number right after a unit is the unit's power. Parser
    `unit_power`; test `unit_power_binds_to_unit`.
11. **Standalone unit names** are operands worth one of the unit (`10 m / s`, `mm`). Compiler
    `resolve_name` (parameters are looked up first); test `standalone_units`.
12. **Syntax error kinds.** An operator without operand is an incomplete expression; text that
    ends inside parentheses, a call or a quote is an abrupt termination; a wrong argument count
    fails to parse at the function name; an unknown name followed by `(` fails to parse; a
    function name without `(` is an unknown parameter. Positions are character indexes.
    Parser `unexpected` / `missing_operand`; test `error_kinds_of_syntax_errors`.
    RESOLVED: the error reporters are confirmed. Empty text sets ExpressionIsEmpty
    (`0x1801_38eb0`, setter `0x1801_3e260`). An operator left without an operand, or a token
    that cannot start an operand, followed by end of tokens, sets FailedToParse with the
    operator flag (`0x1801_38d10`) — cw's IncompleteExpression (`1 +`). Text ending inside
    parentheses or a call is AbruptTermination (`(1 + 2`, setter `0x1801_3e1c0`); a stray
    token is FailedToParse without the flag (`1 2`, `0x1801_3e270`). Wrong argument counts
    and unknown names are settled by the name resolver (`0x1801_325c0`) and the function
    dispatch: `pow(2)` and `Sin(1)` fail to parse, a bare `sin` is InvalidVariable. The test
    is active.

## Functions and units

13. **Trigonometric argument unit.** A dimensionless argument is read in the document's angle
    unit (degrees). The hyperbolic functions are treated as trigonometric (they take angles)
    and the inverse hyperbolic functions as inverse trigonometric (they return angles).
    `policy::trig_default_angle_unit`, `Function::is_trig`, `Function::is_inverse_trig`; test
    `trigonometric_argument_unit`.
14. **Inverse trigonometric result unit** is radians (affects only display and the unit a
    bare sibling takes). `policy::inverse_trig_result_unit`; test
    `inverse_trigonometric_result_unit`.
15. **`log` is base 10.** `policy::LOG_BASE`; test `log_base`.
    RESOLVED: the function dispatch (`0x1801_26980`) maps `log` to the base-10 logarithm and
    `ln` to the natural logarithm. The test is active.
16. **Rounding.** `round` rounds halves away from zero; `floor`, `ceil`, `round` and `sign` act
    in the argument's own unit. `policy::round_half`, `policy::rounding_unit`; test
    `rounding_rules`.
17. **Modulo** takes the sign of the dividend and is computed in internal units.
    `policy::modulo`; test `modulo_rules`.
18. **`max` / `min`** take one or more arguments; the result has the first dimensioned
    argument's unit. `policy::MIN_VARIADIC_ARGS`; test `max_min_arity_and_unit`.
19. **`random()`** takes no argument and returns a uniform value in `[0, 1)`.
    `policy::RANDOM_ARITY`; test `random_form`.
20. **Dimensionless results take the expected unit**, including ratios (`10 mm / 2 mm`
    expected in mm is 5 mm), and a product of bare numbers takes it once (`2 * 3` is 6 mm).
    `policy::DIMENSIONLESS_RESULT_TAKES_EXPECTED_UNIT`; test
    `dimensionless_result_takes_expected_unit`.
21. **Unitless parameters next to dimensioned values** are read in the sibling's unit like a
    bare number (`n + 1 mm`). Compiler `unify`; test `unitless_parameter_next_to_length`.
22. **Booleans and conditions.** Booleans act as 1 and 0 in arithmetic; a dimensionless number
    is a condition (non-zero is true). `policy::BOOLEANS_AS_NUMBERS`,
    `policy::NUMBERS_AS_CONDITIONS`; test `booleans_and_conditions`.
23. **Equality** of numbers is exact. `policy::values_equal`; test `exact_equality`.
24. **Non-finite values** (division by zero, a function outside its domain) are errors, and
    every intermediate value is checked, so `max(1; sqrt(-1))` and `if(sqrt(-1) > 0; 1; 2)`
    fail too; `if` evaluates only the chosen branch. `policy::NON_FINITE_IS_ERROR`,
    `policy::IF_EVALUATES_CHOSEN_BRANCH_ONLY`; tests `non_finite_results`,
    `non_finite_intermediate_values`.
25. **Variable exponents of dimensioned values.** `(3 mm)^n` takes its unit from `n`'s value
    when compiled; evaluating after `n` changed is a units error until recompiled (the
    parameter table recompiles). Compiler `power`; test `variable_exponent_of_a_length`.
26. **Temperatures.** Every literal with a temperature unit is an absolute temperature
    (`20 C + 5 C` is 571.3 K); a unary minus written before a number belongs to the number
    (`-20 C` is 253.15 K); an implicit Celsius or Fahrenheit unit applies once to a whole bare
    sub-expression (`20 + 5` expected in Celsius is 25 °C). Parser `negate`,
    `policy::offset_unit_reads_whole_value`; test `temperatures_are_absolute`.
26a. **Temperatures inside compound units.** A number written in Celsius or Fahrenheit that
    is multiplied or divided by a dimensioned operand is a temperature difference: `10 C / s`
    is 10 K/s, not 283.15 K/s (a compound unit carries no offset). A dimensionless factor
    keeps the offset (`2 * 10 C`). `policy::OFFSET_LITERAL_IN_COMPOUND_IS_DIFFERENCE`; test
    `offset_literal_in_a_compound_unit`.
26b. **Rounding ignores conversion noise.** Before `floor`, `ceil` or `round` act in a unit
    other than the internal one, a value within 8 machine epsilons (relative) of a multiple of
    one half is snapped to it, so `floor(43 mm)` is 43 mm although 4.3 cm converts back to
    42.99999999999999 mm. `policy::snap_for_rounding`, `policy::ROUNDING_SNAP_EPSILONS`;
    test `rounding_ignores_conversion_noise`.

## Text

27. **Text concatenation** of a number formats it in its unit with the display settings
    (`'w = ' + 10 mm` is `w = 10.000 mm` with default settings); a boolean gives `true` or
    `false`. `policy::TEXT_CONCAT_FORMATS_NUMBERS`; test `text_concatenation_of_numbers`.
28. **Text comparisons.** `==` and `<>` compare texts; ordering comparisons on text do not
    evaluate. Compiler `binary`; test `text_comparisons`.

## Results and formatting

29. **Result codes.** Success is 0, then the error kinds in the order `ErrorKind` declares
    them, from 1. `policy::result_code`; test `result_code_values`.
    RESOLVED: the Fusion parse-result setter table (`0x1801_3e1c0`–`0x1801_3e360`) declares
    the kinds in the same order `ErrorKind::ALL` lists them; cw's codes 1–9 sit one above
    Fusion's slots, cw's IncompleteExpression takes the slot Fusion uses for
    FailedToParse-with-operator-flag, cw's ConfiguredVariableUsed matches Fusion's
    ConfiguredVariableUsed slot, and cw's NonFiniteResult has no Fusion counterpart. The
    test is active.
30. **Canonical text layout** (`standardizeExpression`): one space around binary operators,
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

## Parameters

31. **Bare numbers in a parameter.** Documented: creation reads them in the given unit and
    stores the standardized text (`"5"` in inches is stored as `5 in`); an edit reads them in
    the document's default unit of the parameter's unit type. Unconfirmed: the documented
    creation path standardizes with the document length unit when the unit string is empty,
    while here a unitless parameter reads bare numbers as plain numbers; and a unit type with
    no document default (a speed is built from the length and time defaults, a percentage or
    currency keeps the parameter's own unit). `policy::edited_bare_number_unit`; test
    `parameter_bare_number_unit`.
32. **Expression written by the value setter**: the value in the parameter's unit with the
    shortest text that reads back exactly, a space and the canonical unit (`1 in`, `5 / s`,
    `25.4 mm`). `policy::value_expression`; test `value_setter_expression_text`.

## Not implemented

- The expression format version stored with parameters (needs save-file inspection).
- The output layout of Fusion's expression debug text command.
- Re-formatting a value in the style the user typed (the per-literal precision and scientific
  hints are captured in `NumericDetails` but canonical text does not use them yet).
- The design-configuration name carried by a failed parse result.
- Parameter ownership: model parameters owned by features, deletion blocked by active
  configuration rules, and the user-parameter CSV import and export belong to the design layer.
