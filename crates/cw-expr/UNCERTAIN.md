# Unconfirmed behavior in cw-expr

Each item below is the most plausible choice where Fusion's exact behavior is not yet confirmed.
Every choice is isolated behind one named constant or function (almost all in `src/policy.rs`),
and each has a test in `tests/uncertain.rs` marked
`#[ignore = "needs differential confirmation"]` that states what to compare against Fusion.

## Grammar

1. **Precedence of unary minus.** Highest first: unary minus, `^` (left-associative),
   `* / %`, `+ -`, comparisons (one left-associative level), `and`, `or`. So `-2^2` is 4.
   `policy::UNARY_MINUS_ABOVE_POWER`; test `precedence_of_unary_minus_and_power`.
   RESOLVED: unary minus binds tighter than `^` (the operand binds above the power level), and
   `^` folds LEFT: each new power node takes the accumulated base as its left operand, so
   `2^3^2` is `(2^3)^2` = 64. The native atom-level parse and the do-while fold structure are
   recorded at registry r2 item 1. The model was flipped to the left fold (parser `pow`) and
   the test is active, asserting 64.
2. **Unary plus** is accepted and dropped. `policy::UNARY_PLUS_ACCEPTED`; test
   `unary_plus_is_rejected`.
   RESOLVED WITH DIVERGENCE: Fusion REJECTS a leading `+`: no grammar level consumes it, so no
   root node is produced and the driver reports FailedToParse without the operator flag (the
   native atom-level dispatch and null-root path are recorded at registry r2 item 2). The model
   was flipped (`UNARY_PLUS_ACCEPTED = false`) and the test is active: cw rejects `+2` and `+ 2 + 3`.
   The error kinds diverge: cw reports IncompleteExpression (an operator without an operand),
   Fusion reports plain FailedToParse; the rejection itself matches.
3. **Comma** is neither an argument separator nor a decimal separator (syntax error).
   `policy::COMMA_ACCEPTED`; test `comma_is_rejected`.
   RESOLVED WITH DIVERGENCE: a lone comma is not a token (the token-type table has no comma
   entry, recorded at registry r2 item 3), so `max(1, 2)` fails to parse in Fusion too — that
   half of the pin is confirmed. But the plain-number tokenizer accepts `,` as a decimal
   separator beside `.` (the native char test is recorded at registry r2 item 3), so `1,5`
   reads as 1.5 in Fusion while cw rejects it. The pin stands (cw rejects both); the divergence
   is the decimal-comma form.
4. **Percent sign versus modulo.** `%` right after a number with no operand after it is the
   percent unit (`50%`, `50% + 1`); otherwise it is the modulo operator. A signed operand
   does not count, so `7 % -3` is `7% - 3`, not a modulo by -3 (write `7 % (-3)`).
   `policy::percent_sign_is_unit`; test `percent_sign_versus_modulo`.
   RESOLVED WITH DIVERGENCE: `%` is always tokenized as an operator type and is never a unit
   factor — the tokenize loop gives the operator scanner priority at every position, the
   string table holds no `%` unit entry, and the unit parser
   accepts only identifier tokens (the scanner's dispatch priority, the token string table
   and the parser's token acceptance are recorded in the private registry) — so the
   percent reading of `50%` is cw-specific.
   `50%`: the failed unit parse leaves the operator in place, the multiply level sees
   `%` as an operator, its right operand produces no node, so the level
   returns the left value — and the post-parse check
   then reports FailedToParse with the operator flag (the cursor rewind, the leftover's
   classification and the post-parse check are recorded in the private registry). The driver
   discards the node, so the result is no value. `50% + 1`:
   same left half (the right operand `+` produces no node), but the post-parse check is
   silent here (the check's condition on the token after the leftover is recorded in the
   private registry) — the driver's tail still
   discards the node, so the result is no value with no error, not 50. `7 % 3` is a genuine
   modulo and matches: the expression counts as
   fully consumed and the other post-parse path accepts it (the fully-consumed condition is
   recorded in the private registry). `7 % -3` is 7 modulo (−3):
   unary minus binds into the modulo's right operand. Confirmed: `7 % 3` = 1 and
   `7 % (-3)` = 1 on both sides. The pin stands (ignored); three of its five assertions
   diverge.
5. **Double quote versus text.** `"` after a number is the inch; anywhere else it starts quoted
   text. `policy::double_quote_is_inch`; test `double_quote_versus_text`.
   RESOLVED WITH DIVERGENCE: Fusion text is single-quoted. The quoted-text scanner's opening
   character is the string-table entry for `'`, it closes only with that same character, and a
   backslash escapes inside it (the string-table entry and the escape handling are recorded at
   registry r2 item 5). `"` is the inch only when it directly follows a number. A bare `"`
   matches no tokenizer candidate, so it fails to tokenize (or falls to a flag-gated
   single-character fallback — recorded at registry r2 item 5) — it does not start text. The
   `'`-text half and the `5"`-inch half of the pin are confirmed; cw's bare-`"`-starts-text
   reading (lexer) diverges. The pin stands (ignored).
6. **Quantities side by side** (`1 ft 2 in`) add; each one after the first needs its own unit.
   `policy::JUXTAPOSED_QUANTITIES_ADD`; test `side_by_side_quantities`.
   RESOLVED WITH DIVERGENCE: no juxtaposition rule exists in the native grammar. The atom
   consumes `1 ft` through the unit chain, but the tower levels accept only operands and
   operator tokens, and the token-to-unit resolver admits only name/numeric-constant tokens
   (the level tower and the resolver's admitted tokens are recorded at registry r2 item 6),
   so the chain stops at the trailing number. The driver's leftover gate then discards the parse node
   whenever tokens remain: `1 ft 2 in` leaves two tokens, the reporter stays silent and
   the result is null (no value); `1 ft 2` leaves a single token before the end token, which
   reports FailedToParse at the trailing `2` — that half matches cw. The foot/inch mixed
   scanner handles the QUOTE form (`1' 2"`), not the spelled-out form. The pin stands
   (ignored); only the first assertion diverges (cw gives 14 in, native gives no value).
7. **Escape character** is the backslash, inside quoted text (`\'`, `\"`, `\\`) and in
   curly-brace text (`\{`, `\}`, `\\`). `policy::ESCAPE_CHAR`; test `escape_character`.
   RESOLVED IN PART, PIN STANDS: the escape character is the backslash, confirmed. In
   single-quoted text the escape consumer (called only from the text-literal converter) maps
   `\'`→`'`, `\\`→`\`, `\n`→LF, `\t`→tab and drops the backslash of any other escape. In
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
   RESOLVED: the validator tokenizes the candidate name and requires the token chain
   [start, name, end] with no unit match — otherwise the name is refused (result 2, which also
   catches unit spellings; the chain and refusal codes are recorded at registry r2 item 8) — a
   function-name match refuses with its own code — the function table holds `not` but no
   `and`/`or`/`xor`, and the booleans `true`/`false` sit outside the numeric-constant range the
   validator checks, so Fusion admits `and`, `or`, `true` and `false` as names — a
   numeric-constant match refuses with another code, and an existing parameter with a third. The
   name scanner itself rejects a first character that is punctuation, whitespace or a digit, and
   a continuation character that is punctuation or whitespace — digits are allowed after the
   first character — where "punctuation" is the platform punctuation class minus a lazily built
   whitelist of unit-notation characters (`°`, `$`, `µ`, `"`, `.`, and `_`), each whitelist entry
   gated by a caller flag (the punctuation class and the per-entry gating are recorded at
   registry r2 item 8); the name scanner's flags enable the `_` entry. So `_x1` is a valid name
   and every assertion of the pin is confirmed; the test is active. Two divergences remain:
   the native whitelist would also admit `°$µ"` inside a name, while cw allows only letters,
   digits and `_` (untested by the pin); and native admits `and`/`or`/`true`/`false` as names,
   which cw refuses as keywords (the pin asserts cw's side).
9. **Number literals.** `.5`, `5.`, exponents (`1e3`, `1E-3`); an `E` not followed by digits
   starts a unit (`1Em` is one exametre). Lexer `scan_number`; test `number_literal_forms`.
   RESOLVED WITH DIVERGENCE: `.5`, `5.`, `1e3` and `1E-3` all match — the plain-number
   validator accepts `.` (and `,`) as the fraction separator and `E`/`e` with an optional
   sign, but an exponent marker with no digits after it is fatal (no backtracking; the
   validator's accepted forms are recorded at registry r2 item 9). `1Em` fails to tokenize
   in Fusion: all six tokenizer candidates fail on it (each candidate's failure is recorded
   at registry r2 item 9), so the tokenize loop makes the whole remainder one unknown token
   and terminates without an end token; with no parse node the driver reports FailedToParse
   (the head token has a next token, so it is not the abrupt-termination path). cw reads
   `1Em` as Num(1) + Name("Em") = 1 exametre = 1e20 internal cm (cw's internal length
   unit is cm). The pin stands (ignored).
10. **A unit power binds to the unit**: `10 mm^2` is ten square millimetres; `^` followed by an
    optionally signed whole number right after a unit is the unit's power. Parser
    `unit_power`; test `unit_power_binds_to_unit`.
    RESOLVED: the unit power binds to the unit factor — after a unit factor, `^` requires a
    bare positive whole number (a signed, non-integral or non-numeric exponent corrupts the
    token stream and fails to parse), which multiplies the factor by itself that many times.
    `10 mm^2` is ten square millimetres on both sides. The test is active. Unpinned quirk: a
    second `^` after a consumed exponent is trailing input that is silently ignored
    (`10 mm^2^2` is still ten square millimetres natively, where cw reports UnitMismatch).
11. **Standalone unit names** are operands worth one of the unit (`10 m / s`, `mm`). Compiler
    `resolve_name` (parameters are looked up first); test `standalone_units`.
    RESOLVED: a standalone unit name resolves through the name chain — the name classes in
    their fixed order, then a unit lookup that builds a numeric node worth
    one of the unit (the full resolution order is recorded in the private registry) — and a
    fully-consumed expression passes an evaluation path (unit
    evaluation, dimension check against the expected units, unitless-rescue; the
    fully-consumed condition and the evaluation path's stages are recorded in the private
    registry). `mm` alone is 1 mm and `10 m / s` is 10 m/s on both sides (the unit
    chain's `*`/`/` handling inverts denominator factors). The test is active.
12. **Syntax error kinds.** An operator without operand is an incomplete expression; text that
    ends inside parentheses, a call or a quote is an abrupt termination; a wrong argument count
    fails to parse at the function name; an unknown name followed by `(` fails to parse; a
    function name without `(` is an unknown parameter. Positions are character indexes.
    Parser `unexpected` / `missing_operand`; test `error_kinds_of_syntax_errors`.
    RESOLVED: the error reporters are confirmed. Empty text sets ExpressionIsEmpty. An
    operator left without an operand, or a token
    that cannot start an operand, followed by end of tokens, sets FailedToParse with the
    operator flag — cw's IncompleteExpression (`1 +`). Text ending inside
    parentheses or a call is AbruptTermination (`(1 + 2`); a stray
    token is FailedToParse without the flag (`1 2`). Wrong argument counts
    and unknown names are settled by the name resolver and the function
    dispatch: `pow(2)` and `Sin(1)` fail to parse, a bare `sin` is InvalidVariable. The test
    is active.

## Functions and units

13. **Trigonometric argument unit.** A dimensionless argument is read in the document's angle
    unit (degrees). The hyperbolic functions are treated as trigonometric (they take angles)
    and the inverse hyperbolic functions as inverse trigonometric (they return angles).
    `policy::trig_default_angle_unit`, `Function::is_trig`, `Function::is_inverse_trig`; test
    `trigonometric_argument_unit`.
    RESOLVED WITH DIVERGENCE: the function evaluator calls the C runtime directly on the raw
    evaluated argument value — no degree/radian conversion, no unit coercion and no
    document-angle-unit lookup happens anywhere in function evaluation (the angle unit exists
    only in the units system). So Fusion evaluates `sin(30)` in radians (≈ -0.988) even in a
    degree document, while cw converts a dimensionless argument to the document angle unit
    first (`sin(30)` = 0.5 here) — the argument-value half diverges. The classification also
    diverges: cw treats the hyperbolic functions as angle-taking trigonometric and the inverse
    hyperbolic as angle-returning, which native does not. The native domain checks
    (acos/asin/atanh on [-1, 1], acosh ≥ 1) have no cw counterpart worth pinning. The pin stays
    ignored.
14. **Inverse trigonometric result unit** is radians (affects only display and the unit a
    bare sibling takes). `policy::inverse_trig_result_unit`; test
    `inverse_trigonometric_result_unit`.
    RESOLVED WITH DIVERGENCE (framing only): the value half is confirmed — asin/acos/atan yield
    the raw radians value with no unit metadata attached, so `asin(1) + 1` is π/2 + 1 in both
    implementations. But "returns an angle" is a cw construct: native function results carry no
    unit at all, and the inverse hyperbolic functions are not angle-returning there. The pin
    stays ignored.
15. **`log` is base 10.** `policy::LOG_BASE`; test `log_base`.
    RESOLVED: the function dispatch maps `log` to the base-10 logarithm and
    `ln` to the natural logarithm. The test is active.
16. **Rounding.** `round` rounds halves away from zero; `floor`, `ceil`, `round` and `sign` act
    in the argument's own unit. `policy::round_half`, `policy::rounding_unit`; test
    `rounding_rules`.
    RESOLVED WITH DIVERGENCE: the rounding helpers act in the argument's own unit — the value is
    converted to the argument's unit, floored/ceiled/rounded there within a hair of tolerance
    around exact halves (`floor` nudges by the tolerance first, `ceil` by the same amount the
    other way; an exact tie sits inside both tolerance windows and the direction rules agree on
    ±2.5), and converted back to the internal unit — so `round(2.5)` = 3, `round(-2.5)` = −3 and
    `floor(1.5 in)` = 1 in match cw. `sign` diverges: the native sign returns only 0 or 1 (a
    value above zero gives 1; zero, a negative value or not-a-number give 0), never −1, and
    native function results carry no unit at all, so `sign(-2 in)` is 0 unitless in Fusion where
    cw gives −1 in (−2.54 cm). Version-sensitive case the pin does not test: `round(-0.5)` is 1
    below version 5 (the direction rule reads the sign of the truncated value, which is +0 for
    -0.5) and -1 from version 5 on. The pin stays ignored.
17. **Modulo** takes the sign of the dividend and is computed in internal units.
    `policy::modulo`; test `modulo_rules`.
    RESOLVED WITH DIVERGENCE: the value half matches — modulo evaluates fmod on the two
    operands' raw internal values with no operand unit conversion and the result carries an
    empty unit, so `-7 % 3` is -1 (sign of the dividend) in both. The unit half diverges: the
    modulo path unit-evaluates both operands and then requires them dimensionally equivalent,
    with no adoption of a dimensionless operand's sibling unit (unlike the additive path, which
    adopts it). So for `7 in % 2` the left operand is length and the right is dimensionless, the
    equivalence requirement fails, unit evaluation fails, and the driver reports UnitsDontEval
    (no value); cw's unify instead adopts `in` onto the bare `2` (2 in = 5.08 cm), giving
    fmod(17.78, 5.08) = 2.54 = 1 in. The unitless-rescue path is not reached (it requires unit
    evaluation to have succeeded with a unitless result). The pin stays ignored.
18. **`max` / `min`** take one or more arguments; the result has the first dimensioned
    argument's unit. `policy::MIN_VARIADIC_ARGS`; test `max_min_arity_and_unit`.
    RESOLVED WITH DIVERGENCE: the native fold compares the first two children's raw evaluated
    values without unit conversion (the instruction-level comparison is recorded at registry
    r2 item 18) and builds the result as a bare success with
    an empty unit, so a multi-argument `max`/`min` is dimensionless; only a single argument is
    copied through verbatim with its unit intact. cw instead returns the first dimensioned
    argument's unit (defaulting dimensionless siblings to it), so `max(1; 2 in; 3 mm)` carries
    inches in cw and no unit in Fusion. The pin stays ignored.
19. **`random()`** takes no argument and returns a uniform value in `[0, 1)`.
    `policy::RANDOM_ARITY`; test `random_form`.
    RESOLVED WITH DIVERGENCE: native `random` has no arity gate at all — the argument list is
    never evaluated (the dispatch ordering and the result's construction are recorded at
    registry r2 item 19) — and its result lies in [0, 1] INCLUSIVE. cw enforces arity 0 at
    compile time and draws in [0, 1). Both halves of the pin diverge
    (the argument handling and the upper endpoint); the pin stands.
20. **Dimensionless results take the expected unit**, including ratios (`10 mm / 2 mm`
    expected in mm is 5 mm), and a product of bare numbers takes it once (`2 * 3` is 6 mm).
    `policy::DIMENSIONLESS_RESULT_TAKES_EXPECTED_UNIT`; test
    `dimensionless_result_takes_expected_unit`.
    RESOLVED: the driver reaches a rescue branch exactly when unit evaluation succeeded, an
    expected unit was given, the computed result is not equivalent to it, the expected unit is
    dimensioned and the computed result is unitless; the rescue's unit-adoption, re-evaluation
    and value-conversion handling are recorded at registry r2 item 20, and the result is
    accepted — so `2 * 3` expected in mm is 6 mm read in mm = 0.6 cm internal, and
    `10 mm / 2 mm` expected in mm is 5 mm = 0.5 cm. cw's root check applies the same policy
    (apply_default pushes the unit to the bare literals, literal_value converts via the unit's
    to_internal). The rescue's variable-node exclusion does not apply (the roots are a product
    and a quotient). The test is active.
21. **Unitless parameters next to dimensioned values** are read in the sibling's unit like a
    bare number (`n + 1 mm`). Compiler `unify`; test `unitless_parameter_next_to_length`.
    RESOLVED WITH DIVERGENCE (corrects the earlier RESOLVED annotation, which had the gate
    backwards): the additive unit path unit-evaluates both operands and requires both to be
    numbers; when exactly one side is unitless, the unitless side adopts the dimensioned
    sibling's unit — but the adoption entry point is gated on a per-class predicate only
    numeric-constant nodes pass: the constant node's gate always admits,
    the variable node's gate always refuses (the predicate's construction, the gates'
    polarity, the adoption's unit assignment, the cache invalidation and the short-circuit
    re-evaluation are recorded in the private registry). The dimensional-equivalence check passes
    and the result carries the unified unit — so
    `3 + 1 mm` is 4 mm = 0.4 cm internal in both. A unitless variable cannot adopt: the
    adoption call's failure is ignored and the variable's re-evaluation fails the equivalence
    check, so the whole expression fails unit evaluation with no value (the failure path's
    re-evaluation mechanics are recorded in the private registry) — so `n + 1 mm`
    (n unitless = 3) errors in Fusion, where cw's unify adopts mm onto n and returns 4 mm
    = 0.4. No rescue follows (rescue requires a successful unit evaluation). Pin stays
    ignored.
22. **Booleans and conditions.** Booleans act as 1 and 0 in arithmetic; a dimensionless number
    is a condition (non-zero is true). `policy::BOOLEANS_AS_NUMBERS`,
    `policy::NUMBERS_AS_CONDITIONS`; test `booleans_and_conditions`.
    RESOLVED WITH DIVERGENCE: the condition half matches — a dimensionless number is a valid
    condition, so `if(2; 1; 0)` is 1 in both. The arithmetic half diverges: the native additive
    path rejects a boolean left operand — and any operand pair that is not two numerics
    (the native type classification and the absence of coercion are recorded at registry r2
    item 22) — with a unit/type-mismatch error, so
    `true + 1` is an error in Fusion where cw's BOOLEANS_AS_NUMBERS reads it as 1 + 1 = 2. (A
    boolean as a whole result IS converted to 0/1 by the value path, but that is the result
    path, not an operand of `+`.) The pin stays ignored; one of its two assertions diverges.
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
    RESOLVED: the general finiteness check exists. The evaluation entry point dispatches the
    node's compute function and then post-checks every successful numeric result: a value-class
    test rejects not-a-number and both infinities (the post-check's status assignment and
    compute-error hook invocation are recorded at registry r2 item 24), so `sqrt(-1)` is a
    compute error, not a successful not-a-number. Every intermediate goes through the same
    entry point, so every successful numeric value is checked; a parent that receives a failed
    child propagates the failed result instead of computing (the propagation's payload
    layout is recorded in the private registry). For `max(1; sqrt(-1))` the min/max helper
    evaluates its second argument through the checked path and propagates its failure. For
    `if(sqrt(-1) > 0; 1; 2)` the comparison inherits the generic binary compute entry, which
    evaluates both children through the checked path and only reaches the comparison itself
    when both succeeded — the failed operand propagates first; the `if` node evaluates its
    first child (the condition) unconditionally before dispatching and propagates a failed
    condition, so branch selection (essentially-zero test for a numeric condition,
    boolean payload otherwise) is reached only for successful conditions. Division by zero is
    its own status (its number and the divisor-magnitude threshold are recorded at registry r2
    item 24), which cw folds together with the compute-error status into the single
    non-finite-result kind, and `sign(1 / 0)` fails with that status propagated through the
    same first-child check. `if` evaluates only the chosen branch: after selection exactly one
    child is evaluated, so `if(true; 1; 1/0)` = 1 (the else branch's division by zero is never
    evaluated). Both tests un-ignored.
25. **Variable exponents of dimensioned values.** `(3 mm)^n` takes its unit from `n`'s value
    when compiled; evaluating after `n` changed is a units error until recompiled (the
    parameter table recompiles). Compiler `power`; test `variable_exponent_of_a_length`.
    RESOLVED IN PART: the native power unit hook unit-evaluates both operands (both must be
    numbers), value-evaluates the exponent, and bakes the resulting unit from the exponent's
    current value (the unit hook's stages — the dimensionless-exponent requirement, integer
    powers and reciprocal-integer roots — are recorded at registry r2 item 25); the value hook
    is a raw power of the two operand values when both are numbers, else a type-mismatch
    error. This matches cw's compile-time bake: `(3 mm)^n` with n = 2 is mm^2. What the
    expression layer does NOT contain: cw's exponent guard (a runtime rejection when the
    exponent differs from the baked value) and any invalidation of dependent nodes' unit
    caches — cache invalidation happens on a node only when it adopts a unit or is marked to
    convert to its default unit (both variable-node-only; the invalidation triggers are
    recorded at registry r2 item 25). Rejecting a parameter change whose dependent fails is
    therefore a parameter-table policy; no decompiled parameter layer shows it, so the pin's
    `set_expression` error remains a differential-confirmation target. PIN STANDS. Remaining
    observable check: `set_expression` rejection of a broken dependent stays a
    differential-confirmation target.
26. **Temperatures.** Every literal with a temperature unit is an absolute temperature
    (`20 C + 5 C` is 571.3 K); a unary minus written before a number belongs to the number
    (`-20 C` is 253.15 K); an implicit Celsius or Fahrenheit unit applies once to a whole bare
    sub-expression (`20 + 5` expected in Celsius is 25 °C). Parser `negate`,
    `policy::offset_unit_reads_whole_value`; test `temperatures_are_absolute`.
    RESOLVED: a temperature literal is internalized at parse time — the atom dispatcher
    converts the literal's value into its unit as it builds the node (the internalization
    mechanics, the plus value hook's numeric branch and the unary-minus
    in-place mirror's construction are recorded in the private registry) — so literals are
    absolute temperatures and a binary plus raw-adds the internalized values (293.15 + 278.15
    = 571.3 K). A unary minus before a numeric atom mirrors the atom's value in place and
    reuses the same node for offset-unit atoms, so "-20
    C" is 253.15 K with no wrapper; any other atom gets a sign-flipping wrapper node (the
    mirror's unit condition and construction are recorded in the private registry). The
    evaluation entry returns the internalized value as-is, with no boundary conversion. The
    pin's two values match; the test is active. The remaining clause — an implicit Celsius or
    Fahrenheit unit applying once to a whole bare sub-expression — is cw policy: the
    expression layer stores the parse's expected unit on the node base, a numeric node's unit
    hook reports only its literal unit, and the mark that makes a node report or convert its
    default unit is variable-node-only (item 21) (these three storage facts are recorded at
    registry r2 item 26), so the whole-sub-expression application is outside the traced
    expression path; it is not pinned and stays a differential target.
26a. **Temperatures inside compound units.** A number written in Celsius or Fahrenheit that
    is multiplied or divided by a dimensioned operand is a temperature difference: `10 C / s`
    is 10 K/s, not 283.15 K/s (a compound unit carries no offset). A dimensionless factor
    keeps the offset (`2 * 10 C`). `policy::OFFSET_LITERAL_IN_COMPOUND_IS_DIFFERENCE`; test
    `offset_literal_in_a_compound_unit`.
    RESOLVED: "10 C / s" parses as ONE numeric atom whose unit is the compound C/s — the
    compound-unit parser consumes the "/" — and a compound unit with a denominator converts
    through the factors' no-offset path (the no-offset conversion path is recorded at registry
    r2 item 26a), so the value stays 10 (a rate, not an absolute temperature). A unary minus
    on a compound-unit atom fails the in-place mirror (which requires a simple unit with a
    nonzero offset) and becomes a sign-flipping wrapper node, so "-10 C / s" is -10. A
    dimensionless factor keeps the offset: "2 * 10 C" raw-multiplies the internalized values
    (2 * 283.15 = 566.3) and the multiply unit hook merges the operands' units without a
    dimension check (the value/unit hook mechanics are recorded at registry r2 item 26a), so
    the Celsius offset survives a dimensionless factor. The evaluation entry returns the
    internalized value as-is. The pin's three values match; the test is active.
26b. **Rounding ignores conversion noise.** Before `floor`, `ceil` or `round` act in a unit
    other than the internal one, a value within 8 machine epsilons (relative) of a multiple of
    one half is snapped to it, so `floor(43 mm)` is 43 mm although 4.3 cm converts back to
    42.99999999999999 mm. `policy::snap_for_rounding`, `policy::ROUNDING_SNAP_EPSILONS`;
    test `rounding_ignores_conversion_noise`.
    RESOLVED WITH DIVERGENCE: the native rounding functions act on the value converted into
    the argument's own unit and absorb noise with a fixed absolute shift instead of a relative
    snap (the tolerance windows, the tie handling, the version boundary and the 32-bit
    truncation mechanics are recorded at registry r2 item 26b) — floor adds and ceil subtracts
    a tolerance before rounding, and round treats a fractional part within that same absolute
    window of one half as a tie and rounds away from zero. The pin's four values agree under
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
    RESOLVED WITH DIVERGENCE: the native `+` dispatch accepts only numeric and text operands;
    a boolean operand on either side is a type error before any text-concatenation path runs
    (the dispatch's operand classification is recorded at registry r2 item 27), while cw
    admits boolean operands and concatenates `true` or `false` — the boolean half of the
    documented contract diverges. The numeric half delegates to the unit library: the number
    is formatted in the node's cached unit with the standard display settings — a runtime
    singleton the expression tree does not carry — and the text-concatenation path overrides one
    of the settings' precision fields before formatting (the overridden field and its value
    are recorded in the private registry), so the pin's
    forced-decimals expectation (`w = 10.000 mm`) is cw's default-settings behavior, not
    statically confirmable against the reference. Pin stays ignored (asserts cw's side).
28. **Text comparisons.** `==` and `<>` compare texts; ordering comparisons on text do not
    evaluate. Compiler `binary`; test `text_comparisons`.
    RESOLVED: the equality dispatch compares two text operands by exact case-sensitive byte
    comparison and yields a boolean; the ordering comparisons (and their inclusive variants)
    require both operands to be numbers, so a text operand is a type error. cw matches: `Eq`
    and `Ne` on texts yield a boolean without unit unification, and the ordering comparisons
    fail unit unification on the text operand (`UnitsDontEval` documents the wrong-type case).
    `if('a'=='a'; 1; 2)` is 1 (the boolean condition selects the first branch) and `'a' < 'b'`
    is rejected on both sides. The test is active.

## Results and formatting

29. **Result codes.** Success is 0, then the error kinds in the order `ErrorKind` declares
    them, from 1. `policy::result_code`; test `result_code_values`.
    RESOLVED: the Fusion parse-result setter table declares
    the kinds in the same order `ErrorKind::ALL` lists them; cw's codes track Fusion's
    slots with per-kind offsets (the slot-by-slot mapping is recorded in the private
    registry). The test is active.
30. **Canonical text layout** (the units-manager standardization entry): one space around binary operators,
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
    RESOLVED IN PART, PIN STANDS: standardization is not text post-processing of the input.
    The units-manager entry runs its standardization sequence — validate the expression,
    build the expected-unit parse context when one is given, parse in that context, evaluate
    the parse tree, rebuild canonical text by walking the node tree, and convert back to the
    caller's string type (the full execution sequence — the validation checks, the
    units-string conversion, the rebuild walk's precision configuration and the
    unparseable-units-string, failed-parse and failed-evaluation diagnostics — is recorded in
    the private registry). The one-space operators, the argument separator,
    the implicit-unit placement on the first factor of a product, the equation separator and
    the re-reading parentheses are emitted by that per-node reconstruction walk, so the
    layout contract matches the mechanism; the exact strings the walk emits for the pin's
    standardizer assertions are not decoded from the tree (the pin's sixth assertion builds
    its text through the equation constructor, not the standardizer), so the pin stays a
    differential target. Remaining observable check: the exact standardization output strings
    for the pin's standardizer assertions stay differential targets.

## Parameters

31. **Bare numbers in a parameter.** Documented: creation reads them in the given unit and
    stores the standardized text (`"5"` in inches is stored as `5 in`); an edit reads them in
    the document's default unit of the parameter's unit type. Unconfirmed: the documented
    creation path standardizes with the document length unit when the unit string is empty,
    while here a unitless parameter reads bare numbers as plain numbers; and a unit type with
    no document default (a speed is built from the length and time defaults, a percentage or
    currency keeps the parameter's own unit). `policy::edited_bare_number_unit`; test
    `parameter_bare_number_unit`. RESOLVED IN PART, PIN STANDS: the creation path is decoded —
    the user-parameters add entry validates the name first (an invalid name is
    rejected before any work), then routes the value input through the units-manager
    standardizer (real and string inputs alike; the routing's entry points are recorded in
    the private registry), with the fit check applied only when
    an expected unit exists; on the parameter side the stored expression is parsed with a unit
    context whose expected unit depends on the parameter's user-defined and user-default-unit
    flags; a null expected unit (no document unit of that type) leaves a bare number unitless
    (the full creation sequence — the value-input standardizer entry, the empty-units
    sentinel routing, the expected-unit resolver and the default-length-unit lookup — is
    recorded in the private registry). Addresses and member spellings: registry §9. The exact
    strings the pin's assertions read back are not decoded from the parse tree, so the pin
    stays a differential target. Remaining open differential checks: the empty-units
    document-length route is traced only for the traced creation case; the reported open
    question is which case the public string call reaches (empty-units creation with a string
    value); the public call's numeric value and stored expression are open differential
    checks, not a demonstrated divergence — the pin's unitless-number assertion is a
    divergence candidate pending those checks.
32. **Expression written by the value setter**: the value in the parameter's unit with the
    shortest text that reads back exactly, a space and the canonical unit (`1 in`, `5 / s`,
    `25.4 mm`). `policy::value_expression`; test `value_setter_expression_text`.
    RESOLVED IN PART, PIN STANDS 2026-12-22 (corrects the earlier "not located" finding): the
    native value setter exists — the parameter value is a read/write property taking a double,
    and the write is gated read-only-first, then numeric-type-only (a non-numeric parameter
    rejects the write; both gate diagnostics are recorded in the private registry). The value is
    turned into a numeric value input and routed through the units-manager standardizer
    (the same standardization path the creation side uses; the value-input conversion and the
    standardizer's entry points are recorded in the private registry): a bare number is formatted
    at the standard fixed precision, a unit-bearing value is converted into the
    parameter's unit, and the resulting text is re-parsed as an expression (an unparseable
    result is rejected with the diagnostic recorded in the private registry) and applied as an
    expression edit (the full validation order and write path are recorded in the private
    registry). So the written text comes from the fixed-precision standardization scheme, NOT from a
    shortest-round-trip formatter. cw's shape (shortest read-back text, space, canonical unit)
    may coincide with native for the pin's simple values, but the exact readback is not
    decoded, so agreement is not established; the shapes diverge in general — native truncates
    at 7 significant digits while cw keeps full round-trip precision — so the pin is a
    divergence candidate, not a confirmed match; the exact unit interpretation and the precise
    strings are not decoded. Addresses and member spellings: registry §9. Remaining observable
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
