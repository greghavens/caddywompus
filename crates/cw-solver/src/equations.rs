//! The equation system: named variables tied by equations and inequalities written as text.
//!
//! An equation is `left = right`, `left > right` or `left < right` (the first `=` found
//! decides, then the first `>`, then the first `<`; so `a >= b` is an equation). The
//! character just before the relation is dropped from the left side, so `a = b` and
//! `a > b` read as written, while `a=b` has an empty left side. The equation is kept as the expression `left-(right)`, which an
//! equation asks to be zero, a `>` inequality to be positive and a `<` inequality to be
//! negative.
//!
//! Expressions take numbers, variables, the operators `+ - * / ^` (all left-associative,
//! `^` binding tightest), parentheses and the one-argument functions `sin cos tan asin
//! acos atan exp log10 log sqrt floor ceil round`. A `+` or `-` at the start or right after
//! an opening parenthesis is unary.
//!
//! [`EquationSystem::solve`] solves a system of linear equations directly and anything
//! else (a nonlinear expression or an inequality) by Newton steps with exact derivatives.

use crate::system::linsolve;

/// Why an equation was refused. The codes are the product's.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EquationError {
    /// A word that is neither a number, a function nor a variable of the system.
    UnknownWord = 2,
    /// A character outside the expression alphabet.
    BadCharacter = 3,
    /// Unbalanced parentheses.
    Parentheses = 4,
    /// Nothing to evaluate.
    Empty = 5,
    /// An operator or function without enough operands.
    MissingOperand = 6,
    /// Operands left over.
    Malformed = 7,
    /// No `=`, `>` or `<`.
    NoRelation = 9,
    /// The expression names no variable.
    NoVariable = 10,
}

/// What [`EquationSystem::solve_determined`] found.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DeterminedStatus {
    /// No free variable, or the equations contradict each other.
    Inconsistent,
    /// Every free variable is determined (and was written).
    Unique,
    /// A nonlinear equation or an inequality.
    NotLinear,
    /// No equation, or fewer independent equations than free variables.
    Under,
}

/// A variable handle.
pub type VarId = usize;

/// The relation an equation asks for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Relation {
    /// `left = right`.
    Equal,
    /// `left < right`.
    Less,
    /// `left > right`.
    Greater,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Func {
    Sin,
    Cos,
    Tan,
    Asin,
    Acos,
    Atan,
    Exp,
    Log10,
    Log,
    Sqrt,
    Floor,
    Ceil,
    Round,
}

const FUNCS: [(&str, Func); 13] = [
    ("sin", Func::Sin),
    ("cos", Func::Cos),
    ("tan", Func::Tan),
    ("asin", Func::Asin),
    ("acos", Func::Acos),
    ("atan", Func::Atan),
    ("exp", Func::Exp),
    ("log10", Func::Log10),
    ("log", Func::Log),
    ("sqrt", Func::Sqrt),
    ("floor", Func::Floor),
    ("ceil", Func::Ceil),
    ("round", Func::Round),
];

/// Operator ids: `+ - * / ^ ( )`.
#[derive(Clone, Copy, Debug, PartialEq)]
enum Op {
    Add,
    Sub,
    Mul,
    Div,
    Pow,
    Open,
    Close,
}

impl Op {
    fn of(c: u8) -> Option<Self> {
        Some(match c {
            b'+' => Self::Add,
            b'-' => Self::Sub,
            b'*' => Self::Mul,
            b'/' => Self::Div,
            b'^' => Self::Pow,
            b'(' => Self::Open,
            b')' => Self::Close,
            _ => return None,
        })
    }

    fn precedence(self) -> u32 {
        match self {
            Self::Add | Self::Sub => 10,
            Self::Mul | Self::Div => 20,
            Self::Pow => 30,
            Self::Open | Self::Close => 100,
        }
    }

    fn binary(self) -> bool {
        !matches!(self, Self::Open | Self::Close)
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Token {
    Num(f64),
    Var(VarId),
    Op(Op),
    Func(Func),
}

/// A parsed expression in postfix order, with its evaluation history (the values of every
/// node at the last evaluations, which the derivatives of `floor`, `ceil` and `round`
/// read).
#[derive(Clone, Debug)]
struct Expr {
    rpn: Vec<Token>,
    linear: bool,
    cur: Vec<f64>,
    prev: Vec<f64>,
    prev2: Vec<f64>,
}

#[derive(Clone, Debug)]
struct Equation {
    expr: Expr,
    relation: Relation,
    /// Linear form (set while preparing a linear system): coefficient per variable and
    /// the value at all variables zero.
    linear: Option<(Vec<f64>, f64)>,
}

#[derive(Clone, Debug)]
struct Variable {
    name: String,
    value: f64,
    constant: bool,
    /// A constraint was given this variable as its value.
    drives: bool,
}

/// A value with its derivatives with respect to every variable (`grad` empty for a
/// plain number).
#[derive(Clone, Debug)]
struct Val {
    v: f64,
    grad: Option<Vec<f64>>,
}

impl Val {
    fn num(v: f64) -> Self {
        Self { v, grad: None }
    }
}

/// A system of named variables and equations.
#[derive(Clone, Debug, Default)]
pub struct EquationSystem {
    vars: Vec<Variable>,
    eqs: Vec<Equation>,
    ext_param: Option<f64>,
    /// Set after variable values are written: the next evaluation moves the history on.
    rotate: bool,
    linear_tol: f64,
}

/// The size of a residual entry below which an inequality counts as met.
const INEQUALITY_FLOOR: f64 = 1e-9;

impl EquationSystem {
    /// An empty system; `linear_tolerance` is the system's linear tolerance (the met
    /// test asks the residual sum to be below it).
    #[must_use]
    pub fn new(linear_tolerance: f64) -> Self {
        Self {
            linear_tol: linear_tolerance,
            ..Self::default()
        }
    }

    /// Creates a variable, or returns the existing one of that name with `false`.
    pub fn create_variable(&mut self, name: &str, value: f64) -> (VarId, bool) {
        if let Some(i) = self.vars.iter().position(|v| v.name == name) {
            return (i, false);
        }
        self.vars.push(Variable {
            name: name.to_string(),
            value,
            constant: false,
            drives: false,
        });
        self.invalidate();
        (self.vars.len() - 1, true)
    }

    /// The value of a variable.
    #[must_use]
    pub fn value(&self, var: VarId) -> Option<f64> {
        self.vars.get(var).map(|v| v.value)
    }

    /// Sets a variable's value.
    pub fn set_value(&mut self, var: VarId, value: f64) {
        if let Some(v) = self.vars.get_mut(var) {
            v.value = value;
        }
    }

    /// Makes a variable a constant (the solve keeps it) or a variable again.
    pub fn set_constant(&mut self, var: VarId, constant: bool) {
        if let Some(v) = self.vars.get_mut(var) {
            v.constant = constant;
        }
    }

    /// Whether a constraint was ever given the variable as its value (the mark stays).
    #[must_use]
    pub fn drives(&self, var: VarId) -> bool {
        self.vars.get(var).is_some_and(|v| v.drives)
    }

    pub(crate) fn mark_drives(&mut self, var: VarId) {
        if let Some(v) = self.vars.get_mut(var) {
            v.drives = true;
        }
    }

    /// Whether a variable is a constant.
    #[must_use]
    pub fn is_constant(&self, var: VarId) -> bool {
        self.vars.get(var).is_some_and(|v| v.constant)
    }

    /// The divisor `floor`, `ceil` and `round` apply to their argument (`1` when unset):
    /// `floor(x)` is `floor(x / p)`.
    pub fn set_ext_function_param(&mut self, p: Option<f64>) {
        self.ext_param = p;
    }

    /// Removes every variable and equation.
    pub fn clear(&mut self) {
        self.vars.clear();
        self.eqs.clear();
    }

    /// Adds an equation or inequality.
    ///
    /// # Errors
    /// [`EquationError`] when the text does not parse; the system is unchanged.
    pub fn add_equation(&mut self, text: &str) -> Result<(), EquationError> {
        let (relation, pos) = [
            (b'=', Relation::Equal),
            (b'>', Relation::Greater),
            (b'<', Relation::Less),
        ]
        .iter()
        .find_map(|&(c, r)| text.bytes().position(|b| b == c).map(|p| (r, p)))
        .ok_or(EquationError::NoRelation)?;
        let bytes = text.as_bytes();
        let left_len = pos.checked_sub(1).unwrap_or(bytes.len()).min(bytes.len());
        let mut src = bytes[..left_len].to_vec();
        src.extend_from_slice(b"-(");
        src.extend_from_slice(&bytes[pos + 1..]);
        src.push(b')');
        let expr = self.parse(&src)?;
        self.eqs.push(Equation {
            expr,
            relation,
            linear: None,
        });
        self.invalidate();
        Ok(())
    }

    fn invalidate(&mut self) {
        self.eqs.iter_mut().for_each(|e| e.linear = None);
    }

    fn word(&self, w: &[u8]) -> Result<Token, EquationError> {
        if let Some(v) = strtod_whole(w) {
            return Ok(Token::Num(v));
        }
        let s = std::str::from_utf8(w).map_err(|_| EquationError::UnknownWord)?;
        if let Some(&(_, f)) = FUNCS.iter().find(|(n, _)| *n == s) {
            return Ok(Token::Func(f));
        }
        self.vars
            .iter()
            .position(|v| v.name == s)
            .map(Token::Var)
            .ok_or(EquationError::UnknownWord)
    }

    fn parse(&self, src: &[u8]) -> Result<Expr, EquationError> {
        // Tokens.
        let mut tokens: Vec<Token> = Vec::new();
        let mut word: Vec<u8> = Vec::new();
        for &c in src {
            if c.is_ascii_alphanumeric() || c == b'.' || c == b'_' {
                word.push(c);
                continue;
            }
            if let Some(op) = Op::of(c) {
                if !word.is_empty() {
                    tokens.push(self.word(&word)?);
                    word.clear();
                }
                if matches!(op, Op::Add | Op::Sub)
                    && (tokens.is_empty() || tokens.last() == Some(&Token::Op(Op::Open)))
                {
                    tokens.push(Token::Num(0.0));
                }
                tokens.push(Token::Op(op));
                continue;
            }
            if c != b' ' && c != b'\t' {
                return Err(EquationError::BadCharacter);
            }
        }
        if !word.is_empty() {
            tokens.push(self.word(&word)?);
        }
        let has_var = tokens.iter().any(|t| matches!(t, Token::Var(_)));
        // Postfix order.
        let mut out = Vec::new();
        let mut stack: Vec<Token> = Vec::new();
        for t in tokens {
            match t {
                Token::Num(_) | Token::Var(_) => out.push(t),
                Token::Func(_) | Token::Op(Op::Open) => stack.push(t),
                Token::Op(Op::Close) => {
                    loop {
                        match stack.pop() {
                            None => return Err(EquationError::Parentheses),
                            Some(Token::Op(Op::Open)) => break,
                            Some(x) => out.push(x),
                        }
                    }
                    if let Some(Token::Func(_)) = stack.last() {
                        out.push(stack.pop().unwrap());
                    }
                }
                Token::Op(op) => {
                    while let Some(&Token::Op(top)) = stack.last() {
                        if !top.binary() || top.precedence() < op.precedence() {
                            break;
                        }
                        out.push(stack.pop().unwrap());
                    }
                    stack.push(t);
                }
            }
        }
        while let Some(t) = stack.pop() {
            if matches!(t, Token::Op(Op::Open | Op::Close)) {
                return Err(EquationError::Parentheses);
            }
            out.push(t);
        }
        if out.is_empty() {
            return Err(EquationError::Empty);
        }
        if !has_var {
            return Err(EquationError::NoVariable);
        }
        // Linearity: a stack of "depends on a variable" flags.
        let mut linear = true;
        let mut deps: Vec<bool> = Vec::new();
        for t in &out {
            let arity = match t {
                Token::Num(_) => {
                    deps.push(false);
                    continue;
                }
                Token::Var(_) => {
                    deps.push(true);
                    continue;
                }
                Token::Op(_) => 2,
                Token::Func(_) => 1,
            };
            if deps.len() < arity {
                return Err(EquationError::MissingOperand);
            }
            let args = deps.split_off(deps.len() - arity);
            if args.iter().all(|d| !d) {
                deps.push(false);
                continue;
            }
            let nonlinear = match t {
                Token::Func(_) => true,
                Token::Op(Op::Mul) => args[0] && args[1],
                Token::Op(Op::Div) => args[1],
                Token::Op(Op::Pow) => true,
                _ => false,
            };
            if nonlinear {
                linear = false;
                break;
            }
            deps.push(true);
        }
        if linear && deps.len() != 1 {
            return Err(EquationError::Malformed);
        }
        Ok(Expr {
            rpn: out,
            linear,
            cur: Vec::new(),
            prev: Vec::new(),
            prev2: Vec::new(),
        })
    }

    /// Evaluates expression `e` (derivatives with respect to every variable when `fad`);
    /// `None` on a malformed stack. `rotate` moves the history on first.
    fn eval(
        vars: &[Variable],
        ext: Option<f64>,
        e: &mut Expr,
        fad: bool,
        rotate: bool,
    ) -> Option<Val> {
        if rotate {
            e.prev2 = std::mem::take(&mut e.prev);
            e.prev = std::mem::take(&mut e.cur);
        }
        e.cur.clear();
        let n = vars.len();
        let mut stack: Vec<Val> = Vec::new();
        for t in e.rpn.clone() {
            let val = match t {
                Token::Num(v) => Val::num(v),
                Token::Var(i) => {
                    let v = vars[i].value;
                    if fad {
                        let mut g = vec![0.0; n];
                        g[i] = 1.0;
                        Val { v, grad: Some(g) }
                    } else {
                        Val::num(v)
                    }
                }
                Token::Op(op) => {
                    if stack.len() < 2 {
                        return None;
                    }
                    let b = stack.pop().unwrap();
                    let a = stack.pop().unwrap();
                    binary(op, &a, &b)
                }
                Token::Func(f) => {
                    let a = stack.pop()?;
                    let k = e.cur.len();
                    let p3 = if e.prev.is_empty() {
                        e.cur[k - 1]
                    } else {
                        e.prev[k - 1]
                    };
                    let p4 = if !e.prev2.is_empty() {
                        e.prev2[k - 1]
                    } else if !e.prev.is_empty() {
                        e.prev[k - 1]
                    } else {
                        f64::MAX
                    };
                    func(f, &a, p3, p4, ext)
                }
            };
            e.cur.push(val.v);
            stack.push(val);
        }
        if stack.len() == 1 { stack.pop() } else { None }
    }

    /// The value of equation `i` and its derivatives (an empty gradient for a linear
    /// form); `None` when it does not evaluate.
    fn equation_value(&mut self, i: usize, fad: bool, rotate: bool) -> Option<(f64, Vec<f64>)> {
        let eq = &mut self.eqs[i];
        if let Some((coef, f0)) = &eq.linear {
            let mut s = 0.0;
            for (c, v) in coef.iter().zip(&self.vars) {
                s += c * v.value;
            }
            return Some((s + f0, coef.clone()));
        }
        let v = Self::eval(&self.vars, self.ext_param, &mut eq.expr, fad, rotate)?;
        let g = v.grad.unwrap_or_else(|| vec![0.0; self.vars.len()]);
        Some((v.v, g))
    }

    /// The residual sum: `|value|` of every equation, and of every inequality it breaks
    /// by at least `1e-9`.
    fn residual(&mut self, fad: bool) -> f64 {
        let rotate = std::mem::take(&mut self.rotate);
        let mut sum = 0.0;
        for i in 0..self.eqs.len() {
            let Some((v, _)) = self.equation_value(i, fad, rotate) else {
                continue;
            };
            let counted = match self.eqs[i].relation {
                Relation::Equal => true,
                Relation::Greater => v.abs() >= INEQUALITY_FLOOR && v < 0.0,
                Relation::Less => v.abs() >= INEQUALITY_FLOOR && v > 0.0,
            };
            if counted {
                sum += v.abs();
            }
        }
        sum
    }

    /// Whether every equation and inequality holds: the residual sum is below the linear
    /// tolerance.
    pub fn is_met(&mut self) -> bool {
        let fad = !self.all_linear();
        self.prepare_linear();
        let r = self.residual(fad);
        r < self.linear_tol && -self.linear_tol < r
    }

    fn all_linear(&self) -> bool {
        self.eqs.iter().all(|e| e.expr.linear)
    }

    /// The linear form of every linear equation: the value with every variable at zero, then
    /// with each variable alone at one.
    fn prepare_linear(&mut self) {
        let n = self.vars.len();
        let saved: Vec<f64> = self.vars.iter().map(|v| v.value).collect();
        for i in 0..self.eqs.len() {
            if self.eqs[i].linear.is_some() || !self.eqs[i].expr.linear {
                continue;
            }
            self.vars.iter_mut().for_each(|v| v.value = 0.0);
            let f0 = Self::eval(
                &self.vars,
                self.ext_param,
                &mut self.eqs[i].expr,
                false,
                false,
            )
            .map_or(0.0, |v| v.v);
            let mut coef = vec![0.0; n];
            for (j, c) in coef.iter_mut().enumerate() {
                self.vars.iter_mut().for_each(|v| v.value = 0.0);
                self.vars[j].value = 1.0;
                let f = Self::eval(
                    &self.vars,
                    self.ext_param,
                    &mut self.eqs[i].expr,
                    false,
                    false,
                )
                .map_or(0.0, |v| v.v);
                *c = f + -f0;
            }
            self.eqs[i].linear = Some((coef, f0));
        }
        for (v, s) in self.vars.iter_mut().zip(saved) {
            v.value = s;
        }
    }

    fn free_vars(&self) -> Vec<usize> {
        (0..self.vars.len())
            .filter(|&i| !self.vars[i].constant)
            .collect()
    }

    /// Solves the system. Returns `true` on success; on failure the variables keep (or
    /// are put back to) their values from before the call.
    pub fn solve(&mut self) -> bool {
        if self.vars.is_empty() || self.eqs.is_empty() {
            return false;
        }
        self.prepare_linear();
        if self.all_linear() && self.eqs.iter().all(|e| e.relation == Relation::Equal) {
            return self.solve_linear();
        }
        self.newton(false) || self.newton(true)
    }

    /// Whether any equation names `var`.
    #[must_use]
    pub fn in_equation(&self, var: VarId) -> bool {
        self.eqs
            .iter()
            .any(|e| e.expr.rpn.contains(&Token::Var(var)))
    }

    /// The variables that are not constants, in creation order.
    #[must_use]
    pub fn free_variables(&self) -> Vec<VarId> {
        self.free_vars()
    }

    /// The number of variables.
    #[must_use]
    pub fn variable_count(&self) -> usize {
        self.vars.len()
    }

    /// The direct solve for the free variables when every equation is a linear equation
    /// (tolerances `1e-15`). [`DeterminedStatus::Unique`] writes the values when `write`.
    pub fn solve_determined(&mut self, write: bool) -> DeterminedStatus {
        if self
            .eqs
            .iter()
            .any(|e| !e.expr.linear || e.relation != Relation::Equal)
        {
            return DeterminedStatus::NotLinear;
        }
        self.prepare_linear();
        let free = self.free_vars();
        if free.is_empty() {
            return DeterminedStatus::Inconsistent;
        }
        if self.eqs.is_empty() {
            return DeterminedStatus::Under;
        }
        let (rows, cols) = (self.eqs.len(), free.len());
        let mut a = vec![0.0; rows * cols];
        let mut b = vec![0.0; rows];
        for (r, eq) in self.eqs.iter().enumerate() {
            let (coef, f0) = eq.linear.as_ref().unwrap();
            for (c, &j) in free.iter().enumerate() {
                a[r * cols + c] = coef[j];
            }
            let mut fixed = 0.0;
            if free.len() < self.vars.len() {
                for (j, v) in self.vars.iter().enumerate() {
                    if v.constant {
                        fixed += v.value * coef[j];
                    }
                }
            }
            b[r] = -f0 - fixed;
        }
        match linsolve::classify(&a, &b, rows, cols, 1e-15, 1e-15) {
            linsolve::Determined::Inconsistent => DeterminedStatus::Inconsistent,
            linsolve::Determined::Under => DeterminedStatus::Under,
            linsolve::Determined::Unique(x) => {
                if write {
                    for (&j, v) in free.iter().zip(x) {
                        self.vars[j].value = v;
                    }
                }
                DeterminedStatus::Unique
            }
        }
    }

    /// Writes the free variables' values (in [`Self::free_variables`] order) for the
    /// next evaluation, which moves the expression histories on when a value changed.
    pub(crate) fn load_free(&mut self, x: &[f64]) {
        let free = self.free_vars();
        let same = free.iter().zip(x).all(|(&j, &v)| self.vars[j].value == v);
        if !same {
            self.set_free(&free, x);
        }
    }

    /// Sets the linear tolerance the met test compares against.
    pub fn set_linear_tolerance(&mut self, tol: f64) {
        self.linear_tol = tol;
    }

    /// The rows the equations add to a sketch solve, one per equation: the value and its
    /// derivatives along every variable. An inequality that holds gives an empty row.
    pub(crate) fn sketch_rows(&mut self) -> Vec<(f64, Vec<f64>)> {
        self.prepare_linear();
        let fad = !self.all_linear();
        let n = self.vars.len();
        let mut out = Vec::with_capacity(self.eqs.len());
        for i in 0..self.eqs.len() {
            let rotate = std::mem::take(&mut self.rotate);
            let (v, g) = self
                .equation_value(i, fad, rotate)
                .unwrap_or((0.0, vec![0.0; n]));
            let keep = match self.eqs[i].relation {
                Relation::Equal => true,
                Relation::Greater => v < 0.0,
                Relation::Less => v > 0.0,
            };
            out.push(if keep { (v, g) } else { (0.0, vec![0.0; n]) });
        }
        out
    }

    /// The residual sum the met test compares against the linear tolerance.
    pub(crate) fn residual_sum(&mut self) -> f64 {
        let fad = !self.all_linear();
        self.prepare_linear();
        self.residual(fad)
    }

    /// The number of equations.
    #[must_use]
    pub fn equation_count(&self) -> usize {
        self.eqs.len()
    }

    fn solve_linear(&mut self) -> bool {
        if self.is_met() {
            return true;
        }
        let free = self.free_vars();
        let (rows, cols) = (self.eqs.len(), free.len());
        if rows == 0 || cols == 0 {
            return false;
        }
        let mut a = vec![0.0; rows * cols];
        let mut b = vec![0.0; rows];
        for (r, eq) in self.eqs.iter().enumerate() {
            let (coef, f0) = eq.linear.as_ref().unwrap();
            for (c, &j) in free.iter().enumerate() {
                a[r * cols + c] = coef[j];
            }
            let mut fixed = 0.0;
            for (j, v) in self.vars.iter().enumerate() {
                if v.constant {
                    fixed += v.value * coef[j];
                }
            }
            b[r] = -f0 - fixed;
        }
        let Ok(x) = linsolve::solve_with(&a, &b, rows, cols, 1e-15, 1e-15) else {
            return false;
        };
        for (&j, xv) in free.iter().zip(x) {
            self.vars[j].value = xv;
        }
        self.is_met()
    }

    fn set_free(&mut self, free: &[usize], x: &[f64]) {
        for (&j, &v) in free.iter().zip(x) {
            self.vars[j].value = v;
        }
        self.rotate = true;
    }

    /// One Newton pass: thresholds `1e-12` (first pass) or `1e-9` (second pass, which
    /// also searches along a rising step).
    fn newton(&mut self, second: bool) -> bool {
        let fad = !self.all_linear();
        let free = self.free_vars();
        if self.is_met() {
            return true;
        }
        let (n_eq, n_var) = (self.eqs.len(), free.len());
        if n_eq == 0 || n_var == 0 {
            return false;
        }
        let thr = if second { 1e-9 } else { 1e-12 };
        let original: Vec<f64> = free.iter().map(|&j| self.vars[j].value).collect();
        let mut r0 = self.residual(fad);
        if r0 > thr {
            let mut iter = 0;
            loop {
                let x0: Vec<f64> = free.iter().map(|&j| self.vars[j].value).collect();
                let Some(dx) = self.newton_step(&free, fad) else {
                    break;
                };
                let step = |s: &mut Self, t: f64| {
                    let x: Vec<f64> = x0.iter().zip(&dx).map(|(a, d)| t * d + a).collect();
                    s.set_free(&free, &x);
                    s.residual(fad)
                };
                let mut r1 = step(self, 1.0);
                if r0 < r1 {
                    if !second {
                        if r0 <= 1e-9 {
                            self.set_free(&free, &x0);
                            break;
                        }
                    } else {
                        let rh = step(self, 0.5);
                        let den = (r1 * 4.0 - rh * 8.0) + r0 * 4.0;
                        if self.linear_tol <= den.abs() {
                            let mut t = ((r1 - rh * 4.0) + r0 * 3.0) / den;
                            if t < 0.01 {
                                t = 0.01;
                            } else if 1.0 < t {
                                t = 0.5;
                            }
                            r1 = step(self, t);
                        }
                        if r0 < r1 {
                            r1 = step(self, 0.01);
                        }
                    }
                }
                let norm = dx.iter().map(|d| d * d).sum::<f64>().sqrt();
                if norm <= thr
                    || r1 <= thr
                    || 99_999_999.0 < r1
                    || (iter > 19 && (r0 - r1) / r0 < 0.01)
                    || iter > 99
                {
                    break;
                }
                iter += 1;
                r0 = r1;
            }
        }
        if self.is_met() {
            return true;
        }
        self.set_free(&free, &original);
        false
    }

    /// The Newton step `J dx = −v` over the free variables: one row per equation and per
    /// broken inequality.
    fn newton_step(&mut self, free: &[usize], fad: bool) -> Option<Vec<f64>> {
        let (n_eq, cols) = (self.eqs.len(), free.len());
        let mut a = vec![0.0; n_eq * cols];
        let mut b = vec![0.0; n_eq];
        let mut row = 0;
        for i in 0..n_eq {
            let rotate = std::mem::take(&mut self.rotate);
            let (v, g) = self
                .equation_value(i, fad, rotate)
                .unwrap_or((0.0, vec![0.0; self.vars.len()]));
            let keep = match self.eqs[i].relation {
                Relation::Equal => true,
                Relation::Greater => v < 0.0,
                Relation::Less => v > 0.0,
            };
            if !keep {
                continue;
            }
            b[row] = -v;
            for (c, &j) in free.iter().enumerate() {
                a[row * cols + c] = g[j];
            }
            row += 1;
        }
        linsolve::solve_with(&a, &b, n_eq, cols, 1e-15, 1e-15).ok()
    }
}

fn binary(op: Op, a: &Val, b: &Val) -> Val {
    let v = match op {
        Op::Add => a.v + b.v,
        Op::Sub => a.v - b.v,
        Op::Mul => a.v * b.v,
        Op::Div => a.v / b.v,
        Op::Pow => a.v.powf(b.v),
        Op::Open | Op::Close => f64::NAN,
    };
    let grad = match (&a.grad, &b.grad) {
        (None, None) => None,
        (Some(ga), None) => Some(match op {
            Op::Mul => ga.iter().map(|d| b.v * d).collect(),
            Op::Div => ga.iter().map(|d| d / b.v).collect(),
            Op::Pow => {
                let p = a.v.powf(b.v - 1.0);
                ga.iter().map(|d| p * b.v * d).collect()
            }
            _ => ga.clone(),
        }),
        (None, Some(gb)) => Some(match op {
            Op::Sub => gb.iter().map(|d| -d).collect(),
            Op::Mul => gb.iter().map(|d| a.v * d).collect(),
            Op::Div => {
                let q = a.v / b.v;
                gb.iter().map(|d| d * -q / b.v).collect()
            }
            Op::Pow => {
                let l = a.v.ln();
                gb.iter().map(|d| v * d * l).collect()
            }
            _ => gb.clone(),
        }),
        (Some(ga), Some(gb)) => Some(match op {
            Op::Add => ga.iter().zip(gb).map(|(x, y)| x + y).collect(),
            Op::Sub => ga.iter().zip(gb).map(|(x, y)| x - y).collect(),
            Op::Mul => ga.iter().zip(gb).map(|(x, y)| y * a.v + x * b.v).collect(),
            Op::Div => {
                let q = a.v / b.v;
                ga.iter().zip(gb).map(|(x, y)| (x - y * q) / b.v).collect()
            }
            Op::Pow => {
                let l = a.v.ln();
                ga.iter()
                    .zip(gb)
                    .map(|(x, y)| (l * y + (b.v / a.v) * x) * v)
                    .collect()
            }
            Op::Open | Op::Close => vec![f64::NAN; ga.len()],
        }),
    };
    Val { v, grad }
}

fn func(f: Func, a: &Val, prev: f64, prev2: f64, ext: Option<f64>) -> Val {
    let x = a.v;
    let p = ext.unwrap_or(1.0);
    let v = match f {
        Func::Sin => x.sin(),
        Func::Cos => x.cos(),
        Func::Tan => x.tan(),
        Func::Asin => x.asin(),
        Func::Acos => x.acos(),
        Func::Atan => x.atan(),
        Func::Exp => x.exp(),
        Func::Log10 => x.log10(),
        Func::Log => x.ln(),
        Func::Sqrt => x.sqrt(),
        Func::Floor => (x / p).floor(),
        Func::Ceil => (x / p).ceil(),
        Func::Round => (x / p).round(),
    };
    let Some(ga) = &a.grad else {
        return Val::num(v);
    };
    // A step function is flat while its argument settles inside the current step.
    let flat = |lo: f64, hi: f64| {
        let moved = (x - prev).abs() > 1e-9;
        let was_moving = (prev - prev2).abs() > 1e-9;
        let q = prev / p;
        moved != was_moving && lo <= q && q < hi
    };
    let scale = |k: f64| ga.iter().map(|d| d * k).collect::<Vec<_>>();
    let grad = match f {
        Func::Sin => scale(x.cos()),
        Func::Cos => ga.iter().map(|d| -x.sin() * d).collect(),
        Func::Tan => scale(v * v + 1.0),
        Func::Asin => ga.iter().map(|d| d / (1.0 - x * x).sqrt()).collect(),
        Func::Acos => ga.iter().map(|d| -d / (1.0 - x * x).sqrt()).collect(),
        Func::Atan => ga.iter().map(|d| d / (x * x + 1.0)).collect(),
        Func::Exp => scale(v),
        Func::Log10 => ga
            .iter()
            .map(|d| d / (std::f64::consts::LN_10 * x))
            .collect(),
        Func::Log => ga.iter().map(|d| d / x).collect(),
        Func::Sqrt => ga.iter().map(|d| d / (v + v)).collect(),
        Func::Floor | Func::Ceil | Func::Round => {
            let (lo, hi) = match f {
                Func::Floor => (v, v + 1.0),
                Func::Ceil => (v - 1.0, v),
                _ => (v - 0.5, v + 0.5),
            };
            if flat(lo, hi) {
                vec![0.0; ga.len()]
            } else {
                ga.iter().map(|d| d / p).collect()
            }
        }
    };
    Val {
        v,
        grad: Some(grad),
    }
}

/// The value of `w` when a C `strtod` reads all of it (decimal with optional fraction and
/// exponent digits, hexadecimal with `0x`, `inf`, `infinity` and `nan` in any case); the
/// word holds only letters, digits, `.` and `_`, so it carries no sign.
fn strtod_whole(w: &[u8]) -> Option<f64> {
    let s = std::str::from_utf8(w).ok()?;
    let lower = s.to_ascii_lowercase();
    match lower.as_str() {
        "inf" | "infinity" => return Some(f64::INFINITY),
        "nan" => return Some(f64::NAN),
        _ => {}
    }
    if let Some(h) = lower.strip_prefix("0x") {
        return hex_float(h);
    }
    let b = lower.as_bytes();
    let mut i = 0;
    let digits = |i: &mut usize| {
        let s = *i;
        while *i < b.len() && b[*i].is_ascii_digit() {
            *i += 1;
        }
        *i - s
    };
    let int = digits(&mut i);
    let mut frac = 0;
    if i < b.len() && b[i] == b'.' {
        i += 1;
        frac = digits(&mut i);
    }
    if int + frac == 0 {
        return None;
    }
    if i < b.len() && b[i] == b'e' {
        let mut j = i + 1;
        if digits(&mut j) == 0 {
            return None;
        }
        i = j;
    }
    if i != b.len() {
        return None;
    }
    lower.parse().ok()
}

fn hex_float(h: &str) -> Option<f64> {
    let (mant, exp) = match h.find('p') {
        Some(k) => (&h[..k], Some(&h[k + 1..])),
        None => (h, None),
    };
    let (ip, fp) = match mant.find('.') {
        Some(k) => (&mant[..k], &mant[k + 1..]),
        None => (mant, ""),
    };
    if ip.is_empty() && fp.is_empty() {
        return None;
    }
    let mut v = 0.0f64;
    for c in ip.chars() {
        v = v * 16.0 + f64::from(c.to_digit(16)?);
    }
    let mut scale = 1.0 / 16.0;
    for c in fp.chars() {
        v += f64::from(c.to_digit(16)?) * scale;
        scale /= 16.0;
    }
    if let Some(e) = exp {
        if e.is_empty() || !e.bytes().all(|c| c.is_ascii_digit()) {
            return None;
        }
        v *= 2f64.powi(e.parse::<i32>().ok()?);
    }
    Some(v)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sys() -> EquationSystem {
        EquationSystem::new(1e-8)
    }

    #[test]
    fn linear_system_is_solved_directly() {
        let mut s = sys();
        let (a, _) = s.create_variable("a", 0.0);
        let (b, _) = s.create_variable("b", 0.0);
        s.add_equation("a + b = 10").unwrap();
        s.add_equation("a - b = 2").unwrap();
        assert!(s.solve());
        assert!((s.value(a).unwrap() - 6.0).abs() < 1e-12);
        assert!((s.value(b).unwrap() - 4.0).abs() < 1e-12);
    }

    #[test]
    fn constants_keep_their_values() {
        let mut s = sys();
        let (a, _) = s.create_variable("a", 3.0);
        let (b, _) = s.create_variable("b", 0.0);
        s.set_constant(a, true);
        s.add_equation("b = 2*a + 1").unwrap();
        assert!(s.solve());
        assert_eq!(s.value(a), Some(3.0));
        assert!((s.value(b).unwrap() - 7.0).abs() < 1e-12);
    }

    #[test]
    fn nonlinear_equation_is_solved_by_newton() {
        let mut s = sys();
        let (x, _) = s.create_variable("x", 1.0);
        s.add_equation("x^2 = 2").unwrap();
        assert!(s.solve());
        assert!((s.value(x).unwrap() - 2f64.sqrt()).abs() < 1e-8);
        let mut s = sys();
        let (y, _) = s.create_variable("y", 0.5);
        s.add_equation("sin(y) = 0.5").unwrap();
        assert!(s.solve());
        assert!((s.value(y).unwrap() - std::f64::consts::FRAC_PI_6).abs() < 1e-8);
    }

    #[test]
    fn inequality_moves_only_when_broken() {
        let mut s = sys();
        let (x, _) = s.create_variable("x", 5.0);
        s.add_equation("x > 3").unwrap();
        assert!(s.solve());
        assert_eq!(s.value(x), Some(5.0));
        s.set_value(x, 1.0);
        assert!(s.solve());
        assert!((s.value(x).unwrap() - 3.0).abs() < 1e-8);
    }

    #[test]
    fn failed_solve_restores_the_values() {
        let mut s = sys();
        let (x, _) = s.create_variable("x", 0.5);
        s.add_equation("x*x = 0 - 1").unwrap();
        assert!(!s.solve());
        assert_eq!(s.value(x), Some(0.5));
    }

    #[test]
    fn existing_name_returns_the_same_variable() {
        let mut s = sys();
        let (a, new_a) = s.create_variable("a", 1.0);
        let (b, new_b) = s.create_variable("a", 9.0);
        assert!(new_a && !new_b);
        assert_eq!(a, b);
        assert_eq!(s.value(a), Some(1.0));
    }

    #[test]
    fn parse_errors_carry_the_codes() {
        let mut s = sys();
        s.create_variable("a", 0.0);
        assert_eq!(s.add_equation("a + 1"), Err(EquationError::NoRelation));
        assert_eq!(s.add_equation("a + q = 1"), Err(EquationError::UnknownWord));
        assert_eq!(
            s.add_equation("a # 2 = 1"),
            Err(EquationError::BadCharacter)
        );
        assert_eq!(s.add_equation("(a = 1"), Err(EquationError::Parentheses));
        assert_eq!(s.add_equation("1 = 2"), Err(EquationError::NoVariable));
        assert_eq!(
            s.add_equation("a + = 1"),
            Err(EquationError::MissingOperand)
        );
    }

    #[test]
    fn relation_drops_the_character_before_it() {
        let mut s = sys();
        let (a, _) = s.create_variable("a", 0.0);
        // `a=4` keeps an empty left side: the equation reads `-(4)`, with no variable.
        assert_eq!(s.add_equation("a=4"), Err(EquationError::NoVariable));
        s.add_equation("a =4").unwrap();
        assert!(s.solve());
        assert!((s.value(a).unwrap() - 4.0).abs() < 1e-12);
    }

    #[test]
    fn unary_minus_and_precedence() {
        let mut s = sys();
        let (a, _) = s.create_variable("a", 0.0);
        s.add_equation("a = -2 + 3*2^2 - (-1)").unwrap();
        assert!(s.solve());
        assert!((s.value(a).unwrap() - 11.0).abs() < 1e-12);
    }

    #[test]
    fn determined_solve_classifies_the_linear_system() {
        let mut s = sys();
        let (a, _) = s.create_variable("a", 0.0);
        let (b, _) = s.create_variable("b", 0.0);
        s.add_equation("a + b = 3").unwrap();
        assert_eq!(s.solve_determined(true), DeterminedStatus::Under);
        s.add_equation("a - b = 1").unwrap();
        assert_eq!(s.solve_determined(true), DeterminedStatus::Unique);
        assert!((s.value(a).unwrap() - 2.0).abs() < 1e-12);
        assert!((s.value(b).unwrap() - 1.0).abs() < 1e-12);
        s.add_equation("a = 5").unwrap();
        assert_eq!(s.solve_determined(true), DeterminedStatus::Inconsistent);
        let mut s = sys();
        s.create_variable("x", 1.0);
        s.add_equation("x*x = 4").unwrap();
        assert_eq!(s.solve_determined(true), DeterminedStatus::NotLinear);
    }

    #[test]
    fn floor_divides_by_the_extra_parameter() {
        let mut s = sys();
        let (a, _) = s.create_variable("a", 0.0);
        let (b, _) = s.create_variable("b", 7.5);
        s.set_constant(b, true);
        s.set_ext_function_param(Some(2.0));
        s.add_equation("a = floor(b)").unwrap();
        assert!(s.solve());
        assert!((s.value(a).unwrap() - 3.0).abs() < 1e-9);
    }
}
