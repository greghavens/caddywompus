//! Built-in functions and constants.

use cw_units::{ComplexUnit, Prefix, SimpleUnit, UnitFactor};

/// A built-in function. Arguments are separated by `;`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Function {
    /// Cosine of an angle.
    Cos,
    /// Inverse cosine of the raw internal value; the result is in radians.
    Acos,
    /// Hyperbolic cosine; its argument is read like an angle.
    Cosh,
    /// Inverse hyperbolic cosine of the raw internal value; the result is in radians.
    Acosh,
    /// Sine of an angle.
    Sin,
    /// Inverse sine of the raw internal value; the result is in radians.
    Asin,
    /// Hyperbolic sine; its argument is read like an angle.
    Sinh,
    /// Inverse hyperbolic sine of the raw internal value; the result is in radians.
    Asinh,
    /// Tangent of an angle.
    Tan,
    /// Inverse tangent of the raw internal value; the result is in radians.
    Atan,
    /// Hyperbolic tangent; its argument is read like an angle.
    Tanh,
    /// Inverse hyperbolic tangent of the raw internal value; the result is in radians.
    Atanh,
    /// Square root; the unit must be a perfect square.
    Sqrt,
    /// Exponential of a unitless value.
    Exp,
    /// `pow(x; n)`, the same as `x ^ n`.
    Pow,
    /// Natural logarithm of a unitless value.
    Ln,
    /// Base-10 logarithm of a unitless value.
    Log,
    /// Largest whole number not above the value, in the value's unit.
    Floor,
    /// Smallest whole number not below the value, in the value's unit.
    Ceil,
    /// Nearest whole number in the value's unit.
    Round,
    /// Absolute value.
    Abs,
    /// 1 for a value above zero, else 0; unitless.
    Sign,
    /// The larger of two values of equivalent units (the first on a tie).
    Max,
    /// The smaller of two values of equivalent units (the first on a tie).
    Min,
    /// `if(condition; a; b)`.
    If,
    /// Boolean negation.
    Not,
    /// A random number in `[0, 1]`, both ends included.
    Random,
}

impl Function {
    /// All functions in token order.
    pub const ALL: [Function; 27] = [
        Function::Cos,
        Function::Acos,
        Function::Cosh,
        Function::Acosh,
        Function::Sin,
        Function::Asin,
        Function::Sinh,
        Function::Asinh,
        Function::Tan,
        Function::Atan,
        Function::Tanh,
        Function::Atanh,
        Function::Sqrt,
        Function::Exp,
        Function::Pow,
        Function::Ln,
        Function::Log,
        Function::Floor,
        Function::Ceil,
        Function::Round,
        Function::Abs,
        Function::Sign,
        Function::Max,
        Function::Min,
        Function::If,
        Function::Not,
        Function::Random,
    ];

    /// The function's name as written.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Function::Cos => "cos",
            Function::Acos => "acos",
            Function::Cosh => "cosh",
            Function::Acosh => "acosh",
            Function::Sin => "sin",
            Function::Asin => "asin",
            Function::Sinh => "sinh",
            Function::Asinh => "asinh",
            Function::Tan => "tan",
            Function::Atan => "atan",
            Function::Tanh => "tanh",
            Function::Atanh => "atanh",
            Function::Sqrt => "sqrt",
            Function::Exp => "exp",
            Function::Pow => "pow",
            Function::Ln => "ln",
            Function::Log => "log",
            Function::Floor => "floor",
            Function::Ceil => "ceil",
            Function::Round => "round",
            Function::Abs => "abs",
            Function::Sign => "sign",
            Function::Max => "max",
            Function::Min => "min",
            Function::If => "if",
            Function::Not => "not",
            Function::Random => "random",
        }
    }

    /// The function with this exact (case-sensitive) name.
    #[must_use]
    pub fn from_name(s: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|f| f.name() == s)
    }

    /// The number of arguments: `(minimum, maximum)`; `None` maximum for no limit.
    #[must_use]
    pub const fn arity(self) -> (usize, Option<usize>) {
        match self {
            Function::Pow => (2, Some(2)),
            Function::If => (3, Some(3)),
            Function::Max | Function::Min => (2, Some(2)),
            Function::Random => (0, Some(0)),
            _ => (1, Some(1)),
        }
    }

    /// Whether the function reads its argument as an angle (a unitless argument in the
    /// trigonometric argument unit) and returns a unitless value.
    #[must_use]
    pub const fn is_trig(self) -> bool {
        matches!(
            self,
            Function::Cos
                | Function::Cosh
                | Function::Sin
                | Function::Sinh
                | Function::Tan
                | Function::Tanh
        )
    }

    /// Whether the function acts on its argument's raw internal value and returns radians.
    #[must_use]
    pub const fn is_inverse_trig(self) -> bool {
        matches!(
            self,
            Function::Acos
                | Function::Acosh
                | Function::Asin
                | Function::Asinh
                | Function::Atan
                | Function::Atanh
        )
    }
}

/// A named numeric constant.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum Constant {
    /// π, unitless.
    Pi,
    /// Euler's number, unitless.
    E,
    /// Standard gravity, 980.665 cm/s².
    Gravity,
    /// The speed of light, 29979245800 cm/s.
    SpeedOfLight,
}

const CENTIMETER: UnitFactor = UnitFactor {
    unit: SimpleUnit::Meter,
    prefix: Some(Prefix::Centi),
    power: 1,
    spelling: cw_units::Spelling::Symbol,
};

const fn per_second(power: i8) -> UnitFactor {
    UnitFactor {
        unit: SimpleUnit::Second,
        prefix: None,
        power: -power,
        spelling: cw_units::Spelling::Symbol,
    }
}

impl Constant {
    /// All constants.
    pub const ALL: [Constant; 4] = [
        Constant::Pi,
        Constant::E,
        Constant::Gravity,
        Constant::SpeedOfLight,
    ];

    /// The constant's name as written.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Constant::Pi => "PI",
            Constant::E => "E",
            Constant::Gravity => "Gravity",
            Constant::SpeedOfLight => "SpeedOfLight",
        }
    }

    /// The constant with this exact name.
    #[must_use]
    pub fn from_name(s: &str) -> Option<Self> {
        Self::ALL.into_iter().find(|c| c.name() == s)
    }

    /// The value in internal units.
    #[must_use]
    pub const fn value(self) -> f64 {
        match self {
            // Exactly 3.141592653589793 and 2.718281828459045, as in Fusion.
            Constant::Pi => core::f64::consts::PI,
            Constant::E => core::f64::consts::E,
            Constant::Gravity => 980.665,
            Constant::SpeedOfLight => 29979245800.0,
        }
    }

    /// The unit attached to the constant (unitless for `PI` and `E`).
    #[must_use]
    pub fn unit(self) -> ComplexUnit {
        let mut u = ComplexUnit::UNITLESS;
        match self {
            Constant::Pi | Constant::E => {}
            Constant::Gravity => {
                // Two factors always fit.
                let _ = u.push(CENTIMETER);
                let _ = u.push(per_second(2));
            }
            Constant::SpeedOfLight => {
                let _ = u.push(CENTIMETER);
                let _ = u.push(per_second(1));
            }
        }
        u
    }
}

/// Words that are operators of the language and cannot be parameter names (`true` and `false`
/// can: a parameter of that name hides the boolean).
pub const KEYWORDS: [&str; 2] = ["and", "or"];
