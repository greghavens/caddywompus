//! Parameter expression language: parsing and evaluation with units.
//!
//! Expressions drive every parameter, dimension and value input of a design. They combine
//! numbers with units (`10 mm`, `5"`, `30°`, `1 ft 2 in`), parameter references, the operators
//! `+ - * / % ^`, comparisons (`> < >= <= == <>`), `and` / `or`, the constants `PI`, `E`,
//! `Gravity`, `SpeedOfLight`, `true`, `false`, quoted text and the built-in functions (`sin`,
//! `sqrt`, `pow`, `floor`, `max`, `if`, ...). Function arguments are separated by `;`.
//!
//! Values are computed in internal units (length cm, angle rad, mass kg, time s; derived units
//! follow), with dimension checking and implicit units: a bare number takes the unit of the
//! operand it is added to or compared with, or else the expected unit.
//!
//! An expression is parsed once into a flat syntax tree, type-checked with units resolved, and
//! compiled to a compact bytecode that evaluates without heap allocation.
//!
//! ```
//! use cw_expr::{CompileOptions, Expected, Expression, NoVariables, evaluate_expression};
//! use cw_units::{UnitContext, UnitSystem, parse_unit};
//!
//! let ctx = UnitContext::for_system(UnitSystem::MillimeterGram);
//! // A bare number takes the expected unit: 1 mm is 0.1 cm.
//! assert_eq!(evaluate_expression("1", "mm", &ctx, &NoVariables).unwrap(), 0.1);
//! assert!((evaluate_expression("1cm + 1in", "cm", &ctx, &NoVariables).unwrap() - 3.54).abs() < 1e-12);
//!
//! // Compile once, evaluate many times.
//! let opts = CompileOptions::expecting(Expected::Unit(parse_unit("mm").unwrap()));
//! let e = Expression::compile("max(2; 3 mm) * 2", &opts, &NoVariables).unwrap();
//! assert!((e.evaluate(&NoVariables).unwrap() - 0.6).abs() < 1e-12);
//! ```

#![warn(missing_docs)]

pub mod api;
pub mod ast;
pub mod compile;
pub mod error;
mod eval;
pub mod format;
pub mod functions;
mod lexer;
pub mod params;
pub mod parser;
pub mod policy;
pub mod text;
mod vm;

pub use api::{
    evaluate_expression, expected_from_units, is_valid_expression, standardize_error_code,
    standardize_expression,
};
pub use ast::{Ast, BinOp, Node, NodeId, NodeKind, NumericDetails};
pub use compile::{
    CompileOptions, Expected, Expression, NoVariables, ResultType, Variable, VariableKind,
    VariableRef, VariableResolver,
};
pub use error::{
    CYCLIC_PARAMETER_REFERENCE_ERROR, ErrorKind, ExprError,
    PARAMETER_REFERENCED_BY_OTHER_PARAMETER_ERROR, STANDARDIZE_EMPTY_ERROR_CODE,
};
pub use eval::Value;
pub use format::EquationContext;
pub use functions::{Constant, Function};
pub use params::{
    ParamId, Parameter, ParameterEdit, ParameterError, ParameterKind, ParameterTable,
    ParameterUnit, is_valid_parameter_name,
};
pub use parser::{Lookup, ParseOptions, parse, parse_value_input, parse_with};
pub use text::{
    TextPart, compile_curly_braces, curly_braces_to_expression, evaluate_curly_braces,
    expression_to_curly_braces, expression_to_literal_text, literal_text_to_expression,
    split_curly_braces,
};
pub use vm::{VariableValues, set_random_seed};
