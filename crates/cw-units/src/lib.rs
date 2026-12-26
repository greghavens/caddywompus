//! Units of measure: definitions, conversion, parsing and formatting.
//!
//! The crate holds two independent unit engines:
//!
//! * The **parameter unit system** (crate root): 93 simple units, magnitude prefixes, complex
//!   units built with `*`, `/` and `^`, conversion through internal units (length cm, mass kg,
//!   time s, angle rad, temperature K, current A, amount mol, luminous intensity cd) and value
//!   display. Every parameter, dimension and API value uses it.
//! * The **material-property unit engine** ([`material`]): 79 groups and 835 units addressed by
//!   integer ids, converting through SI with dimension tags, plus a number formatter and a
//!   quantity parser.
//!
//! ```
//! use cw_units::{convert, parse_unit};
//!
//! assert_eq!(convert(2.0, "in", "internalUnits", None).unwrap(), 5.08);
//! assert_eq!(convert(18.0, "in", "ft", None).unwrap(), 1.5);
//! assert_eq!(parse_unit("cm*cm*cm/s").unwrap().to_string(), "cm^3 / s");
//! assert!(convert(1.0, "mm", "deg", None).is_err());
//! ```

#![warn(missing_docs)]

pub mod complex;
pub mod convert;
pub mod dims;
pub mod display;
pub mod error;
pub mod lex;
pub mod material;
pub mod parse;
pub mod prefix;
pub mod simple;
pub mod system;

pub use complex::{ComplexUnit, MAX_POWER, Spelling, UnitFactor};
pub use convert::{
    Conversion, DEFAULT_DISTANCE, INTERNAL_UNITS, UnitSpec, convert, convert_difference,
    convert_units, resolve_units,
};
pub use dims::{Dimensions, Quantity};
pub use display::{
    DegreeDisplay, DisplaySettings, FootAndInchDisplay, FormatOptions, default_length_units,
    format_internal_value, format_units, format_units_with, format_value, format_value_in,
};
pub use error::{
    API_FAILURE_VALUE, EXPRESSION_ERROR_CODE, INTERNAL_ERROR_CODE, INVALID_ARGUMENT_ERROR_CODE,
    UnitError,
};
pub use parse::{lookup_spelling, parse_unit, resolve_name};
pub use prefix::Prefix;
pub use simple::{SIMPLE_UNITS, SimpleUnit, SimpleUnitDef};
pub use system::{
    DistanceUnits, ForceUnits, MassUnits, UnitContext, UnitSystem, force_unit_string,
};
