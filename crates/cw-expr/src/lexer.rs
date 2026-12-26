//! Lexer: expression text to tokens. The tokenizer lives in `cw_units::lex`, which reads unit
//! strings with it too.

pub(crate) use cw_units::lex::{
    LexOptions, SpecialUnit, Tok, Token, scan_text, tokenize, utf16_index,
};
