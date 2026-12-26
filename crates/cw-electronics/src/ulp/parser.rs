//! Parse a token stream and bind references to frame slots.
use super::{
    ast::*,
    builtins::{self, Builtin},
    consts,
    error::{UlpError, UlpResult as Result},
    lexer::{self, Tok, Token},
    types::*,
};
use std::{collections::BTreeMap, rc::Rc};

#[derive(Clone, Copy)]
enum Binding {
    Var(VarRef, Ty),
    Int(i32),
    Func(u32),
}
struct Parser {
    tokens: Vec<Token>,
    i: usize,
    scopes: Vec<BTreeMap<String, Binding>>,
    slots: u32,
    depth: usize,
    prog: Program,
}

/// Parse a program. Includes must be supplied explicitly with [parse_with_includes].
pub fn parse(file: &str, source: &[u8]) -> Result<Program> {
    parse_with_includes(file, source, &BTreeMap::new())
}
/// Load includes from a caller-supplied set, without accessing host files.
pub fn parse_with_includes(
    file: &str,
    source: &[u8],
    includes: &BTreeMap<String, Vec<u8>>,
) -> Result<Program> {
    let mut prog = Program {
        files: vec![],
        functions: vec![],
        globals: vec![],
        top: vec![],
        top_slots: 0,
        main: None,
        usage: vec![],
        require: None,
    };
    let mut tokens = vec![];
    fn expand(
        name: &str,
        src: &[u8],
        includes: &BTreeMap<String, Vec<u8>>,
        p: &mut Program,
        out: &mut Vec<Token>,
        depth: u32,
    ) -> Result<()> {
        if depth > 32 || p.files.len() >= 4096 {
            return Err(UlpError::io(name, "include nesting or file count exceeded"));
        }
        let id = p.files.len() as u16;
        p.files.push(name.into());
        for token in lexer::tokenize(src, id, name)? {
            match token.kind {
                Tok::Eof if id != 0 => (),
                Tok::Include(path) => {
                    let path = String::from_utf8_lossy(&path);
                    let data = includes
                        .get(path.as_ref())
                        .ok_or_else(|| UlpError::io(&path, "missing include"))?;
                    expand(&path, data, includes, p, out, depth + 1)?
                }
                Tok::Usage(v) => {
                    if id == 0 {
                        p.usage.extend(v)
                    }
                }
                Tok::Require(n) => p.require = Some(p.require.unwrap_or_default().max(n)),
                _ => out.push(token),
            }
            if out.len() > 1_000_000 {
                return Err(UlpError::io(name, "program too large"));
            }
        }
        Ok(())
    }
    expand(file, source, includes, &mut prog, &mut tokens, 0)?;
    let mut p = Parser {
        tokens,
        i: 0,
        scopes: vec![BTreeMap::new()],
        slots: 0,
        depth: 0,
        prog,
    };
    while p.peek() != &Tok::Eof {
        let stmt = p.statement()?;
        p.prog.top.push(stmt)
    }
    p.prog.top_slots = p.slots;
    Ok(p.prog)
}
fn base(name: &str) -> Option<Base> {
    Some(match name {
        "int" => Base::Int,
        "real" => Base::Real,
        "char" => Base::Char,
        "string" => Base::Str,
        "void" => Base::Void,
        _ => Base::Obj(ObjType::from_name(name)?),
    })
}
fn binary(s: &str) -> Option<(u8, BinOp)> {
    use BinOp::*;
    Some(match s {
        "|" => (5, BitOr),
        "^" => (6, BitXor),
        "&" => (7, BitAnd),
        "==" => (8, Eq),
        "!=" => (8, Ne),
        "<" => (9, Lt),
        ">" => (9, Gt),
        "<=" => (9, Le),
        ">=" => (9, Ge),
        "<<" => (10, Shl),
        ">>" => (10, Shr),
        "+" => (11, Add),
        "-" => (11, Sub),
        "*" => (12, Mul),
        "/" => (12, Div),
        "%" => (12, Rem),
        _ => return None,
    })
}
impl Parser {
    fn pos(&self) -> Pos {
        let t = &self.tokens[self.i];
        Pos {
            file: t.file,
            line: t.line,
        }
    }
    fn error(&self, msg: impl AsRef<str>) -> UlpError {
        let p = self.pos();
        UlpError::syntax(&self.prog.files[p.file as usize], p.line, msg.as_ref())
    }
    fn peek(&self) -> &Tok {
        &self.tokens[self.i].kind
    }
    fn next(&mut self) -> Tok {
        let t = self.peek().clone();
        if t != Tok::Eof {
            self.i += 1
        }
        t
    }
    fn word(&self) -> &str {
        match self.peek() {
            Tok::Ident(s) => s,
            Tok::Punct(s) => s,
            _ => "",
        }
    }
    fn eat(&mut self, s: &str) -> bool {
        if self.word() == s {
            self.i += 1;
            true
        } else {
            false
        }
    }
    fn expect(&mut self, s: &str) -> Result<()> {
        if self.eat(s) {
            Ok(())
        } else {
            Err(self.error(format!("expected {s}")))
        }
    }
    fn name(&mut self) -> Result<String> {
        if let Tok::Ident(n) = self.next() {
            Ok(n)
        } else {
            Err(self.error("expected name"))
        }
    }
    fn bind(&mut self, n: String, b: Binding) -> Result<()> {
        if self
            .scopes
            .last_mut()
            .unwrap()
            .insert(n.clone(), b)
            .is_some()
        {
            return Err(self.error(format!("duplicate {n}")));
        }
        Ok(())
    }
    fn lookup(&self, n: &str) -> Option<Binding> {
        self.scopes.iter().rev().find_map(|s| s.get(n).copied())
    }
    fn variable(&mut self, n: String, ty: Ty, numeric: bool) -> Result<VarRef> {
        let var = if self.scopes.len() == 1 {
            self.prog.globals.push((ty, numeric));
            VarRef::Global(self.prog.globals.len() as u32 - 1)
        } else {
            self.slots += 1;
            VarRef::Local(self.slots - 1)
        };
        self.bind(n, Binding::Var(var, ty))?;
        Ok(var)
    }
    fn list(&mut self, end: &str) -> Result<Vec<Expr>> {
        let mut args = vec![];
        while !self.eat(end) {
            args.push(self.expr(1)?);
            if !self.eat(",") {
                self.expect(end)?;
                break;
            }
        }
        Ok(args)
    }
    fn atom(&mut self) -> Result<Expr> {
        use ExprKind as K;
        let pos = self.pos();
        let (kind, ty) = match self.next() {
            Tok::Int(i) => (K::Int(i), Ty::INT),
            Tok::Char(c) => (K::Char(c), Ty::CHAR),
            Tok::Real(r) => (K::Real(r), Ty::REAL),
            Tok::Str(mut bytes) => {
                while let Tok::Str(v) = self.peek() {
                    bytes.extend(v);
                    self.i += 1
                }
                (K::Str(bytes.into()), Ty::STR)
            }
            Tok::Punct("(") => {
                let e = self.expr(0)?;
                self.expect(")")?;
                return Ok(e);
            }
            Tok::Punct(op @ ("!" | "~" | "+" | "-" | "++" | "--")) => {
                let a = Box::new(self.expr(13)?);
                let ty = a.ty;
                if matches!(op, "++" | "--") {
                    if !a.is_lvalue() {
                        return Err(self.error("expected variable"));
                    }
                    (
                        K::IncDec {
                            pre: true,
                            inc: op == "++",
                            target: a,
                        },
                        ty,
                    )
                } else {
                    let un = match op {
                        "!" => UnOp::Not,
                        "~" => UnOp::BitNot,
                        "+" => UnOp::Plus,
                        _ => UnOp::Neg,
                    };
                    (
                        K::Unary(un, a),
                        if ty == Ty::REAL && op != "!" {
                            ty
                        } else {
                            Ty::INT
                        },
                    )
                }
            }
            Tok::Ident(n) => {
                if self.eat("(") {
                    let mut args = self.list(")")?;
                    if let Some(Binding::Func(id)) = self.lookup(&n) {
                        let f = &self.prog.functions[id as usize];
                        if args.len() != f.params.len() {
                            return Err(self.error(format!("argument count for {n}")));
                        }
                        (K::Call(id, args), f.ret)
                    } else if let Some(b) = Builtin::from_name(&n) {
                        let (min, max, forms) = builtins::signature(b);
                        if !(min..=max).contains(&args.len()) {
                            return Err(self.error(format!("argument count for {n}")));
                        }
                        for (i, a) in args.iter().enumerate() {
                            if matches!(forms.get(i).or(forms.last()), Some(builtins::ArgForm::Ref))
                                && !a.is_lvalue()
                            {
                                return Err(self.error(format!("expected variable for {n}")));
                            }
                        }
                        let ty = builtins::result_type(
                            b,
                            &args.iter().map(|a| a.ty).collect::<Vec<_>>(),
                        );
                        (K::Builtin(b, args), ty)
                    } else if let Some(t) = base(&n).filter(|_| args.len() == 1) {
                        (K::Cast(t, Box::new(args.remove(0))), Ty::scalar(t))
                    } else {
                        return Err(self.error(format!("unknown function {n}")));
                    }
                } else {
                    match self.lookup(&n) {
                        Some(Binding::Var(v, ty)) => (K::Var(v), ty),
                        Some(Binding::Int(i)) => (K::Int(i), Ty::INT),
                        _ => {
                            if let Some(i) = consts::int_const(&n) {
                                (K::Int(i), Ty::INT)
                            } else if let Some(ty) = consts::special_type(&n) {
                                (K::Const(n), ty)
                            } else if let Some(ctx) = ContextKind::from_name(&n) {
                                (K::ContextFlag(ctx), Ty::INT)
                            } else {
                                return Err(self.error(format!("unknown name {n}")));
                            }
                        }
                    }
                }
            }
            _ => return Err(self.error("expected expression")),
        };
        Ok(Expr { kind, ty, pos })
    }
    fn expr(&mut self, min: u8) -> Result<Expr> {
        if self.depth >= 48 {
            return Err(self.error("excessive nesting"));
        }
        self.depth += 1;
        let result = self.infix(min);
        self.depth -= 1;
        result
    }
    fn infix(&mut self, min: u8) -> Result<Expr> {
        use ExprKind as K;
        let pos = self.pos();
        let mut a = self.atom()?;
        for _ in 0..128 {
            let op = match self.peek() {
                Tok::Punct(s) => *s,
                _ => return Ok(a),
            };
            let ty = a.ty;
            let (kind, ty) = match op {
                "[" => {
                    self.i += 1;
                    let index = self.expr(0)?;
                    self.expect("]")?;
                    let item = if ty.array {
                        Ty::scalar(ty.base)
                    } else if ty == Ty::STR {
                        Ty::CHAR
                    } else {
                        return Err(self.error("index on scalar"));
                    };
                    (K::Index(Box::new(a), Box::new(index)), item)
                }
                "." => {
                    let Base::Obj(obj) = ty.base else {
                        return Err(self.error("expected object"));
                    };
                    self.i += 1;
                    let n = self.name()?;
                    let Some(member) = data_member(obj, &n) else {
                        if loop_member(obj, &n).is_some() {
                            self.i -= 2;
                            return Ok(a);
                        }
                        return Err(self.error(format!("unknown member {n}")));
                    };
                    let index = if member.idx != Idx::No && self.eat("[") {
                        let e = self.expr(0)?;
                        self.expect("]")?;
                        Some(Box::new(e))
                    } else {
                        None
                    };
                    (K::Member(Box::new(a), member, index), Ty::scalar(member.ty))
                }
                "++" | "--" => {
                    self.i += 1;
                    if !a.is_lvalue() {
                        return Err(self.error("expected variable"));
                    }
                    (
                        K::IncDec {
                            pre: false,
                            inc: op == "++",
                            target: Box::new(a),
                        },
                        ty,
                    )
                }
                "," if min == 0 => {
                    self.i += 1;
                    let b = self.expr(1)?;
                    let ret = b.ty;
                    (K::Comma(vec![a, b]), ret)
                }
                "?" if min <= 2 => {
                    self.i += 1;
                    let yes = self.expr(0)?;
                    self.expect(":")?;
                    let no = self.expr(2)?;
                    let ret = yes.ty;
                    (K::Cond(Box::new(a), Box::new(yes), Box::new(no)), ret)
                }
                "=" | "+=" | "-=" | "*=" | "/=" | "%=" | "&=" | "|=" | "^=" | "<<=" | ">>="
                    if min <= 1 =>
                {
                    if !a.is_lvalue() {
                        return Err(self.error("assignment requires a variable"));
                    }
                    self.i += 1;
                    (
                        K::Assign(
                            binary(&op[..op.len() - 1]).map(|b| b.1),
                            Box::new(a),
                            Box::new(self.expr(1)?),
                        ),
                        ty,
                    )
                }
                "&&" | "||" => {
                    let prec = if op == "&&" { 4 } else { 3 };
                    if prec < min {
                        return Ok(a);
                    }
                    self.i += 1;
                    (
                        K::Logic(op == "&&", Box::new(a), Box::new(self.expr(prec + 1)?)),
                        Ty::INT,
                    )
                }
                _ => {
                    let Some((prec, b)) = binary(op).filter(|p| p.0 >= min) else {
                        return Ok(a);
                    };
                    self.i += 1;
                    let rhs = self.expr(prec + 1)?;
                    let ret = if prec <= 10 || b == BinOp::Rem {
                        Ty::INT
                    } else if ty == Ty::STR || rhs.ty == Ty::STR {
                        Ty::STR
                    } else if ty == Ty::REAL || rhs.ty == Ty::REAL {
                        Ty::REAL
                    } else {
                        Ty::INT
                    };
                    (K::Binary(b, Box::new(a), Box::new(rhs)), ret)
                }
            };
            a = Expr { kind, ty, pos };
        }
        Err(self.error("expression too long"))
    }
}
