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

impl Parser {
    fn variable_type(&mut self, b: Base) -> Result<Ty> {
        if b == Base::Void {
            return Err(self.error("void variable"));
        }
        if self.eat("[") {
            self.expect("]")?;
            Ok(Ty::array(b))
        } else {
            Ok(Ty::scalar(b))
        }
    }
    fn declaration(&mut self, b: Base, numeric: bool) -> Result<Stmt> {
        let pos = self.pos();
        self.i += 1;
        let mut name = self.name()?;
        if self.eat("(") {
            if self.scopes.len() != 1 {
                return Err(self.error("nested function"));
            }
            let id = self.prog.functions.len() as u32;
            self.bind(name.clone(), Binding::Func(id))?;
            if name == "main" {
                self.prog.main = Some(id)
            }
            self.scopes.push(BTreeMap::new());
            let saved = std::mem::take(&mut self.slots);
            let mut params = vec![];
            if !self.eat(")") {
                if !self.eat("void") {
                    loop {
                        let t = base(&self.name()?)
                            .ok_or_else(|| self.error("expected parameter type"))?;
                        let n = self.name()?;
                        let ty = self.variable_type(t)?;
                        self.variable(n, ty, false)?;
                        params.push(ty);
                        if !self.eat(",") {
                            break;
                        }
                    }
                }
                self.expect(")")?;
            }
            self.prog.functions.push(Function {
                name,
                ret: Ty::scalar(b),
                params,
                nslots: 0,
                body: Rc::new(Stmt::Empty),
                pos,
            });
            if self.word() != "{" {
                return Err(self.error("expected function body"));
            }
            let body = Rc::new(self.statement()?);
            let f = &mut self.prog.functions[id as usize];
            f.body = body;
            f.nslots = self.slots;
            self.slots = saved;
            self.scopes.pop();
            return Ok(Stmt::Empty);
        }
        let mut list = vec![];
        loop {
            let ty = self.variable_type(b)?;
            let var = self.variable(name, ty, numeric)?;
            let init = if self.eat("=") {
                Some(if self.eat("{") {
                    Init::List(self.list("}")?)
                } else {
                    Init::Expr(self.expr(1)?)
                })
            } else {
                None
            };
            list.push(Declarator {
                var,
                ty,
                numeric,
                init,
            });
            if !self.eat(",") {
                break;
            }
            name = self.name()?
        }
        self.expect(";")?;
        Ok(Stmt::Decl(list))
    }
    fn integer(&mut self) -> Result<i32> {
        let neg = self.eat("-");
        let value = match self.next() {
            Tok::Int(i) => i,
            Tok::Char(c) => i32::from(c),
            Tok::Ident(s) => match self.lookup(&s) {
                Some(Binding::Int(i)) => i,
                _ => consts::int_const(&s).ok_or_else(|| self.error("expected constant"))?,
            },
            _ => return Err(self.error("expected integer")),
        };
        Ok(if neg { value.wrapping_neg() } else { value })
    }
    fn condition(&mut self) -> Result<Expr> {
        self.expect("(")?;
        let e = self.expr(0)?;
        self.expect(")")?;
        Ok(e)
    }
    fn body(&mut self) -> Result<Box<Stmt>> {
        Ok(Box::new(self.statement()?))
    }
    fn statement(&mut self) -> Result<Stmt> {
        if self.depth >= 48 {
            return Err(self.error("excessive nesting"));
        }
        self.depth += 1;
        let stmt = self.inner()?;
        self.depth -= 1;
        Ok(stmt)
    }
    fn inner(&mut self) -> Result<Stmt> {
        let pos = self.pos();
        if self.eat(";") {
            return Ok(Stmt::Empty);
        }
        if self.eat("{") {
            self.scopes.push(BTreeMap::new());
            let mut statements = vec![];
            while !self.eat("}") {
                statements.push(self.statement()?)
            }
            self.scopes.pop();
            return Ok(Stmt::Block(statements));
        }
        if self.eat("enum") {
            self.expect("{")?;
            let mut value = 0i32;
            while !self.eat("}") {
                let name = self.name()?;
                if self.eat("=") {
                    value = self.integer()?
                }
                self.bind(name, Binding::Int(value))?;
                value = value.wrapping_add(1);
                if !self.eat(",") {
                    self.expect("}")?;
                    break;
                }
            }
            self.expect(";")?;
            return Ok(Stmt::Empty);
        }
        let numeric = self.eat("numeric");
        if let Some(b) = base(self.word())
            && matches!(
                self.tokens.get(self.i + 1).map(|t| &t.kind),
                Some(Tok::Ident(_))
            )
        {
            return self.declaration(b, numeric);
        }
        if self.eat("if") {
            let cond = self.condition()?;
            let yes = self.body()?;
            let no = if self.eat("else") {
                Some(self.body()?)
            } else {
                None
            };
            return Ok(Stmt::If(cond, yes, no));
        }
        if self.eat("while") {
            return Ok(Stmt::While(self.condition()?, self.body()?));
        }
        if self.eat("do") {
            let body = self.body()?;
            self.expect("while")?;
            let e = self.condition()?;
            self.expect(";")?;
            return Ok(Stmt::DoWhile(body, e));
        }
        if self.eat("for") {
            self.scopes.push(BTreeMap::new());
            self.expect("(")?;
            let init = if self.eat(";") {
                None
            } else {
                Some(self.body()?)
            };
            let cond = if self.eat(";") {
                None
            } else {
                let e = self.expr(0)?;
                self.expect(";")?;
                Some(e)
            };
            let inc = if self.eat(")") {
                None
            } else {
                let e = self.expr(0)?;
                self.expect(")")?;
                Some(e)
            };
            let body = self.body()?;
            self.scopes.pop();
            return Ok(Stmt::For {
                init,
                cond,
                inc,
                body,
            });
        }
        if self.eat("switch") {
            let expr = self.condition()?;
            self.expect("{")?;
            self.scopes.push(BTreeMap::new());
            let mut body = Vec::new();
            let mut cases = Vec::new();
            let mut default = None;
            while !self.eat("}") {
                if self.eat("case") {
                    let k = self.integer()?;
                    if cases.iter().any(|&(i, _)| i == k) {
                        return Err(self.error("duplicate case"));
                    }
                    cases.push((k, body.len()));
                    self.expect(":")?
                } else if self.eat("default") {
                    if default.replace(body.len()).is_some() {
                        return Err(self.error("duplicate default"));
                    }
                    self.expect(":")?
                } else {
                    body.push(self.statement()?)
                }
            }
            self.scopes.pop();
            return Ok(Stmt::Switch {
                expr,
                body,
                cases,
                default,
            });
        }
        if self.eat("continue") {
            self.expect(";")?;
            return Ok(Stmt::Continue);
        }
        if self.eat("break") {
            self.expect(";")?;
            return Ok(Stmt::Break);
        }
        if self.eat("return") {
            let e = if self.eat(";") {
                None
            } else {
                let e = self.expr(0)?;
                self.expect(";")?;
                Some(e)
            };
            return Ok(Stmt::Return(e, pos));
        }
        if self.eat("output") {
            self.expect("(")?;
            let file = self.expr(1)?;
            let mode = if self.eat(",") {
                Some(self.expr(1)?)
            } else {
                None
            };
            self.expect(")")?;
            return Ok(Stmt::Output {
                file,
                mode,
                body: self.body()?,
                pos,
            });
        }
        let project = self.eat("project");
        if project {
            self.expect(".")?
        }
        if let Some(kind) = ContextKind::from_name(self.word())
            && self
                .tokens
                .get(self.i + 1)
                .is_some_and(|t| t.kind == Tok::Punct("("))
        {
            self.i += 2;
            let name = self.name()?;
            self.expect(")")?;
            self.scopes.push(BTreeMap::new());
            let var = self.variable(name, Ty::scalar(Base::Obj(kind.obj_type())), false)?;
            let body = self.body()?;
            self.scopes.pop();
            return Ok(Stmt::Context {
                kind,
                project,
                var,
                body,
                pos,
            });
        }
        let obj = self.expr(0)?;
        if self.eat(".")
            && let Base::Obj(t) = obj.ty.base
        {
            let name = self.name()?;
            let member = loop_member(t, &name).ok_or_else(|| self.error("expected loop member"))?;
            self.expect("(")?;
            let n = self.name()?;
            let arg = if self.eat(",") {
                Some(self.expr(1)?)
            } else {
                None
            };
            self.expect(")")?;
            self.scopes.push(BTreeMap::new());
            let var = self.variable(n, Ty::scalar(Base::Obj(member.elem)), false)?;
            let body = self.body()?;
            self.scopes.pop();
            return Ok(Stmt::Loop {
                obj,
                member,
                var,
                arg,
                body,
                pos,
            });
        }
        self.expect(";")?;
        Ok(Stmt::Expr(obj))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn bind_scopes_and_precedence() {
        let p = parse(
            "count",
            br#"
 enum { START=2, STEP };
 int counter;
 int add(int n){return n ? STEP + add(n-1) : START;}
 for (int i=0;i<3;++i) {int counter=add(i);}
 board(b) b.elements(e) printf("%s", e.name);
 counter=3+5*4;
 "#,
        )
        .unwrap();
        assert_eq!(p.globals.len(), 1);
        assert_eq!(p.functions[0].nslots, 1);
        assert_eq!(p.top_slots, 4);
        let Stmt::Expr(Expr {
            kind: ExprKind::Assign(_, _, ref rhs),
            ..
        }) = p.top[5]
        else {
            panic!()
        };
        let ExprKind::Binary(BinOp::Add, _, ref b) = rhs.kind else {
            panic!()
        };
        assert!(matches!(b.kind, ExprKind::Binary(BinOp::Mul, ..)));
        assert!(parse("bad", b"int a; {int x;} a=x;").is_err());
        assert!(parse("bad", b"int a = ;").is_err());
    }
    #[test]
    fn includes_and_positions() {
        let files = BTreeMap::from([("defs".into(), b"#require 6.1\nint a;".to_vec())]);
        let p = parse_with_includes("root", b"#include \"defs\"\na=1;", &files).unwrap();
        assert_eq!(p.require, Some(6.1));
        assert_eq!(p.files, ["root", "defs"]);
    }
}
