//! Evaluate a parsed ULP with in-memory files. Output paths and exit commands
//! are returned as data. The evaluator never invokes a command interpreter.
mod drawing;
mod format;
mod functions;
mod io;
mod value;
use super::{
    ast::*,
    builtins::Builtin as B,
    error::{UlpError, UlpResult as Result},
    types::*,
};
use drawing::{Drawing, Handle};
use std::{collections::BTreeMap, rc::Rc};
use value::Value;

/// File or directory request with its title, initial path and filter.
pub type PathChooser = fn(B, &str, &str, &str) -> String;

/// Inputs exposed to a script.
#[derive(Debug, Default)]
pub struct Environment {
    /// Arguments after the program filename.
    pub arguments: Vec<String>,
    /// Virtual input files.
    pub files: BTreeMap<String, Vec<u8>>,
    /// Modification times of virtual inputs, in Unix seconds.
    pub modified: BTreeMap<String, i32>,
    /// String configuration entries.
    pub config: BTreeMap<String, String>,
    /// Active assembly variant.
    pub variant: String,
    /// Resolve a message and explicit button labels to a zero-based selection.
    /// Without a handler, take the cancel action.
    pub message_box: Option<fn(&str, &[String]) -> usize>,
    /// Choose a directory or file from a title, starting path and filter.
    pub choose_path: Option<PathChooser>,
    /// Execution limit in statements and expressions. Zero selects ten million.
    pub step_limit: u64,
}
/// Output of one run.
#[derive(Debug, Default)]
pub struct Output {
    /// Bytes written outside an output block.
    pub stdout: Vec<u8>,
    /// File contents by output block path.
    pub files: BTreeMap<String, Vec<u8>>,
    /// Integer return or exit status.
    pub status: i32,
    /// Commands returned by a string exit argument.
    pub commands: Vec<u8>,
}

enum Flow {
    Next,
    Break,
    Continue,
    Return(Value),
}
struct Slot {
    var: VarRef,
    indices: Vec<usize>,
    ty: Ty,
}
struct Vm<'a> {
    p: &'a Program,
    env: &'a mut Environment,
    out: Output,
    globals: Vec<Value>,
    frame: Vec<Value>,
    numeric: std::collections::BTreeSet<u32>,
    target: Option<String>,
    steps: u64,
    depth: usize,
    exit: bool,
    active: std::collections::BTreeSet<String>,
    start: std::time::Instant,
    file_error: bool,
    drawing: Drawing,
    argv: Value,
}
/// Evaluate source in the supplied environment.
pub fn run(name: &str, source: &[u8], env: &mut Environment) -> Result<Output> {
    evaluate(name, source, env, Drawing::new(None, ""))
}
/// Evaluate a program with a read-only drawing and its logical file name.
pub fn run_drawing(
    name: &str,
    source: &[u8],
    env: &mut Environment,
    file: &crate::eagle::EagleFile,
    path: &str,
) -> Result<Output> {
    evaluate(name, source, env, Drawing::new(Some(file), path))
}
fn evaluate(name: &str, source: &[u8], env: &mut Environment, drawing: Drawing) -> Result<Output> {
    let p = super::parser::parse_with_includes(name, source, &env.files)?;
    let argv = Value::Array(Rc::new(
        std::iter::once(Value::string(name))
            .chain(env.arguments.iter().map(Value::string))
            .collect(),
    ));
    let mut vm = Vm {
        p: &p,
        steps: if env.step_limit == 0 {
            10_000_000
        } else {
            env.step_limit
        },
        env,
        out: Output::default(),
        globals: p
            .globals
            .iter()
            .map(|(ty, _)| Value::default_for(*ty))
            .collect(),
        frame: vec![Value::Void; p.top_slots as usize],
        numeric: Default::default(),
        target: None,
        depth: 0,
        exit: false,
        start: std::time::Instant::now(),
        active: Default::default(),
        file_error: false,
        drawing,
        argv,
    };
    let result = vm.block(&p.top).and_then(|flow| match flow {
        Flow::Return(v) => Ok(v),
        Flow::Next => {
            if let Some(id) = p.main {
                vm.call(id, vec![])
            } else {
                Ok(Value::Void)
            }
        }
        _ => Err(vm.err(Pos::default(), "invalid loop control")),
    });
    if !vm.exit {
        vm.out.status = result?.int()
    }
    Ok(vm.out)
}
impl Vm<'_> {
    fn err(&self, pos: Pos, s: impl Into<String>) -> UlpError {
        UlpError::runtime(&self.p.files[pos.file as usize], pos.line, s)
    }
    fn tick(&mut self, pos: Pos) -> Result<()> {
        if self.steps == 0 || self.depth >= 96 {
            return Err(self.err(pos, "execution limit exceeded"));
        }
        self.steps -= 1;
        Ok(())
    }
    fn var(&mut self, v: VarRef) -> &mut Value {
        match v {
            VarRef::Global(i) => &mut self.globals[i as usize],
            VarRef::Local(i) => &mut self.frame[i as usize],
        }
    }
    fn slot(&mut self, e: &Expr) -> Result<Slot> {
        match &e.kind {
            ExprKind::Var(v) => Ok(Slot {
                var: *v,
                indices: vec![],
                ty: e.ty,
            }),
            ExprKind::Index(base, idx) => {
                let mut s = self.slot(base)?;
                let i = self.eval(idx)?.int();
                if !(0..1_048_576).contains(&i) {
                    return Err(self.err(e.pos, "index out of range"));
                }
                s.indices.push(i as usize);
                Ok(s)
            }
            _ => Err(self.err(e.pos, "expected variable")),
        }
    }
    fn read(&mut self, s: &Slot) -> Value {
        let mut v = self.var(s.var).clone();
        let mut ty = s.ty;
        for &i in &s.indices {
            ty = if ty.array {
                Ty::scalar(ty.base)
            } else {
                Ty::CHAR
            };
            v = Self::index(&v, i, ty)
        }
        v
    }
    fn index(v: &Value, i: usize, ty: Ty) -> Value {
        match v {
            Value::Str(s) => Value::Int(s.get(i).copied().unwrap_or(0) as i32),
            Value::Array(a) => a.get(i).cloned().unwrap_or_else(|| Value::default_for(ty)),
            _ => Value::default_for(ty),
        }
    }
    fn write(&mut self, s: &Slot, v: Value) -> Value {
        let mut dest = self.var(s.var);
        let mut ty = s.ty;
        for &i in &s.indices {
            if let Value::Str(src) = dest {
                let mut bytes = src.to_vec();
                let ch = v.int() as u8;
                if ch == 0 {
                    bytes.truncate(i)
                } else {
                    if i >= bytes.len() {
                        bytes.resize(i + 1, b' ')
                    }
                    bytes[i] = ch
                }
                *src = bytes.into();
                return Value::Int(ch as i32);
            }
            if !matches!(dest, Value::Array(_)) {
                *dest = Value::Array(Rc::default())
            }
            let Value::Array(a) = dest else {
                unreachable!()
            };
            let a = Rc::make_mut(a);
            ty = Ty::scalar(ty.base);
            if a.len() <= i {
                a.resize(i + 1, Value::default_for(ty))
            }
            dest = &mut a[i];
        }
        *dest = v.cast(ty);
        dest.clone()
    }
    fn constant(&self, n: &str, ty: Ty) -> Value {
        match n {
            "PI" => Value::Real(std::f64::consts::PI),
            "REAL_MIN" => Value::Real(f64::MIN_POSITIVE),
            "REAL_MAX" => Value::Real(f64::MAX),
            "REAL_EPSILON" => Value::Real(f64::EPSILON),
            "argc" => Value::Int(1 + self.env.arguments.len() as i32),
            "argv" => self.argv.clone(),
            "usage" => Value::string(self.p.usage.first().map(Vec::as_slice).unwrap_or_default()),
            "OS_SIGNATURE" => Value::string(std::env::consts::OS),
            _ => Value::default_for(ty),
        }
    }
    fn call(&mut self, id: u32, args: Vec<Value>) -> Result<Value> {
        let p = self.p;
        let f = &p.functions[id as usize];
        self.tick(f.pos)?;
        if f.params.len() != args.len() {
            return Err(self.err(f.pos, "invalid argument count"));
        }
        let mut frame = vec![Value::Void; f.nslots as usize];
        for (i, (arg, ty)) in args.into_iter().zip(&f.params).enumerate() {
            frame[i] = arg.cast(*ty)
        }
        let numeric = std::mem::take(&mut self.numeric);
        std::mem::swap(&mut self.frame, &mut frame);
        let flow = self.execute(&f.body);
        self.frame = frame;
        self.numeric = numeric;
        match flow? {
            Flow::Return(v) => Ok(v.cast(f.ret)),
            Flow::Next => Ok(Value::default_for(f.ret)),
            _ => Err(self.err(f.pos, "invalid function control flow")),
        }
    }
    fn eval(&mut self, e: &Expr) -> Result<Value> {
        self.tick(e.pos)?;
        self.depth += 1;
        let v = self.expression(e);
        self.depth -= 1;
        v
    }
    fn expression(&mut self, e: &Expr) -> Result<Value> {
        use ExprKind as K;
        use Value::*;
        Ok(match &e.kind {
            K::Int(i) => Int(*i),
            K::Char(c) => Int(*c as i32),
            K::Real(r) => Real(*r),
            K::Str(s) => Value::string(s),
            K::Const(n) => self.constant(n, e.ty),
            K::Var(v) => self.var(*v).clone(),
            K::Index(base, idx) => {
                let v = self.eval(base)?;
                let i = self.eval(idx)?.int();
                if i < 0 {
                    return Err(self.err(e.pos, "negative index"));
                }
                Self::index(&v, i as usize, e.ty)
            }
            K::Assign(op, lhs, rhs) => {
                let s = self.slot(lhs)?;
                let v = self.eval(rhs)?;
                let v = if let Some(op) = op {
                    self.read(&s)
                        .binary(*op, v)
                        .map_err(|m| self.err(e.pos, m))?
                } else {
                    v
                };
                self.write(&s, v)
            }
            K::IncDec { pre, inc, target } => {
                let s = self.slot(target)?;
                let old = self.read(&s);
                let v = old
                    .clone()
                    .binary(if *inc { BinOp::Add } else { BinOp::Sub }, Int(1))
                    .map_err(|m| self.err(e.pos, m))?;
                let after = self.write(&s, v);
                if *pre { after } else { old }
            }
            K::Unary(op, a) => {
                let v = self.eval(a)?;
                match op {
                    UnOp::Not => Int((!v.truth()) as i32),
                    UnOp::BitNot => Int(!v.int()),
                    UnOp::Plus => v,
                    UnOp::Neg => {
                        if let Real(r) = v {
                            Real(-r)
                        } else {
                            Int(v.int().wrapping_neg())
                        }
                    }
                }
            }
            K::Binary(op, a, b) => self
                .eval(a)?
                .binary(*op, self.eval(b)?)
                .map_err(|m| self.err(e.pos, m))?,
            K::Logic(and, a, b) => {
                let v = self.eval(a)?.truth();
                Int(if v == *and { self.eval(b)?.truth() } else { v } as i32)
            }
            K::Cond(c, a, b) => {
                if self.eval(c)?.truth() {
                    self.eval(a)?
                } else {
                    self.eval(b)?
                }
            }
            K::Comma(items) => {
                let mut v = Void;
                for item in items {
                    v = self.eval(item)?
                }
                v
            }
            K::Cast(_, a) => self.eval(a)?.cast(e.ty),
            K::Call(id, args) => {
                let values = args.iter().map(|x| self.eval(x)).collect::<Result<_>>()?;
                self.call(*id, values)?
            }
            K::Builtin(b, args) => self.builtin(*b, args, e.pos)?,
            K::ContextFlag(kind) => Int((self.drawing.context(*kind).node != 0) as i32),
            K::Member(base, member, index) => {
                let Value::Object(h) = self.eval(base)? else {
                    return Err(self.err(e.pos, "expected object"));
                };
                let arg = index.as_ref().map(|e| self.eval(e)).transpose()?;
                self.drawing.field(h, base.ty.base, member, arg.as_ref())
            }
            _ => return Err(self.err(e.pos, "unsupported expression")),
        })
    }
    fn block(&mut self, items: &[Stmt]) -> Result<Flow> {
        for s in items {
            let flow = self.execute(s)?;
            if !matches!(flow, Flow::Next) {
                return Ok(flow);
            }
        }
        Ok(Flow::Next)
    }
    fn execute(&mut self, s: &Stmt) -> Result<Flow> {
        self.tick(Pos::default())?;
        self.depth += 1;
        let flow = self.statement(s);
        self.depth -= 1;
        flow
    }
    fn statement(&mut self, s: &Stmt) -> Result<Flow> {
        use Stmt::*;
        match s {
            Empty => (),
            Expr(e) => {
                self.eval(e)?;
            }
            Decl(decls) => {
                for d in decls {
                    if d.numeric
                        && let VarRef::Local(id) = d.var
                    {
                        self.numeric.insert(id);
                    }
                    let v = match &d.init {
                        None => Value::default_for(d.ty),
                        Some(Init::Expr(e)) => self.eval(e)?.cast(d.ty),
                        Some(Init::List(list)) => Value::Array(Rc::new(
                            list.iter()
                                .map(|e| self.eval(e).map(|v| v.cast(Ty::scalar(d.ty.base))))
                                .collect::<Result<_>>()?,
                        )),
                    };
                    *self.var(d.var) = v;
                }
            }
            Block(items) => return self.block(items),
            If(c, a, b) => {
                if self.eval(c)?.truth() {
                    return self.execute(a);
                } else if let Some(other) = b {
                    return self.execute(other);
                }
            }
            While(c, body) | DoWhile(body, c) => {
                let mut first = matches!(s, DoWhile(..));
                while first || self.eval(c)?.truth() {
                    first = false;
                    match self.execute(body)? {
                        Flow::Break => break,
                        r @ Flow::Return(_) => return Ok(r),
                        _ => (),
                    }
                }
            }
            For {
                init,
                cond,
                inc,
                body,
            } => {
                if let Some(i) = init {
                    self.execute(i)?;
                }
                loop {
                    if let Some(c) = cond
                        && !self.eval(c)?.truth()
                    {
                        break;
                    }
                    match self.execute(body)? {
                        Flow::Break => break,
                        r @ Flow::Return(_) => return Ok(r),
                        _ => (),
                    }
                    if let Some(i) = inc {
                        self.eval(i)?;
                    }
                }
            }
            Switch {
                expr,
                body,
                cases,
                default,
            } => {
                let v = self.eval(expr)?.int();
                if let Some(start) = cases.iter().find(|p| p.0 == v).map(|p| p.1).or(*default) {
                    let flow = self.block(&body[start..])?;
                    if !matches!(flow, Flow::Break) {
                        return Ok(flow);
                    }
                }
            }
            Return(value, _) => {
                return Ok(Flow::Return(if let Some(v) = value {
                    self.eval(v)?
                } else {
                    Value::Void
                }));
            }
            Break => return Ok(Flow::Break),
            Continue => return Ok(Flow::Continue),
            Output {
                file, mode, body, ..
            } => {
                let name = self.eval(file)?.text();
                let flags = mode
                    .as_ref()
                    .map(|m| self.eval(m).map(|v| v.text()))
                    .transpose()?
                    .unwrap_or_default();
                let append = flags.chars().rev().find(|c| matches!(c, 'a' | 'w')) == Some('a');
                if name.is_empty()
                    || !flags.contains('F')
                        && [".brd", ".sch", ".lbr"]
                            .iter()
                            .any(|ext| name.to_ascii_lowercase().ends_with(ext))
                    || !self.active.insert(name.clone())
                {
                    return Err(self.err(file.pos, "invalid or already active output"));
                }
                if append {
                    self.out
                        .files
                        .entry(name.clone())
                        .or_insert_with(|| self.env.files.get(&name).cloned().unwrap_or_default());
                } else {
                    self.out.files.insert(name.clone(), vec![]);
                }
                let saved = self.target.replace(name.clone());
                let result = self.execute(body);
                self.target = saved;
                self.active.remove(&name);
                return result;
            }
            Context {
                kind,
                var,
                body,
                pos,
                ..
            } => {
                let h = self.drawing.context(*kind);
                if h.node != 0 {
                    *self.var(*var) = Value::Object(h);
                    return self.execute(body);
                }
                return Err(self.err(*pos, "drawing context not available"));
            }
            Loop {
                obj,
                member,
                var,
                arg,
                body,
                pos,
            } => {
                let Value::Object(h) = self.eval(obj)? else {
                    return Err(self.err(*pos, "expected drawing"));
                };
                let arg = arg.as_ref().map(|e| self.eval(e)).transpose()?;
                for handle in self.drawing.items(h, member, arg.as_ref()) {
                    *self.var(*var) = Value::Object(handle);
                    match self.execute(body)? {
                        Flow::Break => break,
                        r @ Flow::Return(_) => return Ok(r),
                        _ => (),
                    }
                }
            }
            _ => return Err(self.err(Pos::default(), "unsupported statement")),
        }
        Ok(Flow::Next)
    }
    fn builtin(&mut self, b: B, args: &[Expr], pos: Pos) -> Result<Value> {
        let forms = super::builtins::signature(b).2;
        let mut refs = BTreeMap::new();
        let mut vals = Vec::new();
        for (index, a) in args.iter().enumerate() {
            if matches!(
                forms.get(index).or(forms.last()),
                Some(super::builtins::ArgForm::Ref)
            ) {
                let slot = self.slot(a)?;
                vals.push(self.read(&slot));
                refs.insert(index, slot);
            } else {
                vals.push(self.eval(a)?)
            }
        }
        match b {
            B::Exit => {
                self.exit = true;
                match vals.first() {
                    Some(Value::Str(s)) => self.out.commands = s.to_vec(),
                    Some(v) => self.out.status = v.int(),
                    _ => (),
                }
                Err(self.err(pos, "exit"))
            }
            B::Printf | B::Sprintf => {
                let i = usize::from(b == B::Sprintf);
                let bytes = format::render(vals[i].bytes(), &vals[i + 1..])
                    .map_err(|m| self.err(pos, m))?;
                let count = if i == 1 {
                    bytes.iter().position(|b| *b == 0).unwrap_or(bytes.len())
                } else {
                    bytes.len()
                };
                if i == 1 {
                    self.write(&refs[&0], Value::string(bytes));
                } else {
                    let target = if let Some(n) = &self.target {
                        self.out.files.get_mut(n).unwrap()
                    } else {
                        &mut self.out.stdout
                    };
                    if target.len() + count > 67_108_864 {
                        return Err(self.err(pos, "output limit exceeded"));
                    }
                    target.extend(bytes);
                }
                Ok(Value::Int(count as i32))
            }
            B::StrLen => Ok(Value::Int(vals[0].bytes().len() as i32)),
            _ => self.function(b, &vals, &refs, pos),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn scopes_calls_and_outputs() {
        let r = run(
            "calc",
            br#"
 int sum(int n){if(n==0)return 0;return n+sum(n-1);}
 int total;
 for(int i=0;i<6;++i){
 switch(i){case 1:continue;case 2:case 3:total+=2;break;default:total+=1;}
 }
 string a[];
 a[1]="z";
 a[1][0]='x';
 char b=254; b+=3;
 int k=0;
 output("one"){
 printf("%05d %d %s%s %d %.2f",sum(5),total,a[0],a[1],b,2.25);
 output("two") printf("%d",0&&k++);
 printf(" %d",k);
 }
 output("one","at")printf("!");
 exit("done");
 printf("unreachable");"#,
            &mut Environment::default(),
        )
        .unwrap();
        assert_eq!(r.files["one"], b"00015 7 x 1 2.25 0!");
        assert_eq!(r.files["two"], b"0");
        assert_eq!(r.commands, b"done");
        assert!(r.stdout.is_empty())
    }
    #[test]
    fn arrays_files_xml_and_units() {
        let mut env = Environment::default();
        env.files
            .insert("data/a.xml".into(), b"<p><n>a</n><n>b</n></p>".to_vec());
        let r=run("test",br#"
 string names[],src,items[];
 fileglob(names,"data/*.xml");
 fileread(src,names[0]);
 int n=xmlelements(items,src,"p/n");
 numeric string refs[]={"A12","A2","A20"};
 sort(3,refs);
 int order[];sort(3,order,refs);
 string text[ ];int k=0;
 sprintf(text[k++],"%s %d %s %s %d",t2string(0,"Uyyyy-MM-dd"),n,xmltext(items[1],"n"),strjoin(refs,','),mm2u(1));
 printf("%s %d %d",text[0],k,order[2]);
 "#,&mut env).unwrap();
        assert_eq!(r.stdout, b"1970-01-01 2 b A2,A12,A20 320000 1 2")
    }
    #[test]
    fn runtime_errors_and_limits() {
        let mut env = Environment {
            step_limit: 100,
            ..Default::default()
        };
        let e = run("broken", b"int a=1;\na/=0;", &mut env).unwrap_err();
        assert_eq!(e.line, 2);
        assert!(run("loop", b"for(;;);", &mut env).is_err());
        assert!(run("bad", b"int n[]; n[-1]=2;", &mut env).is_err());
        assert!(run("host", br#"system("noop");"#, &mut env).is_err());
    }
}

#[cfg(test)]
mod behavior {
    use super::*;
    #[test]
    fn explicit_dialog_responses() {
        let mut env = Environment::default();
        let program = br#"if(dlgMessageBox("Proceed?", "Yes","No")) exit(4); printf("ok");"#;
        assert_eq!(run("choice", program, &mut env).unwrap().status, 4);
        env.message_box = Some(|_, _| 0);
        assert_eq!(run("choice", program, &mut env).unwrap().stdout, b"ok");
    }
    #[test]
    fn checked_domains_strings_and_output_scope() {
        let mut env = Environment::default();
        for src in [
            r#"sqrt(-1);"#,
            r#"output("a") output("a");"#,
            r#"output("a.brd");"#,
            r#"board(b);"#,
        ] {
            assert!(run("bad", src.as_bytes(), &mut env).is_err())
        }
        let program=br#"string a[]={"1","2"};
 printf("%d [%s] [%s] %d %s",strchr("abc",'b',-2),strsub("abc",-1),strsub("abc",0,-1),urnversion("id"),strjoin(a,'\n'));
 filesize("missing"); printf("%d%d",fileerror(),fileerror());"#;
        assert_eq!(
            run("ok", program, &mut env).unwrap().stdout,
            b"1 [] [] -1 1\n2\n10"
        );
    }
}
