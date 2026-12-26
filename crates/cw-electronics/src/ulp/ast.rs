//! Syntax tree of a parsed program. Names are resolved by the parser: variables
//! are slots (global or in the current function's frame), functions are indices.

use std::rc::Rc;

use super::builtins::Builtin;
use super::types::{Base, DataMember, LoopMember, ObjType, Ty};

/// Where a variable lives.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum VarRef {
    /// Global slot.
    Global(u32),
    /// Slot in the frame of the running function (or of the top-level code).
    Local(u32),
}

/// A source position.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub struct Pos {
    /// Source file index.
    pub file: u16,
    /// Line, 1-based.
    pub line: u32,
}

/// Unary operators.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum UnOp {
    /// `!`
    Not,
    /// `~`
    BitNot,
    /// unary `+`
    Plus,
    /// unary `-`
    Neg,
}

/// Binary operators (assignment forms reuse them).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[allow(missing_docs)]
pub enum BinOp {
    Mul,
    Div,
    Rem,
    Add,
    Sub,
    Shl,
    Shr,
    Lt,
    Le,
    Gt,
    Ge,
    Eq,
    Ne,
    BitAnd,
    BitXor,
    BitOr,
}

/// Context statements and the matching int constants.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[allow(missing_docs)]
pub enum ContextKind {
    Board,
    Schematic,
    Sheet,
    Module,
    Library,
    DeviceSet,
    Symbol,
    Footprint,
}

impl ContextKind {
    /// The keyword for a context (`package` is an alias of `footprint`).
    pub fn from_name(n: &str) -> Option<Self> {
        Some(match n {
            "board" => Self::Board,
            "schematic" => Self::Schematic,
            "sheet" => Self::Sheet,
            "module" => Self::Module,
            "library" => Self::Library,
            "deviceset" => Self::DeviceSet,
            "symbol" => Self::Symbol,
            "footprint" | "package" => Self::Footprint,
            _ => return None,
        })
    }

    /// Object type bound by the context statement.
    pub fn obj_type(self) -> ObjType {
        match self {
            Self::Board => ObjType::Board,
            Self::Schematic => ObjType::Schematic,
            Self::Sheet => ObjType::Sheet,
            Self::Module => ObjType::Module,
            Self::Library => ObjType::Library,
            Self::DeviceSet => ObjType::DeviceSet,
            Self::Symbol => ObjType::Symbol,
            Self::Footprint => ObjType::Footprint,
        }
    }
}

/// An expression with its static type.
#[derive(Clone, Debug)]
pub struct Expr {
    /// The expression.
    pub kind: ExprKind,
    /// Static type.
    pub ty: Ty,
    /// Position.
    pub pos: Pos,
}

/// Expression kinds.
#[derive(Clone, Debug)]
pub enum ExprKind {
    /// int constant.
    Int(i32),
    /// real constant.
    Real(f64),
    /// char constant.
    Char(u8),
    /// string constant.
    Str(Rc<[u8]>),
    /// Variable.
    Var(VarRef),
    /// A builtin constant or variable (`argc`, `PI`, `path_lbr`, ...).
    Const(String),
    /// Element of an array or character of a string.
    Index(Box<Expr>, Box<Expr>),
    /// Data member of an object, with its optional index.
    Member(Box<Expr>, &'static DataMember, Option<Box<Expr>>),
    /// Call of a user function.
    Call(u32, Vec<Expr>),
    /// Call of a builtin function.
    Builtin(Builtin, Vec<Expr>),
    /// Unary operator.
    Unary(UnOp, Box<Expr>),
    /// Binary operator.
    Binary(BinOp, Box<Expr>, Box<Expr>),
    /// `&&` (true) or `||` (false).
    Logic(bool, Box<Expr>, Box<Expr>),
    /// Assignment; with an operator for compound forms.
    Assign(Option<BinOp>, Box<Expr>, Box<Expr>),
    /// `++`/`--`, prefix or postfix.
    IncDec {
        /// Prefix form.
        pre: bool,
        /// Increment (else decrement).
        inc: bool,
        /// Target.
        target: Box<Expr>,
    },
    /// `?:`
    Cond(Box<Expr>, Box<Expr>, Box<Expr>),
    /// Comma operator.
    Comma(Vec<Expr>),
    /// Typecast `type(expr)`.
    Cast(Base, Box<Expr>),
    /// `board`, `schematic`, ... used as an int.
    ContextFlag(ContextKind),
    /// `dlgDialog(title) { ... }` used as an expression.
    Dialog(Box<Expr>, Rc<Stmt>),
}

impl Expr {
    /// True if the expression denotes a storage place.
    pub fn is_lvalue(&self) -> bool {
        match &self.kind {
            ExprKind::Var(_) => true,
            ExprKind::Index(b, _) => b.is_lvalue(),
            _ => false,
        }
    }
}

/// A variable declarator.
#[derive(Clone, Debug)]
pub struct Declarator {
    /// Slot.
    pub var: VarRef,
    /// Type.
    pub ty: Ty,
    /// `numeric` string array.
    pub numeric: bool,
    /// Initializer.
    pub init: Option<Init>,
}

/// Variable initializer.
#[derive(Clone, Debug)]
pub enum Init {
    /// `= expr`.
    Expr(Expr),
    /// `= { a, b, ... }` for arrays.
    List(Vec<Expr>),
}

/// Dialog objects that appear as statements.
#[derive(Clone, Debug)]
pub enum DlgKind {
    /// `dlgCell(row, col[, row2, col2]) statement`.
    Cell(Vec<Expr>),
    /// `dlgCheckBox(text, &int) [statement]`.
    CheckBox(Expr, Expr),
    /// `dlgComboBox(array, &int) [statement]`.
    ComboBox(Expr, Expr),
    /// `dlgGridLayout statement`.
    Grid,
    /// `dlgGroup(title) statement`.
    Group(Expr),
    /// `dlgHBoxLayout statement`.
    HBox,
    /// `dlgVBoxLayout statement`.
    VBox,
    /// `dlgIntEdit(&int, min, max)`.
    IntEdit(Expr, Expr, Expr),
    /// `dlgRealEdit(&real, min, max)`.
    RealEdit(Expr, Expr, Expr),
    /// `dlgSpinBox(&int, min, max)`.
    SpinBox(Expr, Expr, Expr),
    /// `dlgLabel(text[, update])`; the text expression is kept to re-read it.
    Label(Expr, Option<Expr>),
    /// `dlgListBox(array, &int) [statement]`.
    ListBox(Expr, Expr),
    /// `dlgListView(headers, array, &sel[, &sort]) [statement]`.
    ListView(Expr, Expr, Expr, Option<Expr>),
    /// `dlgPushButton(text) statement`.
    PushButton(Expr),
    /// `dlgRadioButton(text, &int) [statement]`.
    RadioButton(Expr, Expr),
    /// `dlgSpacing(size)`.
    Spacing(Expr),
    /// `dlgStretch(factor)`.
    Stretch(Expr),
    /// `dlgStringEdit(&text[, &history[], size])`.
    StringEdit(Expr, Option<Expr>, Option<Expr>),
    /// `dlgTabPage(title) statement`.
    TabPage(Expr),
    /// `dlgTabWidget[(&index)] { pages }`.
    TabWidget(Option<Expr>),
    /// `dlgTextEdit(&text)`.
    TextEdit(Expr),
    /// `dlgTextView(text[, &link] statement)`.
    TextView(Expr, Option<Expr>),
}

/// Statements.
#[derive(Clone, Debug)]
pub enum Stmt {
    /// Empty statement.
    Empty,
    /// Expression statement.
    Expr(Expr),
    /// Variable definitions.
    Decl(Vec<Declarator>),
    /// Compound statement.
    Block(Vec<Stmt>),
    /// if / else.
    If(Expr, Box<Stmt>, Option<Box<Stmt>>),
    /// while.
    While(Expr, Box<Stmt>),
    /// do ... while.
    DoWhile(Box<Stmt>, Expr),
    /// for.
    For {
        /// Initializer (expression or declaration).
        init: Option<Box<Stmt>>,
        /// Test.
        cond: Option<Expr>,
        /// Increment.
        inc: Option<Expr>,
        /// Body.
        body: Box<Stmt>,
    },
    /// switch: the body's statements and the case labels pointing into them.
    Switch {
        /// Switch expression.
        expr: Expr,
        /// Statements of the switch body in order.
        body: Vec<Stmt>,
        /// Case values and the index of the statement they label.
        cases: Vec<(i32, usize)>,
        /// Index of the statement labelled `default`.
        default: Option<usize>,
    },
    /// break.
    Break,
    /// continue.
    Continue,
    /// return.
    Return(Option<Expr>, Pos),
    /// Loop member call `obj.member(var[, arg]) statement`.
    Loop {
        /// Object expression.
        obj: Expr,
        /// Member.
        member: &'static LoopMember,
        /// Loop variable slot.
        var: VarRef,
        /// Extra argument.
        arg: Option<Expr>,
        /// Body.
        body: Box<Stmt>,
        /// Position.
        pos: Pos,
    },
    /// Context statement `board(B) statement` (or `project.board(B)`).
    Context {
        /// Which context.
        kind: ContextKind,
        /// Reached through `project.`.
        project: bool,
        /// Variable slot.
        var: VarRef,
        /// Body.
        body: Box<Stmt>,
        /// Position.
        pos: Pos,
    },
    /// `output(file[, mode]) statement`.
    Output {
        /// File name.
        file: Expr,
        /// Mode.
        mode: Option<Expr>,
        /// Body.
        body: Box<Stmt>,
        /// Position.
        pos: Pos,
    },
    /// A dialog object with its optional callback or content statement.
    Dlg {
        /// Object kind and arguments.
        kind: DlgKind,
        /// Content (layouts, groups, tabs, cells) or callback (buttons, fields).
        body: Option<Rc<Stmt>>,
        /// Position.
        pos: Pos,
    },
}

/// A user function.
#[derive(Clone, Debug)]
pub struct Function {
    /// Name.
    pub name: String,
    /// Result type.
    pub ret: Ty,
    /// Parameter slots and types (parameters are the first frame slots).
    pub params: Vec<Ty>,
    /// Frame size.
    pub nslots: u32,
    /// Body.
    pub body: Rc<Stmt>,
    /// Position of the definition.
    pub pos: Pos,
}

/// A parsed program.
#[derive(Clone, Debug)]
pub struct Program {
    /// Source file names (index 0 is the main file).
    pub files: Vec<String>,
    /// Functions in definition order.
    pub functions: Vec<Function>,
    /// Types of the global slots.
    pub globals: Vec<(Ty, bool)>,
    /// Top-level statements in order.
    pub top: Vec<Stmt>,
    /// Frame size of the top-level code.
    pub top_slots: u32,
    /// Index of `main` when defined.
    pub main: Option<u32>,
    /// The `#usage` texts of the main file.
    pub usage: Vec<Vec<u8>>,
    /// The highest `#require` version.
    pub require: Option<f64>,
}
