use super::*;
use std::cmp::Ordering;
#[derive(Clone, Debug, Default)]
pub(super) enum Value {
    #[default]
    Void,
    Int(i32),
    Real(f64),
    Str(Rc<[u8]>),
    Array(Rc<Vec<Value>>),
    Object(Handle),
}
impl Value {
    pub(super) fn string(s: impl AsRef<[u8]>) -> Self {
        Self::Str(Rc::from(s.as_ref().split(|b| *b == 0).next().unwrap()))
    }
    pub(super) fn default_for(t: Ty) -> Self {
        if t.array {
            return Self::Array(Rc::default());
        }
        match t.base {
            Base::Void => Self::Void,
            Base::Str => Self::Str(Rc::default()),
            Base::Real => Self::Real(0.),
            Base::Obj(_) => Self::Object(Handle::default()),
            _ => Self::Int(0),
        }
    }
    pub(super) fn int(&self) -> i32 {
        match self {
            Self::Int(i) => *i,
            Self::Real(r) => *r as i32,
            Self::Object(id) => i32::from(id.node != 0),
            Self::Str(s) => i32::from(!s.is_empty()),
            _ => 0,
        }
    }
    pub(super) fn real(&self) -> f64 {
        if let Self::Real(r) = self {
            *r
        } else {
            self.int() as f64
        }
    }
    pub(super) fn truth(&self) -> bool {
        self.real() != 0.
    }
    pub(super) fn bytes(&self) -> &[u8] {
        if let Self::Str(s) = self { s } else { &[] }
    }
    pub(super) fn text(&self) -> String {
        String::from_utf8_lossy(self.bytes()).into_owned()
    }
    pub(super) fn cast(self, t: Ty) -> Self {
        if t.array {
            return self;
        }
        match t.base {
            Base::Char => Self::Int(self.int() & 255),
            Base::Int => Self::Int(self.int()),
            Base::Real => Self::Real(self.real()),
            Base::Str if !matches!(self, Self::Str(_)) => Self::string([self.int() as u8]),
            Base::Void => Self::Void,
            _ => self,
        }
    }
    pub(super) fn compare(&self, b: &Self) -> Option<Ordering> {
        match (self, b) {
            (Self::Str(s), Self::Str(t)) => Some(s.cmp(t)),
            (Self::Object(x), Self::Object(y)) => Some(x.cmp(y)),
            _ => self.real().partial_cmp(&b.real()),
        }
    }
    pub(super) fn binary(self, op: BinOp, b: Self) -> std::result::Result<Self, &'static str> {
        use BinOp::*;
        use Value::*;
        let (x, y) = (self.int(), b.int());
        let (a, r) = (self.real(), b.real());
        let real = matches!(self, Real(_)) || matches!(b, Real(_));
        let cmp = self.compare(&b);
        Ok(match op {
            Add if matches!(self, Str(_)) || matches!(b, Str(_)) => {
                if self.bytes().len() + b.bytes().len() > 16_777_216 {
                    return Err("string too long");
                }
                let mut s = self.cast(Ty::STR).bytes().to_vec();
                s.extend_from_slice(b.cast(Ty::STR).bytes());
                Self::string(s)
            }
            Add if real => Real(a + r),
            Sub if real => Real(a - r),
            Mul if real => Real(a * r),
            Div if real => Real(a / r),
            Add => Int(x.wrapping_add(y)),
            Sub => Int(x.wrapping_sub(y)),
            Mul => Int(x.wrapping_mul(y)),
            Div | Rem if y == 0 => return Err("integer division by zero"),
            Div => Int(x.wrapping_div(y)),
            Rem => Int(x.wrapping_rem(y)),
            Shl => Int(x.wrapping_shl(y as u32)),
            Shr => Int(x.wrapping_shr(y as u32)),
            BitAnd => Int(x & y),
            BitOr => Int(x | y),
            BitXor => Int(x ^ y),
            Eq => Int((cmp == Some(Ordering::Equal)) as i32),
            Ne => Int((cmp != Some(Ordering::Equal)) as i32),
            Lt => Int(cmp.is_some_and(Ordering::is_lt) as i32),
            Gt => Int(cmp.is_some_and(Ordering::is_gt) as i32),
            Le => Int(cmp.is_some_and(Ordering::is_le) as i32),
            Ge => Int(cmp.is_some_and(Ordering::is_ge) as i32),
        })
    }
}
