//! Laws: functions from a point in some number of inputs to a point in some number of outputs,
//! built from expression text or by other laws.
//!
//! A [`Law`] is a shared node. Its input and output sizes ([`Law::take_dim`],
//! [`Law::return_dim`]) are worked out the first time they are asked for and kept.

use std::cell::{Cell, RefCell};
use std::fmt;
use std::rc::Rc;

use crate::data::LawData;
use crate::problem::{LawError, Result};
use crate::registry::Class;

/// A law.
#[derive(Clone)]
pub struct Law(pub(crate) Rc<Node>);

pub(crate) struct Node {
    pub(crate) kind: Kind,
    take: Cell<Option<i32>>,
    ret: Cell<Option<i32>>,
    /// What the law is known not to be: 1 zero, 3 constant, 4 linear (0: nothing known).
    pub(crate) not_level: Cell<i32>,
    /// What the law is known to be, on the same scale.
    pub(crate) is_level: Cell<i32>,
    /// The law's simplified form and the level it was simplified to.
    pub(crate) simplified: RefCell<Option<(Simplified, i32)>>,
    /// The derivatives worked out so far, by input.
    pub(crate) derivatives: RefCell<Vec<Option<Law>>>,
    /// The inverse, once one has been found.
    pub(crate) inverse: RefCell<Option<Law>>,
    /// The law a FRENET, NORM, SIZE or SURFNORM builds for itself when it is made, and
    /// evaluates, differentiates and simplifies through.
    pub(crate) helper: Option<Law>,
    /// What a class works out for itself when it is made, apart from a law.
    pub(crate) state: RefCell<State>,
}

/// What a D or a MINROT keeps from when it was made.
#[derive(Clone, Debug, Default)]
pub(crate) enum State {
    #[default]
    None,
    /// A D by its first input: the range of the law it differentiates, or `(MAX, -MAX)` when
    /// that has none or is unbounded.
    Range(f64, f64),
    /// A MINROT: the frames worked out at evenly spaced samples, and whether it steps with the
    /// rotation-minimising correction.
    MinRotation {
        frames: Vec<[f64; 3]>,
        corrected: bool,
    },
    /// A MULTI_CUR: each segment's range, where each segment ends in the joined parameter,
    /// the joined length, whether the ends meet smoothly, and the segment last found (which
    /// work at versions before 216 starts its search from).
    MultipleCurve {
        starts: Vec<f64>,
        ends: Vec<f64>,
        joins: Vec<f64>,
        total: f64,
        periodic: bool,
        last: Cell<i32>,
    },
    /// A MULTI_CURPERP: each segment's range.
    MultipleCurveperp { starts: Vec<f64>, ends: Vec<f64> },
    /// A DRAFT: what it read from its constant arguments, and its fit.
    Draft(Box<crate::draft::Draft>),
}

/// A law's simplified form: the law itself or another.
#[derive(Clone)]
pub(crate) enum Simplified {
    Itself,
    Other(Law),
}

/// What a law node is and what it holds.
#[derive(Clone)]
pub(crate) enum Kind {
    /// A constant (`2.5`), or a named constant class (`PI`, `E`, `TRUE`, `FALSE`).
    Constant { class: Option<Class>, value: f64 },
    /// One input coordinate: `X`, `Y`, `Z`, `T`, `U`, `V`, or a letter with a one-based number.
    Identity { index: i32, letter: u8 },
    /// What the kernel takes for a law when the text names the law of a data item that holds
    /// none (`LAW1` over a curve): any use of it reaches memory that is not a law.
    Foreign,
    /// A class with one law argument.
    Unary { class: Class, sub: Option<Law> },
    /// A class with two law operands.
    Binary {
        class: Class,
        left: Option<Law>,
        right: Option<Law>,
    },
    /// A class with a list of law arguments (`None`: the class kept no list).
    Multiple {
        class: Class,
        subs: Option<Vec<Option<Law>>>,
    },
    /// A class with one data argument.
    UnaryData { class: Class, data: Option<LawData> },
    /// A class with a list of data arguments.
    MultipleData { class: Class, data: Vec<LawData> },
}

const MISSING: LawError = LawError::Crash("a missing law is used");
const DATA_MISSING: LawError = LawError::Crash("a missing data item is used");

pub(crate) fn need(law: &Option<Law>) -> Result<&Law> {
    law.as_ref().ok_or(MISSING)
}

impl Law {
    pub(crate) fn new(kind: Kind) -> Self {
        Self::with_helper(kind, None)
    }

    /// A law that carries the law it built for itself.
    pub(crate) fn with_helper(kind: Kind, helper: Option<Law>) -> Self {
        Self(Rc::new(Node {
            kind,
            helper,
            take: Cell::new(None),
            ret: Cell::new(None),
            not_level: Cell::new(0),
            is_level: Cell::new(0),
            simplified: RefCell::new(None),
            derivatives: RefCell::new(Vec::new()),
            inverse: RefCell::new(None),
            state: RefCell::new(State::None),
        }))
    }

    /// Keeps what the class worked out for itself when it was made.
    pub(crate) fn set_state(&self, state: State) {
        *self.0.state.borrow_mut() = state;
    }

    /// What the class worked out for itself when it was made.
    pub(crate) fn state(&self) -> std::cell::Ref<'_, State> {
        self.0.state.borrow()
    }

    /// Sets the law's derivative by input `which`, as the kernel's `set_derivative` keeps one a
    /// law made for itself.
    pub(crate) fn set_derivative(&self, which: i32, d: Law) {
        let Ok(slot) = usize::try_from(which) else {
            return;
        };
        let mut cache = self.0.derivatives.borrow_mut();
        if cache.len() <= slot {
            cache.resize(slot + 1, None);
        }
        cache[slot] = Some(d);
    }

    /// The law the node built for itself, if any.
    pub(crate) fn helper(&self) -> Option<&Law> {
        self.0.helper.as_ref()
    }

    /// Whether `self` and `other` are the same node.
    pub fn same_node(&self, other: &Law) -> bool {
        Rc::ptr_eq(&self.0, &other.0)
    }

    /// Whether the law is of the class numbered `id`, of its category (unary 0x78, binary
    /// 0x10, multiple 0x4f, unary data 0x77, multiple data 0x4e, constant 0x17), or a law at
    /// all (0xe).
    pub fn isa(&self, id: i32) -> Result<bool> {
        if id == 0xe {
            return Ok(true);
        }
        Ok(match self.kind() {
            Kind::Foreign => return Err(LawError::Crash("a data item is used as a law")),
            Kind::Constant { class, .. } => id == 0x17 || class.is_some_and(|c| c.id() == id),
            Kind::Identity { .. } => id == 0x3a,
            _ => {
                let class = self.class().expect("a class law");
                let category = match self.kind() {
                    Kind::Unary { .. } => 0x78,
                    Kind::Binary { .. } => 0x10,
                    Kind::Multiple { .. } => 0x4f,
                    Kind::UnaryData { .. } => 0x77,
                    _ => 0x4e,
                };
                id == class.id() || id == category
            }
        })
    }

    /// The law simplified as the kernel simplifies it, problems going to `problems`. The law
    /// keeps its simplified form, so asking again gives the same law.
    pub fn simplified(&self, problems: &mut dyn crate::Problems) -> Result<Law> {
        crate::simplify::simplify(problems, self, 1)
    }

    /// The law's derivative by input `which` (zero-based), simplified and kept on the law.
    pub fn derivative(&self, problems: &mut dyn crate::Problems, which: i32) -> Result<Law> {
        crate::deriv::derivative(problems, self, which)
    }

    /// The law that undoes this one, where the kernel knows one; kept on the law.
    pub fn inverse(&self, problems: &mut dyn crate::Problems) -> Result<Option<Law>> {
        crate::inverse::inverse(problems, self)
    }

    /// A constant law.
    pub fn constant(value: f64) -> Self {
        Self::new(Kind::Constant { class: None, value })
    }

    /// The law of input coordinate `index` (zero-based), written with `letter`.
    pub fn identity(index: i32, letter: u8) -> Self {
        Self::new(Kind::Identity { index, letter })
    }

    pub(crate) fn kind(&self) -> &Kind {
        &self.0.kind
    }

    /// The law's class (`None` for constants, inputs and foreign values).
    pub fn class(&self) -> Option<Class> {
        match self.kind() {
            Kind::Constant { class, .. } => *class,
            Kind::Identity { .. } | Kind::Foreign => None,
            Kind::Unary { class, .. }
            | Kind::Binary { class, .. }
            | Kind::Multiple { class, .. }
            | Kind::UnaryData { class, .. }
            | Kind::MultipleData { class, .. } => Some(*class),
        }
    }

    /// The kernel's number for the law's class (constants written as numbers are 0x17, inputs
    /// 0x3a). Laws check an argument's class by it.
    pub fn id(&self) -> Result<i32> {
        match self.kind() {
            Kind::Foreign => Err(LawError::Crash("a data item is used as a law")),
            Kind::Constant { class: None, .. } => Ok(0x17),
            Kind::Identity { .. } => Ok(0x3a),
            _ => Ok(self.class().map_or(0, Class::id)),
        }
    }

    /// Whether the law is a constant (of any constant class).
    pub fn is_constant(&self) -> Result<bool> {
        match self.kind() {
            Kind::Foreign => Err(LawError::Crash("a data item is used as a law")),
            Kind::Constant { .. } => Ok(true),
            _ => Ok(false),
        }
    }

    /// How many inputs the law takes.
    pub fn take_dim(&self) -> Result<i32> {
        if let Some(v) = self.0.take.get() {
            return Ok(v);
        }
        let v = self.take_size()?;
        self.0.take.set(Some(v));
        Ok(v)
    }

    /// How many outputs the law gives.
    pub fn return_dim(&self) -> Result<i32> {
        if let Some(v) = self.0.ret.get() {
            return Ok(v);
        }
        let v = self.return_size()?;
        self.0.ret.set(Some(v));
        Ok(v)
    }

    fn take_size(&self) -> Result<i32> {
        use Class as C;
        Ok(match self.kind() {
            Kind::Foreign => return Err(LawError::Crash("a data item is used as a law")),
            Kind::Constant { .. } => 0,
            Kind::Identity { index, .. } => index.wrapping_add(1),
            Kind::Unary { sub, .. } => need(sub)?.take_dim()?,
            Kind::Binary {
                class, left, right, ..
            } => {
                if *class == C::Composite {
                    need(right)?.take_dim()?
                } else {
                    need(left)?.take_dim()?.max(need(right)?.take_dim()?)
                }
            }
            Kind::Multiple { class, subs } => multiple_take(*class, subs.as_deref())?,
            Kind::UnaryData { class, data } => unary_data_take(*class, data.as_ref())?,
            Kind::MultipleData { class, data } => multiple_data_take(*class, data)?,
        })
    }

    fn return_size(&self) -> Result<i32> {
        Ok(match self.kind() {
            Kind::Foreign => return Err(LawError::Crash("a data item is used as a law")),
            Kind::Constant { .. } | Kind::Identity { .. } => 1,
            Kind::Unary { class, sub } => match class {
                Class::Frenet | Class::Surfnorm => 3,
                Class::Size => 1,
                Class::Norm => match sub {
                    None => 0,
                    Some(s) => s.return_dim()?,
                },
                _ => need(sub)?.return_dim()?,
            },
            Kind::Binary {
                class, left, right, ..
            } => {
                if *class == Class::Composite {
                    need(left)?.return_dim()?
                } else {
                    need(left)?.return_dim()?.max(need(right)?.return_dim()?)
                }
            }
            Kind::Multiple { class, subs } => multiple_return(*class, subs.as_deref())?,
            Kind::UnaryData { class, data } => unary_data_return(*class, data.as_ref())?,
            Kind::MultipleData { class, data } => multiple_data_return(*class, data)?,
        })
    }
}

fn sub(subs: Option<&[Option<Law>]>, i: usize) -> Result<&Law> {
    subs.and_then(|s| s.get(i))
        .and_then(Option::as_ref)
        .ok_or(MISSING)
}

fn data_law(data: &[LawData], i: usize) -> Result<&Law> {
    match data.get(i) {
        None => Err(DATA_MISSING),
        Some(d) => d
            .held_law()
            .ok_or(LawError::Crash("a data item without a law is used as one")),
    }
}

fn multiple_take(class: Class, subs: Option<&[Option<Law>]>) -> Result<i32> {
    use Class as C;
    Ok(match class {
        C::MultipleCurveperp | C::CyclidePerp | C::Unbend | C::Bend => 3,
        C::Dcyclide | C::Cyclide => 2,
        C::MultipleCurve | C::Step => 1,
        C::PermanentDomain | C::Domain | C::Term | C::Derivative => sub(subs, 0)?.take_dim()?,
        C::Surfvec => sub(subs, 1)?.take_dim()?.max(sub(subs, 2)?.take_dim()?),
        // POSTRANS, VECTRANS, SCALETRANS, the conic lines, MINROT, PIECEWISE, TWIST, MOD, LOG,
        // CROSS, ARCTAN, DOT, VEC, MIN, MAX, DRAFT: the largest of the arguments'.
        _ => match subs {
            None => 0,
            Some(s) => {
                let mut m = 0;
                for l in s {
                    m = m.max(need(l)?.take_dim()?);
                }
                m
            }
        },
    })
}

fn multiple_return(class: Class, subs: Option<&[Option<Law>]>) -> Result<i32> {
    use Class as C;
    Ok(match class {
        C::Postrans
        | C::Vectrans
        | C::MultipleCurve
        | C::Dcyclide
        | C::Cyclide
        | C::Unbend
        | C::Bend
        | C::MinRotation
        | C::Cross => 3,
        C::MultipleCurveperp | C::Dot | C::Term => 1,
        C::CyclidePerp => 2,
        C::Surfvec => 4,
        C::Vector => subs.map_or(0, |s| s.len() as i32),
        C::Scaletrans | C::PermanentDomain | C::Domain => sub(subs, 0)?.return_dim()?,
        C::Piecewise => sub(subs, 1)?.return_dim()?,
        C::ConicLine | C::ConicTroughLine => return Err(LawError::Hard(0x1773b)),
        // STEP, TWIST, MOD, LOG, ARCTAN, MIN, MAX, D, DRAFT: the first argument's.
        _ => match subs {
            None => 0,
            Some(_) => sub(subs, 0)?.return_dim()?,
        },
    })
}

fn unary_data_take(class: Class, data: Option<&LawData>) -> Result<i32> {
    use Class as C;
    Ok(match class {
        C::Surface
        | C::DistanceI
        | C::IntersectI
        | C::Bs3Surface
        | C::MinCurvature
        | C::MaxCurvature
        | C::MeanCurvature
        | C::GaussianCurvature => 2,
        C::Patterntrans => data.ok_or(DATA_MISSING)?.size(),
        // SPLINE_LAW, PCUR, MTRAIL, CUR, CURC, WIRE.
        _ => 1,
    })
}

fn unary_data_return(class: Class, data: Option<&LawData>) -> Result<i32> {
    use Class as C;
    Ok(match class {
        C::Curve | C::MinrotRail | C::Surface | C::Wire | C::Bs3Surface => 3,
        C::Pcurve => 2,
        C::Patterntrans => 13,
        C::Spline => data.ok_or(DATA_MISSING)?.size(),
        // CURD, CURI, CURC and the surface curvatures.
        _ => 1,
    })
}

fn multiple_data_take(class: Class, data: &[LawData]) -> Result<i32> {
    use Class as C;
    Ok(match class {
        C::Dsurface => 2,
        C::Dwire | C::Dpcurve | C::Dcurve | C::Map => 1,
        C::Rotate | C::Transform => data_law(data, 0)?.take_dim()?,
        C::Curveperp | C::Surfperp => {
            let t = data_law(data, 1)?.take_dim()?;
            if data.len() == 3 {
                t.max(data_law(data, 2)?.take_dim()?)
            } else {
                t
            }
        }
        C::LengthParam => data_law(data, 1)?
            .take_dim()?
            .max(data_law(data, 2)?.take_dim()?),
        _ => unreachable!("not a multiple data class"),
    })
}

fn multiple_data_return(class: Class, data: &[LawData]) -> Result<i32> {
    use Class as C;
    Ok(match class {
        C::Rotate | C::Transform | C::Dsurface | C::Dwire | C::Dcurve => 3,
        C::LengthParam | C::Curveperp => 1,
        C::Surfperp | C::Dpcurve => 2,
        C::Map => data_law(data, 0)?.return_dim()?,
        _ => unreachable!("not a multiple data class"),
    })
}

impl fmt::Debug for Law {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self.kind() {
            Kind::Constant { class, value } => match class {
                Some(c) => write!(f, "{}", c.symbol()),
                None => write!(f, "{value}"),
            },
            Kind::Identity { index, letter } => write!(f, "{}#{}", *letter as char, index + 1),
            Kind::Foreign => write!(f, "<data>"),
            Kind::Unary { class, sub } => write!(f, "{}({:?})", class.symbol(), sub),
            Kind::Binary { class, left, right } => {
                write!(f, "({:?}{}{:?})", left, class.symbol(), right)
            }
            Kind::Multiple { class, subs } => write!(f, "{}{:?}", class.symbol(), subs),
            Kind::UnaryData { class, data } => {
                write!(
                    f,
                    "{}({:?})",
                    class.symbol(),
                    data.as_ref().map(LawData::kind)
                )
            }
            Kind::MultipleData { class, data } => write!(
                f,
                "{}{:?}",
                class.symbol(),
                data.iter().map(LawData::kind).collect::<Vec<_>>()
            ),
        }
    }
}
