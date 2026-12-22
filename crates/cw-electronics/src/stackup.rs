//! Board stack-up, design-rule parameters and the board outline (§22.2, §22.3).
//!
//! A board's design rules are a set of named parameters (the last one of a name
//! wins). Four of them describe the layer stack:
//!
//! - `layerSetup`: the copper layers in use, written as an expression such as
//!   `(1*16)` or `(1*2*15*16)`; every integer in it (after `[ ] ( ) * + :` become
//!   blanks) is a used copper layer;
//! - `mtCopper`: blank-separated copper thicknesses with units, one per layer 1..16;
//! - `mtIsolate`: blank-separated isolation (dielectric) thicknesses with units, one
//!   below each layer 1..15;
//! - the restring rules `rv*` (fractions of the drill) with their `rlMin*`/`rlMax*`
//!   limits, which give pad and via diameters: drill + 2·min(max(drill·rv, rlMin), rlMax).
//!
//! A detailed stack-up lists layer definitions top to bottom; only those of type
//! `signal`, `core` or `prepreg` (case-insensitive) count, and a layer's elevation is
//! the running sum of the thicknesses above it.
//!
//! The board outline is the chain of the board's wires on layer 20 (Dimension); see
//! [`chain_outline`].
//!
//! Lengths are in millimetres here (the stack-up is a manufacturing description; board
//! geometry itself stays in internal units).

use crate::error::EcadError;

/// The Dimension layer whose wires form the board outline.
pub const DIMENSION_LAYER: usize = 20;

/// Parses a length with a unit (`1.6mm`, `35um`, `0.5mil`, `0.062in`, `0.1 mm`) into
/// millimetres. A bare number is millimetres.
pub fn parse_length_mm(text: &str) -> Result<f64, EcadError> {
    let t = text.trim();
    let split = t.find(|c: char| c.is_ascii_alphabetic()).unwrap_or(t.len());
    let (num, unit) = t.split_at(split);
    let value: f64 = num
        .trim()
        .parse()
        .map_err(|_| EcadError::caller(format!("{text:?} is not a length")))?;
    let factor = match unit.trim().to_ascii_lowercase().as_str() {
        "" | "mm" => 1.0,
        "um" | "mic" | "µm" => 0.001,
        "mil" => 0.0254,
        "in" | "inch" => 25.4,
        "cm" => 10.0,
        other => {
            return Err(EcadError::caller(format!("unknown length unit {other:?}")));
        }
    };
    Ok(value * factor)
}

/// The set of copper layers named by a `layerSetup` expression, ascending.
#[must_use]
pub fn layer_setup_layers(setup: &str) -> Vec<usize> {
    let cleaned: String = setup
        .chars()
        .map(|c| if "[]()*+:".contains(c) { ' ' } else { c })
        .collect();
    let mut out: Vec<usize> = cleaned
        .split_whitespace()
        .filter_map(|t| t.parse().ok())
        .collect();
    out.sort_unstable();
    out.dedup();
    out
}

/// A restring rule: fraction of the drill, clamped to `[min, max]` (millimetres).
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Restring {
    /// Fraction of the drill diameter.
    pub fraction: f64,
    /// Smallest annular ring.
    pub min: f64,
    /// Largest annular ring.
    pub max: f64,
}

impl Restring {
    /// The copper diameter around a drill: drill + 2·min(max(drill·fraction, min), max).
    #[must_use]
    pub fn diameter(&self, drill: f64) -> f64 {
        drill + 2.0 * (drill * self.fraction).max(self.min).min(self.max)
    }
}

/// The design-rule parameters of a board.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct DesignRules {
    params: Vec<(String, String)>,
}

impl DesignRules {
    /// An empty rule set.
    #[must_use]
    pub fn new() -> Self {
        Self::default()
    }

    /// Sets a parameter (replacing an earlier one of the same name).
    pub fn set(&mut self, name: &str, value: &str) {
        match self.params.iter_mut().find(|(n, _)| n == name) {
            Some(slot) => slot.1 = value.to_owned(),
            None => self.params.push((name.to_owned(), value.to_owned())),
        }
    }

    /// A parameter's value.
    #[must_use]
    pub fn get(&self, name: &str) -> Option<&str> {
        self.params
            .iter()
            .find(|(n, _)| n == name)
            .map(|(_, v)| v.as_str())
    }

    /// The used copper layers (from `layerSetup`; empty when absent).
    #[must_use]
    pub fn copper_layers(&self) -> Vec<usize> {
        self.get("layerSetup")
            .map(layer_setup_layers)
            .unwrap_or_default()
    }

    fn lengths(&self, name: &str) -> Result<Vec<f64>, EcadError> {
        self.get(name)
            .map(|v| v.split_whitespace().map(parse_length_mm).collect())
            .unwrap_or_else(|| Ok(Vec::new()))
    }

    fn number(&self, name: &str) -> Result<f64, EcadError> {
        match self.get(name) {
            None => Ok(0.0),
            Some(v) => v
                .trim()
                .parse()
                .map_err(|_| EcadError::caller(format!("{name} = {v:?} is not a number"))),
        }
    }

    fn length(&self, name: &str) -> Result<f64, EcadError> {
        self.get(name).map_or(Ok(0.0), parse_length_mm)
    }

    /// Copper thickness of layer `n` (1-based) from `mtCopper`; 0 when absent.
    pub fn copper_thickness(&self, n: usize) -> Result<f64, EcadError> {
        Ok(self
            .lengths("mtCopper")?
            .get(n.wrapping_sub(1))
            .copied()
            .unwrap_or(0.0))
    }

    /// Isolation below layer `n` from `mtIsolate` (layers 1..15; 0 otherwise).
    pub fn isolation_below(&self, n: usize) -> Result<f64, EcadError> {
        if n >= 16 {
            return Ok(0.0);
        }
        Ok(self
            .lengths("mtIsolate")?
            .get(n.wrapping_sub(1))
            .copied()
            .unwrap_or(0.0))
    }

    /// A restring rule by suffix: `ViaOuter`, `ViaInner`, `PadTop`, `PadInner`,
    /// `PadBottom` (reads `rv<suffix>`, `rlMin<suffix>`, `rlMax<suffix>`).
    pub fn restring(&self, suffix: &str) -> Result<Restring, EcadError> {
        Ok(Restring {
            fraction: self.number(&format!("rv{suffix}"))?,
            min: self.length(&format!("rlMin{suffix}"))?,
            max: self.length(&format!("rlMax{suffix}"))?,
        })
    }

    /// The copper layers top to bottom with their copper thickness and the
    /// dielectric thickness above them (the isolation of the previous used layer;
    /// 0 for the first).
    pub fn copper_stack(&self) -> Result<Vec<CopperLayer>, EcadError> {
        let mut out = Vec::new();
        let mut above = 0.0;
        for n in self.copper_layers() {
            out.push(CopperLayer {
                number: n,
                copper_thickness: self.copper_thickness(n)?,
                dielectric_above: above,
            });
            above = self.isolation_below(n)?;
        }
        Ok(out)
    }
}

/// One used copper layer of the stack.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CopperLayer {
    /// Layer number.
    pub number: usize,
    /// Copper thickness (mm).
    pub copper_thickness: f64,
    /// Dielectric thickness above the layer (mm).
    pub dielectric_above: f64,
}

/// The kind of a stack-up layer.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StackLayerKind {
    /// A copper (signal) layer.
    Signal,
    /// A dielectric (core or prepreg).
    Dielectric,
}

/// One layer of a detailed stack-up.
#[derive(Clone, Debug, PartialEq)]
pub struct StackLayer {
    /// The layer number of a signal layer (0 for dielectrics).
    pub number: usize,
    /// Name.
    pub name: String,
    /// Kind.
    pub kind: StackLayerKind,
    /// Thickness (mm).
    pub thickness: f64,
    /// Distance from the top of the stack to the top of this layer (mm).
    pub elevation: f64,
}

/// A detailed stack-up, top to bottom.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct LayerStackup {
    layers: Vec<StackLayer>,
    via_types: Vec<ViaType>,
}

/// One via type of the stack-up: the copper layers it drills between, the name it
/// is listed under, whether it is mirrored, and its kind.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct ViaType {
    /// The name.
    pub name: String,
    /// The first copper layer.
    pub first_layer: u16,
    /// The last copper layer.
    pub last_layer: u16,
    /// A second layer pair the type also stands for; used only when both layers are
    /// above zero.
    pub alternate: Option<(u16, u16)>,
    /// Whether the pair is mirrored.
    pub mirror: bool,
    /// The kind.
    pub kind: ViaKind,
}

/// The kind of a via type.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ViaKind {
    /// Drilled through every layer.
    Through,
    /// Reaching one outer layer.
    Blind,
    /// Reaching no outer layer.
    Buried,
    /// A micro via.
    Micro,
}

impl ViaKind {
    /// The kind's stored code: 1 through, 2 blind, 3 buried, 4 micro.
    #[must_use]
    pub fn code(self) -> i32 {
        match self {
            Self::Through => 1,
            Self::Blind => 2,
            Self::Buried => 3,
            Self::Micro => 4,
        }
    }

    /// The kind a stored code names; `None` for any other code, which is no kind
    /// (none of the four kind tests holds).
    #[must_use]
    pub fn from_code(code: i32) -> Option<Self> {
        match code {
            1 => Some(Self::Through),
            2 => Some(Self::Blind),
            3 => Some(Self::Buried),
            4 => Some(Self::Micro),
            _ => None,
        }
    }
}

impl LayerStackup {
    /// Builds a stack-up from layer definitions `(number, name, type, thickness)` in
    /// order; definitions whose type is not `signal`, `core` or `prepreg` are skipped.
    pub fn from_defs(defs: &[(usize, &str, &str, &str)]) -> Result<Self, EcadError> {
        let mut layers = Vec::new();
        let mut elevation = 0.0;
        for (number, name, kind, thickness) in defs {
            let kind = match kind.to_ascii_lowercase().as_str() {
                "signal" => StackLayerKind::Signal,
                "core" | "prepreg" => StackLayerKind::Dielectric,
                _ => continue,
            };
            let thickness = parse_length_mm(thickness)?;
            layers.push(StackLayer {
                number: if kind == StackLayerKind::Signal {
                    *number
                } else {
                    0
                },
                name: (*name).to_owned(),
                kind,
                thickness,
                elevation,
            });
            elevation += thickness;
        }
        Ok(Self {
            layers,
            via_types: Vec::new(),
        })
    }

    /// The via types, in order.
    #[must_use]
    pub fn via_types(&self) -> &[ViaType] {
        &self.via_types
    }

    /// Replaces the via types.
    pub fn set_via_types(&mut self, types: Vec<ViaType>) {
        self.via_types = types;
    }

    /// The via types as the scope rules read them: each type's layer pair, its
    /// second pair, and whether it is a micro via, in order.
    #[must_use]
    pub fn scope_via_pairs(&self) -> Vec<crate::scope::ViaPair> {
        self.via_types
            .iter()
            .map(|t| crate::scope::ViaPair {
                pair: (t.first_layer, t.last_layer),
                alternate: t.alternate,
                micro: t.kind == ViaKind::Micro,
            })
            .collect()
    }

    /// The layers, top to bottom.
    #[must_use]
    pub fn layers(&self) -> &[StackLayer] {
        &self.layers
    }

    /// True when no layer qualified.
    #[must_use]
    pub fn is_empty(&self) -> bool {
        self.layers.is_empty()
    }

    /// Total thickness (mm).
    #[must_use]
    pub fn thickness(&self) -> f64 {
        self.layers.iter().map(|l| l.thickness).sum()
    }
}

/// A board-outline segment: a straight wire or an arc (`curve` in degrees, positive
/// counter-clockwise from start to end), in internal units.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct OutlineSegment {
    /// Start X.
    pub x1: i32,
    /// Start Y.
    pub y1: i32,
    /// End X.
    pub x2: i32,
    /// End Y.
    pub y2: i32,
    /// Arc angle; 0 for a straight segment.
    pub curve: f64,
}

impl OutlineSegment {
    fn reversed(self) -> Self {
        Self {
            x1: self.x2,
            y1: self.y2,
            x2: self.x1,
            y2: self.y1,
            curve: -self.curve,
        }
    }

    fn start(&self) -> (i32, i32) {
        (self.x1, self.y1)
    }

    fn end(&self) -> (i32, i32) {
        (self.x2, self.y2)
    }
}

/// Chains outline segments (§22.3). With two or fewer segments the outline is
/// empty. Otherwise the first segment seeds the chain; the remaining segments are
/// scanned in order and the first that attaches is moved into the chain, then the
/// scan restarts: a segment attaches at the tail when its start (as is) or end
/// (reversed) meets the tail's end, else at the head when its start (reversed) or end
/// (as is) meets the head's start. Reversal swaps the ends and negates the curve. The
/// chain is returned even when open; segments that never attach are dropped.
#[must_use]
pub fn chain_outline(segments: &[OutlineSegment]) -> Vec<OutlineSegment> {
    if segments.len() <= 2 {
        return Vec::new();
    }
    let mut rest: Vec<OutlineSegment> = segments.to_vec();
    let mut chain = std::collections::VecDeque::from([rest.remove(0)]);
    'scan: loop {
        for i in 0..rest.len() {
            let c = rest[i];
            let tail = chain.back().map(OutlineSegment::end);
            let head = chain.front().map(OutlineSegment::start);
            let placed = if Some(c.start()) == tail {
                chain.push_back(c);
                true
            } else if Some(c.end()) == tail {
                chain.push_back(c.reversed());
                true
            } else if Some(c.start()) == head {
                chain.push_front(c.reversed());
                true
            } else if Some(c.end()) == head {
                chain.push_front(c);
                true
            } else {
                false
            };
            if placed {
                rest.remove(i);
                continue 'scan;
            }
        }
        break;
    }
    chain.into()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn via_kind_codes_are_fixed() {
        for (c, k) in [
            (1, ViaKind::Through),
            (2, ViaKind::Blind),
            (3, ViaKind::Buried),
            (4, ViaKind::Micro),
        ] {
            assert_eq!(ViaKind::from_code(c), Some(k));
            assert_eq!(k.code(), c);
        }
        assert_eq!(ViaKind::from_code(0), None);
        assert_eq!(ViaKind::from_code(5), None);
    }

    #[test]
    fn via_types_feed_the_scope_rules_in_order() {
        let mut s = LayerStackup::default();
        assert!(s.via_types().is_empty());
        let t = |first, last, kind| ViaType {
            name: String::new(),
            first_layer: first,
            last_layer: last,
            alternate: None,
            mirror: false,
            kind,
        };
        s.set_via_types(vec![t(1, 2, ViaKind::Micro), t(1, 16, ViaKind::Through)]);
        let pairs = s.scope_via_pairs();
        assert_eq!(pairs.len(), 2);
        assert!(pairs[0].micro && pairs[0].joins(2, 1));
        assert!(!pairs[1].micro && pairs[1].joins(1, 16));
    }

    #[test]
    fn lengths_and_units() {
        assert_eq!(parse_length_mm("1.6mm").unwrap(), 1.6);
        assert!((parse_length_mm("35um").unwrap() - 0.035).abs() < 1e-12);
        assert!((parse_length_mm("10mil").unwrap() - 0.254).abs() < 1e-12);
        assert!((parse_length_mm("0.1in").unwrap() - 2.54).abs() < 1e-12);
        assert_eq!(parse_length_mm("2").unwrap(), 2.0);
        assert!(parse_length_mm("abc").is_err());
        assert!(parse_length_mm("3furlong").is_err());
    }

    #[test]
    fn layer_setup_expressions() {
        assert_eq!(layer_setup_layers("(1*16)"), [1, 16]);
        assert_eq!(layer_setup_layers("(1*2*15*16)"), [1, 2, 15, 16]);
        assert_eq!(layer_setup_layers("[2:1+((2*15))+16:15]"), [1, 2, 15, 16]);
        assert!(layer_setup_layers("").is_empty());
    }

    #[test]
    fn copper_stack_from_rules() {
        let mut r = DesignRules::new();
        r.set("layerSetup", "(1*2*15*16)");
        r.set("mtCopper", "0.035mm 0.0175mm 0.0175mm 0.0175mm 0.0175mm 0.0175mm 0.0175mm 0.0175mm 0.0175mm 0.0175mm 0.0175mm 0.0175mm 0.0175mm 0.0175mm 0.0175mm 0.035mm");
        r.set("mtIsolate", "1.5mm 0.15mm 0.2mm 0.15mm 0.2mm 0.15mm 0.2mm 0.15mm 0.2mm 0.15mm 0.2mm 0.15mm 0.2mm 0.15mm 0.3mm");
        let stack = r.copper_stack().unwrap();
        assert_eq!(
            stack.iter().map(|l| l.number).collect::<Vec<_>>(),
            [1, 2, 15, 16]
        );
        assert_eq!(stack[0].dielectric_above, 0.0);
        assert_eq!(stack[1].dielectric_above, 1.5);
        assert_eq!(stack[2].dielectric_above, 0.15, "isolation below layer 2");
        assert_eq!(stack[3].dielectric_above, 0.3, "isolation below layer 15");
        assert_eq!(stack[3].copper_thickness, 0.035);
        assert_eq!(r.isolation_below(16).unwrap(), 0.0);
        r.set("layerSetup", "(1*16)");
        assert_eq!(
            r.copper_layers(),
            [1, 16],
            "later values replace earlier ones"
        );
    }

    #[test]
    fn restring_diameters() {
        let mut r = DesignRules::new();
        r.set("rvPadTop", "0.25");
        r.set("rlMinPadTop", "10mil");
        r.set("rlMaxPadTop", "20mil");
        let rule = r.restring("PadTop").unwrap();
        // 0.25 × 0.8 = 0.2 mm, within [0.254, 0.508] → clamped up to 0.254.
        assert!((rule.diameter(0.8) - (0.8 + 0.508)).abs() < 1e-12);
        // 0.25 × 1.6 = 0.4 mm lies inside the limits.
        assert!((rule.diameter(1.6) - 2.4).abs() < 1e-12);
        // 0.25 × 4 = 1 mm, clamped down to 0.508.
        assert!((rule.diameter(4.0) - (4.0 + 1.016)).abs() < 1e-12);
        assert_eq!(r.restring("ViaInner").unwrap(), Restring::default());
        r.set("rvViaOuter", "x");
        assert!(r.restring("ViaOuter").is_err());
    }

    #[test]
    fn detailed_stackup() {
        let s = LayerStackup::from_defs(&[
            (1, "Top", "Signal", "0.035mm"),
            (0, "Mask", "soldermask", "0.02mm"),
            (0, "Core", "core", "1.5mm"),
            (16, "Bottom", "signal", "35um"),
        ])
        .unwrap();
        assert_eq!(s.layers().len(), 3);
        assert_eq!(s.layers()[1].kind, StackLayerKind::Dielectric);
        assert!((s.layers()[2].elevation - 1.535).abs() < 1e-12);
        assert!((s.thickness() - 1.57).abs() < 1e-12);
        assert!(
            LayerStackup::from_defs(&[(0, "M", "mask", "1mm")])
                .unwrap()
                .is_empty()
        );
    }

    fn seg(x1: i32, y1: i32, x2: i32, y2: i32, curve: f64) -> OutlineSegment {
        OutlineSegment {
            x1,
            y1,
            x2,
            y2,
            curve,
        }
    }

    #[test]
    fn outline_chaining() {
        // A square given out of order, one edge reversed, plus a stray segment.
        let segs = [
            seg(0, 0, 10, 0, 0.0),
            seg(10, 10, 0, 10, 0.0),
            seg(50, 50, 60, 60, 0.0),
            seg(10, 10, 10, 0, 90.0),
            seg(0, 10, 0, 0, 0.0),
        ];
        let chain = chain_outline(&segs);
        assert_eq!(chain.len(), 4, "the stray segment is dropped");
        assert_eq!(chain[0], seg(0, 0, 10, 0, 0.0));
        assert_eq!(
            chain[1],
            seg(10, 0, 10, 10, -90.0),
            "reversed with negated curve"
        );
        assert_eq!(chain[2], seg(10, 10, 0, 10, 0.0));
        assert_eq!(chain[3], seg(0, 10, 0, 0, 0.0));
        assert!(chain_outline(&segs[..2]).is_empty());
    }

    #[test]
    fn outline_prepends_at_the_head() {
        let segs = [
            seg(10, 0, 20, 0, 0.0),
            seg(0, 0, 10, 0, 0.0),
            seg(30, 0, 20, 0, 0.0),
        ];
        let chain = chain_outline(&segs);
        assert_eq!(
            chain,
            [
                seg(0, 0, 10, 0, 0.0),
                seg(10, 0, 20, 0, 0.0),
                seg(20, 0, 30, 0, 0.0)
            ]
        );
    }
}
