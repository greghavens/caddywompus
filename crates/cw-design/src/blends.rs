//! The definitions of fillet and chamfer features: their edge sets, full-round face sets
//! and rule settings, and which of the feature's model parameters drives each value.
//!
//! A fillet or chamfer is added in one transaction: the timeline feature with one model
//! parameter per value, in creation order, and the definition that says how the
//! parameters group into edge sets. The parameter roles follow the feature classes'
//! own order: each fillet edge set has a tangency weight first, then its radius (constant
//! radius), chord length, two offsets (asymmetric) or start radius, end radius, the mid
//! radii and the mid positions (variable radius); each equal-distance chamfer edge set has
//! one distance.

use std::collections::BTreeMap;

use serde::{Deserialize, Serialize};

use crate::design::Design;
use crate::error::{DesignError, DesignResult, api};
use crate::journal::Op;
use crate::state::State;
use crate::types::{EntryKey, ParamKey};
use cw_features::FeatureClass;

/// The kind of a fillet edge set.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum FilletEdgeSetKind {
    /// One radius along the edges.
    ConstantRadius,
    /// A start and an end radius, with optional radii at points between.
    VariableRadius,
    /// One chord length along the edges.
    ChordLength,
    /// Two offsets, one onto each adjoining face.
    Asymmetric,
}

impl FilletEdgeSetKind {
    /// The parameter roles one edge set creates, in creation order.
    #[must_use]
    pub fn roles(self, mid_count: usize) -> Vec<&'static str> {
        let mut roles = vec!["TangencyWeight"];
        match self {
            Self::ConstantRadius => roles.push("Radius"),
            Self::ChordLength => roles.push("ChordLen"),
            Self::Asymmetric => {
                roles.push("EdgeOffset1");
                roles.push("EdgeOffset2");
            }
            Self::VariableRadius => {
                roles.push("StartRadius");
                roles.push("EndRadius");
                roles.extend(std::iter::repeat_n("MidRadius", mid_count));
                roles.extend(std::iter::repeat_n("MidParams", mid_count));
            }
        }
        roles
    }
}

/// One fillet edge set.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct FilletEdgeSetDef {
    /// The kind.
    pub kind: FilletEdgeSetKind,
    /// The edges, as entity tokens.
    pub edges: Vec<String>,
    /// Whether tangent edges are added to the set.
    pub is_tangent_chain: bool,
    /// The surface continuity (API value: 1 tangent, 2 curvature).
    pub continuity: i32,
    /// Whether the two offsets of an asymmetric set are swapped.
    pub is_flipped: bool,
    /// The number of mid points of a variable-radius set.
    pub mid_count: usize,
}

/// One full-round face set.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct FullRoundFaceSetDef {
    /// The centre face, as an entity token.
    pub center_face: String,
    /// The faces on the first side.
    pub side_one_faces: Vec<String>,
    /// The faces on the second side.
    pub side_two_faces: Vec<String>,
}

/// The settings of a rule fillet.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct RuleFilletDef {
    /// The rule (API value: 0 all edges, 1 between faces).
    pub rule_type: i32,
    /// The topology (API value: 0 rounds and fillets, 1 rounds only, 2 fillets only).
    pub topology_type: i32,
    /// Whether the fillet has one radius (otherwise two offsets).
    pub is_constant_radius: bool,
    /// The faces or features of an all-edges rule.
    pub faces_or_features: Vec<String>,
    /// The first faces or features of a between-faces rule.
    pub faces_or_features_one: Vec<String>,
    /// The second faces or features of a between-faces rule.
    pub faces_or_features_two: Vec<String>,
}

impl RuleFilletDef {
    /// The parameter roles the rule creates, in creation order.
    #[must_use]
    pub fn roles(&self) -> Vec<&'static str> {
        if self.is_constant_radius {
            vec!["Radius"]
        } else {
            vec!["EdgeOffset1", "EdgeOffset2"]
        }
    }
}

/// What a fillet is made of.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum FilletBody {
    /// Edge sets.
    EdgeSets(Vec<FilletEdgeSetDef>),
    /// Full-round face sets.
    FullRound(Vec<FullRoundFaceSetDef>),
    /// A rule.
    Rule(RuleFilletDef),
}

/// A fillet's definition.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct FilletDef {
    /// Whether corners use a rolling ball (otherwise setback corners).
    pub is_rolling_ball_corner: bool,
    /// The edge sets, face sets or rule.
    pub body: FilletBody,
}

impl FilletDef {
    /// The parameter roles the fillet creates, in creation order.
    #[must_use]
    pub fn roles(&self) -> Vec<&'static str> {
        match &self.body {
            FilletBody::EdgeSets(sets) => sets
                .iter()
                .flat_map(|s| s.kind.roles(s.mid_count))
                .collect(),
            FilletBody::FullRound(_) => Vec::new(),
            FilletBody::Rule(rule) => rule.roles(),
        }
    }
}

/// One chamfer edge set.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct ChamferEdgeSetDef {
    /// The edges, as entity tokens.
    pub edges: Vec<String>,
    /// Whether tangent edges are added to the set.
    pub is_tangent_chain: bool,
}

/// A chamfer's definition: equal-distance edge sets, one distance each.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct ChamferDef {
    /// The edge sets.
    pub edge_sets: Vec<ChamferEdgeSetDef>,
}

/// A blend definition.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum BlendDef {
    /// A fillet.
    Fillet(FilletDef),
    /// A chamfer.
    Chamfer(ChamferDef),
}

/// One journalled blend operation.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum BlendOp {
    /// The definition of the feature entry `feature`.
    Define {
        /// The feature entry index.
        feature: u64,
        /// The definition.
        def: BlendDef,
    },
}

/// The blend definitions of a design, by feature entry index.
#[derive(Debug, Default)]
pub(crate) struct BlendStore {
    pub(crate) defs: BTreeMap<u64, BlendDef>,
}

impl State {
    pub(crate) fn apply_blend_op(&mut self, op: &BlendOp) -> DesignResult<()> {
        match op {
            BlendOp::Define { feature, def } => {
                if self.entry(*feature).is_none() {
                    return Err(DesignError::internal("a blend definition for no entry"));
                }
                self.blends.defs.insert(*feature, def.clone());
            }
        }
        Ok(())
    }
}

impl Design {
    fn add_blend(
        &mut self,
        class: FeatureClass,
        def: BlendDef,
        roles: &[&str],
        expressions: &[&str],
    ) -> DesignResult<EntryKey> {
        api(|| {
            if expressions.len() != roles.len() {
                return Err(DesignError::bad_call(
                    "one expression is needed for each parameter",
                ));
            }
            if !self.state.parametric() {
                return Err(DesignError::bad_call(
                    "fillets and chamfers are timeline features",
                ));
            }
            let feature = self.state.next_index;
            self.commit(
                &format!("create {}", class.default_name()),
                true,
                vec![
                    Op::AddFeature {
                        class: class.index(),
                        roles: roles.iter().map(|r| (*r).to_owned()).collect(),
                        expressions: expressions.iter().map(|e| (*e).to_owned()).collect(),
                    },
                    Op::Blend(BlendOp::Define { feature, def }),
                ],
            )?;
            Ok(self.state.entry_key(feature))
        })
    }

    /// Adds a fillet at the marker: `expressions` give the fillet's parameters in the
    /// order of [`FilletDef::roles`].
    ///
    /// # Errors
    /// Code 3 in a direct design, for a count of expressions that does not match the
    /// roles, or for an expression the parameters refuse.
    pub fn add_fillet(&mut self, def: FilletDef, expressions: &[&str]) -> DesignResult<EntryKey> {
        let roles = def.roles();
        self.add_blend(
            FeatureClass::Fillet,
            BlendDef::Fillet(def),
            &roles,
            expressions,
        )
    }

    /// Adds an equal-distance chamfer at the marker: one distance expression per edge
    /// set.
    ///
    /// # Errors
    /// As [`Design::add_fillet`].
    pub fn add_chamfer(&mut self, def: ChamferDef, distances: &[&str]) -> DesignResult<EntryKey> {
        let roles = vec!["Distance"; def.edge_sets.len()];
        self.add_blend(
            FeatureClass::Chamfer,
            BlendDef::Chamfer(def),
            &roles,
            distances,
        )
    }

    /// The definition of a fillet or chamfer entry, with the parameters that drive it in
    /// creation order. `None` for any other entry.
    #[must_use]
    pub fn blend_definition(&self, key: EntryKey) -> Option<(BlendDef, Vec<ParamKey>)> {
        let index = self.entry_index(key).ok()?;
        let def = self.state.blends.defs.get(&index)?.clone();
        Some((def, self.entry_parameters(key)))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::NewDesignOptions;

    #[test]
    fn a_fillet_keeps_its_edge_sets_and_parameters_in_creation_order() {
        let mut d = Design::new(NewDesignOptions::default());
        let def = FilletDef {
            is_rolling_ball_corner: true,
            body: FilletBody::EdgeSets(vec![
                FilletEdgeSetDef {
                    kind: FilletEdgeSetKind::ConstantRadius,
                    edges: vec!["e1".to_owned()],
                    is_tangent_chain: true,
                    continuity: 1,
                    is_flipped: false,
                    mid_count: 0,
                },
                FilletEdgeSetDef {
                    kind: FilletEdgeSetKind::Asymmetric,
                    edges: vec!["e2".to_owned()],
                    is_tangent_chain: false,
                    continuity: 1,
                    is_flipped: true,
                    mid_count: 0,
                },
            ]),
        };
        assert_eq!(
            def.roles(),
            [
                "TangencyWeight",
                "Radius",
                "TangencyWeight",
                "EdgeOffset1",
                "EdgeOffset2"
            ]
        );
        let key = d
            .add_fillet(def.clone(), &["1", "2 mm", "1", "1 mm", "3 mm"])
            .expect("fillet");
        assert_eq!(d.entry_name(key).as_deref(), Ok("Fillet1"));
        let (stored, params) = d.blend_definition(key).expect("definition");
        assert_eq!(stored, BlendDef::Fillet(def));
        let expressions: Vec<String> = params
            .iter()
            .map(|p| d.parameter_expression(*p).expect("expression"))
            .collect();
        assert_eq!(expressions, ["1", "2 mm", "1", "1 mm", "3 mm"]);
        // The definition is part of the history: undo removes it with the feature.
        assert!(d.undo().unwrap());
        assert!(d.entries().is_empty());
        assert!(d.redo().unwrap());
        let key = d.entries()[0];
        assert!(d.blend_definition(key).is_some());
        // A count of expressions that does not match the roles is refused.
        let chamfer = ChamferDef {
            edge_sets: vec![ChamferEdgeSetDef {
                edges: vec!["e3".to_owned()],
                is_tangent_chain: true,
            }],
        };
        assert!(d.add_chamfer(chamfer, &[]).is_err());
    }
}
