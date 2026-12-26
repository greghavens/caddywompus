//! Planar strips between corresponding profile vertices, shared by sweeps and lofts.
use crate::body_ops::{BodyOutcome, InputSnapshot};
use crate::copy_ops::Work;
use crate::error::FeatureError;
use crate::extrude::FeatureOperations;
use crate::polyhedral::{PlanarFace, ShellSpec, build_topology, newell};
use cw_brep::BRepBody;
use cw_math::{Point3, Vector3};
use cw_topology::BodyId;

const INVALID: FeatureError =
    FeatureError::InternalValidation("the section planes cannot be joined");

/// Each ring has the same winding, with its normal pointing along the path.
/// A strip with consecutive coplanar quads forms a single face.
pub(crate) fn polygon(
    rings: &[Vec<Point3>],
    closed: bool,
    solid: bool,
) -> Result<BRepBody, FeatureError> {
    let first = rings.first().ok_or(INVALID)?;
    let last = rings.last().ok_or(INVALID)?;
    if rings.len() < 2
        || first.len() < if closed { 3 } else { 2 }
        || rings.iter().any(|s| s.len() != first.len())
    {
        return Err(INVALID);
    }
    let mut faces = Vec::new();
    for i in 0..first.len() - usize::from(!closed) {
        let j = (i + 1) % first.len();
        let mut start = 0;
        let mut previous = Vector3::ZERO;
        for (k, pair) in rings.windows(2).enumerate() {
            let quad = [pair[0][i], pair[0][j], pair[1][j], pair[1][i]];
            let n = newell(&quad).try_normalized().ok_or(INVALID)?;
            if (quad[2] - quad[0]).dot(n).abs() > 1e-7 {
                return Err(INVALID);
            }
            let finish = |from: usize, to: usize, normal| {
                let slice = &rings[from..=to];
                let points = slice
                    .iter()
                    .map(|r| r[j])
                    .chain(slice.iter().rev().map(|r| r[i]))
                    .collect();
                PlanarFace::polygon(normal, vec![points])
            };
            if k > 0 && (n - previous).length() > 1e-8 {
                faces.push(finish(start, k, previous));
                start = k;
            }
            if k + 2 == rings.len() {
                faces.push(finish(start, k + 1, n));
            }
            previous = n;
        }
    }
    if solid && closed {
        for ring in [
            first.iter().rev().copied().collect::<Vec<_>>(),
            last.clone(),
        ] {
            faces.push(PlanarFace::polygon(
                newell(&ring).try_normalized().ok_or(INVALID)?,
                vec![ring],
            ));
        }
    }
    let topo = build_topology(&[ShellSpec {
        faces,
        closed: closed && solid,
        void: false,
    }])?;
    Ok(BRepBody::from_built_topology(topo))
}

pub(crate) fn outcome(
    inputs: &InputSnapshot,
    body: &BRepBody,
    operation: FeatureOperations,
    participants: &[BodyId],
) -> Result<BodyOutcome, FeatureError> {
    let mut work = Work::new(inputs);
    work.apply(body, operation, participants)?;
    let mut outcome = work.outcome(&[]);
    outcome.new_component = operation == FeatureOperations::NewComponentFeatureOperation;
    Ok(outcome)
}
