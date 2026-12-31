//! The boolean engine for solids with any faces (§8 `booleanOperation`): planes, cylinders,
//! cones, spheres, tori, elliptical cylinders and cones, and splines.
//!
//! 1. Every edge of each operand is cut where it meets the other's faces, the curves in
//!    which two faces meet are found and cut at the same points, and every piece of edge
//!    that runs across a face divides it ([`imprint`]).
//! 2. The pieces divide each face into regions. Their boundaries are walked by the order of
//!    the pieces round each vertex in the tangent plane; separate boundaries of one region
//!    are joined by a path along the surface between them ([`cells`]).
//! 3. A point of each region is inside, outside or on the other operand, and the
//!    operation's rule keeps the region or drops it.
//! 4. Kept regions join across every new edge between them, and across an edge between
//!    faces of the two operands on one surface. Edges join where nothing divides them any
//!    more, and the result is assembled into shells and lumps ([`build`]).

mod build;
mod cells;
mod imprint;
mod model;
mod shadow;
mod sheet;

use cw_math::Point3;

use crate::body::BRepBody;
use crate::error::BRepError;
use crate::prism::{Op, Outcome};
use cells::Cell;
pub(crate) use model::points_on_face;
use model::{Solid, same_surface};
pub use shadow::Shadow;
use sheet::{Place, TOL, grown};

/// Where a region of one operand's face lies against the other operand.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum State {
    In,
    Out,
    /// On a face with the same outward normal.
    OnSame,
    /// On a face with the opposite outward normal.
    OnOpposite,
}

/// Coincident regions are kept once, from the target.
fn keeps(op: Op, side: usize, state: State) -> bool {
    match (op, side == 0) {
        (Op::Union, true) => matches!(state, State::Out | State::OnSame),
        (Op::Union, false) => state == State::Out,
        (Op::Intersect, true) => matches!(state, State::In | State::OnSame),
        (Op::Intersect, false) => state == State::In,
        (Op::Subtract, true) => matches!(state, State::Out | State::OnOpposite),
        (Op::Subtract, false) => state == State::In,
    }
}

/// A kept region: the operand and face it is of.
struct Kept {
    side: usize,
    face: usize,
    cell: Cell,
}

/// The state of a point of a face; `None` where the point is too near another part of the
/// other operand to tell for the whole region.
fn state(
    solids: &[Solid; 2],
    side: usize,
    face: usize,
    p: Point3,
) -> Result<Option<State>, BRepError> {
    let (own, other) = (&solids[side].faces[face], &solids[1 - side]);
    let n = own.sheet.normal(p);
    for f in &other.faces {
        if !f.bounds.contains(p) || !f.on_surface(p) || f.locate(p, TOL)? == Place::Outside {
            continue;
        }
        let m = f.sheet.normal(p);
        if m.length() < 0.5 || m.cross(n).length() > 1e-4 {
            return Ok(None);
        }
        return Ok(Some(if m.dot(n) > 0.0 {
            State::OnSame
        } else {
            State::OnOpposite
        }));
    }
    let all: Vec<usize> = (0..other.faces.len()).collect();
    Ok(Some(if other.closed && other.holds(p, &all)? {
        State::In
    } else {
        State::Out
    }))
}

/// The state of a region: that of the first of its points that tells.
fn region_state(
    solids: &[Solid; 2],
    side: usize,
    face: usize,
    cell: &Cell,
) -> Result<State, BRepError> {
    for &p in &cell.points {
        if let Some(s) = state(solids, side, face, p)? {
            return Ok(s);
        }
    }
    Err(BRepError::internal(
        "solid engine: a region could not be placed against the other body",
    ))
}

/// The boolean of two bodies.
pub(crate) fn boolean(target: &BRepBody, tool: &BRepBody, op: Op) -> Result<Outcome, BRepError> {
    let solids = [Solid::of(target)?, Solid::of(tool)?];
    let imprint = imprint::Imprint::of(&solids)?;
    let mut kept = Vec::new();
    for side in 0..2 {
        for (fi, face) in solids[side].faces.iter().enumerate() {
            for cell in cells::cells(&imprint, side, fi, face)? {
                if keeps(op, side, region_state(&solids, side, fi, &cell)?) {
                    kept.push(Kept {
                        side,
                        face: fi,
                        cell,
                    });
                }
            }
        }
    }
    build::build([target, tool], &solids, imprint, kept, op)
}

/// Whether two kept regions lie on one surface with one outward normal.
fn on_one_surface(solids: &[Solid; 2], a: &Kept, b: &Kept, op: Op) -> bool {
    let (f, g) = (&solids[a.side].faces[a.face], &solids[b.side].faces[b.face]);
    let turned = |k: &Kept| op == Op::Subtract && k.side == 1;
    let mut region = grown(&f.bounds, TOL);
    region.combine(&g.bounds);
    same_surface(&f.sheet.surface, &g.sheet.surface, &region)
        .is_some_and(|agree| agree == ((f.sheet.flip ^ turned(a)) == (g.sheet.flip ^ turned(b))))
}

#[cfg(test)]
mod tests;
