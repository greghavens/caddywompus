//! A DXF spline given by control points, built as the reference reader builds it: see
//! [`cw_geom::spline_data`], where the construction lives so that the drawing writers can
//! share it.

pub(crate) use cw_geom::span_eval::{Curve, EvalCache, Evaluator};
pub(crate) use cw_geom::spline_data::{
    GLOBAL_KNOT_TOLERANCE, POINT_TOLERANCE, build, make_non_periodic, make_periodic, points_equal,
    repair_knots,
};
