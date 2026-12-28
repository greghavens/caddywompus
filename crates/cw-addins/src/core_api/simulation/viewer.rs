//! Route display requests to the desktop that owns the viewport.
use super::*;

const QUOTE: &str = "cw::sim::CostFuture";
struct Quote(RefCell<cw_simulation::CostFuture>);
impl ApiObject for Quote {
    fn object_type(&self) -> String {
        QUOTE.into()
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
}
fn cost(o: &ObjRef) -> BindingResult<&RefCell<cw_simulation::CostFuture>> {
    Ok(&downcast::<Quote>(o, QUOTE)?.0)
}
pub(super) fn cost_class() -> ClassDef {
    class(
        QUOTE,
        Some(BASE),
        vec![
            prop("isComplete", "bool", |o| {
                Ok(ApiValue::Bool(cost(o)?.borrow().is_complete()))
            }),
            prop("isSucceeded", "bool", |o| {
                Ok(ApiValue::Bool(cost(o)?.borrow().is_succeeded()))
            }),
            prop("cost", "int", |o| Ok(int_value(cost(o)?.borrow().cost()))),
            method("cancel", vec![], "bool", |o, _| {
                Ok(ApiValue::Bool(cost(o)?.borrow_mut().cancel()))
            }),
        ],
    )
}
fn show(o: &ObjRef, on: bool) -> BindingResult<ApiValue> {
    let h = handle(o)?;
    let id = h.1.study_id();
    h.access(false, |s, _| {
        let t = s.study_by_id(id).ok_or_else(stale)?;
        if on {
            if t.mesh_db().fields().is_empty() || t.mesh_db().mesh_fragments().is_empty() {
                return Err(SimError::new(
                    ErrorCode::BadApiCall,
                    "solve the study to obtain results",
                ));
            }
            let pos = index(s, id)?;
            s.studies().activate(s, pos)?;
        }
        Ok(())
    })?;
    let host = require_session()?;
    let mut product = host.simulation.try_borrow_mut().map_err(|_| invalid())?;
    if on || product.displayed == Some(id) {
        product.displayed = on.then_some(id);
        product.invalidate_plot = true;
    }
    Ok(ApiValue::Bool(true))
}
pub(super) fn members() -> Vec<MemberDef> {
    vec![
        method("showResults", vec![], "bool", |o, _| show(o, true)),
        method("exitResults", vec![], "bool", |o, _| show(o, false)),
        method("solveCost", vec![], "cw.sim.CostFuture", |o, _| {
            study(o, |s| {
                s.solve_cost().map_or(ApiValue::None, |x| {
                    ApiValue::Object(ObjRef::new(Quote(RefCell::new(x))))
                })
            })
        }),
        prop("displayMode", "int", |o| {
            read(o, |s, n| {
                let study = s.study_by_id(n.study_id()).ok_or_else(stale)?;
                let mut last = cw_simulation::LastError::new();
                study
                    .display_mode(&mut last)
                    .map(|v| int_value(v.api_value()))
            })
        }),
    ]
}
