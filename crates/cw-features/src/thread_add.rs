//! The hidden-thread lane (§14.3): the thread feature a tapped hole owns, and the
//! standalone `ThreadFeatures::add` creation path.
//!
//! A tapped hole (`HoleTapType::Tapped` / `TaperTapped`) owns a hidden Thread
//! feature (§6.2 `thread`): it is created without a timeline node because the hole
//! feature represents it, and its
//! [`ThreadInfo`](crate::thread::ThreadInfo) is the cut's source of truth
//! (`compute_hole` reads the minor radius through it). The standalone path creates
//! a timeline thread feature from a
//! [`ThreadFeatureInput`](crate::thread::ThreadFeatureInput).
//!
//! The settled creation checks that need the body topology (the inside/outside
//! sense must match the thread gender, the partial length bounds against the
//! axial length) are not modelled: the face representation is the seam of
//! `UNCERTAIN.md` CF-28. The non-topology checks are modelled below.

use crate::component::Component;
use crate::error::{FeatureError, record_feature_error};
use crate::extent::ValueInput;
use crate::extrude::value_text;
use crate::feature::{FeatureClass, FeatureId};
use crate::hole::HoleTapType;
use crate::thread::{ThreadFeatureInput, ThreadInfo, ThreadState};

/// `ThreadFeatures::add(input)` (§14.3): creates the standalone thread feature.
/// The failed calls are recorded into the last-error sink (§24) before they are
/// returned.
pub fn add_thread(
    comp: &mut Component,
    input: &ThreadFeatureInput,
) -> Result<FeatureId, FeatureError> {
    match create_thread(comp, input) {
        Ok(id) => Ok(id),
        Err(err) => {
            record_feature_error(&err);
            Err(err)
        }
    }
}

/// The creation checks and the feature creation (§14.3).
///
/// The settled checks that need the body topology (the bound face must be
/// cylindrical — [`ThreadFeatureInput::new`](crate::thread::ThreadFeatureInput::new)
/// already rejects those — the inside/outside sense must match the thread gender,
/// the partial length bounds against the axial length) are not modelled: the face
/// representation is the seam of `UNCERTAIN.md` CF-28. The modelled checks are:
///
/// - the face list is not empty (code 3);
/// - the thread info is attached (code 3);
/// - a stored partial length/offset is not negative (code 3);
/// - a tapered standalone thread: modeled → code 3, cosmetic → straight
///   readback (§22.1).
fn create_thread(
    comp: &mut Component,
    input: &ThreadFeatureInput,
) -> Result<FeatureId, FeatureError> {
    // Check 1: the face list is not empty (the input constructor rejects an
    // empty list with the same code; the check mirrors it as a guard).
    if input.input_cylindrical_faces().is_empty() {
        return Err(FeatureError::NullArgument("faces"));
    }
    // Check 2: the thread info is attached.
    let mut info = input
        .thread_info()
        .cloned()
        .ok_or(FeatureError::NullArgument("threadInfo"))?;
    // Check 3: a stored partial length/offset is not negative.
    if !input.is_full_length() {
        let negative = input
            .thread_length()
            .ok()
            .iter()
            .chain(input.thread_offset().ok().iter())
            .any(|value| value.as_real().is_some_and(|v| v < 0.0));
        if negative {
            return Err(FeatureError::InvalidArgument("thread length/offset"));
        }
    }

    // Check 4: a tapered standalone thread (M–Z §14.2 create table: "Tapered
    // threads are allowed only for tapped holes, not for thread features").
    // The modeled add failed during thread-tool construction with code 3, while
    // the cosmetic add returned a healthy feature whose attached info reported
    // a straight thread (§22.1, run 20261221T152827Z). The modeled check must
    // run before the readback flag is set: the flag flips `is_tapered()` to
    // false. The generalization of the readback beyond NPT is CF-40.
    if info.is_tapered() {
        if input.is_modeled() {
            return Err(FeatureError::InvalidArgument("thread tool"));
        }
        info.cosmetic_straight_readback = true;
    }

    // The standalone thread is a timeline feature (§14.3): the class's initial
    // roles (ThreadOffset, ThreadDepth) allocate with the placeholder
    // expressions (§24.6).
    let id = comp.add_feature(FeatureClass::Thread);
    let mut state = ThreadState::new(info);
    state.faces = input.input_cylindrical_faces().to_vec();
    state.is_modeled = input.is_modeled();
    state.is_full_length = input.is_full_length();
    state.thread_location = input.thread_location();
    state.thread_length = input.thread_length().ok();
    state.thread_offset = input.thread_offset().ok();
    state.thread_info.set_owner(id);
    comp.set_thread_state(id, state);

    // The stored partial pair is written into the role parameters (§24.6, no
    // roll-back gate); a full-length thread keeps the placeholders.
    write_role_expr(
        comp,
        id,
        "ThreadOffset",
        input.thread_offset().ok().as_ref(),
    );
    write_role_expr(comp, id, "ThreadDepth", input.thread_length().ok().as_ref());

    Ok(id)
}

/// Creates the hidden thread a tapped hole owns (§6.2 `thread`, §14.3).
///
/// Returns `None` when the hole has no stored state (a direct design stores none)
/// or its tap type does not select a threaded cut (`Simple`/`Clearance`): such a
/// hole does not own a thread. Otherwise the created feature's id.
pub fn add_hidden_thread_for_hole(comp: &mut Component, hole: FeatureId) -> Option<FeatureId> {
    let hole_state = comp.hole_state(hole)?;
    let is_tapered = match hole_state.tap_type {
        HoleTapType::Tapped => false,
        HoleTapType::TaperTapped => true,
        HoleTapType::Simple | HoleTapType::Clearance => return None,
    };
    let tapped = hole_state.tapped.as_ref()?;
    // The tapped record carries no family key: the first family within the
    // mode whose designation table carries the string wins (CF-37).
    let thread_type = crate::thread::family_for_designation(&tapped.designation, is_tapered)?;
    let mut info =
        ThreadInfo::create(is_tapered, true, thread_type, &tapped.designation, "", true).ok()?;
    // The flags the stored state takes from the hole, extracted before the
    // mutable feature allocation.
    let (is_modeled, is_full_length, thread_length, thread_offset) = (
        hole_state.is_modeled,
        hole_state.is_full_length,
        hole_state.thread_length.clone(),
        hole_state.thread_offset.clone(),
    );
    // A cosmetic tapered tap reads back straight (§22.1, run 20261221T152827Z:
    // the cosmetic thread's attached info reported isTapered=false). The
    // tapped-hole path also allows a modeled tapered tap (M–Z §14.2 create
    // table), which keeps its modeled readback; the standalone add path
    // rejects that case with code 3 instead.
    if is_tapered && !is_modeled {
        info.cosmetic_straight_readback = true;
    }

    // The hole-owned thread gets no timeline node: the hole represents it (§14.3).
    let id = comp.add_feature_without_timeline(
        FeatureClass::Thread,
        FeatureClass::Thread.initial_parameter_roles(),
    );

    let mut state = ThreadState::new(info);
    state.hole = Some(hole);
    if is_tapered {
        // A tapered tap forces full length and drops any stored length/offset (§6.2).
        state.is_modeled = is_modeled;
        state.is_full_length = true;
        state.thread_length = None;
        state.thread_offset = None;
    } else {
        // The straight tap carries the hole's flags and stored length/offset;
        // when the hole stored no pair, the builder's fallback applies
        // (U-HO9, §6.2: thread length 1.0 cm, offset 0.0). Creation ignores
        // the stored pair when the flag is true (§6.2).
        state.is_modeled = is_modeled;
        state.is_full_length = is_full_length;
        if !is_full_length {
            state.thread_length = Some(thread_length.unwrap_or(ValueInput::Real(1.0)));
            state.thread_offset = Some(thread_offset.unwrap_or(ValueInput::Real(0.0)));
        }
    }
    state.thread_info.set_owner(id);
    comp.set_thread_state(id, state);
    Some(id)
}

/// Writes one stored `ValueInput` into the feature's role parameter, when present.
fn write_role_expr(
    comp: &mut Component,
    feature: FeatureId,
    role: &str,
    value: Option<&ValueInput>,
) {
    let Some(value) = value else {
        return;
    };
    let Some(f) = comp.feature(feature) else {
        return;
    };
    let Some(pid) = f
        .parameters()
        .iter()
        .copied()
        .find(|pid| comp.param(*pid).is_some_and(|p| p.role() == role))
    else {
        return;
    };
    if let Some(param) = comp.param_mut(pid) {
        param.set_expression(&value_text(value));
    }
}
