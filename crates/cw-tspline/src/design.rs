//! The document context the T-Spline layer reads: the design type, the
//! occurrences a body can be seen through, the browser visibility of the
//! folders above a body, and entity-token lookup (§2, §4.1).
//!
//! A [`Design`] is shared (`Arc`) by every collection created in it. Each
//! `TSplineBodies` collection carries a [`BodiesContext`]: its owner (the
//! component, or the actual form feature it adds into), the light bulbs of its
//! Bodies folder and of the owning component, and the design. Every body keeps
//! that context, so effective visibility, the parent form feature and token
//! lookup are resolved through the owning document rather than stored as
//! loose copies on the body.

use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, AtomicU32, AtomicU64, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};

use cw_math::Matrix4;

use crate::body::{FormFeatureHandle, is_valid_unscaled_transform};
use crate::error::TsplineError;
use crate::manager::Entity;

/// The process-wide design identity counter (tokens embed it so a token of
/// one design never resolves in another).
static NEXT_DESIGN_UID: AtomicU64 = AtomicU64::new(1);

/// An occurrence of the component that owns T-Spline bodies (§2 assembly
/// proxies): an identity within its design.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub struct OccurrenceId(u64);

impl OccurrenceId {
    /// The raw identity.
    #[must_use]
    pub const fn raw(self) -> u64 {
        self.0
    }
}

#[derive(Debug)]
struct OccurrenceState {
    transform: Matrix4,
    is_light_bulb_on: bool,
}

#[derive(Debug, Default)]
struct DesignState {
    /// Token → body serial.
    tokens: HashMap<String, usize>,
    next_token: u64,
    occurrences: HashMap<OccurrenceId, OccurrenceState>,
    next_occurrence: u64,
}

/// A design: the document the T-Spline collections live in.
#[derive(Debug)]
pub struct Design {
    uid: u64,
    direct_modeling: bool,
    state: Mutex<DesignState>,
}

impl Design {
    /// A design of the given type (direct modeling or parametric).
    #[must_use]
    pub fn new(direct_modeling: bool) -> Arc<Self> {
        Arc::new(Self {
            uid: NEXT_DESIGN_UID.fetch_add(1, Ordering::Relaxed),
            direct_modeling,
            state: Mutex::new(DesignState::default()),
        })
    }

    fn lock(&self) -> MutexGuard<'_, DesignState> {
        self.state.lock().expect("the design state is not poisoned")
    }

    /// Whether the design is direct-modeling (§5.1/§6 owner gates).
    #[must_use]
    pub const fn is_direct_modeling(&self) -> bool {
        self.direct_modeling
    }

    // ------------------------------------------------------------------
    // Occurrences (§2 assembly proxies)
    // ------------------------------------------------------------------

    /// Adds an occurrence with the given placement. An occurrence transform is
    /// rigid: a matrix that is not a finite, unscaled, right-handed transform
    /// is refused (code 3).
    pub fn add_occurrence(&self, transform: Matrix4) -> Result<OccurrenceId, TsplineError> {
        if !is_valid_unscaled_transform(&transform) {
            return Err(TsplineError::validation("occurrence transform"));
        }
        let mut state = self.lock();
        state.next_occurrence += 1;
        let id = OccurrenceId(state.next_occurrence);
        state.occurrences.insert(
            id,
            OccurrenceState {
                transform,
                is_light_bulb_on: true,
            },
        );
        Ok(id)
    }

    /// The placement of an occurrence, if it exists.
    #[must_use]
    pub fn occurrence_transform(&self, id: OccurrenceId) -> Option<Matrix4> {
        self.lock().occurrences.get(&id).map(|o| o.transform)
    }

    /// Sets an occurrence's light bulb; false when the occurrence does not
    /// exist.
    pub fn set_occurrence_light_bulb(&self, id: OccurrenceId, value: bool) -> bool {
        match self.lock().occurrences.get_mut(&id) {
            Some(o) => {
                o.is_light_bulb_on = value;
                true
            }
            None => false,
        }
    }

    /// An occurrence's light bulb, if it exists.
    #[must_use]
    pub fn occurrence_light_bulb(&self, id: OccurrenceId) -> Option<bool> {
        self.lock().occurrences.get(&id).map(|o| o.is_light_bulb_on)
    }

    // ------------------------------------------------------------------
    // Entity tokens (§2)
    // ------------------------------------------------------------------

    /// Registers a body and returns its token.
    pub(crate) fn register_body(&self, serial: usize) -> String {
        let mut state = self.lock();
        state.next_token += 1;
        let token = format!("tspline:{}:{}", self.uid, state.next_token);
        state.tokens.insert(token.clone(), serial);
        token
    }

    /// Drops a body's token.
    pub(crate) fn unregister_body(&self, token: &str) {
        self.lock().tokens.remove(token);
    }

    /// The token of a body seen through an occurrence (§2: a proxy has its
    /// own token that resolves to the proxy).
    pub(crate) fn proxy_token(body_token: &str, occurrence: OccurrenceId) -> String {
        format!("{body_token}@{}", occurrence.0)
    }

    /// Resolves an entity token to the body it was issued for (`Design.
    /// findEntityByToken`, §2): the native body for a body token, the proxy
    /// for a proxy token. `None` when the token is unknown, belongs to a body
    /// that no longer exists, or names an occurrence that does not exist.
    #[must_use]
    pub fn find_entity_by_token(&self, token: &str) -> Option<Entity> {
        let (body_token, occurrence) = match token.split_once('@') {
            Some((body, occurrence)) => (body, Some(OccurrenceId(occurrence.parse().ok()?))),
            None => (token, None),
        };
        let state = self.lock();
        let serial = *state.tokens.get(body_token)?;
        match occurrence {
            Some(id) => {
                state.occurrences.get(&id)?;
                Some(Entity::body(serial).in_occurrence(id))
            }
            None => Some(Entity::body(serial)),
        }
    }
}

/// The owner a `TSplineBodies` collection was taken from (§5.1).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BodiesOwner {
    /// `Component.tSplineBodies`: in a design that is not direct-modeling,
    /// every creating method fails with code 3 — the Component collection
    /// does **not** create a form feature implicitly (§5.1).
    Component,
    /// `FormFeature.tSplineBodies`: adds into that feature.
    FormFeature(FormFeatureHandle),
}

/// The context a collection shares with its bodies: the design, the owner,
/// and the light bulbs above the bodies (the Bodies folder and the owning
/// component).
#[derive(Debug)]
pub struct BodiesContext {
    design: Arc<Design>,
    owner: BodiesOwner,
    folder_light_bulb: AtomicBool,
    parent_light_bulb: AtomicBool,
    /// The owning component's body-creation counter: the number the next
    /// default body name takes. It only goes up.
    next_body_number: AtomicU32,
    /// The browser names of the collection's live bodies, by body serial.
    names: Mutex<HashMap<usize, String>>,
}

impl BodiesContext {
    pub(crate) fn new(design: Arc<Design>, owner: BodiesOwner) -> Arc<Self> {
        Arc::new(Self {
            design,
            owner,
            folder_light_bulb: AtomicBool::new(true),
            parent_light_bulb: AtomicBool::new(true),
            next_body_number: AtomicU32::new(1),
            names: Mutex::new(HashMap::new()),
        })
    }

    /// The design.
    #[must_use]
    pub fn design(&self) -> &Arc<Design> {
        &self.design
    }

    /// The owner of the collection.
    #[must_use]
    pub const fn owner(&self) -> BodiesOwner {
        self.owner
    }

    /// The Bodies folder's light bulb.
    #[must_use]
    pub fn folder_light_bulb(&self) -> bool {
        self.folder_light_bulb.load(Ordering::Relaxed)
    }

    /// Sets the Bodies folder's light bulb.
    pub fn set_folder_light_bulb(&self, value: bool) {
        self.folder_light_bulb.store(value, Ordering::Relaxed);
    }

    /// The owning component's light bulb.
    #[must_use]
    pub fn parent_light_bulb(&self) -> bool {
        self.parent_light_bulb.load(Ordering::Relaxed)
    }

    /// Sets the owning component's light bulb.
    pub fn set_parent_light_bulb(&self, value: bool) {
        self.parent_light_bulb.store(value, Ordering::Relaxed);
    }

    /// Takes the next number of the owning component's body-creation
    /// counter. The counter starts at 1, goes up once per new body and never
    /// goes down, so a deleted body's number is not reused.
    pub fn take_body_number(&self) -> u32 {
        self.next_body_number.fetch_add(1, Ordering::Relaxed)
    }

    /// The default browser name of the next created body: `Body{n}` with `n`
    /// from the body-creation counter.
    pub fn next_default_body_name(&self) -> String {
        format!("Body{}", self.take_body_number())
    }

    fn names(&self) -> MutexGuard<'_, HashMap<usize, String>> {
        self.names
            .lock()
            .expect("the name registry is not poisoned")
    }

    /// The name a body (by serial) gets when it asks for `wanted`: `wanted`
    /// itself when no other live body of the collection carries it (an exact,
    /// case-sensitive comparison), otherwise `"wanted (k)"` with the smallest
    /// `k` from 1 that no other body carries.
    #[must_use]
    pub fn unique_body_name(&self, serial: usize, wanted: &str) -> String {
        let names = self.names();
        let taken = |name: &str| {
            names
                .iter()
                .any(|(&other, other_name)| other != serial && other_name == name)
        };
        if !taken(wanted) {
            return wanted.to_string();
        }
        (1u64..)
            .map(|k| format!("{wanted} ({k})"))
            .find(|candidate| !taken(candidate))
            .expect("some suffix is free")
    }

    /// Records the current name of a live body.
    pub(crate) fn set_body_name(&self, serial: usize, name: &str) {
        self.names().insert(serial, name.to_string());
    }

    /// Forgets a body that no longer exists.
    pub(crate) fn remove_body_name(&self, serial: usize) {
        self.names().remove(&serial);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cw_math::Vector3;

    #[test]
    fn occurrences_are_rigid_and_toggle_visibility() {
        let design = Design::new(false);
        let scaled = Matrix4::from_rows([
            [2.0, 0.0, 0.0, 0.0],
            [0.0, 2.0, 0.0, 0.0],
            [0.0, 0.0, 2.0, 0.0],
            [0.0, 0.0, 0.0, 1.0],
        ]);
        assert!(design.add_occurrence(scaled).is_err());
        let id = design
            .add_occurrence(Matrix4::from_translation(Vector3::new(1.0, 0.0, 0.0)))
            .expect("rigid");
        assert_eq!(design.occurrence_light_bulb(id), Some(true));
        assert!(design.set_occurrence_light_bulb(id, false));
        assert_eq!(design.occurrence_light_bulb(id), Some(false));
    }

    #[test]
    fn body_names_count_up_and_stay_unique() {
        let context = BodiesContext::new(Design::new(true), BodiesOwner::Component);
        assert_eq!(context.next_default_body_name(), "Body1");
        assert_eq!(context.next_default_body_name(), "Body2");
        context.set_body_name(1, "Body1");
        context.set_body_name(2, "Body2");
        // A body asking for its own name keeps it; another gets a suffix.
        assert_eq!(context.unique_body_name(2, "Body2"), "Body2");
        assert_eq!(context.unique_body_name(1, "Body2"), "Body2 (1)");
        context.set_body_name(3, "Body2 (1)");
        assert_eq!(context.unique_body_name(1, "Body2"), "Body2 (2)");
        // The comparison is case-sensitive.
        assert_eq!(context.unique_body_name(1, "body2"), "body2");
        // A removed body frees its name; the counter never goes back.
        context.remove_body_name(2);
        assert_eq!(context.unique_body_name(1, "Body2"), "Body2");
        assert_eq!(context.next_default_body_name(), "Body3");
    }

    #[test]
    fn tokens_resolve_within_their_design() {
        let design = Design::new(true);
        let other = Design::new(true);
        let token = design.register_body(41);
        assert_eq!(design.find_entity_by_token(&token), Some(Entity::body(41)));
        assert_eq!(other.find_entity_by_token(&token), None);
        let occurrence = design.add_occurrence(Matrix4::IDENTITY).expect("rigid");
        let proxy = Design::proxy_token(&token, occurrence);
        assert_eq!(
            design.find_entity_by_token(&proxy),
            Some(Entity::body(41).in_occurrence(occurrence))
        );
        design.unregister_body(&token);
        assert_eq!(design.find_entity_by_token(&token), None);
        assert_eq!(design.find_entity_by_token(&proxy), None);
    }
}
