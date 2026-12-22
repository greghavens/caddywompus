//! Occurrences seen through occurrence paths (design-structure.md §2.3, §8.1): the
//! assembly-context proxy pattern, names and full path names, the placement of a path
//! and the placement relative to the parent occurrence, and the child occurrences of an
//! occurrence in its context.
//!
//! An [`OccurrencePath`] names an occurrence in the context of a component. A path of one
//! occurrence is the native occurrence; `createForAssemblyContext(context)` prefixes the
//! context's path, giving a proxy whose `assemblyContext` is the context and whose
//! `nativeObject` is the native occurrence. Placement-dependent values are expressed in
//! the path's context: `transform2` is the product of the placements along the path, and
//! the retired `transform` removes the parent path's placement from the front of it
//! (`parent⁻¹ × full`), so it is the occurrence's placement relative to its parent
//! occurrence.

use crate::design::Design;
use crate::error::{DesignError, DesignResult, api};
use crate::journal::Op;
use crate::matrix;
use crate::types::{ComponentKey, OccurrenceKey, OccurrencePath, Transform};

impl Design {
    /// Resolves a path handle: it must come from this design and every occurrence on it
    /// must still exist (code 3 otherwise); a path whose occurrences do not chain (each
    /// one held by the component the previous one places) or that the marker rolls back
    /// is an internal error (code 2).
    pub(crate) fn path_indices(&self, path: &OccurrencePath) -> DesignResult<Vec<u64>> {
        if path.design != self.state.uid {
            return Err(DesignError::bad_call(
                "the occurrence belongs to another design",
            ));
        }
        if path.path.is_empty() {
            return Err(DesignError::bad_call("the occurrence is null"));
        }
        if path
            .path
            .iter()
            .any(|i| !self.state.occurrences.contains_key(i))
        {
            return Err(DesignError::bad_call("the occurrence no longer exists"));
        }
        if self.state.path_context(&path.path).is_none() {
            return Err(DesignError::internal("the occurrence path is not valid"));
        }
        Ok(path.path.clone())
    }

    fn path_handle(&self, path: Vec<u64>) -> OccurrencePath {
        OccurrencePath {
            design: self.state.uid,
            path,
        }
    }

    /// The component handle of an index.
    pub(crate) fn component_key(&self, index: u64) -> ComponentKey {
        ComponentKey {
            design: self.state.uid,
            index,
        }
    }

    /// `Occurrence.component`: the component the occurrence places.
    ///
    /// # Errors
    /// As [`Design::path_indices`].
    pub fn occurrence_component(
        &self,
        occurrence: impl Into<OccurrencePath>,
    ) -> DesignResult<ComponentKey> {
        api(|| {
            let path = self.path_indices(&occurrence.into())?;
            let leaf = path[path.len() - 1];
            Ok(self.component_key(self.state.occurrences[&leaf].component))
        })
    }

    /// `Occurrence.sourceComponent`: the component at the root end of the path (the
    /// component whose context the occurrence is seen in).
    ///
    /// # Errors
    /// As [`Design::path_indices`].
    pub fn occurrence_source_component(
        &self,
        occurrence: impl Into<OccurrencePath>,
    ) -> DesignResult<ComponentKey> {
        api(|| {
            let path = self.path_indices(&occurrence.into())?;
            let context = self
                .state
                .path_context(&path)
                .ok_or_else(|| DesignError::internal("the occurrence path is not valid"))?;
            Ok(self.component_key(context))
        })
    }

    /// `Occurrence.fullPathName`: the occurrence names along the path joined with `+`.
    ///
    /// # Errors
    /// As [`Design::path_indices`].
    pub fn occurrence_full_path_name(
        &self,
        occurrence: impl Into<OccurrencePath>,
    ) -> DesignResult<String> {
        api(|| {
            let path = self.path_indices(&occurrence.into())?;
            let names: Vec<String> = path
                .iter()
                .map(|i| self.state.occurrence_name(*i).unwrap_or_default())
                .collect();
            Ok(names.join("+"))
        })
    }

    /// `Occurrence.childOccurrences`: the occurrences the occurrence's component holds,
    /// seen through the occurrence (each path extended by one child), in creation order.
    ///
    /// # Errors
    /// As [`Design::path_indices`].
    pub fn occurrence_child_occurrences(
        &self,
        occurrence: impl Into<OccurrencePath>,
    ) -> DesignResult<Vec<OccurrencePath>> {
        api(|| {
            let handle = occurrence.into();
            let path = self.path_indices(&handle)?;
            let component = self.state.occurrences[&path[path.len() - 1]].component;
            Ok(self
                .state
                .child_occurrences(component)
                .into_iter()
                .map(|c| handle.child(c))
                .collect())
        })
    }

    /// `Occurrence.createForAssemblyContext(context)`: the proxy of a native occurrence
    /// seen through `context`, an occurrence whose component holds this occurrence.
    ///
    /// # Errors
    /// Code 3 when this occurrence is already a proxy, or when `context` does not place
    /// the component that holds it; otherwise as [`Design::path_indices`].
    pub fn create_occurrence_for_assembly_context(
        &self,
        occurrence: impl Into<OccurrencePath>,
        context: impl Into<OccurrencePath>,
    ) -> DesignResult<OccurrencePath> {
        api(|| {
            let native = self.path_indices(&occurrence.into())?;
            if native.len() != 1 {
                return Err(DesignError::bad_call(
                    "a proxy cannot be placed in another assembly context",
                ));
            }
            let context_path = self.path_indices(&context.into())?;
            let holder = self.state.occurrences[&native[0]].parent;
            let placed = self.state.occurrences[&context_path[context_path.len() - 1]].component;
            if holder != placed {
                return Err(DesignError::bad_call(
                    "the context occurrence does not place the component holding the occurrence",
                ));
            }
            let mut path = context_path;
            path.push(native[0]);
            Ok(self.path_handle(path))
        })
    }

    /// `Occurrence.transform2`: the placement of the occurrence in its context (the
    /// product of the placements along the path).
    ///
    /// # Errors
    /// As [`Design::path_indices`].
    pub fn occurrence_transform2(
        &self,
        occurrence: impl Into<OccurrencePath>,
    ) -> DesignResult<Transform> {
        api(|| {
            let path = self.path_indices(&occurrence.into())?;
            self.state
                .path_transform(&path)
                .ok_or_else(|| DesignError::internal("the occurrence path is not valid"))
        })
    }

    /// The retired `Occurrence.transform`: the placement relative to the parent
    /// occurrence, the full placement with the parent path's placement removed from the
    /// front (`parent⁻¹ × full`). For a native occurrence it equals `transform2`.
    ///
    /// # Errors
    /// As [`Design::path_indices`]; code 2 when the parent placement is singular.
    pub fn occurrence_parent_relative_transform(
        &self,
        occurrence: impl Into<OccurrencePath>,
    ) -> DesignResult<Transform> {
        api(|| {
            let path = self.path_indices(&occurrence.into())?;
            let full = self
                .state
                .path_transform(&path)
                .ok_or_else(|| DesignError::internal("the occurrence path is not valid"))?;
            if path.len() == 1 {
                return Ok(full);
            }
            let parent = self
                .state
                .path_transform(&path[..path.len() - 1])
                .ok_or_else(|| DesignError::internal("the occurrence path is not valid"))?;
            matrix::pop_front(&parent, &full)
                .ok_or_else(|| DesignError::internal("the parent placement is singular"))
        })
    }

    /// `Occurrence.transform2` setter: places the occurrence so that its placement in the
    /// path's context becomes `transform`. The occurrence's own placement (relative to
    /// the component that holds it) becomes `parent⁻¹ × transform`, so every instance of
    /// the holding component sees the move. In a parametric design the move is pending
    /// until a snapshot captures it.
    ///
    /// # Errors
    /// Code 3 for a non-finite placement; code 2 when the parent placement is singular;
    /// otherwise as [`Design::path_indices`].
    pub fn set_occurrence_transform2(
        &mut self,
        occurrence: impl Into<OccurrencePath>,
        transform: Transform,
    ) -> DesignResult<bool> {
        api(|| {
            let path = self.path_indices(&occurrence.into())?;
            if !matrix::is_finite(&transform) {
                return Err(DesignError::bad_call("the placement must be finite"));
            }
            let local = if path.len() == 1 {
                transform
            } else {
                let parent = self
                    .state
                    .path_transform(&path[..path.len() - 1])
                    .ok_or_else(|| DesignError::internal("the occurrence path is not valid"))?;
                matrix::pop_front(&parent, &transform)
                    .ok_or_else(|| DesignError::internal("the parent placement is singular"))?
            };
            let leaf = path[path.len() - 1];
            self.commit("move", true, vec![Op::SetOccurrenceTransform(leaf, local)])?;
            Ok(true)
        })
    }

    /// The native occurrence handle of an index.
    pub(crate) fn native_key(&self, index: u64) -> OccurrenceKey {
        self.state.occurrence_key(index)
    }
}
