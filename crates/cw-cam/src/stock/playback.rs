//! In-process stock and ordered contact reports for operations sharing a work frame.

use super::{Contact, CutOptions, DexelStock, ToolProfile, Toolpath};
use crate::document::{CamDocument, ObjectId, ObjectKind};
use crate::enums::OperationTypes;
use crate::{CamError, CamResult};

/// A tool and motion sequence in stock coordinates (cm).
#[derive(Clone, Debug)]
pub struct Pass {
    /// CAM operation ID.
    pub id: ObjectId,
    /// Revolved cutting and noncutting geometry.
    pub tool: ToolProfile,
    /// Motions, including any expanded drilling cycles.
    pub path: Toolpath,
}

/// One completed command. Contact indices are local to the operation.
#[derive(Clone, Debug, PartialEq)]
pub struct Step {
    /// CAM operation ID.
    pub operation: ObjectId,
    /// Zero-based move in that operation.
    pub index: usize,
    /// Removed volume in cubic centimetres.
    pub removed: f64,
    /// Contacts in detection order.
    pub contacts: Vec<Contact>,
}

/// Seekable CPU stock simulation. Each pass starts at its own path start.
#[derive(Debug)]
pub struct Playback {
    initial: DexelStock,
    current: DexelStock,
    passes: Vec<Pass>,
    ends: Vec<usize>,
    options: CutOptions,
    steps: Vec<Step>,
}

impl CamDocument {
    /// Snapshot the unsuppressed operations of one milling setup in browser order.
    /// Stock and toolpaths must share a coordinate system.
    ///
    /// # Errors
    /// Rejects missing tools, stale paths, non-milling setups and invalid stock.
    pub fn stock_playback(
        &self,
        setup: ObjectId,
        initial: DexelStock,
        options: CutOptions,
    ) -> CamResult<Playback> {
        if self.object(setup)?.kind != ObjectKind::Setup(OperationTypes::MillingOperation) {
            return Err(CamError::bad_call("expected a milling setup"));
        }
        let mut passes = Vec::new();
        for id in self.all_operations(Some(setup)) {
            if self.is_effectively_suppressed(id) {
                continue;
            }
            let tool = self
                .object(id)?
                .tool
                .as_ref()
                .ok_or_else(|| CamError::bad_call("operation has no tool"))?;
            if !tool.geometry.cutter_diameter.is_finite()
                || tool.geometry.cutter_diameter <= 0.
                || tool.geometry.flute_length <= 0.
            {
                return Err(CamError::bad_call("invalid cutter geometry"));
            }
            let path = self
                .toolpath(id)
                .filter(|_| self.is_toolpath_valid(id))
                .ok_or_else(|| CamError::bad_call("operation requires generation"))?;
            passes.push(Pass {
                id,
                tool: ToolProfile::from_geometry(tool.tool_type, &tool.geometry),
                path: path.clone(),
            });
        }
        Playback::new(initial, passes, options)
    }
}

impl Playback {
    /// Start at the uncut stock.
    ///
    /// # Errors
    /// Rejects malformed grids, nonfinite positions and empty paths or tools.
    pub fn new(initial: DexelStock, passes: Vec<Pass>, options: CutOptions) -> CamResult<Self> {
        if initial.cell <= 0.
            || !initial.cell.is_finite()
            || initial.nx.checked_mul(initial.ny) != Some(initial.rays.len())
            || initial.rays.is_empty()
            || !initial.origin.iter().all(|x| x.is_finite())
            || initial.rays.iter().any(|ray| {
                ray.iter()
                    .any(|&(a, b)| !a.is_finite() || !b.is_finite() || a >= b)
                    || ray.windows(2).any(|w| w[0].1 > w[1].0)
            })
        {
            return Err(CamError::bad_call("invalid stock grid"));
        }
        let mut ends = Vec::new();
        let mut count = 0;
        for pass in &passes {
            if pass.tool.max_radius(&[super::ToolPart::Cutter])<=0. || pass.path.moves.is_empty() || !pass.path.start.iter().all(|x|x.is_finite()) ||
                pass.path.moves.iter().any(|m| !m.target.iter().chain(&m.tool_axis).all(|x|x.is_finite()) || m.tool_axis==[0.;3] || matches!(m.kind,super::MoveKind::Arc{center,..} if !center.iter().all(|x|x.is_finite()))) {
                return Err(CamError::bad_call("invalid tool or toolpath"));
            }
            count += pass.path.moves.len();
            ends.push(count);
        }
        if count == 0 {
            return Err(CamError::bad_call("no operations to simulate"));
        }
        Ok(Self {
            current: initial.clone(),
            initial,
            passes,
            ends,
            options,
            steps: Vec::new(),
        })
    }
    /// Snapshot of the setup operations, in playback order.
    #[must_use]
    pub fn passes(&self) -> &[Pass] {
        &self.passes
    }

    /// Initial stock, before any machining.
    #[must_use]
    pub fn initial(&self) -> &DexelStock {
        &self.initial
    }
    /// Current in-process stock.
    #[must_use]
    pub fn current(&self) -> &DexelStock {
        &self.current
    }
    /// Completed commands in playback order.
    #[must_use]
    pub fn steps(&self) -> &[Step] {
        &self.steps
    }
    /// Number of commands in the full job.
    #[must_use]
    pub fn command_count(&self) -> usize {
        self.ends.last().copied().unwrap_or_default()
    }

    fn rewind(&mut self) {
        self.current.clone_from(&self.initial);
        self.steps.clear();
    }

    /// Recut to the current position with new stock removal settings.
    pub fn recalculate(&mut self, options: CutOptions) {
        let target = self.steps.len();
        self.options = options;
        self.rewind();
        self.advance(target, false);
    }

    /// Seek to a completed command count. When requested, pause after the
    /// first move with contacts. Returns the number of completed moves.
    ///
    /// # Errors
    /// An out-of-range target leaves the simulation unchanged.
    pub fn seek(&mut self, target: usize, stop_on_collision: bool) -> CamResult<usize> {
        if target > self.command_count() {
            return Err(CamError::bad_call("command outside toolpath"));
        }
        if target < self.steps.len() {
            self.rewind();
        }
        self.advance(target, stop_on_collision);
        Ok(self.steps.len())
    }

    fn advance(&mut self, target: usize, stop: bool) {
        while self.steps.len() < target {
            let command = self.steps.len();
            let p = self.ends.partition_point(|&end| end <= command);
            let pass = &self.passes[p];
            let moves = &pass.path.moves;
            let index = command - (self.ends[p] - moves.len());
            let m = &moves[index];
            let (from, axis) = if index == 0 {
                (pass.path.start, m.tool_axis)
            } else {
                let prev = &moves[index - 1];
                (prev.target, prev.tool_axis)
            };
            let mut contacts = Vec::new();
            let removed = self.current.cut_move(
                &pass.tool,
                index,
                from,
                axis,
                m,
                &self.options,
                &mut contacts,
            );
            let pause = stop && !contacts.is_empty();
            self.steps.push(Step {
                operation: pass.id,
                index,
                removed,
                contacts,
            });
            if pause {
                break;
            }
        }
    }
}
