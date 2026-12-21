# cw-compute: behaviour not yet confirmed against Fusion

Each item below is a choice this crate made where Fusion's exact behaviour is not yet
confirmed. Each has a matching ignored test in `tests/uncertain.rs` that pins the current
behaviour and says what to compare against Fusion. To confirm an item, run the described
check in Fusion, update the code if needed and remove the `#[ignore]`.

1. **Non-finite `min_distance` winners** (`cpu::min_distance`, `gpu::min_distance`). The
   running winner is seeded with the first pair and is never replaced by a NaN candidate;
   when every squared distance is infinite the first pair wins with distance `inf`. Ties
   between finite distances resolve to the smaller index. All three paths (serial, rayon,
   GPU tree reduction) agree on this convention. Test:
   `min_distance_non_finite_convention`. Compare against Fusion's closest-pair result on a
   batch whose coordinates include infinities.

2. **Singularity threshold under GPU FMA contraction** (the `gpu` determinant and inverse
   kernels, threshold `1e-12`). GPU compilers may contract the multiply-add expressions into
   fused operations, so a determinant within floating-point noise of the `1e-12` threshold can
   classify differently from the CPU reference; the returned singular indices can then differ,
   and with them which `dst` cells are written. CubeCL 0.11.4 exposes no contraction knob, so
   this cannot be disabled at the moment. Test: `gpu_singular_threshold_contraction` (needs a
   device; skipped without one). Compare a near-threshold determinant against Fusion's
   singular/rejection behaviour on both backends.

3. **GPU basis parity tolerance under FMA contraction** (`gpu::basis_derivatives`,
   `gpu::find_spans`). The GPU basis recurrence contains multiply-add expressions that may
   contract and round differently from the CPU reference, while the routed NURBS evaluator
   claims bit identity between backends and the registered contraction exception above covers
   matrix singularity classification only. The tolerance for basis values — and for the
   downstream `EvalError::Degenerate` classification near stationary points, where a rounding
   difference can flip the error — is not yet defined against Fusion. The curve `tangents`
   path already re-verifies degenerate candidates with the scalar kernel (cw-nurbs); the
   reverse direction (GPU non-zero where scalar zero) stays an open tolerance question.
   Test: `gpu_basis_parity_fma_contraction` (needs a device; skipped without one). Compare a
   representative batch of basis rows on both backends, and the evaluator tolerance, against
   Fusion's batch evaluation.