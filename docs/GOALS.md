# caddywompus: goals

caddywompus is an open-source CAD/CAM/CAE/PCB suite for Linux that provides **everything
Fusion does except its cloud features**, in one codebase, with the user **owning their
own files on their own PC**.

## Scope

- **In scope: all local functionality.** Design, sketching, features, assemblies and joints,
  surfaces, T-splines and mesh, sheet metal, drawings, rendering and animation, simulation, CAM
  and additive manufacturing, electronics, file import and export, scripting and add-ins. Designs
  are built, saved, exported and rendered locally.
- **Out of scope: cloud features.** Anything that needs the reference product's servers is
  not part of caddywompus: cloud storage, sync, sharing and data management, sign-in,
  licensing, entitlements and credits, telemetry, and features computed on the reference
  product's servers (such as generative design, cloud simulation solves and cloud rendering).
- **Local files.** Where Fusion would save something to its cloud as part of a local workflow,
  caddywompus saves it to local files the user owns.
- **Native file format: `.c3d`.** caddywompus saves designs as `.c3d` by default: an
  efficient, enhanced counterpart of Fusion's `.f3d` that holds the same design data without
  loss, so converting either way loses nothing. A `.c3d` keeps its own version history: each
  save appends only what changed, earlier versions can be opened or restored from the same file,
  and old versions can be compacted away on request. caddywompus also opens `.f3d` files and
  exports `.f3d` that Fusion opens.
- **Compatibility.** Same inputs give the same outputs as Fusion. This is proven by black-box
  differential testing: the same operations run in caddywompus and in Fusion, and the results
  are compared under defined rules per kind of output (exact bytes, geometric tolerance, G-code,
  images).

## Implementation

- **Rust, for performance.** Compatibility constrains outputs, not algorithms: caddywompus may
  use different and faster algorithms, data structures and parallelism wherever the outputs
  still match.
- **GPU acceleration when available.** Linear algebra and vector computation runs on CUDA
  (NVIDIA) or MLX when the hardware is present, and on the CPU (SIMD) otherwise. All
  computation goes through one compute layer that picks the backend at run time; the CPU path is
  always available and is the reference implementation. GPU paths must produce results that
  pass the same compatibility rules as the CPU path.
- **Assembler where it is the only way** to reach the performance a component needs (for
  example SIMD hot loops in the geometry kernel, meshers, toolpath or solver inner loops). It
  sits behind a safe Rust interface, keeps a portable reference path for testing, and is
  justified by a benchmark.

## Clean-room rule

The repository never contains the reference product's code, text or assets, or any
reverse-engineering material.
caddywompus is written from an understanding of how Fusion behaves, never by translating its
implementation.
