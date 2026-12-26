# caddywompus

An open-source CAD/CAM/CAE/PCB suite for Linux, written in Rust. See [docs/GOALS.md](docs/GOALS.md).

## Layout

- `app/caddywompus`: the application.
- `crates/`: libraries (units, expressions, geometry, file formats, ...).

## Building

    cargo build --release
    cargo test --workspace

Eleven tests check the file formats against a corpus of sample designs that is not part of the
repository. They fail unless `CW_TEST_F3D_DIR` names a directory of re-saved `.f3d` designs
and `CW_TEST_F3D_ORIGINALS_DIR` the designs they were saved from. One more compares the
render's meshes of saved bodies with recorded ones, also kept out of the repository: it fails
unless `CW_TEST_RENDER_MESH_DIR` names a directory of `<name>.f3d` designs, each with its
recorded triangles in `<name>.tri`. CI has none of this data and skips exactly these twelve
by name (see `.github/workflows/ci.yml`).
