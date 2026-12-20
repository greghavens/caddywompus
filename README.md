# caddywompus

An open-source CAD/CAM/CAE/PCB suite for Linux, written in Rust. See [docs/GOALS.md](docs/GOALS.md).

## Layout

- `app/caddywompus`: the application.
- `crates/`: libraries (units, expressions, geometry, file formats, ...).

## Building

    cargo build --release
    cargo test --workspace
