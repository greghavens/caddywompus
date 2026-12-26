//! `cw-electronics`: the electronics documents of caddywompus — schematics, boards
//! and the linked electronics design.
//!
//! - [`units`]: internal units (1 mm = 320 000), conversions, [`units::EcadPoint2D`]
//!   and the angle rules;
//! - [`enums`]: every enumeration of the electronics API;
//! - [`error`]: [`error::EcadError`] with the three failure codes and the status
//!   table;
//! - [`names`]: the name rules and lookup case rules;
//! - [`ids`]: process-wide object ids; every reference between objects is an id;
//! - [`command`]: command batches with stop and rollback semantics;
//! - [`document`]: drawings and the linked design that keeps the board in step
//!   with the schematic;
//! - [`schematic`]: sheets, parts, placed gates and their pins;
//! - [`net`]: nets, segments, wires, junctions, labels, no-connect marks and buses;
//! - [`bus`]: the bus-specification grammar;
//! - [`module`]: modules, ports and module instances;
//! - [`variant`]: assembly variants;
//! - [`board`]: elements, board wires and the outline;
//! - [`frame`]: drawing frames and the frame cell grid (column and row);
//! - [`primitives`]: wires, circles, rectangles, holes, texts, shapes, splines and
//!   dimensions of boards, sheets, packages and symbols;
//! - [`layers`]: layers, grid, net classes and DRC/ERC findings;
//! - [`stackup`]: design-rule parameters, the layer stack and outline chaining;
//! - [`library`]: symbols, packages with pads and SMDs, device sets, devices and
//!   technologies;
//! - [`libindex`]: the library index database, guarded read-only queries over
//!   its published views, library search and lookups by reference;
//! - [`attributes`]: meta attributes of libraries, documents and parts, and placed
//!   attributes.

#![warn(missing_docs)]

pub mod attributes;
pub mod board;
pub mod bsdl;
pub mod builtin;
pub mod bus;
pub use cw_clipper::clipper;
pub mod command;
pub mod copper;
pub mod document;
pub mod drcpoly;
pub mod dxfsvg;
pub mod eagle;
pub mod enums;
pub mod error;
pub mod frame;
pub mod ids;
pub mod layers;
pub mod legacy;
pub mod libindex;
pub mod library;
pub mod mask;
pub mod module;
pub mod names;
pub mod net;
pub mod outline;
pub mod pkggen;
pub mod primitives;
pub mod ring;
pub mod rtree;
pub mod rule;
pub mod rules;
pub mod schematic;
pub mod scope;
pub mod spice;
pub mod stackup;
pub use cw_clipper::stdsort;
pub mod ulp;
pub mod units;
pub mod variant;
pub mod width;
