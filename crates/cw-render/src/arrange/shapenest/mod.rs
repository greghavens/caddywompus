//! The shape nester behind the true-shape 2D solver.
#![allow(dead_code)]

pub(crate) mod geo;
pub(crate) mod math;
pub(crate) mod mem;

/// Development tap: runs one stage on raw working blocks (comparison tooling only).
#[doc(hidden)]
pub fn dev_run(stage: &str, blocks: &mut [Vec<u8>]) {
    match stage {
        "compact_tables" => {
            let mut g = geo::Geo::from_raw(&blocks[0], &blocks[1], &blocks[2]);
            g.compact_tables();
            g.to_raw(blocks);
        }
        _ => panic!("unknown stage {stage}"),
    }
}
