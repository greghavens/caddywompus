//! The shape nester behind the true-shape 2D solver.
#![allow(dead_code)]

pub(crate) mod arcs;
pub(crate) mod compress;
pub(crate) mod geo;
pub(crate) mod math;
pub(crate) mod mem;
pub(crate) mod prims;

/// Development tap: runs one stage on raw working blocks (comparison tooling only).
#[doc(hidden)]
pub fn dev_run(stage: &str, blocks: &mut [Vec<u8>]) {
    match stage {
        "compact_tables" => {
            let mut g = geo::Geo::from_raw(&blocks[0], &blocks[1], &blocks[2]);
            g.compact_tables();
            g.to_raw(blocks);
        }
        "flatten_arcs" => {
            // Blocks: geometry, splines, arcs, constants, job settings.
            let mut g = geo::Geo::from_raw(&blocks[0], &blocks[1], &blocks[2]);
            let c = &blocks[3];
            let f = |o: usize| f32::from_le_bytes(c[o..o + 4].try_into().unwrap());
            let k = arcs::Consts {
                pi: f(24),
                two_pi: f(32),
                tol: f(36),
                unit: f(40),
            };
            let mut tolsq = f32::from_le_bytes(blocks[4][144..148].try_into().unwrap());
            g.flatten_arcs(&k, &mut tolsq);
            g.to_raw(blocks);
            blocks[4][144..148].copy_from_slice(&tolsq.to_le_bytes());
        }
        "compress_splines" => {
            // Blocks: geometry, splines, arcs, constants.
            let mut g = geo::Geo::from_raw(&blocks[0], &blocks[1], &blocks[2]);
            let c = &blocks[3];
            let f = |o: usize| f32::from_le_bytes(c[o..o + 4].try_into().unwrap());
            let k = arcs::Consts {
                pi: f(24),
                two_pi: f(32),
                tol: f(36),
                unit: f(40),
            };
            let half = k.tol * 0.5;
            g.compress_splines(&k, half, k.tol, half, k.tol);
            g.to_raw(blocks);
        }
        _ => panic!("unknown stage {stage}"),
    }
}
