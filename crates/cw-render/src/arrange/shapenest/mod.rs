//! The shape nester behind the true-shape 2D solver.
#![allow(dead_code)]

pub(crate) mod arcs;
pub(crate) mod bbox;
pub(crate) mod compress;
pub mod engine;
pub(crate) mod geo;
pub(crate) mod math;
pub(crate) mod mem;
#[cfg(test)]
mod nest_tests;
pub(crate) mod prims;
pub mod run;
pub mod shape;
pub(crate) mod store;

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
        "add_shapes" => {
            // Blocks: geometry, splines, arcs, constants, shape page, point page, rotation fan,
            // orientation step, part totals page, part boxes page, text, files, last point,
            // part slot. The part is the page's first.
            let g = geo::Geo::from_raw(&blocks[0], &blocks[1], &blocks[2]);
            let c = blocks[3].clone();
            let f = |o: usize| f32::from_le_bytes(c[o..o + 4].try_into().unwrap());
            let d = |o: usize| f64::from_le_bytes(c[o..o + 8].try_into().unwrap());
            let k = arcs::Consts {
                pi: f(24),
                two_pi: f(32),
                tol: f(36),
                unit: f(40),
            };
            let ang = bbox::Angles {
                pi: d(0),
                half_pi: d(8),
                two_pi: d(16),
            };
            let rd = |b: &[u8], o: usize| f64::from_le_bytes(b[o..o + 8].try_into().unwrap());
            let step = bbox::Step {
                angle: rd(&blocks[7], 0),
                cos: rd(&blocks[7], 8),
                sin: rd(&blocks[7], 16),
            };
            let i4 = |b: &[u8], o: usize| i32::from_le_bytes(b[o..o + 4].try_into().unwrap());
            let f4 = |b: &[u8], o: usize| f32::from_le_bytes(b[o..o + 4].try_into().unwrap());
            let mut st = store::Store {
                shapes: mem::Block::from_raw(&blocks[4], store::PAGE_LEN),
                points: mem::Block::from_raw(&blocks[5], store::PAGE_LEN),
                units: [i4(&blocks[11], 0), i4(&blocks[11], 16)],
                records: Default::default(),
                last: (f4(&blocks[12], 4), f4(&blocks[12], 0), i4(&blocks[12], 8)),
            };
            let mut fan_blk = mem::Block::from_raw(&blocks[6], blocks[6].len());
            let text = mem::Block::from_raw(&blocks[10], blocks[10].len());
            let mut step_boxes: Vec<f32> = (0..60).map(|n| f4(&blocks[9], 120 + n * 4)).collect();
            let pos = usize::try_from(i4(&blocks[13], 0) - 1).unwrap();
            let drop_small = i4(&blocks[11], 1_042_548) != 0;
            let small_area = f4(&blocks[11], 1_042_552);
            let mut sums = store::PartSums::default();
            {
                let mut ctx = store::AddCtx {
                    k,
                    ang,
                    step,
                    step_boxes: &mut step_boxes,
                    steps: 15,
                    boxes: true,
                    fan: bbox::Fan { blk: &mut fan_blk },
                    text_lines: &text,
                    drop_small,
                    small_area,
                };
                let mut first = true;
                g.add_shapes(&mut st, &mut ctx, &mut sums, &mut first);
            }
            blocks[4] = st.shapes.raw().to_vec();
            blocks[5] = st.points.raw().to_vec();
            blocks[6] = fan_blk.raw().to_vec();
            for (n, v) in step_boxes.iter().enumerate() {
                blocks[9][120 + n * 4..124 + n * 4].copy_from_slice(&v.to_le_bytes());
            }
            let put =
                |b: &mut Vec<u8>, o: usize, v: f32| b[o..o + 4].copy_from_slice(&v.to_le_bytes());
            put(&mut blocks[8], pos * 4, sums.area);
            put(&mut blocks[8], 340 + pos * 4, sums.perim);
            put(&mut blocks[8], 680 + pos * 4, sums.extra_len);
            put(&mut blocks[8], 1020 + pos * 4, sums.cx);
            put(&mut blocks[8], 1360 + pos * 4, sums.cy);
            blocks[8][1700 + pos * 2..1702 + pos * 2]
                .copy_from_slice(&sums.extra_count.to_le_bytes());
            let (lx, ly, li) = st.last;
            blocks[12][0..4].copy_from_slice(&ly.to_le_bytes());
            blocks[12][4..8].copy_from_slice(&lx.to_le_bytes());
            blocks[12][8..12].copy_from_slice(&li.to_le_bytes());
        }
        _ => panic!("unknown stage {stage}"),
    }
}
