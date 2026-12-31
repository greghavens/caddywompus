//! The finished nests, read back from the records the run kept them in.

use super::layout::{NEST_LIST, PICKS, UNIT_COUNTS};
use super::{Engine, Ptr};

/// One nest: a sheet, how many are cut alike, and the parts on it.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Nest {
    /// The sheet of the job, from 0.
    pub(crate) sheet: usize,
    /// Sheets cut with this nest.
    pub(crate) copies: i32,
    /// The parts, in the order they were placed.
    pub(crate) picks: Vec<Placed>,
}

/// One part placed: turned about its origin, mirrored first when it is, then moved.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Placed {
    /// The kit of the job, from 0.
    pub(crate) part: usize,
    /// How far it is moved along the sheet.
    pub(crate) x: f32,
    /// How far it is moved across the sheet.
    pub(crate) y: f32,
    /// The turn in degrees.
    pub(crate) turn: f32,
    /// Whether it is placed mirrored.
    pub(crate) mirrored: bool,
}

impl Engine {
    /// The nests of the better of the two lists, in the order they were made. The positions
    /// are the ones on the sheet from its low corner: the corner nested from was worked in
    /// when each nest was recorded.
    pub(crate) fn nests(&mut self) -> Vec<Nest> {
        let (a, b) = (self.f(PICKS + 2192), self.f(PICKS + 2196));
        let list = if a <= 0.0 {
            if 0.0 < b { 2 } else { self.i(NEST_LIST) }
        } else if b == 0.0 {
            1
        } else {
            i32::from(self.f(PICKS + 2204) / b < self.f(PICKS + 2200) / a) + 1
        };
        if 0 < self.i(PICKS + 2092) {
            self.store_page(UNIT_COUNTS, self.i(PICKS + 2088), PICKS);
        }
        self.set_i(PICKS + 2092, 0);
        let list = 4 * list as Ptr;
        let mut rec = self.i(PICKS + 2204 + list);
        let mut out = Vec::new();
        for _ in 0..self.i(PICKS + 2220 + list) {
            self.load_page(UNIT_COUNTS, rec, PICKS);
            let mut nest = Nest {
                sheet: usize::try_from(self.h(PICKS + 2022) - 1).unwrap_or(0),
                copies: i32::from(self.h(PICKS + 2024)),
                picks: Vec::new(),
            };
            let count = i32::from(self.h(PICKS + 2034));
            for n in 0..count {
                let k = (n % 45) as Ptr;
                if 0 < n && k == 0 {
                    rec += 2;
                    self.load_page(UNIT_COUNTS, rec, PICKS);
                }
                nest.picks.push(Placed {
                    part: usize::try_from(self.h(PICKS + 2 * k) - 1).unwrap_or(0),
                    x: self.f(PICKS + 900 + 4 * k),
                    y: self.f(PICKS + 1080 + 4 * k),
                    turn: self.f(PICKS + 1260 + 4 * k),
                    mirrored: self.h(PICKS + 90 + 2 * k) < 0,
                });
            }
            rec += 2;
            out.push(nest);
        }
        self.set_i(PICKS + 2088, rec - 2);
        out
    }
}
