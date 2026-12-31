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

#[cfg(test)]
mod tests {
    use super::*;

    /// Writes one record of picks numbered from `first`, the page `record` of a nest of
    /// `count` picks on sheet 2, three sheets of it.
    fn page(e: &mut Engine, record: i32, first: i32, count: i32) {
        for k in 0..45 {
            let n = first + k as i32;
            e.set_h(PICKS + 2 * k, (n + 1) as i16);
            e.set_h(PICKS + 90 + 2 * k, if n % 2 == 0 { 1 } else { -1 });
            e.set_f(PICKS + 900 + 4 * k, n as f32);
            e.set_f(PICKS + 1080 + 4 * k, 0.5 * n as f32);
            e.set_f(PICKS + 1260 + 4 * k, 90.0);
        }
        e.set_h(PICKS + 2022, 2);
        e.set_h(PICKS + 2024, 3);
        e.set_h(PICKS + 2034, count as i16);
        e.store_page(UNIT_COUNTS, record, PICKS);
    }

    /// An engine whose list 1 holds nests of 47 and 2 picks from record 4 and whose list 2
    /// holds one of 1 pick from record 5, with the uses `one` and `two`.
    fn engine(one: f32, two: f32) -> Engine {
        let mut e = Engine::new();
        e.set_i(UNIT_COUNTS, 19);
        page(&mut e, 4, 0, 47);
        page(&mut e, 6, 45, 47);
        page(&mut e, 8, 0, 2);
        page(&mut e, 5, 7, 1);
        e.set_i(PICKS + 2208, 4);
        e.set_i(PICKS + 2224, 2);
        e.set_i(PICKS + 2212, 5);
        e.set_i(PICKS + 2228, 1);
        e.set_f(PICKS + 2192, 1.0);
        e.set_f(PICKS + 2196, 1.0);
        e.set_f(PICKS + 2200, one);
        e.set_f(PICKS + 2204, two);
        e
    }

    #[test]
    fn nests_run_over_the_pages_of_their_picks() {
        let nests = engine(1.0, 2.0).nests();
        let sizes: Vec<usize> = nests.iter().map(|n| n.picks.len()).collect();
        assert_eq!(sizes, [47, 2]);
        assert!(nests.iter().all(|n| n.sheet == 1 && n.copies == 3));
        let last = &nests[0].picks[46];
        assert_eq!(
            (last.part, last.x, last.y, last.turn),
            (46, 46.0, 23.0, 90.0)
        );
        assert!(!last.mirrored && nests[0].picks[45].mirrored);
    }

    #[test]
    fn the_list_that_costs_less_for_what_it_places_is_read() {
        let nests = engine(2.0, 1.0).nests();
        assert_eq!(nests.len(), 1);
        assert_eq!(nests[0].picks[0].part, 7);
    }

    #[test]
    fn a_run_without_nests_gives_none() {
        let mut e = Engine::new();
        e.set_i(NEST_LIST, 1);
        assert!(e.nests().is_empty());
        assert!(e.fault.is_none());
    }
}
