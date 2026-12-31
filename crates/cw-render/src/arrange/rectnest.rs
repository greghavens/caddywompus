//! The rectangular sheet nester behind the rectangular 2D solver.
//!
//! Sheets are nested one after another, each afresh with the parts that still have copies, and
//! a layout is repeated on as many sheets as the remaining copies allow. Each sheet is cut into
//! strips: a free region is taken from a stack (the one with the smallest short side, then the
//! smallest area), a strip of parts is laid along its length and another across its width, and
//! the leftover corner and any enclosed waste go back on the stack. Several strip strategies
//! are tried per sheet and the best one by a weighted utilisation score is kept.
//!
//! All arithmetic is single precision, in the order the strategies evaluate it, since ties
//! between candidate layouts are decided by exact comparisons. Arrays are one-based to keep
//! the strategies' index arithmetic exact; the free-space map is kept as a raw word array for
//! the same reason.

/// Most parts one sheet job can hold (including filler entries).
const MAX_PARTS: usize = 10_000;
/// Most stacked free regions.
const MAX_REGIONS: usize = 1000;
/// Most entries in one strip list.
const MAX_STRIP: usize = 1000;
/// Words in the free-space map.
const VEC_WORDS: usize = 6008;
/// Equality tolerance of the filler test.
const FILLER_TOL: f32 = 0.001;

/// One part type of a rectangular sheet job.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RectPart {
    /// The part outline's bounding box: maximum X, maximum Y, minimum X, minimum Y.
    pub bbox: [f32; 4],
    /// Copies still to place; decreased by [`nest_sheet`].
    pub quantity: i32,
    /// Placement priority; lower values are placed first.
    pub priority: i32,
    /// Whether the part may be placed a quarter turn.
    pub may_turn: bool,
    /// Group number reported with each placement.
    pub group: i32,
    /// The outline's true area (statistics only).
    pub area: f32,
}

/// The sheet and settings of one rectangular sheet job.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RectSheet {
    /// Sheet length (along X).
    pub length: f32,
    /// Sheet width (along Y).
    pub width: f32,
    /// Gap kept between parts; also kept, halved, at the sheet frame.
    pub kerf: f32,
    /// Margin kept at every sheet edge (may be negative).
    pub frame: f32,
    /// The strategy selector character of the job's first sequence.
    pub strategy: u8,
    /// Smallest leftover length that counts as a remnant.
    pub min_remnant_length: f32,
    /// Smallest leftover width that counts as a remnant.
    pub min_remnant_width: f32,
    /// Filler strip width, when the job carries a filler.
    pub filler: Option<f32>,
    /// Sheets available; each layout is repeated on as many of them as the parts allow.
    pub quantity: i32,
}

/// One sheet layout and the number of sheets that carry it.
#[derive(Clone, Debug, PartialEq)]
pub struct RectLayout {
    /// The placements, in output order.
    pub placements: Vec<RectPlacement>,
    /// Sheets carrying this layout.
    pub repeats: i32,
}

/// One placed copy.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RectPlacement {
    /// Index of the part type in the job.
    pub part: usize,
    /// X translation of the part outline.
    pub x: f32,
    /// Y translation of the part outline.
    pub y: f32,
    /// Whether the copy is placed a quarter turn.
    pub turned: bool,
    /// The part's group number.
    pub group: i32,
}

/// One saved strip pair of a trial layout.
#[derive(Clone, Debug, Default, PartialEq)]
struct Chunk {
    x: f32,
    y: f32,
    along: Vec<(i32, i32)>,
    across: Vec<(i32, i32)>,
}

/// The nester's working state.
struct Nester {
    n_parts: usize,
    // Part arrays, one-based (index 0 unused); filler entries follow the parts.
    part_w: Vec<f32>,
    part_l: Vec<f32>,
    left: Vec<i32>,
    fixed: Vec<i32>,
    prio: Vec<i32>,
    group: Vec<i32>,
    bbox: Vec<[f32; 4]>,
    area: Vec<f32>,
    // The sheet (one plate per call).
    sheet_w: f32,
    sheet_l: f32,
    sheets_left: i32,
    // Settings.
    strip_rows: bool,
    frame: f32,
    kerf: f32,
    waste_weight: f32,
    fill_weight: f32,
    min_rem_l: f32,
    min_rem_w: f32,
    strategy: u8,
    filler_on: bool,
    filler: f32,
    filler_count: i32,
    // Sort lists.
    sort: [Vec<i32>; 3],
    sort_len: [i32; 3],
    // Free-region stack, one-based.
    free_x: Vec<f32>,
    free_y: Vec<f32>,
    free_l: Vec<f32>,
    free_w: Vec<f32>,
    free_top: i32,
    // The current region and the used corner.
    region_x: f32,
    region_y: f32,
    region_len: f32,
    region_wid: f32,
    used_l: f32,
    used_w: f32,
    // The trial layout.
    trial_rem_w: f32,
    trial_rem_l: f32,
    trial_area: f32,
    trial_score: f32,
    trial_count: i32,
    trial_left: Vec<i32>,
    // The best layout.
    best_rem_w: f32,
    best_rem_l: f32,
    best_area: f32,
    best_score: f32,
    best_count: i32,
    best_left: Vec<i32>,
    // The current strip pair.
    along_ids: Vec<i32>,
    along_counts: Vec<i32>,
    across_ids: Vec<i32>,
    across_counts: Vec<i32>,
    n_along: i32,
    n_across: i32,
    // The best strip pair of the exhaustive strategy.
    s_along_ids: Vec<i32>,
    s_along_counts: Vec<i32>,
    s_across_ids: Vec<i32>,
    s_across_counts: Vec<i32>,
    s_n_along: i32,
    s_n_across: i32,
    s_area: f32,
    s_larea: f32,
    s_small: f32,
    s_ul: f32,
    s_uw: f32,
    s_score: f32,
    s_rq: Vec<i32>,
    // The free-space map.
    v: Vec<u32>,
    // Saved trial layouts, slots 1 and 2.
    slots: [Vec<Chunk>; 3],
    /// Numeric trace of the strategies (development comparison only).
    trace: Option<Vec<String>>,
}

/// The sheets as the nester counts them, in 16 bits: of more than 32767 only the low bits
/// remain, and less than one is none.
const fn sheets_counted(quantity: i32) -> i32 {
    quantity as i16 as i32
}

/// A part's copies as the nester counts them: in 16 bits too, none when fewer than one is
/// asked for.
const fn copies_counted(quantity: i32) -> i32 {
    if quantity < 1 {
        0
    } else {
        quantity as i16 as i32
    }
}

/// Nests the parts on the sheets: lays out sheet after sheet until the parts or the sheets run
/// out, decreases the parts' remaining quantities, and returns the layouts in order.
#[must_use]
pub fn nest_sheets(parts: &mut [RectPart], sheet: &RectSheet) -> Vec<RectLayout> {
    nest_sheets_traced(parts, sheet, None)
}

/// [`nest_sheets`] with an optional numeric trace of the strategies.
#[doc(hidden)]
#[must_use]
pub fn nest_sheets_traced(
    parts: &mut [RectPart],
    sheet: &RectSheet,
    trace: Option<&mut Vec<String>>,
) -> Vec<RectLayout> {
    let mut out = Vec::new();
    let mut lines = Vec::new();
    let mut sheets_left = sheets_counted(sheet.quantity);
    let mut left: Vec<i32> = parts.iter().map(|p| copies_counted(p.quantity)).collect();
    while sheets_left > 0 {
        // Every sheet starts afresh with only the parts that still have copies.
        let live: Vec<usize> = (0..parts.len()).filter(|&k| left[k] > 0).collect();
        if live.is_empty() || live.len() + 2 > MAX_PARTS {
            break;
        }
        let job: Vec<RectPart> = live
            .iter()
            .map(|&k| RectPart {
                quantity: left[k],
                ..parts[k]
            })
            .collect();
        let mut one = *sheet;
        one.quantity = sheets_left;
        let mut rn = Nester::new(&job, &one, trace.is_some());
        let layout = rn.nest_one_sheet();
        for (j, &k) in live.iter().enumerate() {
            parts[k].quantity -= left[k] - rn.left[j + 1];
            left[k] = rn.left[j + 1];
        }
        if let Some(mine) = rn.trace.take() {
            lines.extend(mine);
        }
        let Some(mut layout) = layout else { break };
        for p in &mut layout.placements {
            p.part = live[p.part];
        }
        sheets_left -= layout.repeats;
        out.push(layout);
    }
    if let Some(t) = trace {
        *t = lines;
    }
    out
}

/// How the unused rest of a sheet is cut off.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum RestCut {
    /// Straight across the sheet, the way that leaves more.
    #[default]
    Straight,
    /// Round the nest in steps.
    Steps,
    /// Off a roll: nothing when it could be cut both ways.
    Roll,
}

/// A size of sheet for [`nest_on_stocks`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RectStock {
    /// Sheet length (along X).
    pub length: f32,
    /// Sheet width (along Y).
    pub width: f32,
    /// How many there are.
    pub quantity: i32,
    /// What one costs, a square metre.
    pub cost: f32,
    /// Strips kept clear at the left, top, right and bottom, where wider than the frame.
    pub trims: [f32; 4],
    /// How the rest is cut off.
    pub cut: RestCut,
}

/// How [`nest_on_stocks`] chooses the next sheet.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum RectChoice {
    /// In the order they are listed, each while it takes parts.
    #[default]
    AsListed,
    /// The size used best, for every sheet anew.
    BestMix,
    /// The one size the whole job is used best on, however many of it there are. Sizes that
    /// cannot take the whole job are passed over.
    BestSize,
}

/// The settings of [`nest_on_stocks`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RectJob {
    /// Gap kept between parts.
    pub kerf: f32,
    /// Margin kept at every sheet edge besides the gap.
    pub frame: f32,
    /// How sheets are chosen.
    pub choice: RectChoice,
    /// Sheets cut together.
    pub stack: i32,
    /// The smallest rest worth keeping: length, width and area.
    pub least_rest: [i32; 3],
}

/// A nest of [`nest_on_stocks`].
#[derive(Clone, Debug, PartialEq)]
pub struct RectNest {
    /// The stock it is on.
    pub stock: usize,
    /// The placements, from the sheet's lower left corner.
    pub placements: Vec<RectPlacement>,
    /// How many sheets are cut alike.
    pub copies: i32,
}

/// The way the rest of a sheet lies.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RestShape {
    /// Beside the nest, over the full width of the sheet.
    Beside,
    /// Above or below the nest, over the full length.
    Along,
    /// Both, round the nest.
    Around,
}

/// The rest of a sheet that can be kept.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Rest {
    /// The way it lies.
    pub shape: RestShape,
    /// Its lower left corner; of one round the nest, that of the part away from the nest.
    pub low: (f32, f32),
    /// Its upper right corner.
    pub high: (f32, f32),
    /// Its area before it is cut to size, for comparing nests.
    raw: f32,
}

impl Rest {
    /// The area kept of a sheet of `length` by `width` when `kerf` is lost along the cut.
    #[must_use]
    pub fn area(&self, length: f32, width: f32, kerf: f32) -> f64 {
        let side = |a: f32, b: f32| f64::from(a) - f64::from(b);
        let (w, h) = (side(self.high.0, self.low.0), side(self.high.1, self.low.1));
        let kerf = f64::from(kerf);
        let cut = (w - kerf) * (h - kerf);
        match self.shape {
            RestShape::Beside | RestShape::Along => cut,
            RestShape::Around => w * f64::from(width) + h * f64::from(length) - cut,
        }
    }
}

/// The least difference in length that counts.
const LENGTH_TOL: f32 = 0.025_400_002;
/// Rests are cut down to whole steps of this.
const REST_STEP: f32 = 0.25;

/// A trim, where it is wider than the frame.
fn wide(trim: f32, frame: f32) -> Option<f32> {
    (frame < trim && LENGTH_TOL < trim.abs()).then_some(trim)
}

/// The rest of a sheet beside a nest `nest` long and wide that keeps `edge` clear all round, in
/// the corner to the right or left and at the top or bottom. `frame` is the margin the trims
/// are compared with, and `all_trims` takes the trims off the rest's far side too.
#[must_use]
pub fn sheet_rest(
    stock: &RectStock,
    nest: (f32, f32),
    edge: f32,
    frame: f32,
    (right, high): (bool, bool),
    least: [i32; 3],
    all_trims: bool,
) -> Option<Rest> {
    let (w, h) = (stock.length, stock.width);
    let e2 = edge + edge;
    let least_size = |v: f32| if 1.0 <= v { 1.0 } else { v };
    let nw = (nest.0 + e2).max(least_size(w));
    let nh = (nest.1 + e2).max(least_size(h));
    let limit = |size: f32, least: i32| (size * 0.99).min(least as f32) - LENGTH_TOL;
    let (cut_w, cut_h) = (limit(w, least[0]), limit(h, least[1]));
    let area = least[2] as f32 - LENGTH_TOL;
    let (rw, rh) = (w - nw, h - nh);
    let beside = cut_w < rw && cut_h < h && area < h * rw && 0.0 < cut_w && 0.0 < area;
    let along = !(rh <= cut_h || w <= cut_w || w * rh <= area || cut_h <= 0.0) && 0.0 < area;
    let shape = match (beside, along, stock.cut) {
        (false, false, _) | (true, true, RestCut::Roll) => return None,
        (true, false, _) => RestShape::Beside,
        (false, true, _) => RestShape::Along,
        (true, true, RestCut::Straight) if w * rh < h * rw => RestShape::Beside,
        (true, true, RestCut::Straight) => RestShape::Along,
        (true, true, RestCut::Steps) => RestShape::Around,
    };
    let raw = match shape {
        RestShape::Beside => rw * h,
        RestShape::Along => rh * w,
        RestShape::Around => (h * rw + w * rh) - rh * rw,
    };
    let [left, top, right_trim, bottom] = stock.trims;
    // one side of the rest: from the nest's end to the sheet's, trimmed and in whole steps
    let side = |size: f32, from: f32, free: bool, far_end: bool, near: f32, far: f32| {
        let (mut lo, mut hi) = if far_end {
            (0.0, size - from)
        } else {
            (from, size)
        };
        if free {
            let mut cut = |trim: f32| {
                if let Some(t) = wide(trim, frame) {
                    if far_end {
                        hi = (hi - t) + frame;
                    } else {
                        lo = (t + lo) - frame;
                    }
                }
            };
            cut(near);
            if all_trims {
                cut(far);
            }
        }
        let mut v = hi - lo;
        if shape == RestShape::Around || (v - size).abs() > REST_STEP {
            v = (v / REST_STEP) as i32 as f32 * REST_STEP;
        }
        if far_end { (lo, lo + v) } else { (hi - v, hi) }
    };
    let beside = shape != RestShape::Along;
    let along = shape != RestShape::Beside;
    let x = side(
        w,
        if beside { nw } else { 0.0 },
        beside,
        right,
        if right { right_trim } else { left },
        if right { left } else { right_trim },
    );
    let y = side(
        h,
        if along { nh } else { 0.0 },
        along,
        high,
        if high { top } else { bottom },
        if high { bottom } else { top },
    );
    Some(Rest {
        shape,
        low: (x.0, y.0),
        high: (x.1, y.1),
        raw,
    })
}

/// A sheet tried.
#[derive(Clone, Debug)]
struct Trial {
    stock: usize,
    placements: Vec<RectPlacement>,
    use_share: f32,
    cost: f32,
    area: f32,
    rest: f32,
    /// Sheets it was made for at once.
    stack: i32,
}

/// The nests of a job made so far, with the parts and sheets left.
struct JobRun {
    nests: Vec<RectNest>,
    left: Vec<i32>,
    used: Vec<i32>,
    /// The parts' area, and the area of the sheets they take at its cost.
    area: f32,
    spent: f32,
}

/// Nests the parts on sheets of the stocks, chosen as the job says, until the parts or the
/// sheets run out; decreases the parts' remaining quantities and returns the nests in order.
/// Every nest starts at the lower left corner of its sheet.
#[must_use]
pub fn nest_on_stocks(
    parts: &mut [RectPart],
    stocks: &[RectStock],
    job: &RectJob,
) -> Vec<RectNest> {
    let start = || JobRun {
        nests: Vec::new(),
        left: parts.iter().map(|p| copies_counted(p.quantity)).collect(),
        used: vec![0; stocks.len()],
        area: 0.0,
        spent: 0.0,
    };
    let more = |run: &JobRun| run.left.iter().any(|&n| 0 < n);
    let in_stock = |run: &JobRun, k: usize| run.used[k] < sheets_counted(stocks[k].quantity);
    let mut run = start();
    // the side of the sheet in hand a nest is tried on: ties go to the second
    let mut sides: [Option<Trial>; 2] = [None, None];
    let mut side = 0;
    match job.choice {
        RectChoice::AsListed => {
            for k in 0..stocks.len() {
                while more(&run) && in_stock(&run, k) {
                    let Some(trial) = try_stock(parts, stocks, job, &run, k) else {
                        break;
                    };
                    record(stocks, job, &mut run, trial, k);
                }
            }
        }
        RectChoice::BestMix => {
            while more(&run) {
                let mut seen: Vec<(f32, f32)> = Vec::new();
                let mut last = 0;
                for k in 0..stocks.len() {
                    if !in_stock(&run, k) {
                        continue;
                    }
                    let size = (stocks[k].length, stocks[k].width);
                    let same = |a: f32, b: f32| (a - b).abs() <= LENGTH_TOL;
                    if seen.iter().any(|s| same(s.0, size.0) && same(s.1, size.1)) {
                        continue;
                    }
                    seen.push(size);
                    last = k;
                    let Some(trial) = try_stock(parts, stocks, job, &run, k) else {
                        continue;
                    };
                    sides[side] = Some(trial);
                    side = 1 - better_side(&sides);
                }
                let best = better_side(&sides);
                let Some(trial) = sides[best].take() else {
                    break;
                };
                record(stocks, job, &mut run, trial, last);
                sides = [None, None];
                side = best;
            }
        }
        RectChoice::BestSize => {
            let mut lists: [Option<JobRun>; 2] = [None, None];
            let mut list = 0;
            for k in 0..stocks.len() {
                let mut whole = start();
                while more(&whole) {
                    let Some(trial) = try_stock(parts, stocks, job, &whole, k) else {
                        break;
                    };
                    record(stocks, job, &mut whole, trial, k);
                }
                if whole.nests.is_empty() || more(&whole) {
                    lists[list] = None;
                    continue;
                }
                lists[list] = Some(whole);
                // the list to fill next is the one that made less of its sheets
                list = match &lists {
                    [None, _] => 0,
                    [_, None] => 1,
                    [Some(a), Some(b)] => usize::from(a.spent / a.area <= b.spent / b.area),
                };
            }
            if let Some(best) = lists[1 - list].take() {
                run = best;
            }
        }
    }
    let placed = start();
    for (k, p) in parts.iter_mut().enumerate() {
        p.quantity -= placed.left[k] - run.left[k];
    }
    run.nests
}

/// Which of the two sides uses its sheet better. A nest for a lower stack counts nothing.
fn better_side(sides: &[Option<Trial>; 2]) -> usize {
    let stack = |k: usize| sides[k].as_ref().map_or(1, |t| t.stack);
    let score = |k: usize| {
        let lower = stack(k) < stack(1 - k);
        let of = sides[k].as_ref();
        of.map_or(-1.0, |t| t.use_share / t.cost) * if lower { 0.0 } else { 1.0 }
    };
    usize::from(score(0) <= score(1))
}

/// Nests what is left on one sheet of a stock.
fn try_stock(
    parts: &[RectPart],
    stocks: &[RectStock],
    job: &RectJob,
    run: &JobRun,
    k: usize,
) -> Option<Trial> {
    let stock = &stocks[k];
    let sheets = if job.choice == RectChoice::BestSize {
        job.stack
    } else {
        job.stack.min(sheets_counted(stock.quantity) - run.used[k])
    };
    let most = run.left.iter().copied().max().unwrap_or(0);
    let stack = most.min(sheets).max(1);
    let clear = |size: f32, a: f32, b: f32| {
        let mut size = (size - (job.frame + job.frame)) - (job.kerf + job.kerf);
        for t in [a, b] {
            if let Some(t) = wide(t, job.frame) {
                size = (size - t) + job.frame;
            }
        }
        size
    };
    let [left, top, right, bottom] = stock.trims;
    let (length, width) = (
        clear(stock.length, left, right),
        clear(stock.width, top, bottom),
    );
    let fits = |p: &RectPart| {
        let (l, w) = (p.bbox[0] - p.bbox[2], p.bbox[1] - p.bbox[3]);
        (l <= length && w <= width) || (w <= length && l <= width)
    };
    let live: Vec<usize> = (0..parts.len())
        .filter(|&i| 0 < run.left[i] / stack && fits(&parts[i]))
        .collect();
    if live.is_empty() || live.len() + 2 > MAX_PARTS {
        return None;
    }
    let of_sheet: Vec<RectPart> = live
        .iter()
        .map(|&i| RectPart {
            quantity: run.left[i] / stack,
            ..parts[i]
        })
        .collect();
    // The trims only leave out parts too large; the nest itself has the whole sheet and is
    // then moved clear of the left and bottom ones.
    let sheet = RectSheet {
        length: stock.length,
        width: stock.width,
        kerf: job.kerf,
        frame: job.frame,
        strategy: b'1',
        min_remnant_length: job.least_rest[0] as f32,
        min_remnant_width: job.least_rest[1] as f32,
        filler: None,
        quantity: 1,
    };
    let mut layout = Nester::new(&of_sheet, &sheet, false).nest_one_sheet()?;
    for p in &mut layout.placements {
        p.part = live[p.part];
    }
    let mut b = [f32::MIN, f32::MIN, f32::MAX, f32::MAX];
    let mut area = 0.0;
    for p in &layout.placements {
        let of = parts[p.part].bbox;
        let r = if p.turned {
            [p.x + of[1], p.y - of[2], p.x + of[3], p.y - of[0]]
        } else {
            [p.x + of[0], p.y + of[1], p.x + of[2], p.y + of[3]]
        };
        b = [
            b[0].max(r[0]),
            b[1].max(r[1]),
            b[2].min(r[2]),
            b[3].min(r[3]),
        ];
        area += parts[p.part].area;
    }
    let edge = job.frame + job.kerf;
    let moved = |low: f32, trim: f32| {
        let v = edge - low;
        wide(trim, job.frame).map_or(v, |t| (v + t) - job.frame)
    };
    let (dx, dy) = (moved(b[2], left), moved(b[3], bottom));
    for p in &mut layout.placements {
        p.x += dx;
        p.y += dy;
    }
    let size = (b[0] - b[2], b[1] - b[3]);
    let sheet_area = stock.length * stock.width;
    let all_trims = stocks.iter().any(|s| s.cut == RestCut::Roll);
    let rest = sheet_rest(
        stock,
        size,
        edge,
        job.frame,
        (false, false),
        job.least_rest,
        all_trims,
    );
    let raw = rest.map_or(0.0, |r| r.raw);
    let bonus = (((sheet_area - size.0 * size.1) * 0.001) / (sheet_area + 0.01)).min(0.001);
    let base = sheet_area - raw;
    let (mut use_share, mut cost) = (0.0, 1.0);
    if 0.0 < base {
        let extra = (if base <= raw { base } else { raw }) * 0.33;
        let c = ((extra + base) * stock.cost) / base;
        if 0.0 < c {
            cost = c;
        }
        use_share = area / base;
    }
    Some(Trial {
        stock: k,
        placements: layout.placements,
        use_share: bonus + use_share,
        cost,
        area,
        rest: rest.map_or(0.0, |r| r.area(stock.length, stock.width, job.kerf) as f32),
        stack,
    })
}

/// Adds a nest to the run, on as many sheets as the parts, the stack and the sheets allow.
/// `last` is the stock tried last: when its rest is cut in steps or off a roll the nest is made
/// for one stack at most.
fn record(stocks: &[RectStock], job: &RectJob, run: &mut JobRun, trial: Trial, last: usize) {
    let k = trial.stock;
    let mut placed = vec![0; run.left.len()];
    for p in &trial.placements {
        placed[p.part] += 1;
    }
    let mut copies = placed
        .iter()
        .zip(&run.left)
        .filter(|(n, _)| 0 < **n)
        .map(|(n, left)| (left - n) / n)
        .min()
        .unwrap_or(0);
    if job.choice == RectChoice::BestSize {
        copies += 1;
    } else {
        let left = sheets_counted(stocks[k].quantity) - run.used[k];
        copies = copies.min(left - 1) + 1;
        if 0 < job.stack && job.stack < copies {
            copies = copies / job.stack * job.stack;
        }
    }
    if stocks[last].cut != RestCut::Straight {
        copies = copies.min(job.stack);
    }
    for (left, n) in run.left.iter_mut().zip(&placed) {
        *left -= n * copies;
    }
    run.used[k] += copies;
    let n = copies as f32;
    let sheet = stocks[k].length * stocks[k].width;
    run.area += n * trial.area;
    run.spent += n * trial.cost * (sheet - trial.rest);
    run.nests.push(RectNest {
        stock: k,
        placements: trial.placements,
        copies,
    });
}

fn new_f(n: usize) -> Vec<f32> {
    vec![0.0; n]
}

fn new_i(n: usize) -> Vec<i32> {
    vec![0; n]
}

fn ix(i: i32) -> usize {
    usize::try_from(i).expect("one-based index")
}

impl Nester {
    fn new(parts: &[RectPart], sheet: &RectSheet, tracing: bool) -> Self {
        let np = parts.len();
        let n = MAX_PARTS + 2;
        let mut rn = Self {
            n_parts: np,
            part_w: new_f(n),
            part_l: new_f(n),
            left: new_i(n),
            fixed: new_i(n),
            prio: new_i(n),
            group: new_i(n),
            bbox: vec![[0.0; 4]; n],
            area: new_f(n),
            sheet_w: sheet.width,
            sheet_l: sheet.length,
            sheets_left: sheet.quantity,
            strip_rows: sheet.strategy != b'2',
            frame: sheet.frame,
            kerf: sheet.kerf,
            waste_weight: 0.0,
            fill_weight: 0.0,
            min_rem_l: sheet.min_remnant_length,
            min_rem_w: sheet.min_remnant_width,
            strategy: sheet.strategy,
            filler_on: false,
            filler: 0.0,
            filler_count: 0,
            sort: [new_i(1), new_i(n), new_i(n)],
            sort_len: [0; 3],
            free_x: new_f(MAX_REGIONS + 2),
            free_y: new_f(MAX_REGIONS + 2),
            free_l: new_f(MAX_REGIONS + 2),
            free_w: new_f(MAX_REGIONS + 2),
            free_top: 0,
            region_x: 0.0,
            region_y: 0.0,
            region_len: 0.0,
            region_wid: 0.0,
            used_l: 0.0,
            used_w: 0.0,
            trial_rem_w: 0.0,
            trial_rem_l: 0.0,
            trial_area: 0.0,
            trial_score: 0.0,
            trial_count: 0,
            trial_left: new_i(n),
            best_rem_w: 0.0,
            best_rem_l: 0.0,
            best_area: 0.0,
            best_score: 0.0,
            best_count: 0,
            best_left: new_i(n),
            along_ids: new_i(MAX_STRIP + 2),
            along_counts: new_i(MAX_STRIP + 2),
            across_ids: new_i(MAX_STRIP + 2),
            across_counts: new_i(MAX_STRIP + 2),
            n_along: 0,
            n_across: 0,
            s_along_ids: new_i(MAX_STRIP + 2),
            s_along_counts: new_i(MAX_STRIP + 2),
            s_across_ids: new_i(MAX_STRIP + 2),
            s_across_counts: new_i(MAX_STRIP + 2),
            s_n_along: 0,
            s_n_across: 0,
            s_area: 0.0,
            s_larea: 0.0,
            s_small: 0.0,
            s_ul: 0.0,
            s_uw: 0.0,
            s_score: 0.0,
            s_rq: new_i(n),
            v: vec![0; VEC_WORDS],
            slots: [Vec::new(), Vec::new(), Vec::new()],
            trace: tracing.then(Vec::new),
        };
        for (k, p) in parts.iter().enumerate() {
            let k = k + 1;
            rn.left[k] = p.quantity;
            rn.prio[k] = p.priority;
            rn.group[k] = p.group;
            rn.fixed[k] = i32::from(!p.may_turn);
            rn.bbox[k] = p.bbox;
            rn.area[k] = p.area;
        }
        if let Some(f) = sheet.filler {
            rn.filler_on = true;
            rn.filler = f;
        }
        rn
    }

    fn tr(&mut self, s: impl FnOnce() -> String) {
        if let Some(t) = self.trace.as_mut() {
            t.push(s());
        }
    }

    /// Sheet and part set-up: part footprints grow by the kerf, the sheet shrinks by both
    /// frames and the kerf, and the filler entry follows the parts.
    fn load_job(&mut self) {
        let desired = 75.0_f32;
        self.waste_weight = (100.0 - desired) + 1.0;
        self.fill_weight = desired - 1.0;
        let k = self.kerf;
        for i in 1..=self.n_parts {
            let b = self.bbox[i];
            self.part_l[i] = (b[0] - b[2]) + k;
            self.part_w[i] = (b[1] - b[3]) + k;
        }
        let e = self.n_parts + 1;
        // The filler entry is only live with a filler strip width (set elsewhere); without
        // one it is an empty, zero-quantity entry.
        self.part_l[e] = 0.0;
        self.part_w[e] = 0.0;
        self.filler_count = 0;
        self.left[e] = self.filler_count;
        self.group[e] = 0;
        self.prio[e] = 0;
        let fr = self.frame + self.frame;
        self.sheet_l = (self.sheet_l - fr) - k;
        self.sheet_w = (self.sheet_w - fr) - k;
        let (np, pl, pw) = (self.n_parts, self.part_l.clone(), self.part_w.clone());
        self.tr(|| {
            let mut s = format!("JOB {np}");
            for i in 1..=np {
                s += &format!(" {} {}", pl[i], pw[i]);
            }
            s
        });
    }

    /// The two candidate lists: part `k`, then `-k` (turned) when it may turn, ordered by
    /// length then width descending (list 1) or width then length (list 2), then by
    /// priority.
    fn build_sort_lists(&mut self) {
        for s in 1..=2 {
            let mut list = vec![0_i32; 1];
            for k in 1..=self.n_parts {
                let k = i32::try_from(k).expect("part count");
                list.push(k);
                if self.fixed[ix(k)] == 0 {
                    list.push(-k);
                }
            }
            let mut n = list.len() - 1;
            if self.left[self.n_parts + 1] > 0 && n > 0 {
                list.push(i32::try_from(self.n_parts + 1).expect("part count"));
                n += 1;
            }
            self.sort_len[s] = i32::try_from(n).expect("list length");
            list.resize(self.left.len(), 0);
            self.sort[s] = list;
        }
        let (pl, pw) = (self.part_l.clone(), self.part_w.clone());
        shell_sort(&pl, &pw, &mut self.sort[1], self.sort_len[1]);
        shell_sort(&pw, &pl, &mut self.sort[2], self.sort_len[2]);
        let pri = self.prio.clone();
        priority_sort(&pri, &mut self.sort[1], self.sort_len[1]);
        priority_sort(&pri, &mut self.sort[2], self.sort_len[2]);
        let (a, b) = (self.sort[1].clone(), self.sort[2].clone());
        let (n1, n2) = (ix(self.sort_len[1]), ix(self.sort_len[2]));
        self.tr(|| format!("SORT {:?} {:?}", &a[1..=n1], &b[1..=n2]));
    }
}

/// The (along, across) sizes of a candidate: `(a, b)` of part `idx`, swapped when turned.
fn pick_sizes(a: &[f32], b: &[f32], idx: i32) -> (f32, f32) {
    if idx < 0 {
        let k = ix(-idx);
        (b[k], a[k])
    } else {
        let k = ix(idx);
        (a[k], b[k])
    }
}

/// Shell sort of a candidate list, descending by `a` then `b`; equal keys move forward.
fn shell_sort(a: &[f32], b: &[f32], list: &mut [i32], n: i32) {
    let mut gap = n;
    if gap <= 1 {
        return;
    }
    loop {
        gap /= 2;
        let mut i = gap + 1;
        while i <= n {
            let (ai, bi) = pick_sizes(a, b, list[ix(i)]);
            let mut j = i;
            loop {
                let (aj, bj) = pick_sizes(a, b, list[ix(j - gap)]);
                if !(aj <= ai) || (aj == ai && !(bj <= bi)) {
                    break;
                }
                list.swap(ix(j - gap), ix(j));
                j -= gap;
                if !(gap < j) {
                    break;
                }
            }
            i += 1;
        }
        if !(1 < gap) {
            break;
        }
    }
}

/// Insertion sort by priority, ascending; stable.
fn priority_sort(pri: &[i32], list: &mut [i32], n: i32) {
    let mut i = 2;
    while i <= n {
        let pi = pri[ix(list[ix(i)].abs())];
        let mut j = i;
        loop {
            let pj = pri[ix(list[ix(j - 1)].abs())];
            if !(pi < pj) {
                break;
            }
            list.swap(ix(j - 1), ix(j));
            j -= 1;
            if !(1 < j) {
                break;
            }
        }
        i += 1;
    }
}

impl Nester {
    fn any_left(q: &[i32], n: usize) -> bool {
        (1..=n).any(|k| q[k] > 0)
    }

    /// The sheet loop: every strategy is tried and scored, and the best layout is output.
    fn nest_one_sheet(&mut self) -> Option<RectLayout> {
        self.load_job();
        self.build_sort_lists();
        let mut turned_won = false;
        let mut slot: i32 = 1;
        {
            if !Self::any_left(&self.left, self.n_parts) || self.sheets_left <= 0 {
                return None;
            }
            self.best_score = 0.0;
            self.best_count = 100;
            if !self.strip_rows {
                for a in 1..=2 {
                    for b in 1..=2 {
                        for c in 1..=2 {
                            for d in 1..=2 {
                                self.try_strategy([a, b, c, d], slot);
                                self.keep_if_better(&mut slot);
                            }
                        }
                    }
                }
            }
            for ml in 1..=2 {
                if self.strategy != b'3' && self.strategy != b'6' {
                    self.try_strategy([ml, 0, 2, 1], slot);
                    self.keep_if_better(&mut slot);
                }
                let mut u = self.strategy != b'4' && self.strategy != b'7';
                if u {
                    self.try_strategy([0, ml, 1, 2], slot);
                    let before = slot;
                    self.keep_if_better(&mut slot);
                    if slot == before {
                        u = turned_won;
                    }
                    turned_won = u;
                }
            }
            if !(b'3'..=b'8').contains(&self.strategy) {
                self.try_all_regions(slot);
                self.keep_if_better(&mut slot);
            }
            let (bs, bn) = (self.best_score, self.best_count);
            self.tr(|| format!("BEST {bs} {bn}"));
            if self.best_score <= 0.0 {
                return None;
            }
            slot = 2 - slot / 2;
            Some(self.commit_best(slot))
        }
    }

    /// Starts a trial layout in `slot` over the whole sheet.
    fn start_trial(&mut self, slot: i32) {
        self.slots[ix(slot)].clear();
        self.trial_rem_l = 0.0;
        self.trial_rem_w = 0.0;
        self.trial_area = 0.0;
        self.trial_count = 0;
        let n = self.n_parts + 1;
        self.trial_left[1..=n].copy_from_slice(&self.left[1..=n]);
        self.free_top = 1;
        self.free_l[1] = self.sheet_l;
        self.free_w[1] = self.sheet_w;
        self.free_x[1] = 0.0;
        self.free_y[1] = 0.0;
    }

    /// After a layout's strip pair is chosen: keep it and put the leftover back.
    fn after_pick(&mut self, slot: i32, area: f32, mut larea: f32, small: f32) {
        self.trial_area += area;
        self.trial_count += self.strip_total();
        self.save_strips(slot);
        let (ul, uw) = (self.used_l, self.used_w);
        let f9 = self.region_len - ul;
        let f12 = self.region_wid - uw;
        if f9 < small || f12 < small {
            self.free_top -= 1;
            if self.strip_rows {
                let f10 = self.region_wid - uw;
                if self.trial_rem_l * self.trial_rem_w < f9 * f10
                    && self.min_rem_l <= f9
                    && self.min_rem_w <= f10
                {
                    self.trial_rem_w = f10;
                    self.trial_rem_l = f9;
                }
            } else {
                larea += f9 * (self.region_wid - uw);
                self.used_l = self.region_len;
                self.used_w = self.region_wid;
            }
        } else {
            let t = ix(self.free_top);
            self.free_l[t] = f9;
            self.free_w[t] = f12;
            self.free_x[t] = ul + self.region_x;
            self.free_y[t] = uw + self.region_y;
        }
        if area != larea {
            let rq = std::mem::take(&mut self.trial_left);
            self.record_waste(small, &rq);
            self.trial_left = rq;
        }
    }

    fn strip_total(&self) -> i32 {
        self.n_along + self.n_across
    }

    /// The best remnant among the regions left when the parts ran out.
    fn final_remnant(&mut self) {
        let top = self.free_top;
        if top < 1 {
            return;
        }
        let (mut w, mut l) = (self.trial_rem_w, self.trial_rem_l);
        let (mut bw, mut bl) = (false, false);
        for i in 1..=ix(top) {
            let (f1, f2) = (self.free_l[i], self.free_w[i]);
            if l * w < f1 * f2 && self.min_rem_l <= f1 && !(f2 < self.min_rem_w) {
                w = f2;
                l = f1;
                bw = true;
                bl = true;
            }
        }
        if bw {
            self.trial_rem_w = w;
        }
        if bl {
            self.trial_rem_l = l;
        }
    }

    /// One strip strategy over the sheet, written to `slot`.
    fn try_strategy(&mut self, m: [i32; 4], slot: i32) {
        self.start_trial(slot);
        while Self::any_left(&self.trial_left, self.n_parts) {
            self.next_region();
            let (area, larea, small) = self.choose_strips(m);
            if self.n_along + self.n_across < 1 {
                self.free_top -= 1;
                self.empty_region();
            } else {
                self.after_pick(slot, area, larea, small);
            }
            if self.free_top < 1 {
                return;
            }
        }
        self.final_remnant();
    }

    /// The exhaustive strategy: each region takes the best of the strip strategies.
    fn try_all_regions(&mut self, slot: i32) {
        self.start_trial(slot);
        while Self::any_left(&self.trial_left, self.n_parts) {
            self.next_region();
            let (area, larea, small) = self.best_strips();
            if self.n_along + self.n_across < 1 {
                self.free_top -= 1;
                self.empty_region();
            } else {
                self.after_pick(slot, area, larea, small);
            }
            if self.free_top < 1 {
                return;
            }
        }
        self.final_remnant();
    }

    /// A region nothing fits in: it may become the trial's remnant.
    fn empty_region(&mut self) {
        if self.trial_rem_l * self.trial_rem_w < self.region_len * self.region_wid
            && self.min_rem_l <= self.region_len
            && self.min_rem_w <= self.region_wid
        {
            self.trial_rem_l = self.region_len;
            self.trial_rem_w = self.region_wid;
        }
    }

    /// Scores the trial in `slot`; a better trial becomes the best and the next trial uses
    /// the other slot.
    fn keep_if_better(&mut self, slot: &mut i32) {
        if self.trial_count <= 0 {
            return;
        }
        let (f3, f4) = if self.trial_rem_w < self.sheet_w || self.trial_rem_l < self.sheet_l {
            let a = self.sheet_w * self.sheet_l;
            (
                (self.trial_area * 100.0) / (a - self.trial_rem_w * self.trial_rem_l),
                (self.trial_area * 100.0) / a,
            )
        } else {
            (0.0, 0.0)
        };
        self.trial_score = f3 * self.waste_weight + f4 * self.fill_weight;
        let (ca, cs, cn) = (self.trial_area, self.trial_score, self.trial_count);
        self.tr(|| format!("TRIAL {ca} {cs} {cn}"));
        if self.best_score < self.trial_score
            || (self.trial_score == self.best_score && self.trial_count < self.best_count)
        {
            self.best_count = self.trial_count;
            self.best_area = self.trial_area;
            self.best_rem_w = self.trial_rem_w;
            self.best_rem_l = self.trial_rem_l;
            self.best_score = self.trial_score;
            let n = self.n_parts;
            self.best_left[1..=n].copy_from_slice(&self.trial_left[1..=n]);
            *slot = 2 - *slot / 2;
        }
    }

    /// Commits the best layout: quantities drop by what it used.
    fn commit_best(&mut self, slot: i32) -> RectLayout {
        let mut reps = self.sheets_left;
        for k in 1..=self.n_parts {
            let d = self.left[k] - self.best_left[k];
            if d > 0 {
                let r = self.left[k] / d;
                if r < reps {
                    reps = r;
                }
            }
        }
        self.sheets_left -= reps;
        for k in 1..=self.n_parts {
            let d = self.left[k] - self.best_left[k];
            if d > 0 {
                self.left[k] -= d * reps;
            }
        }
        RectLayout {
            placements: self.emit_layout(slot),
            repeats: reps,
        }
    }

    /// Saves the current strip pair at the current region into `slot`.
    fn save_strips(&mut self, slot: i32) {
        let c = Chunk {
            x: self.region_x,
            y: self.region_y,
            along: (1..=ix(self.n_along))
                .map(|i| (self.along_ids[i], self.along_counts[i]))
                .collect(),
            across: (1..=ix(self.n_across))
                .map(|i| (self.across_ids[i], self.across_counts[i]))
                .collect(),
        };
        let (n1, n2) = (c.along.clone(), c.across.clone());
        let (x, y) = (c.x, c.y);
        self.tr(|| format!("SAVE {x} {y} {n1:?} {n2:?}"));
        self.slots[ix(slot)].push(c);
    }

    /// The (rows, columns, row pitch, column pitch) of a kit candidate; single parts are one
    /// cell.
    fn rows_cols(&self, idx: i32) -> (i32, i32, f32, f32) {
        let k = ix(idx.abs());
        let g = self.group[k];
        if g < 0 {
            let base = ix(-g);
            if idx < 0 {
                let f6 = self.part_l[base];
                let rows = ((self.part_l[k] + 0.001) / f6) as i32;
                let f5 = self.part_w[base];
                let cols = ((self.part_w[k] + 0.001) / f5) as i32;
                (rows, cols, f6, f5)
            } else {
                let f6 = self.part_w[base];
                let rows = ((self.part_w[k] + 0.001) / f6) as i32;
                let f5 = self.part_l[base];
                let cols = ((self.part_l[k] + 0.001) / f5) as i32;
                (rows, cols, f6, f5)
            }
        } else {
            (1, 1, 0.0, 0.0)
        }
    }

    /// Writes the placements of the layout in `slot`.
    fn emit_layout(&mut self, slot: i32) -> Vec<RectPlacement> {
        let chunks = self.slots[ix(slot)].clone();
        let half = self.kerf * 0.5;
        let fr = self.frame;
        let mut cells: Vec<(i32, f32, f32)> = Vec::new();
        for c in &chunks {
            let mut x = c.x;
            let mut y_top = c.y;
            for (i, &(idx, n)) in c.along.iter().enumerate() {
                let (fl, fw) = self.cell_size(idx);
                let (rows, cols, rp, cp) = self.rows_cols(idx);
                let tag = self.kit_tag(idx);
                for r in 0..n.max(0) {
                    for row in 0..rows {
                        for col in 0..cols.max(0) {
                            let px = (col as f32) * cp + half + x + fr;
                            let py = (row as f32) * rp + (r as f32) * fw + half + c.y + fr;
                            cells.push((tag, px, py));
                        }
                    }
                }
                x += fl;
                if i == 0 {
                    y_top += fw;
                }
                if self.last_is_filler(&cells) {
                    cells.truncate(cells.len().saturating_sub(ix(n.max(0))));
                }
            }
            let x0 = c.x;
            let mut y = y_top;
            for &(idx, n) in &c.across {
                let (fl, fw) = self.cell_size(idx);
                let (rows, cols, rp, cp) = self.rows_cols(idx);
                let tag = self.kit_tag(idx);
                for r in 0..n.max(0) {
                    for row in 0..rows {
                        for col in 0..cols.max(0) {
                            let px = (col as f32) * cp + (r as f32) * fl + half + x0 + fr;
                            let py = (row as f32) * rp + half + y + fr;
                            cells.push((tag, px, py));
                        }
                    }
                }
                y += fw;
                if self.last_is_filler(&cells) {
                    cells.truncate(cells.len().saturating_sub(ix(n.max(0))));
                }
            }
        }
        cells
            .into_iter()
            .map(|(tag, px, py)| {
                let k = ix(tag.abs());
                let b = self.bbox[k];
                if tag < 0 {
                    RectPlacement {
                        part: k - 1,
                        x: px - b[3],
                        y: b[0] + py,
                        turned: true,
                        group: self.group[k],
                    }
                } else {
                    RectPlacement {
                        part: k - 1,
                        x: px - b[2],
                        y: py - b[3],
                        turned: false,
                        group: self.group[k],
                    }
                }
            })
            .collect()
    }

    fn cell_size(&self, idx: i32) -> (f32, f32) {
        if idx < 0 {
            let k = ix(-idx);
            (self.part_w[k], self.part_l[k])
        } else {
            let k = ix(idx);
            (self.part_l[k], self.part_w[k])
        }
    }

    /// The part index written for a candidate: kits report their base part.
    fn kit_tag(&self, idx: i32) -> i32 {
        let g = self.group[ix(idx.abs())];
        if g < 0 {
            if idx >= 0 { -g } else { g }
        } else {
            idx
        }
    }

    /// Whether the last written cell is a filler entry (dropped from the output).
    fn last_is_filler(&self, cells: &[(i32, f32, f32)]) -> bool {
        cells
            .last()
            .is_some_and(|c| i64::from(c.0) > i64::try_from(self.n_parts).expect("part count"))
    }
}

/// One strip-filling call's arguments (the sizes are read as (along, across) of each
/// candidate from `a`, `b`).
struct Pick<'a> {
    list: usize,
    pos: &'a mut i32,
    limit: f32,
    whole: f32,
    rem: f32,
    used: f32,
    others_from: usize,
    others_n: i32,
    first: i32,
    prev: f32,
    probe: i32,
    turned_list: bool,
}

impl Nester {
    /// Takes the next free region: the one with the smallest short side, then the smallest
    /// area, moved to the top of the stack.
    fn next_region(&mut self) {
        if self.free_top <= 0 {
            return;
        }
        let top = ix(self.free_top);
        if top > 1 {
            let mut best = 1;
            let mut m = if self.free_w[1] <= self.free_l[1] {
                self.free_w[1]
            } else {
                self.free_l[1]
            };
            for u in 2..=top {
                let (f1, f2) = (self.free_l[u], self.free_w[u]);
                let mi = if f2 <= f1 { f2 } else { f1 };
                if mi < m {
                    best = u;
                    m = mi;
                } else if mi == m && f1 * f2 < self.free_l[best] * self.free_w[best] {
                    best = u;
                }
            }
            self.free_x.swap(best, top);
            self.free_y.swap(best, top);
            self.free_l.swap(best, top);
            self.free_w.swap(best, top);
        }
        self.region_len = self.free_l[top];
        self.region_wid = self.free_w[top];
        self.region_x = self.free_x[top];
        self.region_y = self.free_y[top];
        if self.filler_on && 0.001 < self.region_x {
            if self.region_len <= self.filler {
                self.region_len = 0.0;
            } else {
                self.region_len -= self.filler;
                self.region_x += self.filler;
            }
        }
        let (a, b, c, d) = (
            self.region_len,
            self.region_wid,
            self.region_x,
            self.region_y,
        );
        self.tr(|| format!("NEXT {a} {b} {c} {d}"));
    }

    /// One strip strategy's pick for the current region: returns (area used, area of the
    /// used corner, smallest remaining part side).
    fn choose_strips(&mut self, m: [i32; 4]) -> (f32, f32, f32) {
        let mode = (b'6'..=b'8').contains(&self.strategy);
        self.fill_strip(m, mode);
        let (n1, n2) = (self.n_along, self.n_across);
        let a: Vec<(i32, i32)> = (1..=ix(n1))
            .map(|i| (self.along_ids[i], self.along_counts[i]))
            .collect();
        let b: Vec<(i32, i32)> = (1..=ix(n2))
            .map(|i| (self.across_ids[i], self.across_counts[i]))
            .collect();
        self.tr(|| format!("PICK {m:?} {a:?} {b:?}"));
        let small = self.smallest_side_left();
        let rq = self.trial_left.clone();
        self.remnant_corner(small, &rq);
        let mut area = self.choose_arrangement(true);
        let larea = self.choose_arrangement(false);
        area += larea;
        let larea = (self.region_len - self.used_l) * self.used_w + self.used_l * self.region_wid;
        let (ul, uw) = (self.used_l, self.used_w);
        self.tr(|| format!("LW {area} {larea} {small} {ul} {uw}"));
        (area, larea, small)
    }

    /// Area of the along (`true`) or across strip.
    fn choose_arrangement(&self, along: bool) -> f32 {
        let (ch, n, cnt) = if along {
            (&self.along_ids, &self.along_counts, self.n_along)
        } else {
            (&self.across_ids, &self.across_counts, self.n_across)
        };
        let mut s = 0.0_f32;
        for i in 1..=ix(cnt.max(0)) {
            let k = ix(ch[i].abs());
            s += self.part_w[k] * self.part_l[k] * (n[i] as f32);
        }
        s
    }

    /// Smallest side among the parts still to place (0 when none is left).
    fn smallest_side_left(&self) -> f32 {
        let mut f3 = 0.0_f32;
        let mut found = false;
        for k in 1..=self.n_parts {
            if self.trial_left[k] > 0 {
                if !found {
                    f3 = if self.part_l[k] <= self.part_w[k] {
                        self.part_l[k]
                    } else {
                        self.part_w[k]
                    };
                    found = true;
                }
                let f4 = if f3 <= self.part_w[k] {
                    f3
                } else {
                    self.part_w[k]
                };
                f3 = if f4 <= self.part_l[k] {
                    f4
                } else {
                    self.part_l[k]
                };
            }
        }
        f3
    }

    /// Whether the along strip is laid first.
    fn side_length(p3: i32, p4: i32, rl: f32, rw: f32) -> bool {
        if p3 == p4 {
            if p3 == 1 {
                if rl <= rw {
                    return true;
                }
            } else if p3 == 2 && rw < rl {
                return true;
            }
        }
        p4 < p3
    }

    /// Fills the current region's along and across strips for strategy `m`.
    #[allow(clippy::too_many_lines, unused_assignments)]
    fn fill_strip(&mut self, m: [i32; 4], mode: bool) {
        let [p1, p2, p3, p4] = m;
        let mut first = 0_i32;
        let mut pos1 = 1_i32;
        let mut pos2 = 1_i32;
        self.n_along = 0;
        self.n_across = 0;
        let mut f60 = 0.0_f32; // first along entry's length
        let mut f68 = 0.0_f32; // first along entry's width
        let mut f84 = 0.0_f32; // last across entry's length
        let mut f88 = 0.0_f32; // last along entry's width
        let mut rl = self.region_len;
        let mut rw = self.region_wid;
        'top: loop {
            if Self::side_length(p3, p4, rl, rw) {
                // Along strip first.
                if p1 >= 1 {
                    let got = self.next_candidate(
                        false,
                        Pick {
                            list: ix(p1),
                            pos: &mut pos1,
                            limit: self.region_wid,
                            whole: self.region_len,
                            rem: rl,
                            used: f68,
                            others_from: 1,
                            others_n: self.n_across,
                            first,
                            prev: f88,
                            probe: 1,
                            turned_list: false,
                        },
                        mode,
                    );
                    if let Some((idx, n, xf)) = got {
                        let (u, v) = pick_sizes(&self.part_l, &self.part_w, idx);
                        if xf {
                            self.add_extension(&mut rl, true, v, self.filler);
                        }
                        self.push1(idx, n);
                        rl -= u;
                        if first == 0 {
                            rw -= v;
                            f68 = v;
                            f60 = u;
                            first = 1;
                            f84 = u;
                        }
                        f88 = v;
                        continue 'top;
                    }
                }
                // No along entry: finish with across entries only.
                if mode && first != 0 {
                    let cur = rl;
                    self.add_extension(&mut rl, true, f88, cur);
                }
                if p2 > 0 {
                    loop {
                        let got = self.next_candidate(
                            true,
                            Pick {
                                list: ix(p2),
                                pos: &mut pos2,
                                limit: self.region_len,
                                whole: self.region_wid,
                                rem: rw,
                                used: f60,
                                others_from: 2,
                                others_n: self.n_along - 1,
                                first,
                                prev: f84,
                                probe: 0,
                                turned_list: true,
                            },
                            mode,
                        );
                        let Some((idx, n, xf)) = got else { break };
                        let (u, v) = pick_sizes(&self.part_l, &self.part_w, idx);
                        if xf {
                            self.add_extension(&mut rw, false, u, self.filler);
                        }
                        rw -= v;
                        if first == 0 {
                            self.push1(idx, n);
                            f60 = u;
                            first = 1;
                            f88 = v;
                        } else {
                            self.push2(idx, n);
                        }
                        f84 = u;
                    }
                }
                return;
            }
            // Across strip first.
            if p2 >= 1 {
                let got = self.next_candidate(
                    true,
                    Pick {
                        list: ix(p2),
                        pos: &mut pos2,
                        limit: self.region_len,
                        whole: self.region_wid,
                        rem: rw,
                        used: f60,
                        others_from: 2,
                        others_n: self.n_along - 1,
                        first,
                        prev: f84,
                        probe: 0,
                        turned_list: true,
                    },
                    mode,
                );
                if let Some((idx, n, xf)) = got {
                    let (u, v) = pick_sizes(&self.part_l, &self.part_w, idx);
                    if xf {
                        self.add_extension(&mut rw, false, u, self.filler);
                    }
                    rw -= v;
                    if first == 0 {
                        self.push1(idx, n);
                        rl -= u;
                        f60 = u;
                        f68 = v;
                        first = 1;
                        f88 = v;
                    } else {
                        self.push2(idx, n);
                    }
                    f84 = u;
                    continue 'top;
                }
            }
            break;
        }
        if mode && first != 0 {
            let cur = rw;
            self.add_extension(&mut rw, false, f84, cur);
        }
        if p1 == 0 {
            return;
        }
        loop {
            let got = self.next_candidate(
                false,
                Pick {
                    list: ix(p1),
                    pos: &mut pos1,
                    limit: self.region_wid,
                    whole: self.region_len,
                    rem: rl,
                    used: f68,
                    others_from: 1,
                    others_n: self.n_across,
                    first,
                    prev: f88,
                    probe: 1,
                    turned_list: false,
                },
                mode,
            );
            let Some((idx, n, xf)) = got else { break };
            let (u, v) = pick_sizes(&self.part_l, &self.part_w, idx);
            if xf {
                self.add_extension(&mut rl, true, v, self.filler);
            }
            self.push1(idx, n);
            rl -= u;
            f88 = v;
        }
    }

    fn push1(&mut self, idx: i32, n: i32) {
        self.n_along += 1;
        let i = ix(self.n_along);
        self.along_ids[i] = idx;
        self.along_counts[i] = n;
    }

    fn push2(&mut self, idx: i32, n: i32) {
        self.n_across += 1;
        let i = ix(self.n_across);
        self.across_ids[i] = idx;
        self.across_counts[i] = n;
    }

    /// The next fitting candidate from a sort list: it must have copies left, fit the
    /// remaining strip length and the region's other side, and not run into the other
    /// strip. Returns (candidate, copies, filler wanted).
    fn next_candidate(
        &mut self,
        across: bool,
        p: Pick<'_>,
        mode: bool,
    ) -> Option<(i32, i32, bool)> {
        let n = self.sort_len[p.list];
        let mut l = *p.pos;
        while l <= n {
            let idx = self.sort[p.list][ix(l)];
            let k = ix(idx.abs());
            // Sizes as (along the strip, across it).
            let (u, v) = if across {
                pick_sizes(&self.part_w, &self.part_l, idx)
            } else {
                pick_sizes(&self.part_l, &self.part_w, idx)
            };
            let _ = p.turned_list;
            let mut skip = self.trial_left[k] < 1 || p.rem < u || p.limit < v;
            if !skip && p.first != 0 && mode && !((p.prev - v).abs() <= FILLER_TOL) {
                skip = true;
            }
            let mut xflag = false;
            if !skip {
                let (bad, xf) = self.bad_extension(p.probe, p.first, p.rem, u, v, p.prev);
                xflag = xf;
                skip = bad;
            }
            if skip {
                *p.pos = l;
            } else {
                let x = p.whole - p.rem;
                let y = v - p.used;
                if !self.overlaps(across, p.others_from, p.others_n, x, y) {
                    let cnt = if !self.strip_rows {
                        1
                    } else {
                        let mut c = (p.used / v) as i32;
                        if self.trial_left[k] < c {
                            c = self.trial_left[k];
                        }
                        if c < 1 {
                            c = 1;
                        }
                        c
                    };
                    self.trial_left[k] -= cnt;
                    return Some((idx, cnt, xflag));
                }
            }
            l += 1;
        }
        None
    }

    /// Whether a new entry at strip position `x` reaching `y` beyond the first row runs into
    /// the other strip's entries.
    fn overlaps(&self, across: bool, from: usize, cnt: i32, x: f32, y: f32) -> bool {
        let (ch, a, b) = if across {
            (&self.along_ids, &self.part_l, &self.part_w)
        } else {
            (&self.across_ids, &self.part_w, &self.part_l)
        };
        let mut f3 = 0.0_f32;
        for i in 0..ix(cnt.max(0)) {
            if y <= f3 {
                return false;
            }
            let (s, t) = pick_sizes(a, b, ch[from + i]);
            if x < t {
                return true;
            }
            f3 += s;
        }
        false
    }

    /// The filler test: (candidate rejected, filler wanted).
    fn bad_extension(
        &self,
        probe: i32,
        first: i32,
        rem: f32,
        u: f32,
        v: f32,
        prev: f32,
    ) -> (bool, bool) {
        if probe != 0 && first != 0 && self.filler_on {
            if (v - prev).abs() <= FILLER_TOL {
                (false, false)
            } else {
                let bad = rem < u + self.filler;
                (bad, !bad)
            }
        } else {
            (false, false)
        }
    }

    /// Adds a filler entry to a strip.
    fn add_extension(&mut self, rem: &mut f32, along: bool, val: f32, len: f32) {
        self.filler_count += 1;
        let i = self.n_parts + ix(self.filler_count);
        if along {
            self.part_l[i] = len;
            self.part_w[i] = val;
        } else {
            self.part_w[i] = len;
            self.part_l[i] = val;
        }
        *rem -= len;
        self.left[i] = 0;
        self.group[i] = 0;
        self.prio[i] = 0;
        let idx = i32::try_from(i).expect("part count");
        if along {
            self.push1(idx, 1);
        } else {
            self.push2(idx, 1);
        }
    }

    /// The used corner of the region after the strips are filled.
    fn remnant_corner(&mut self, small: f32, rq: &[i32]) {
        if !self.strip_rows {
            self.used_l = self.region_len;
            self.used_w = self.region_wid;
            self.make_free_map();
            let (plen, pwid) = (self.region_len, self.region_wid);
            if let Some((_, _, x, y)) = self.biggest_region(true, rq, plen, pwid, small) {
                self.used_l = x;
                self.used_w = y;
            } else {
                self.used_l = self.region_len;
                self.used_w = self.region_wid;
            }
            return;
        }
        let mut a8 = 0.0_f32;
        let mut ac = 0.0_f32;
        for i in 1..=ix(self.n_along.max(0)) {
            let (b0, mut b4) = pick_sizes(&self.part_l, &self.part_w, self.along_ids[i]);
            if self.along_counts[i] > 1 {
                b4 *= self.along_counts[i] as f32;
            }
            if ac < b4 {
                ac = b4;
            }
            a8 += b0;
        }
        let mut bc = 0.0_f32;
        let mut c0 = if self.n_along < 1 {
            0.0
        } else {
            pick_sizes(&self.part_l, &self.part_w, self.along_ids[1]).1
        };
        for i in 1..=ix(self.n_across.max(0)) {
            let (mut b0, b4) = pick_sizes(&self.part_l, &self.part_w, self.across_ids[i]);
            if self.across_counts[i] > 1 {
                b0 *= self.across_counts[i] as f32;
            }
            if bc < b0 {
                bc = b0;
            }
            c0 += b4;
        }
        let (f4, f3) = (ac, bc);
        if a8 < bc {
            a8 = bc;
        }
        if c0 < ac {
            c0 = ac;
        }
        let f2 = small;
        let (l, w) = (self.region_len, self.region_wid);
        let a0 = [f2 <= l && f2 <= w - c0, f2 <= w && f2 <= l - a8];
        let ar = [(w - c0) * l, (l - a8) * w];
        let f8 = w - f4;
        let u7 = f2 <= f8 && f2 <= l - f3;
        let f8 = (l - f3) * f8;
        let pick = 2 - usize::from(!a0[1] || a0[0]);
        let iv5: usize = if a0[0] != a0[1] || ar[1] <= ar[0] {
            pick
        } else {
            2
        };
        let i = iv5 - 1;
        if (ar[i] < f8 && a0[i] == u7) || (u7 && !a0[i]) {
            self.used_l = f3;
            self.used_w = f4;
        } else if iv5 == 1 {
            self.used_l = 0.0;
            self.used_w = c0;
        } else {
            self.used_l = a8;
            self.used_w = 0.0;
        }
    }

    /// The exhaustive strategy's pick for one region: the best of the strip strategies by
    /// the same score as whole layouts.
    fn best_strips(&mut self) -> (f32, f32, f32) {
        let keep = self.trial_left.clone();
        self.s_n_across = 0;
        self.s_n_along = 0;
        self.s_area = 100.0;
        self.s_larea = 0.0;
        self.s_ul = 0.0;
        self.s_uw = 0.0;
        self.s_score = 0.0;
        if !self.strip_rows {
            for a in 1..=2 {
                for b in 1..=2 {
                    for c in 1..=2 {
                        for d in 1..=2 {
                            self.trial_left[1..=self.n_parts]
                                .copy_from_slice(&keep[1..=self.n_parts]);
                            let r = self.choose_strips([a, b, c, d]);
                            self.update_strip(r);
                        }
                    }
                }
            }
        }
        for ml in 1..=2 {
            self.trial_left[1..=self.n_parts].copy_from_slice(&keep[1..=self.n_parts]);
            let r = self.choose_strips([ml, 0, 2, 1]);
            self.update_strip(r);
            self.trial_left[1..=self.n_parts].copy_from_slice(&keep[1..=self.n_parts]);
            let r = self.choose_strips([0, ml, 1, 2]);
            self.update_strip(r);
        }
        self.move_strip()
    }

    fn update_strip(&mut self, (area, larea, small): (f32, f32, f32)) {
        if !(0.0 < area) {
            return;
        }
        let f2 = ((area * 100.0) / larea) * self.waste_weight
            + ((area * 100.0) / (self.region_wid * self.region_len)) * self.fill_weight;
        let s = f2;
        self.tr(|| format!("SCORE {s}"));
        if self.s_score < f2
            || (self.s_score == f2
                && self.n_across + self.n_along < self.s_n_along + self.s_n_across)
        {
            self.s_small = small;
            self.s_area = area;
            self.s_larea = larea;
            self.s_score = f2;
            self.s_along_ids[1..=ix(self.n_along)]
                .copy_from_slice(&self.along_ids[1..=ix(self.n_along)]);
            self.s_along_counts[1..=ix(self.n_along)]
                .copy_from_slice(&self.along_counts[1..=ix(self.n_along)]);
            self.s_n_along = self.n_along;
            self.s_across_ids[1..=ix(self.n_across)]
                .copy_from_slice(&self.across_ids[1..=ix(self.n_across)]);
            self.s_across_counts[1..=ix(self.n_across)]
                .copy_from_slice(&self.across_counts[1..=ix(self.n_across)]);
            self.s_n_across = self.n_across;
            self.s_ul = self.used_l;
            self.s_uw = self.used_w;
            let n = self.n_parts;
            self.s_rq[1..=n].copy_from_slice(&self.trial_left[1..=n]);
        }
    }

    fn move_strip(&mut self) -> (f32, f32, f32) {
        let n1 = ix(self.s_n_along);
        self.along_ids[1..=n1].copy_from_slice(&self.s_along_ids[1..=n1]);
        self.along_counts[1..=n1].copy_from_slice(&self.s_along_counts[1..=n1]);
        self.n_along = self.s_n_along;
        let n2 = ix(self.s_n_across);
        self.across_ids[1..=n2].copy_from_slice(&self.s_across_ids[1..=n2]);
        self.across_counts[1..=n2].copy_from_slice(&self.s_across_counts[1..=n2]);
        self.n_across = self.s_n_across;
        self.used_l = self.s_ul;
        self.used_w = self.s_uw;
        let n = self.n_parts;
        self.trial_left[1..=n].copy_from_slice(&self.s_rq[1..=n]);
        (self.s_area, self.s_larea, self.s_small)
    }
}

// The free-space map. Words 0..999 hold the column breakpoints XV (XV(i) at word i - 1),
// words 1000..4999 the free y-intervals YV (YV(1, j) at word 998 + 2j, YV(2, j) at word
// 999 + 2j), words 5000..5999 each column's first interval IP (IP(i) at word 4999 + i), and
// word 6000 the column count. The update moves the tail of the arrays to their far end and
// merges it back, exactly as the strategies index it.
impl Nester {
    fn vf(&self, w: i64) -> f32 {
        f32::from_bits(self.v[usize::try_from(w).expect("map word")])
    }

    fn vi(&self, w: i64) -> i32 {
        self.v[usize::try_from(w).expect("map word")] as i32
    }

    fn vw(&self, w: i64) -> u32 {
        self.v[usize::try_from(w).expect("map word")]
    }

    fn set_vf(&mut self, w: i64, x: f32) {
        self.v[usize::try_from(w).expect("map word")] = x.to_bits();
    }

    fn set_vi(&mut self, w: i64, x: i32) {
        self.v[usize::try_from(w).expect("map word")] = x as u32;
    }

    fn set_vw(&mut self, w: i64, x: u32) {
        self.v[usize::try_from(w).expect("map word")] = x;
    }

    fn nv(&self) -> i64 {
        i64::from(self.vi(6000))
    }

    /// Builds the map of the current region with the strips (and the used corner) filled.
    fn make_free_map(&mut self) {
        self.set_vi(0, 0);
        self.set_vf(1, self.region_len);
        self.set_vi(1000, 0);
        self.set_vf(1001, self.region_wid);
        self.set_vi(5000, 1);
        self.set_vi(5001, 2);
        self.set_vi(6000, 1);
        let mut x0 = 0.0_f32;
        let mut y0 = if self.n_along < 1 {
            0.0
        } else {
            pick_sizes(&self.part_l, &self.part_w, self.along_ids[1]).1
        };
        for i in 1..=ix(self.n_across.max(0)) {
            let (l, w) = pick_sizes(&self.part_l, &self.part_w, self.across_ids[i]);
            let mut x = 0.0_f32;
            for _ in 0..self.across_counts[i].max(0) {
                self.update_free_map(l, w, x, y0);
                x += l;
            }
            y0 += w;
        }
        for i in 1..=ix(self.n_along.max(0)) {
            let (l, w) = pick_sizes(&self.part_l, &self.part_w, self.along_ids[i]);
            let mut y = 0.0_f32;
            for _ in 0..self.along_counts[i].max(0) {
                self.update_free_map(l, w, x0, y);
                y += w;
            }
            x0 += l;
        }
        if self.used_l < self.region_len && self.used_w < self.region_wid {
            let (l, w) = (self.region_len - self.used_l, self.region_wid - self.used_w);
            let (x, y) = (self.used_l, self.used_w);
            self.update_free_map(l, w, x, y);
        }
    }

    /// The biggest free rectangle starting at a column's left edge: in remnant mode it must
    /// reach the region's top and right edges; in waste mode some part must fit in it.
    /// Returns (length, width, x, y).
    fn biggest_region(
        &self,
        remnant: bool,
        rq: &[i32],
        plen: f32,
        pwid: f32,
        small: f32,
    ) -> Option<(f32, f32, f32, f32)> {
        let mut bl = 0.0_f32;
        let mut bw = 0.0_f32;
        let mut found: Option<(f32, f32, f32, f32)> = None;
        let nv = self.nv();
        if nv < 1 {
            return None;
        }
        for k in 1..=nv {
            let lo = i64::from(self.vi(4999 + k));
            let hi = i64::from(self.vi(5000 + k));
            let xk = self.vf(k - 1);
            let mut j = lo;
            while j < hi {
                let top = self.vf(2 * j + 999);
                if !remnant || top == pwid {
                    let bot = self.vf(2 * j + 998);
                    let h = top - bot;
                    if small <= h && !self.same_vector(k, j) {
                        let len = self.vector_length(k, j);
                        let take = if remnant {
                            len + xk == plen && bw * bl < h * len
                        } else {
                            bl * bw < h * len && self.good_pick(len, h, rq)
                        };
                        if take {
                            bl = len;
                            bw = h;
                            found = Some((len, h, xk, bot));
                        }
                    }
                }
                j += 1;
            }
        }
        found
    }

    /// Whether some part with copies left fits `len` by `wid` (turned if it may turn).
    fn good_pick(&self, len: f32, wid: f32, rq: &[i32]) -> bool {
        for k in 1..=self.n_parts {
            if rq[k] > 0 {
                if self.part_l[k] <= len && self.part_w[k] <= wid {
                    return true;
                }
                if self.fixed[k] == 0 && self.part_l[k] <= wid && self.part_w[k] <= len {
                    return true;
                }
            }
        }
        false
    }

    /// How far right interval `j` of column `k` stays free.
    fn vector_length(&self, k: i64, j: i64) -> f32 {
        let nv = self.nv();
        let (yb, yt) = (self.vf(998 + 2 * j), self.vf(999 + 2 * j));
        let mut m = k + 1;
        while m <= nv {
            let lo = i64::from(self.vi(4999 + m));
            let hi = i64::from(self.vi(5000 + m));
            if hi <= lo {
                return self.vf(m - 1) - self.vf(k - 1);
            }
            let mut jj = lo;
            loop {
                if !(yb < self.vf(998 + 2 * jj) || self.vf(999 + 2 * jj) < yt) {
                    break;
                }
                jj += 1;
                if jj == hi {
                    return self.vf(m - 1) - self.vf(k - 1);
                }
            }
            m += 1;
        }
        self.vf(nv) - self.vf(k - 1)
    }

    /// Whether interval `j` of column `k` also exists in the column before.
    fn same_vector(&self, k: i64, j: i64) -> bool {
        if k <= 1 {
            return false;
        }
        let lo = i64::from(self.vi(5000 + k - 2));
        let hi = i64::from(self.vi(4999 + k));
        let (yb, yt) = (self.vf(998 + 2 * j), self.vf(999 + 2 * j));
        let mut jj = lo;
        while jj < hi {
            if yb == self.vf(998 + 2 * jj) && self.vf(999 + 2 * jj) == yt {
                return true;
            }
            jj += 1;
        }
        false
    }

    /// Pushes the enclosed waste rectangles some part fits in as new regions.
    fn record_waste(&mut self, small: f32, rq: &[i32]) {
        self.make_free_map();
        let (plen, pwid) = (self.region_len, self.region_wid);
        while let Some((l, w, dx, dy)) = self.biggest_region(false, rq, plen, pwid, small) {
            self.free_top += 1;
            let t = ix(self.free_top);
            self.free_l[t] = l;
            self.free_w[t] = w;
            self.free_x[t] = self.region_x + dx;
            self.free_y[t] = self.region_y + dy;
            let (nx, ny) = (self.free_x[t], self.free_y[t]);
            self.tr(|| format!("WASTE {l} {w} {nx} {ny}"));
            self.update_free_map(l, w, dx, dy);
        }
    }

    /// Marks `l` by `w` at (`x`, `y`) as filled.
    #[allow(clippy::too_many_lines)]
    fn update_free_map(&mut self, l: f32, w: f32, x: f32, y: f32) {
        if !(0.0 < l && 0.0 < w) {
            return;
        }
        let f1 = x;
        let f13 = l + x;
        let yend = w + y;
        let nv = self.nv();
        let mut iv8 = nv + 1;
        let mut p = nv;
        loop {
            if self.vf(p) <= f13 {
                break;
            }
            iv8 -= 1;
            p -= 1;
            if !(0 < iv8) {
                break;
            }
        }
        let iv6 = 1000 - nv;
        let iv9 = iv6 + iv8;
        let mut m = iv9 - 1;
        let iv10 = i64::from(self.vi(5000 + nv));
        let l12 = iv8;
        let v = (2000 - iv10) as i32 + self.vi(4999 + l12);
        self.set_vi(4999 + m, v);
        if iv9 < 1001 {
            let mut q = l12;
            let end = 1 + l12 + (1000 - iv9);
            let (mut u2, mut i5);
            loop {
                u2 = self.vw(q);
                self.set_vw(q + iv6 - 1, u2);
                i5 = (2000 - iv10) as i32 + self.vi(q + 5000);
                self.set_vi(q + iv6 + 4999, i5);
                q += 1;
                if q == end {
                    break;
                }
            }
            self.set_vw(999, u2);
            self.set_vi(5999, i5);
        }
        let iv10 = i64::from(self.vi(5000 + m - 1));
        let ip_last = i64::from(self.vi(5999));
        if iv10 < ip_last {
            let l11 = i64::from(self.vi(5000 + l12 - 1));
            let mut q = 2 * l11;
            let end = 2 + 2 * ((ip_last - 1 - iv10) + l11);
            loop {
                let a = self.vw(q + 998);
                self.set_vw(q + (iv10 - l11) * 2 + 1000, a);
                let b = self.vw(q + 999);
                self.set_vw(q + (iv10 - l11) * 2 + 1001, b);
                q += 2;
                if q == end {
                    break;
                }
            }
        }
        if f13 == self.vf(l12 - 1) {
            iv8 -= 1;
        } else {
            self.set_vf(l12, f13);
        }
        let mut p = iv8;
        let mut iv10 = iv8;
        loop {
            if self.vf(p - 1) <= f1 {
                break;
            }
            iv10 -= 1;
            p -= 1;
            if !(0 < iv10) {
                break;
            }
        }
        if iv10 <= iv8 {
            let mut k = iv8;
            let mut c = iv10;
            loop {
                self.merge_vectors(k, &mut m, yend, y);
                k -= 1;
                c += 1;
                if !(c <= iv8) {
                    break;
                }
            }
        }
        let mut nv = iv10;
        if x != self.vf(iv10 - 1) {
            nv = iv10 + 1;
            self.set_vf(iv10, x);
        }
        self.set_vi(6000, nv as i32);
        let l12 = nv;
        let a8 = i64::from(self.vi(4999 + l12));
        let a10 = i64::from(self.vi(4999 + m));
        if m < 1000 {
            let mut q = l12;
            let mut l11 = l12;
            let end = l12 + 1 + (999 - m);
            let (mut u2, mut i6, mut l7);
            loop {
                l7 = l11;
                u2 = self.vw(q + m - l12);
                self.set_vw(q, u2);
                i6 = (a8 - a10) as i32 + self.vi(q + (m - l12) + 5000);
                self.set_vi(q + 5000, i6);
                q += 1;
                l11 = l7 + 1;
                if l7 + 1 == end {
                    break;
                }
            }
            self.set_vi(6000, (l7 + 1) as i32);
            self.set_vw(l7, u2);
            self.set_vi(5000 + l7, i6);
        }
        let a8 = i64::from(self.vi(5000 + l12 - 1));
        let a10 = i64::from(self.vi(5000 + m - 1));
        let ip_last = i64::from(self.vi(5999));
        if a10 < ip_last {
            let l12b = a10;
            let mut q = 2 * a10;
            let end = 2 + 2 * ((ip_last - 1 - a10) + l12b);
            loop {
                let a = self.vw(q + 1000);
                self.set_vw(q + (a8 - l12b) * 2 + 998, a);
                let b = self.vw(q + 1001);
                self.set_vw(q + (a8 - l12b) * 2 + 999, b);
                q += 2;
                if q == end {
                    break;
                }
            }
        }
        let nv = self.nv();
        self.set_vi(6000, (nv - 1) as i32);
    }

    /// Merges column `k` of the moved tail back as column `m`, cutting out `y`..`yend`.
    fn merge_vectors(&mut self, k: i64, m: &mut i64, yend: f32, y: f32) {
        let l7 = k;
        let i2 = i64::from(self.vi(4999 + l7));
        let mut i6 = i64::from(self.vi(5000 + l7));
        let i3 = *m;
        let l8 = i3;
        let mut i9 = i64::from(self.vi(4999 + l8));
        if i2 < i6 {
            let f1 = yend;
            let mut l5 = i6 - 1;
            let mut q = 2 * i6;
            let l10 = i9 - i6;
            let mut cut = false;
            loop {
                i6 = l5;
                if self.vf(q + 996) < f1 {
                    if f1 < self.vf(999 + 2 * l5) {
                        let d = i9 * 2 - 2;
                        self.set_vf(1000 + d, f1);
                        let t = self.vw(1000 + (l5 * 2 - 1));
                        self.set_vw(1001 + d, t);
                        i9 -= 1;
                    }
                    cut = true;
                    break;
                }
                let a = self.vw(q + 996);
                self.set_vw(q + l10 * 2 + 998, a);
                let b = self.vw(q + 997);
                self.set_vw(q + l10 * 2 + 999, b);
                i9 -= 1;
                l5 -= 1;
                q -= 2;
                if !(i2 <= l5) {
                    break;
                }
            }
            if !cut {
                i6 -= 1;
            }
            if i2 <= i6 {
                let f1 = y;
                let mut l5 = i6;
                let mut cut = false;
                loop {
                    i6 = l5;
                    if self.vf(998 + 2 * l5) < f1 {
                        if f1 < self.vf(999 + 2 * l5) {
                            let d = i9 * 2 - 2;
                            let t = self.vw(998 + 2 * l5);
                            self.set_vw(1000 + d, t);
                            self.set_vf(1001 + d, f1);
                            i9 -= 1;
                            i6 -= 1;
                        }
                        cut = true;
                        break;
                    }
                    l5 -= 1;
                    if !(i2 <= l5) {
                        break;
                    }
                }
                if !cut {
                    i6 -= 1;
                }
                if i2 <= i6 {
                    let l5 = i6;
                    let mut q = 2 * l5;
                    let end = -2 + 2 * (l5 - (i6 - i2));
                    loop {
                        let a = self.vw(q + 998);
                        self.set_vw(q + (i9 - l5) * 2 + 998, a);
                        let b = self.vw(q + 999);
                        self.set_vw(q + (i9 - l5) * 2 + 999, b);
                        q -= 2;
                        if q == end {
                            break;
                        }
                    }
                    i9 = i9 - 1 + (i2 - i6);
                }
            }
        }
        let t = self.vw(l7);
        self.set_vw(l8 - 1, t);
        *m = i3 - 1;
        self.set_vi(4998 + l8, i9 as i32);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Nests `parts` (length, width, copies, priority) and returns every sheet's placements as
    /// (part, turned, x, y) with the half kerf added, sorted by x then y.
    fn run(
        parts: &[(f32, f32, i32, i32)],
        sheet: (f32, f32, i32),
        kerf: f32,
        frame: f32,
        turn: bool,
    ) -> Vec<Vec<(usize, bool, f32, f32)>> {
        let mut ps: Vec<RectPart> = parts
            .iter()
            .enumerate()
            .map(|(i, &(l, w, q, pri))| RectPart {
                bbox: [l, w, 0.0, 0.0],
                quantity: q,
                priority: pri,
                may_turn: turn,
                group: i32::try_from(i).unwrap() + 1,
                area: l * w,
            })
            .collect();
        let s = RectSheet {
            length: sheet.0,
            width: sheet.1,
            kerf,
            frame,
            strategy: b'1',
            min_remnant_length: 1.0,
            min_remnant_width: 1.0,
            filler: None,
            quantity: sheet.2,
        };
        let mut out = Vec::new();
        for lay in nest_sheets(&mut ps, &s) {
            let mut v: Vec<_> = lay
                .placements
                .iter()
                .map(|p| (p.part + 1, p.turned, p.x + kerf * 0.5, p.y + kerf * 0.5))
                .collect();
            v.sort_by(|a, b| {
                a.2.total_cmp(&b.2)
                    .then((a.3 * 100.0).round().total_cmp(&(b.3 * 100.0).round()))
            });
            for _ in 0..lay.repeats {
                out.push(v.clone());
            }
        }
        out
    }

    #[test]
    fn a_plain_job_fills_each_sheet_in_strips() {
        let got = run(
            &[(43.5_f32, 85.0_f32, 8, 1), (13.5_f32, 41.0_f32, 9, 1)],
            (269.0_f32, 198.0_f32, 999),
            6.5_f32,
            5.0_f32,
            true,
        );
        let want: Vec<Vec<(usize, bool, f32, f32)>> = vec![
            vec![
                (1, false, 11.5_f32, 11.5_f32),
                (1, true, 11.5_f32, 146.5_f32),
                (2, true, 11.5_f32, 166.5_f32),
                (2, true, 11.5_f32, 186.5_f32),
                (2, true, 59.0_f32, 166.5_f32),
                (1, false, 61.5_f32, 11.5_f32),
                (1, true, 103.0_f32, 146.5_f32),
                (2, true, 106.5_f32, 166.5_f32),
                (1, false, 111.5_f32, 11.5_f32),
                (2, true, 154.0_f32, 166.5_f32),
                (1, false, 161.5_f32, 11.5_f32),
                (2, true, 194.5_f32, 116.5_f32),
                (2, true, 194.5_f32, 136.5_f32),
                (2, true, 201.5_f32, 166.5_f32),
                (1, false, 211.5_f32, 11.5_f32),
                (2, false, 242.0_f32, 103.0_f32),
            ],
            vec![(1, false, 11.5_f32, 11.5_f32)],
        ];
        assert_eq!(got, want);
    }

    #[test]
    fn quantities_count_in_sixteen_bits() {
        let sheets = |parts: i32, sheets: i32| {
            run(
                &[(60.0, 60.0, parts, 1)],
                (100.0, 100.0, sheets),
                0.0,
                0.0,
                true,
            )
            .len()
        };
        assert_eq!(sheets(2, 1000), 2);
        assert_eq!(sheets(2, 65_537), 1);
        assert_eq!(sheets(2, 40_000), 0);
        assert_eq!(sheets(2, -65_535), 1);
        assert_eq!(sheets(65_538, 100), 2);
        assert_eq!(sheets(-65_535, 100), 0);
    }

    #[test]
    fn a_layout_repeats_while_every_part_has_copies() {
        let got = run(
            &[
                (66.0_f32, 61.0_f32, 10, 1),
                (94.0_f32, 16.0_f32, 2, 1),
                (11.0_f32, 15.0_f32, 2, 1),
                (146.0_f32, 34.0_f32, 11, 1),
                (24.0_f32, 19.0_f32, 7, 1),
                (90.0_f32, 120.0_f32, 3, 1),
            ],
            (192.0_f32, 171.0_f32, 999),
            0.0_f32,
            2.0_f32,
            true,
        );
        let want: Vec<Vec<(usize, bool, f32, f32)>> = vec![
            vec![
                (4, true, 2.0_f32, 148.0_f32),
                (5, false, 2.0_f32, 148.0_f32),
                (5, false, 26.0_f32, 148.0_f32),
                (4, true, 36.0_f32, 148.0_f32),
                (5, false, 50.0_f32, 148.0_f32),
                (4, true, 70.0_f32, 148.0_f32),
                (5, false, 74.0_f32, 148.0_f32),
                (5, false, 98.0_f32, 148.0_f32),
                (4, true, 104.0_f32, 148.0_f32),
                (5, false, 122.0_f32, 148.0_f32),
                (4, true, 138.0_f32, 148.0_f32),
                (5, false, 146.0_f32, 148.0_f32),
                (2, true, 172.0_f32, 96.0_f32),
                (3, true, 172.0_f32, 107.0_f32),
                (3, true, 172.0_f32, 118.0_f32),
            ],
            vec![
                (4, true, 2.0_f32, 148.0_f32),
                (4, true, 36.0_f32, 148.0_f32),
                (4, true, 70.0_f32, 148.0_f32),
                (4, true, 104.0_f32, 148.0_f32),
                (4, true, 138.0_f32, 148.0_f32),
                (2, true, 172.0_f32, 96.0_f32),
            ],
            vec![
                (4, true, 2.0_f32, 148.0_f32),
                (6, false, 36.0_f32, 2.0_f32),
                (1, true, 126.0_f32, 68.0_f32),
                (1, true, 126.0_f32, 134.0_f32),
            ],
            vec![
                (6, true, 2.0_f32, 92.0_f32),
                (1, false, 2.0_f32, 92.0_f32),
                (1, false, 68.0_f32, 92.0_f32),
                (1, false, 122.0_f32, 2.0_f32),
            ],
            vec![
                (6, true, 2.0_f32, 92.0_f32),
                (1, false, 2.0_f32, 92.0_f32),
                (1, false, 68.0_f32, 92.0_f32),
                (1, false, 122.0_f32, 2.0_f32),
            ],
            vec![(1, true, 2.0_f32, 68.0_f32), (1, true, 2.0_f32, 134.0_f32)],
        ];
        assert_eq!(got, want);
    }

    #[test]
    fn each_sheet_restarts_with_the_parts_left() {
        let got = run(
            &[
                (66.0_f32, 94.0_f32, 6, 1),
                (134.0_f32, 48.0_f32, 6, 1),
                (26.5_f32, 80.0_f32, 8, 1),
                (109.0_f32, 77.0_f32, 3, 1),
                (96.0_f32, 96.0_f32, 2, 2),
            ],
            (589.0_f32, 230.0_f32, 4),
            2.0_f32,
            5.0_f32,
            true,
        );
        let want: Vec<Vec<(usize, bool, f32, f32)>> = vec![
            vec![
                (2, false, 7.0_f32, 7.0_f32),
                (2, false, 7.0_f32, 57.0_f32),
                (2, false, 7.0_f32, 107.0_f32),
                (2, false, 7.0_f32, 157.0_f32),
                (2, false, 143.0_f32, 7.0_f32),
                (2, false, 143.0_f32, 57.0_f32),
                (4, false, 143.0_f32, 107.0_f32),
                (3, true, 143.0_f32, 212.5_f32),
                (4, false, 279.0_f32, 7.0_f32),
                (4, false, 279.0_f32, 86.0_f32),
                (3, true, 279.0_f32, 191.5_f32),
                (3, true, 279.0_f32, 220.0_f32),
                (1, true, 390.0_f32, 73.0_f32),
                (1, true, 390.0_f32, 141.0_f32),
                (1, true, 390.0_f32, 209.0_f32),
                (1, true, 486.0_f32, 73.0_f32),
                (1, true, 486.0_f32, 141.0_f32),
                (1, true, 486.0_f32, 209.0_f32),
            ],
            vec![
                (3, true, 7.0_f32, 33.5_f32),
                (3, true, 7.0_f32, 62.0_f32),
                (3, true, 7.0_f32, 90.5_f32),
                (3, true, 7.0_f32, 119.0_f32),
                (3, true, 7.0_f32, 147.5_f32),
                (5, true, 89.0_f32, 103.0_f32),
                (5, true, 89.0_f32, 201.0_f32),
            ],
        ];
        assert_eq!(got, want);
    }

    #[test]
    fn kerf_and_a_negative_frame_with_turns() {
        let got = run(
            &[
                (145.5_f32, 26.0_f32, 7, 1),
                (105.5_f32, 43.0_f32, 11, 1),
                (127.0_f32, 92.0_f32, 10, 1),
                (122.5_f32, 28.0_f32, 6, 1),
            ],
            (257.0_f32, 130.0_f32, 999),
            2.0_f32,
            -3.0_f32,
            true,
        );
        let want: Vec<Vec<(usize, bool, f32, f32)>> = vec![
            vec![
                (3, true, -1.0_f32, 126.0_f32),
                (3, true, 93.0_f32, 126.0_f32),
                (4, true, 187.0_f32, 121.5_f32),
                (4, true, 217.0_f32, 121.5_f32),
            ],
            vec![
                (3, true, -1.0_f32, 126.0_f32),
                (3, true, 93.0_f32, 126.0_f32),
                (4, true, 187.0_f32, 121.5_f32),
                (4, true, 217.0_f32, 121.5_f32),
            ],
            vec![
                (3, true, -1.0_f32, 126.0_f32),
                (3, true, 93.0_f32, 126.0_f32),
                (4, true, 187.0_f32, 121.5_f32),
                (4, true, 217.0_f32, 121.5_f32),
            ],
            vec![
                (3, true, -1.0_f32, 126.0_f32),
                (3, true, 93.0_f32, 126.0_f32),
                (2, true, 187.0_f32, 104.5_f32),
            ],
            vec![
                (3, true, -1.0_f32, 126.0_f32),
                (3, true, 93.0_f32, 126.0_f32),
                (2, true, 187.0_f32, 104.5_f32),
            ],
            vec![
                (1, false, -1.0_f32, -1.0_f32),
                (1, false, -1.0_f32, 27.0_f32),
                (1, false, -1.0_f32, 55.0_f32),
                (1, false, -1.0_f32, 83.0_f32),
                (2, false, 146.5_f32, -1.0_f32),
                (2, false, 146.5_f32, 44.0_f32),
            ],
            vec![
                (1, false, -1.0_f32, -1.0_f32),
                (1, false, -1.0_f32, 27.0_f32),
                (1, false, -1.0_f32, 55.0_f32),
                (2, false, -1.0_f32, 83.0_f32),
                (2, false, 146.5_f32, -1.0_f32),
                (2, false, 146.5_f32, 44.0_f32),
            ],
            vec![
                (2, true, -1.0_f32, 104.5_f32),
                (2, true, 44.0_f32, 104.5_f32),
                (2, true, 89.0_f32, 104.5_f32),
                (2, true, 134.0_f32, 104.5_f32),
            ],
        ];
        assert_eq!(got, want);
    }

    #[test]
    fn limited_sheets_and_priorities() {
        let got = run(
            &[
                (51.0_f32, 92.0_f32, 7, 1),
                (133.5_f32, 87.0_f32, 9, 2),
                (10.0_f32, 11.0_f32, 6, 3),
                (89.0_f32, 94.0_f32, 8, 3),
                (125.5_f32, 50.0_f32, 1, 1),
                (90.5_f32, 72.0_f32, 5, 1),
            ],
            (277.0_f32, 332.0_f32, 4),
            0.0_f32,
            5.0_f32,
            true,
        );
        let want: Vec<Vec<(usize, bool, f32, f32)>> = vec![
            vec![
                (5, false, 5.0_f32, 5.0_f32),
                (1, true, 5.0_f32, 106.0_f32),
                (1, true, 5.0_f32, 157.0_f32),
                (1, true, 5.0_f32, 208.0_f32),
                (1, true, 5.0_f32, 259.0_f32),
                (1, true, 5.0_f32, 310.0_f32),
                (3, true, 5.0_f32, 320.0_f32),
                (3, true, 16.0_f32, 320.0_f32),
                (3, true, 27.0_f32, 320.0_f32),
                (3, true, 38.0_f32, 320.0_f32),
                (3, true, 49.0_f32, 320.0_f32),
                (3, true, 60.0_f32, 320.0_f32),
                (1, true, 97.0_f32, 106.0_f32),
                (1, true, 97.0_f32, 157.0_f32),
                (6, false, 97.0_f32, 157.0_f32),
                (6, false, 97.0_f32, 229.0_f32),
                (6, true, 189.0_f32, 145.5_f32),
                (6, true, 189.0_f32, 236.0_f32),
                (6, true, 189.0_f32, 326.5_f32),
            ],
            vec![
                (2, false, 5.0_f32, 5.0_f32),
                (2, false, 5.0_f32, 92.0_f32),
                (2, false, 5.0_f32, 179.0_f32),
                (2, false, 138.5_f32, 5.0_f32),
                (2, false, 138.5_f32, 92.0_f32),
                (2, false, 138.5_f32, 179.0_f32),
            ],
            vec![
                (2, true, 5.0_f32, 138.5_f32),
                (4, false, 5.0_f32, 138.5_f32),
                (4, false, 5.0_f32, 232.5_f32),
                (2, true, 92.0_f32, 138.5_f32),
                (4, false, 94.0_f32, 138.5_f32),
                (4, false, 94.0_f32, 232.5_f32),
                (2, true, 179.0_f32, 138.5_f32),
                (4, false, 183.0_f32, 138.5_f32),
                (4, false, 183.0_f32, 232.5_f32),
            ],
            vec![(4, true, 5.0_f32, 94.0_f32), (4, true, 99.0_f32, 94.0_f32)],
        ];
        assert_eq!(got, want);
    }

    fn stock(
        length: f32,
        width: f32,
        quantity: i32,
        cost: f32,
        trims: [f32; 4],
        cut: RestCut,
    ) -> RectStock {
        RectStock {
            length,
            width,
            quantity,
            cost,
            trims,
            cut,
        }
    }

    fn job(kerf: f32, choice: RectChoice, stack: i32, least_rest: [i32; 3]) -> RectJob {
        RectJob {
            kerf,
            frame: kerf,
            choice,
            stack,
            least_rest,
        }
    }

    /// A nest as recorded: its stock and copies, and each part's index, turn and place, sorted.
    type Recorded = (usize, i32, Vec<(usize, bool, f32, f32)>);

    fn check(
        parts: &[(f32, f32, i32, bool, i32)],
        stocks: &[RectStock],
        job: RectJob,
        expected: &[Recorded],
    ) {
        let mut parts: Vec<RectPart> = parts
            .iter()
            .map(|&(l, w, quantity, may_turn, priority)| RectPart {
                bbox: [l, w, 0.0, 0.0],
                quantity,
                priority,
                may_turn,
                group: 0,
                area: l * w,
            })
            .collect();
        let nests = nest_on_stocks(&mut parts, stocks, &job);
        assert_eq!(nests.len(), expected.len());
        for (nest, (stock, copies, places)) in nests.iter().zip(expected) {
            assert_eq!((nest.stock, nest.copies), (*stock, *copies));
            let mut got: Vec<_> = nest
                .placements
                .iter()
                .map(|p| (p.part, p.turned, p.x, p.y))
                .collect();
            let order = |a: &(usize, bool, f32, f32), b: &(usize, bool, f32, f32)| {
                (a.0, a.1)
                    .cmp(&(b.0, b.1))
                    .then((a.2 * 100.0).round().total_cmp(&(b.2 * 100.0).round()))
                    .then((a.3 * 100.0).round().total_cmp(&(b.3 * 100.0).round()))
            };
            let mut places = places.clone();
            places.sort_by(order);
            got.sort_by(order);
            assert_eq!(got.len(), places.len());
            for (g, p) in got.iter().zip(&places) {
                assert_eq!((g.0, g.1), (p.0, p.1));
                assert!(
                    (g.2 - p.2).abs() < 1e-3 && (g.3 - p.3).abs() < 1e-3,
                    "{g:?} {p:?}"
                );
            }
        }
    }

    /// Jobs on several stocks with every way of choosing sheets, trims, stacks, rolls and rests
    /// cut in steps, against recorded nests.
    #[test]
    fn stocks_are_chosen_as_recorded() {
        check(
            &[(117.0, 95.0, 6, true, 100), (73.0, 36.0, 1, true, 0)],
            &[
                stock(
                    1000.0,
                    500.0,
                    999,
                    2.0,
                    [20.0, 15.0, 0.0, 0.0],
                    RestCut::Straight,
                ),
                stock(
                    300.0,
                    500.0,
                    1,
                    2.0,
                    [0.0, 0.0, 30.0, 9.0],
                    RestCut::Straight,
                ),
                stock(200.0, 500.0, 1, 5.0, [0.0, 15.0, 0.0, 0.0], RestCut::Steps),
                stock(300.0, 300.0, 1, 0.0, [20.0, 0.0, 0.0, 0.0], RestCut::Steps),
            ],
            job(5.0, RectChoice::BestMix, 3, [1, 1, 1]),
            &[
                (0, 3, vec![(0, true, 25.0, 127.0), (0, true, 25.0, 249.0)]),
                (3, 1, vec![(1, false, 25.0, 10.0)]),
            ],
        );
        check(
            &[(115.0, 80.0, 5, true, 0)],
            &[
                stock(1000.0, 200.0, 2, 9.5, [0.0, 0.0, 0.0, 9.0], RestCut::Steps),
                stock(
                    400.0,
                    150.0,
                    2,
                    0.0,
                    [0.0, 0.0, 30.0, 9.0],
                    RestCut::Straight,
                ),
            ],
            job(5.0, RectChoice::AsListed, 3, [1, 1, 1]),
            &[
                (0, 2, vec![(0, false, 10.0, 14.0), (0, false, 10.0, 99.0)]),
                (1, 1, vec![(0, true, 10.0, 129.0)]),
            ],
        );
        check(
            &[(31.0, 54.0, 4, true, 0), (102.0, 77.0, 7, true, 0)],
            &[
                stock(
                    200.0,
                    400.0,
                    999,
                    9.5,
                    [0.0, 0.0, 30.0, 0.0],
                    RestCut::Straight,
                ),
                stock(
                    500.0,
                    200.0,
                    1,
                    2.0,
                    [0.0, 15.0, 30.0, 0.0],
                    RestCut::Straight,
                ),
            ],
            job(5.0, RectChoice::BestSize, 3, [1, 1, 1]),
            &[
                (
                    1,
                    3,
                    vec![
                        (0, false, 117.0, 10.0),
                        (1, false, 10.0, 10.0),
                        (1, false, 10.0, 92.0),
                    ],
                ),
                (1, 1, vec![(0, false, 10.0, 117.0), (1, true, 10.0, 112.0)]),
            ],
        );
        check(
            &[
                (93.0, 38.0, 6, true, 0),
                (76.0, 49.0, 3, false, 100),
                (26.0, 57.0, 14, false, 0),
            ],
            &[
                stock(
                    1000.0,
                    500.0,
                    3,
                    0.0,
                    [0.0, 0.0, 0.0, 9.0],
                    RestCut::Straight,
                ),
                stock(
                    1000.0,
                    400.0,
                    999,
                    5.0,
                    [0.0, 0.0, 0.0, 9.0],
                    RestCut::Straight,
                ),
                stock(
                    1000.0,
                    150.0,
                    1,
                    0.0,
                    [20.0, 0.0, 0.0, 0.0],
                    RestCut::Straight,
                ),
            ],
            job(6.5, RectChoice::BestMix, 3, [1, 1, 1]),
            &[
                (
                    0,
                    3,
                    vec![
                        (0, false, 13.0, 15.5),
                        (0, false, 13.0, 60.0),
                        (1, false, 13.0, 231.5),
                        (2, false, 13.0, 104.5),
                        (2, false, 13.0, 168.0),
                        (2, false, 45.5, 104.5),
                        (2, false, 78.0, 104.5),
                    ],
                ),
                (1, 2, vec![(2, false, 13.0, 15.5)]),
            ],
        );
        check(
            &[
                (50.27, 144.8, 2, false, 100),
                (142.93, 105.17, 3, true, 100),
            ],
            &[
                stock(1000.0, 400.0, 2, 2.0, [0.0, 0.0, 0.0, 0.0], RestCut::Roll),
                stock(1000.0, 150.0, 5, 2.0, [0.0, 0.0, 0.0, 0.0], RestCut::Steps),
                stock(
                    600.0,
                    150.0,
                    1,
                    2.0,
                    [0.0, 0.0, 0.0, 0.0],
                    RestCut::Straight,
                ),
                stock(
                    1250.5,
                    250.0,
                    2,
                    2.0,
                    [12.5, 0.0, 0.0, 0.0],
                    RestCut::Straight,
                ),
            ],
            job(5.0, RectChoice::AsListed, 2, [1, 1, 1]),
            &[
                (0, 2, vec![(0, false, 10.0, 10.0), (1, true, 10.0, 302.73)]),
                (1, 1, vec![(1, false, 10.0, 10.0)]),
            ],
        );
        check(
            &[
                (146.0, 97.0, 5, false, 100),
                (174.0, 115.0, 1, true, 100),
                (52.0, 58.0, 3, false, 100),
            ],
            &[
                stock(
                    1000.0,
                    400.0,
                    999,
                    5.0,
                    [12.5, 0.0, 0.0, 0.0],
                    RestCut::Straight,
                ),
                stock(400.0, 250.0, 2, 5.0, [0.0, 0.0, 0.0, 9.0], RestCut::Roll),
            ],
            job(3.0, RectChoice::BestMix, 1, [1000, 1, 1]),
            &[
                (
                    1,
                    1,
                    vec![
                        (0, false, 183.0, 112.0),
                        (0, false, 183.0, 12.0),
                        (0, false, 6.0, 130.0),
                        (1, false, 6.0, 12.0),
                        (2, false, 332.0, 12.0),
                        (2, false, 332.0, 134.0),
                        (2, false, 332.0, 73.0),
                    ],
                ),
                (1, 1, vec![(0, false, 155.0, 12.0), (0, false, 6.0, 12.0)]),
            ],
        );
    }

    #[test]
    fn the_rest_of_a_sheet_lies_away_from_the_nest() {
        let sheet = stock(1000.0, 500.0, 1, 1.0, [0.0; 4], RestCut::Straight);
        let rest = |s: &RectStock, corner| {
            sheet_rest(s, (60.0, 100.0), 10.0, 10.0, corner, [1; 3], false).unwrap()
        };
        let r = rest(&sheet, (false, false));
        assert_eq!(
            (r.shape, r.low, r.high),
            (RestShape::Beside, (80.0, 0.0), (1000.0, 500.0))
        );
        let r = rest(&sheet, (true, true));
        assert_eq!((r.low, r.high), ((0.0, 0.0), (920.0, 500.0)));
        let steps = RectStock {
            cut: RestCut::Steps,
            ..sheet
        };
        let r = rest(&steps, (false, false));
        assert_eq!((r.shape, r.low), (RestShape::Around, (80.0, 120.0)));
        // off a roll nothing is kept that could be cut both ways
        let roll = RectStock {
            cut: RestCut::Roll,
            ..sheet
        };
        assert!(
            sheet_rest(
                &roll,
                (60.0, 100.0),
                10.0,
                10.0,
                (false, false),
                [1; 3],
                true
            )
            .is_none()
        );
    }
}
