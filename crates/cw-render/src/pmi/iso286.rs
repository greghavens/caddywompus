//! The ISO 286 limits-and-fits database: fit designations (deviation letters plus an IT
//! grade), nominal-size buckets, and the lower and upper deviations of a fit at a size.
//!
//! Interface units are millimetres for sizes and results; the tables hold micrometres.
//! A cell value of `None` means "not defined for this size" and makes the designation
//! invalid at that size.

/// Upper bounds (mm, inclusive) of the 52 nominal-size buckets.
pub const SIZE_BOUNDS_MM: [f64; 52] = [
    1.0, 3.0, 6.0, 10.0, 14.0, 18.0, 24.0, 30.0, 40.0, 50.0, 65.0, 80.0, 100.0, 120.0, 140.0,
    160.0, 180.0, 200.0, 225.0, 250.0, 280.0, 315.0, 355.0, 400.0, 450.0, 500.0, 560.0, 630.0,
    710.0, 800.0, 900.0, 1000.0, 1120.0, 1250.0, 1400.0, 1600.0, 1800.0, 2000.0, 2240.0, 2500.0,
    2800.0, 3150.0, 3550.0, 4000.0, 4500.0, 5000.0, 5600.0, 6300.0, 7100.0, 8000.0, 9000.0,
    10000.0,
];

/// The largest supported size (mm).
pub const MAX_SUPPORTED_SIZE_MM: f64 = 10000.0;

/// `isOverMaxSupportSize(size)`.
#[must_use]
pub fn is_over_max_support_size(size_mm: f64) -> bool {
    size_mm > MAX_SUPPORTED_SIZE_MM
}

/// The bucket of a size: the first bound with `size ≤ bound` or `|bound − size| < 1e-6`;
/// sizes at or above the last bound use the last bucket.
#[must_use]
pub fn size_bucket(size_mm: f64) -> usize {
    SIZE_BOUNDS_MM
        .iter()
        .position(|&b| size_mm <= b || (b - size_mm).abs() < 1e-6)
        .unwrap_or(SIZE_BOUNDS_MM.len() - 1)
}

/// Deviation letters in table order (shafts use the lower-case spelling).
pub const DEVIATIONS: [&str; 28] = [
    "A", "B", "C", "CD", "D", "E", "EF", "F", "FG", "G", "H", "J", "JS", "K", "M", "N", "P", "R",
    "S", "T", "U", "V", "X", "Y", "Z", "ZA", "ZB", "ZC",
];

/// IT grades used in designations.
pub const GRADES: std::ops::RangeInclusive<u32> = 1..=18;

/// Index of `H` in [`DEVIATIONS`]: letters up to it are "above the zero line" for holes.
const H_INDEX: usize = 10;

// Coarse IT-table rows: ≤3, 3–6, 6–10, 10–18, 18–30, 30–50, 50–80, 80–120, 120–180,
// 180–250, 250–315, 315–400, 400–500, 500–630, 630–800, 800–1000, 1000–1250, 1250–1600,
// 1600–2000, 2000–2500, 2500–3150 mm. Values in micrometres, IT1..IT18.
const IT_UM: [[f64; 18]; 21] = [
    [
        0.8, 1.2, 2.0, 3.0, 4.0, 6.0, 10.0, 14.0, 25.0, 40.0, 60.0, 100.0, 140.0, 250.0, 400.0,
        600.0, 1000.0, 1400.0,
    ],
    [
        1.0, 1.5, 2.5, 4.0, 5.0, 8.0, 12.0, 18.0, 30.0, 48.0, 75.0, 120.0, 180.0, 300.0, 480.0,
        750.0, 1200.0, 1800.0,
    ],
    [
        1.0, 1.5, 2.5, 4.0, 6.0, 9.0, 15.0, 22.0, 36.0, 58.0, 90.0, 150.0, 220.0, 360.0, 580.0,
        900.0, 1500.0, 2200.0,
    ],
    [
        1.2, 2.0, 3.0, 5.0, 8.0, 11.0, 18.0, 27.0, 43.0, 70.0, 110.0, 180.0, 270.0, 430.0, 700.0,
        1100.0, 1800.0, 2700.0,
    ],
    [
        1.5, 2.5, 4.0, 6.0, 9.0, 13.0, 21.0, 33.0, 52.0, 84.0, 130.0, 210.0, 330.0, 520.0, 840.0,
        1300.0, 2100.0, 3300.0,
    ],
    [
        1.5, 2.5, 4.0, 7.0, 11.0, 16.0, 25.0, 39.0, 62.0, 100.0, 160.0, 250.0, 390.0, 620.0,
        1000.0, 1600.0, 2500.0, 3900.0,
    ],
    [
        2.0, 3.0, 5.0, 8.0, 13.0, 19.0, 30.0, 46.0, 74.0, 120.0, 190.0, 300.0, 460.0, 740.0,
        1200.0, 1900.0, 3000.0, 4600.0,
    ],
    [
        2.5, 4.0, 6.0, 10.0, 15.0, 22.0, 35.0, 54.0, 87.0, 140.0, 220.0, 350.0, 540.0, 870.0,
        1400.0, 2200.0, 3500.0, 5400.0,
    ],
    [
        3.5, 5.0, 8.0, 12.0, 18.0, 25.0, 40.0, 63.0, 100.0, 160.0, 250.0, 400.0, 630.0, 1000.0,
        1600.0, 2500.0, 4000.0, 6300.0,
    ],
    [
        4.5, 7.0, 10.0, 14.0, 20.0, 29.0, 46.0, 72.0, 115.0, 185.0, 290.0, 460.0, 720.0, 1150.0,
        1850.0, 2900.0, 4600.0, 7200.0,
    ],
    [
        6.0, 8.0, 12.0, 16.0, 23.0, 32.0, 52.0, 81.0, 130.0, 210.0, 320.0, 520.0, 810.0, 1300.0,
        2100.0, 3200.0, 5200.0, 8100.0,
    ],
    [
        7.0, 9.0, 13.0, 18.0, 25.0, 36.0, 57.0, 89.0, 140.0, 230.0, 360.0, 570.0, 890.0, 1400.0,
        2300.0, 3600.0, 5700.0, 8900.0,
    ],
    [
        8.0, 10.0, 15.0, 20.0, 27.0, 40.0, 63.0, 97.0, 155.0, 250.0, 400.0, 630.0, 970.0, 1550.0,
        2500.0, 4000.0, 6300.0, 9700.0,
    ],
    [
        9.0, 11.0, 16.0, 22.0, 32.0, 44.0, 70.0, 110.0, 175.0, 280.0, 440.0, 700.0, 1100.0, 1750.0,
        2800.0, 4400.0, 7000.0, 11000.0,
    ],
    [
        10.0, 13.0, 18.0, 25.0, 36.0, 50.0, 80.0, 125.0, 200.0, 320.0, 500.0, 800.0, 1250.0,
        2000.0, 3200.0, 5000.0, 8000.0, 12500.0,
    ],
    [
        11.0, 15.0, 21.0, 28.0, 40.0, 56.0, 90.0, 140.0, 230.0, 360.0, 560.0, 900.0, 1400.0,
        2300.0, 3600.0, 5600.0, 9000.0, 14000.0,
    ],
    [
        13.0, 18.0, 24.0, 33.0, 47.0, 66.0, 105.0, 165.0, 260.0, 420.0, 660.0, 1050.0, 1650.0,
        2600.0, 4200.0, 6600.0, 10500.0, 16500.0,
    ],
    [
        15.0, 21.0, 29.0, 39.0, 55.0, 78.0, 125.0, 195.0, 310.0, 500.0, 780.0, 1250.0, 1950.0,
        3100.0, 5000.0, 7800.0, 12500.0, 19500.0,
    ],
    [
        18.0, 25.0, 35.0, 46.0, 65.0, 92.0, 150.0, 230.0, 370.0, 600.0, 920.0, 1500.0, 2300.0,
        3700.0, 6000.0, 9200.0, 15000.0, 23000.0,
    ],
    [
        22.0, 30.0, 41.0, 55.0, 78.0, 110.0, 175.0, 280.0, 440.0, 700.0, 1100.0, 1750.0, 2800.0,
        4400.0, 7000.0, 11000.0, 17500.0, 28000.0,
    ],
    [
        26.0, 36.0, 50.0, 68.0, 96.0, 135.0, 210.0, 330.0, 540.0, 860.0, 1350.0, 2100.0, 3300.0,
        5400.0, 8600.0, 13500.0, 21000.0, 33000.0,
    ],
];

/// Multipliers of the standard tolerance unit for IT1..IT18 above 500 mm.
const IT_FACTORS: [f64; 18] = [
    2.0, 2.7, 3.7, 5.0, 7.0, 10.0, 16.0, 25.0, 40.0, 64.0, 100.0, 160.0, 250.0, 400.0, 640.0,
    1000.0, 1600.0, 2500.0,
];

/// The coarse IT row of a fine bucket, or `None` above 3150 mm.
fn coarse_row(bucket: usize) -> Option<usize> {
    const MAP: [usize; 42] = [
        0, 0, 1, 2, 3, 3, 4, 4, 5, 5, 6, 6, 7, 7, 8, 8, 8, 9, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13,
        14, 14, 15, 15, 16, 16, 17, 17, 18, 18, 19, 19, 20, 20,
    ];
    MAP.get(bucket).copied()
}

/// Rounds a value to three significant figures.
fn three_significant(v: f64) -> f64 {
    if v <= 0.0 {
        return v;
    }
    let mag = 10f64.powi(v.log10().floor() as i32 - 2);
    (v / mag).round() * mag
}

/// The IT value (µm) of a grade in a bucket. Above 3150 mm the standard tolerance unit
/// `I = 0.004·D + 2.1` (D the geometric mean of the bucket pair) is scaled by the grade's
/// factor and rounded to three significant figures. IT14..IT18 are not defined up to 1 mm.
#[must_use]
pub fn it_value_um(grade: u32, bucket: usize) -> Option<f64> {
    if !GRADES.contains(&grade) {
        return None;
    }
    let g = grade as usize - 1;
    if bucket == 0 && grade >= 14 {
        return None;
    }
    if let Some(row) = coarse_row(bucket) {
        return Some(IT_UM[row][g]);
    }
    let pair_start = bucket - (bucket - 42) % 2;
    let lo = SIZE_BOUNDS_MM[pair_start - 1];
    let hi = SIZE_BOUNDS_MM[(pair_start + 1).min(51)];
    let d = (lo * hi).sqrt();
    Some(three_significant(IT_FACTORS[g] * (0.004 * d + 2.1)))
}

// Fine rows up to 500 mm, aligned with buckets 1..=25 (bucket 0, up to 1 mm, uses row 0).
// Values are the magnitudes of the shaft fundamental deviations in micrometres.
const A_UM: [f64; 25] = [
    270., 270., 280., 290., 290., 300., 300., 310., 320., 340., 360., 380., 410., 460., 520., 580.,
    660., 740., 820., 920., 1050., 1200., 1350., 1500., 1650.,
];
const B_UM: [f64; 25] = [
    140., 140., 150., 150., 150., 160., 160., 170., 180., 190., 200., 220., 240., 260., 280., 310.,
    340., 380., 420., 480., 540., 600., 680., 760., 840.,
];
const C_UM: [f64; 25] = [
    60., 70., 80., 95., 95., 110., 110., 120., 130., 140., 150., 170., 180., 200., 210., 230.,
    240., 260., 280., 300., 330., 360., 400., 440., 480.,
];
const R_UM: [f64; 25] = [
    10., 15., 19., 23., 23., 28., 28., 34., 34., 41., 43., 51., 54., 63., 65., 68., 77., 80., 84.,
    94., 98., 108., 114., 126., 132.,
];
const S_UM: [f64; 25] = [
    14., 19., 23., 28., 28., 35., 35., 43., 43., 53., 59., 71., 79., 92., 100., 108., 122., 130.,
    140., 158., 170., 190., 208., 232., 252.,
];
const T_UM: [f64; 25] = [
    0., 0., 0., 0., 0., 0., 41., 48., 54., 66., 75., 91., 104., 122., 134., 146., 166., 180., 196.,
    218., 240., 268., 294., 330., 360.,
];
const U_UM: [f64; 25] = [
    18., 23., 28., 33., 33., 41., 48., 60., 70., 87., 102., 124., 144., 170., 190., 210., 236.,
    258., 284., 315., 350., 390., 435., 490., 540.,
];
const V_UM: [f64; 25] = [
    0., 0., 0., 0., 39., 47., 55., 68., 81., 102., 120., 146., 172., 202., 228., 252., 284., 310.,
    340., 385., 425., 475., 530., 595., 660.,
];
const X_UM: [f64; 25] = [
    20., 28., 34., 40., 45., 54., 64., 80., 97., 122., 146., 178., 210., 248., 280., 310., 350.,
    385., 425., 475., 525., 590., 660., 740., 820.,
];
const Y_UM: [f64; 25] = [
    0., 0., 0., 0., 0., 63., 75., 94., 114., 144., 174., 214., 254., 300., 340., 380., 425., 470.,
    520., 580., 650., 730., 820., 920., 1000.,
];
const Z_UM: [f64; 25] = [
    26., 35., 42., 50., 60., 73., 88., 112., 136., 172., 210., 258., 310., 365., 415., 465., 520.,
    575., 640., 710., 790., 900., 1000., 1100., 1250.,
];
const ZA_UM: [f64; 25] = [
    32., 42., 52., 64., 77., 98., 118., 148., 180., 226., 274., 335., 400., 470., 535., 600., 670.,
    740., 820., 920., 1000., 1150., 1300., 1450., 1600.,
];
const ZB_UM: [f64; 25] = [
    40., 50., 67., 90., 108., 136., 160., 200., 242., 300., 360., 445., 525., 620., 700., 780.,
    880., 960., 1050., 1200., 1300., 1500., 1650., 1850., 2100.,
];
const ZC_UM: [f64; 25] = [
    60., 80., 97., 130., 150., 188., 218., 274., 325., 405., 480., 585., 690., 800., 900., 1000.,
    1150., 1250., 1350., 1550., 1700., 1900., 2100., 2400., 2600.,
];

// Fine rows 500..3150 mm (buckets 26..=41) for r, s, t, u.
const R_XL: [f64; 16] = [
    150., 155., 175., 185., 210., 220., 250., 260., 300., 330., 370., 400., 440., 460., 550., 580.,
];
const S_XL: [f64; 16] = [
    280., 310., 340., 380., 430., 470., 520., 580., 640., 720., 820., 920., 1000., 1100., 1250.,
    1350.,
];
const T_XL: [f64; 16] = [
    400., 450., 500., 560., 620., 680., 780., 840., 960., 1050., 1200., 1350., 1500., 1650., 1900.,
    2100.,
];
const U_XL: [f64; 16] = [
    600., 660., 740., 840., 940., 1050., 1150., 1300., 1450., 1600., 1850., 2000., 2300., 2500.,
    2900., 3200.,
];

// Coarse rows (21, as the IT table) for d, e, f, g, m, n, p.
const D_UM: [f64; 21] = [
    20., 30., 40., 50., 65., 80., 100., 120., 145., 170., 190., 210., 230., 260., 290., 320., 350.,
    390., 430., 480., 520.,
];
const E_UM: [f64; 21] = [
    14., 20., 25., 32., 40., 50., 60., 72., 85., 100., 110., 125., 135., 145., 160., 170., 195.,
    220., 240., 260., 290.,
];
const F_UM: [f64; 21] = [
    6., 10., 13., 16., 20., 25., 30., 36., 43., 50., 56., 62., 68., 76., 80., 86., 98., 110., 120.,
    130., 145.,
];
const G_UM: [f64; 21] = [
    2., 4., 5., 6., 7., 9., 10., 12., 14., 15., 17., 18., 20., 22., 24., 26., 28., 30., 32., 34.,
    38.,
];
const M_UM: [f64; 21] = [
    2., 4., 6., 7., 8., 9., 11., 13., 15., 17., 20., 21., 23., 26., 30., 34., 40., 48., 58., 68.,
    76.,
];
const N_UM: [f64; 21] = [
    4., 8., 10., 12., 15., 17., 20., 23., 27., 31., 34., 37., 40., 44., 50., 56., 66., 78., 92.,
    110., 135.,
];
const P_UM: [f64; 21] = [
    6., 12., 15., 18., 22., 26., 32., 37., 43., 50., 56., 62., 68., 78., 88., 100., 120., 140.,
    170., 195., 240.,
];
// k for IT4..IT7 up to 500 mm (coarse rows 0..=12).
const K_UM: [f64; 13] = [0., 1., 1., 1., 2., 2., 2., 3., 3., 4., 4., 4., 5.];
// cd, ef, fg up to 10 mm (coarse rows 0..=2).
const CD_UM: [f64; 3] = [34., 46., 56.];
const EF_UM: [f64; 3] = [10., 14., 18.];
const FG_UM: [f64; 3] = [4., 6., 8.];
// Shaft j (lower deviation magnitudes, negative) for IT5/IT6 and IT7 up to 500 mm; IT8 only to 3 mm.
const J56_UM: [f64; 13] = [2., 2., 2., 3., 4., 5., 7., 9., 11., 13., 16., 18., 20.];
const J7_UM: [f64; 13] = [4., 4., 5., 6., 8., 10., 12., 15., 18., 21., 26., 28., 32.];
// Hole J upper deviations for IT6, IT7, IT8 up to 500 mm.
const HJ6_UM: [f64; 13] = [2., 5., 5., 6., 8., 10., 13., 16., 18., 22., 25., 29., 33.];
const HJ7_UM: [f64; 13] = [4., 6., 8., 10., 12., 14., 18., 22., 26., 30., 36., 39., 43.];
const HJ8_UM: [f64; 13] = [
    6., 10., 12., 15., 20., 24., 28., 34., 41., 47., 55., 60., 66.,
];
// Δ for holes, IT3..IT8, up to 500 mm (coarse rows 0..=12).
const DELTA_UM: [[f64; 6]; 13] = [
    [0., 0., 0., 0., 0., 0.],
    [1., 1.5, 1., 3., 4., 6.],
    [1., 1.5, 2., 3., 6., 7.],
    [1., 2., 3., 3., 7., 9.],
    [1.5, 2., 3., 4., 8., 12.],
    [1.5, 3., 4., 5., 9., 14.],
    [2., 3., 5., 6., 11., 16.],
    [2., 4., 5., 7., 13., 19.],
    [3., 4., 6., 7., 15., 23.],
    [3., 4., 6., 9., 17., 26.],
    [4., 4., 7., 9., 20., 29.],
    [4., 5., 7., 11., 21., 32.],
    [5., 5., 7., 13., 23., 34.],
];

fn fine(table: &[f64; 25], bucket: usize) -> Option<f64> {
    let v = table[bucket.saturating_sub(1).min(24)];
    (bucket <= 25 && v > 0.0).then_some(v)
}

fn fine_xl(small: &[f64; 25], xl: &[f64; 16], bucket: usize) -> Option<f64> {
    if bucket <= 25 {
        fine(small, bucket)
    } else {
        xl.get(bucket - 26).copied()
    }
}

fn coarse(table: &[f64; 21], bucket: usize) -> Option<f64> {
    coarse_row(bucket).map(|r| table[r])
}

/// The shaft fundamental deviation (µm, signed): the upper deviation for `a`..`h`, the
/// lower deviation for `j`..`zc`; `js` is handled by the caller.
fn shaft_fundamental(letter: usize, grade: u32, bucket: usize) -> Option<f64> {
    let row = coarse_row(bucket);
    let small = |n: usize| row.filter(|&r| r < n);
    let over_one = bucket > 0;
    match DEVIATIONS[letter] {
        "A" => over_one.then(|| fine(&A_UM, bucket)).flatten().map(|v| -v),
        "B" => over_one.then(|| fine(&B_UM, bucket)).flatten().map(|v| -v),
        "C" => fine(&C_UM, bucket).map(|v| -v),
        "CD" => small(3).map(|r| -CD_UM[r]),
        "D" => coarse(&D_UM, bucket).map(|v| -v),
        "E" => coarse(&E_UM, bucket).map(|v| -v),
        "EF" => small(3).map(|r| -EF_UM[r]),
        "F" => coarse(&F_UM, bucket).map(|v| -v),
        "FG" => small(3).map(|r| -FG_UM[r]),
        "G" => coarse(&G_UM, bucket).map(|v| -v),
        "H" => Some(0.0),
        "J" => {
            let r = small(13)?;
            match grade {
                5 | 6 => Some(-J56_UM[r]),
                7 => Some(-J7_UM[r]),
                8 if r == 0 => Some(-6.0),
                _ => None,
            }
        }
        "K" => match row {
            Some(r) if r < 13 && (4..=7).contains(&grade) => Some(K_UM[r]),
            Some(_) => Some(0.0),
            None => None,
        },
        "M" => coarse(&M_UM, bucket),
        "N" => coarse(&N_UM, bucket),
        "P" => coarse(&P_UM, bucket),
        "R" => fine_xl(&R_UM, &R_XL, bucket),
        "S" => fine_xl(&S_UM, &S_XL, bucket),
        "T" => fine_xl(&T_UM, &T_XL, bucket),
        "U" => fine_xl(&U_UM, &U_XL, bucket),
        "V" => fine(&V_UM, bucket),
        "X" => fine(&X_UM, bucket),
        "Y" => fine(&Y_UM, bucket),
        "Z" => fine(&Z_UM, bucket),
        "ZA" => fine(&ZA_UM, bucket),
        "ZB" => fine(&ZB_UM, bucket),
        "ZC" => fine(&ZC_UM, bucket),
        _ => None,
    }
}

/// The hole fundamental deviation (µm, signed) before the Δ correction: the lower
/// deviation for `A`..`H`, the upper deviation for `J`..`ZC`.
fn hole_fundamental(letter: usize, grade: u32, bucket: usize, it: f64) -> Option<f64> {
    let row = coarse_row(bucket);
    match DEVIATIONS[letter] {
        "JS" => Some(it / 2.0),
        "J" => {
            let r = row.filter(|&r| r < 13)?;
            match grade {
                6 => Some(HJ6_UM[r]),
                7 => Some(HJ7_UM[r]),
                8 => Some(HJ8_UM[r]),
                _ => None,
            }
        }
        "K" => match row {
            Some(r) if r < 13 && grade <= 8 => Some(-K_UM[r]),
            Some(_) => Some(0.0),
            None => None,
        },
        "N" if grade > 8 => row.map(|_| 0.0),
        _ if letter <= H_INDEX => shaft_fundamental(letter, grade, bucket).map(|v| -v),
        _ => shaft_fundamental(letter, grade, bucket).map(|v| -v),
    }
}

fn delta_um(letter: usize, grade: u32, bucket: usize) -> f64 {
    let name = DEVIATIONS[letter];
    let kmn = matches!(name, "K" | "M" | "N") && (3..=8).contains(&grade);
    let p_on = letter >= 16 && (3..=7).contains(&grade);
    match coarse_row(bucket) {
        Some(r) if r < 13 && (kmn || p_on) => DELTA_UM[r][grade as usize - 3],
        _ => 0.0,
    }
}

/// A parsed fit designation.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Designation {
    /// Index into [`DEVIATIONS`].
    pub letter: usize,
    /// IT grade 1..18.
    pub grade: u32,
    /// Whether it is a hole designation (upper-case letters).
    pub is_hole: bool,
}

/// Parses `H7`, `js6`, `ZC11`, … The letters must be all upper case (hole) or all lower case
/// (shaft); the grade 1..18 without leading zeros.
#[must_use]
pub fn parse_designation(s: &str) -> Option<Designation> {
    let split = s.find(|c: char| c.is_ascii_digit())?;
    let (letters, digits) = s.split_at(split);
    if letters.is_empty() || digits.starts_with('0') || !digits.chars().all(|c| c.is_ascii_digit())
    {
        return None;
    }
    let is_hole = letters.chars().all(|c| c.is_ascii_uppercase());
    let is_shaft = letters.chars().all(|c| c.is_ascii_lowercase());
    if !(is_hole || is_shaft) {
        return None;
    }
    let letter = DEVIATIONS
        .iter()
        .position(|d| d.eq_ignore_ascii_case(letters))?;
    let grade: u32 = digits.parse().ok()?;
    GRADES.contains(&grade).then_some(Designation {
        letter,
        grade,
        is_hole,
    })
}

/// Every hole designation in table order (deviation-major, grades 1..18).
#[must_use]
pub fn all_hole_designations() -> Vec<String> {
    DEVIATIONS
        .iter()
        .flat_map(|d| GRADES.map(move |g| format!("{d}{g}")))
        .collect()
}

/// Every shaft designation in table order.
#[must_use]
pub fn all_shaft_designations() -> Vec<String> {
    DEVIATIONS
        .iter()
        .flat_map(|d| GRADES.map(move |g| format!("{}{g}", d.to_lowercase())))
        .collect()
}

/// Lower and upper deviation (µm) of a designation in a bucket, `None` when undefined.
fn limits_um(d: Designation, bucket: usize) -> Option<(f64, f64)> {
    let t = it_value_um(d.grade, bucket)?;
    if d.is_hole {
        let f = hole_fundamental(d.letter, d.grade, bucket, t)?;
        if d.letter <= H_INDEX {
            Some((f, f + t))
        } else {
            let delta = delta_um(d.letter, d.grade, bucket);
            Some((f - t + delta, f + delta))
        }
    } else if DEVIATIONS[d.letter] == "JS" {
        Some((-t / 2.0, t / 2.0))
    } else {
        let f = shaft_fundamental(d.letter, d.grade, bucket)?;
        if d.letter <= H_INDEX {
            Some((f - t, f))
        } else {
            Some((f, f + t))
        }
    }
}

fn valid(designation: &str, size_mm: f64, hole: bool) -> Option<(f64, f64)> {
    let d = parse_designation(designation).filter(|d| d.is_hole == hole)?;
    if !size_mm.is_finite() {
        return None;
    }
    limits_um(d, size_bucket(size_mm))
}

/// `isValidHoleTolerance(designation, size)`.
#[must_use]
pub fn is_valid_hole_tolerance(designation: &str, size_mm: f64) -> bool {
    valid(designation, size_mm, true).is_some()
}

/// `isValidShaftTolerance(designation, size)`.
#[must_use]
pub fn is_valid_shaft_tolerance(designation: &str, size_mm: f64) -> bool {
    valid(designation, size_mm, false).is_some()
}

fn limit(designation: &str, size_mm: f64, hole: bool, upper: bool) -> f64 {
    if is_over_max_support_size(size_mm) {
        return 0.0;
    }
    valid(designation, size_mm, hole).map_or(0.0, |(lo, hi)| if upper { hi } else { lo } / 1000.0)
}

/// `getHoleLowerTolerance(designation, size)` (mm).
#[must_use]
pub fn hole_lower_tolerance(designation: &str, size_mm: f64) -> f64 {
    limit(designation, size_mm, true, false)
}

/// `getHoleUpperTolerance(designation, size)` (mm).
#[must_use]
pub fn hole_upper_tolerance(designation: &str, size_mm: f64) -> f64 {
    limit(designation, size_mm, true, true)
}

/// `getShaftLowerTolerance(designation, size)` (mm).
#[must_use]
pub fn shaft_lower_tolerance(designation: &str, size_mm: f64) -> f64 {
    limit(designation, size_mm, false, false)
}

/// `getShaftUpperTolerance(designation, size)` (mm).
#[must_use]
pub fn shaft_upper_tolerance(designation: &str, size_mm: f64) -> f64 {
    limit(designation, size_mm, false, true)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn close(a: f64, b: f64) {
        assert!((a - b).abs() < 1e-4, "{a} vs {b}");
    }

    #[test]
    fn reference_vectors() {
        let cases: [(&str, f64, f64, f64); 14] = [
            ("H7", 10.0, 0.0, 0.015),
            ("h6", 10.0, -0.009, 0.0),
            ("H7", 50.0, 0.0, 0.025),
            ("h6", 50.0, -0.016, 0.0),
            ("H7", 1280.0, 0.0, 0.125),
            ("h6", 1280.0, -0.078, 0.0),
            ("H18", 2400.0, 0.0, 28.0),
            ("h18", 2400.0, -28.0, 0.0),
            ("G6", 387.0, 0.018, 0.054),
            ("h7", 387.0, -0.057, 0.0),
            ("K4", 2400.0, -0.055, 0.0),
            ("f16", 2400.0, -11.13, -0.13),
            ("P6", 48.0, -0.037, -0.021),
            ("p1", 48.0, 0.026, 0.0275),
        ];
        for (d, s, lo, hi) in cases {
            if d.chars().next().unwrap().is_ascii_uppercase() {
                close(hole_lower_tolerance(d, s), lo);
                close(hole_upper_tolerance(d, s), hi);
            } else {
                close(shaft_lower_tolerance(d, s), lo);
                close(shaft_upper_tolerance(d, s), hi);
            }
        }
        assert!(is_valid_shaft_tolerance("k16", 14.0));
        assert!(!is_valid_hole_tolerance("nan", 10.0));
        assert!(is_over_max_support_size(10000.1));
        assert!(!is_over_max_support_size(10000.0));
    }

    #[test]
    fn buckets_and_designations() {
        assert_eq!(size_bucket(0.5), 0);
        assert_eq!(size_bucket(3.0), 1);
        assert_eq!(size_bucket(3.0000005), 1);
        assert_eq!(size_bucket(3.1), 2);
        assert_eq!(size_bucket(20000.0), 51);
        assert_eq!(all_hole_designations().len(), 504);
        assert_eq!(all_shaft_designations().len(), 504);
        assert_eq!(all_hole_designations()[17], "A18");
        assert_eq!(all_shaft_designations()[12 * 18], "js1");
        assert!(parse_designation("Hh7").is_none());
        assert!(parse_designation("H07").is_none());
        assert!(parse_designation("H19").is_none());
    }

    #[test]
    fn common_fits() {
        // H7/g6 at 25 mm, H8/f7 at 40 mm, K7 and N7 at 40 mm, js6 at 18 mm.
        close(shaft_upper_tolerance("g6", 25.0), -0.007);
        close(shaft_lower_tolerance("g6", 25.0), -0.020);
        close(shaft_lower_tolerance("f7", 40.0), -0.050);
        close(hole_upper_tolerance("K7", 40.0), 0.007);
        close(hole_lower_tolerance("K7", 40.0), -0.018);
        close(hole_upper_tolerance("N7", 40.0), -0.008);
        close(hole_lower_tolerance("N7", 40.0), -0.033);
        close(shaft_upper_tolerance("js6", 18.0), 0.0055);
        // Undefined cells.
        assert!(!is_valid_shaft_tolerance("a11", 0.5));
        assert!(!is_valid_hole_tolerance("H14", 0.8));
        assert!(!is_valid_shaft_tolerance("t6", 20.0));
        assert!(!is_valid_shaft_tolerance("j9", 20.0));
        assert_eq!(hole_upper_tolerance("H7", 10000.5), 0.0);
    }
}
