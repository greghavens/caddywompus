//! Land-pattern goal tables: toe, heel and side fillet goals and courtyard
//! excess per lead style and density level (most, nominal, least), plated
//! hole factors, silkscreen, assembly outline, text and fabrication
//! attributes. Lengths are in centimetres unless noted.

/// Fillet goals of one lead style, by density level.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Goals {
    /// Toe fillet goals.
    pub toe: [f64; 3],
    /// Heel fillet goals.
    pub heel: [f64; 3],
    /// Side fillet goals.
    pub side: [f64; 3],
    /// Courtyard excess.
    pub courtyard: [f64; 3],
}

/// Gull-wing leads with pitch above the threshold.
pub const GULLWING_GT: Goals = Goals {
    toe: [0.0550, 0.0350, 0.0150],
    heel: [0.0450, 0.0350, 0.0250],
    side: [0.0050, 0.0030, 0.0010],
    courtyard: [0.0500, 0.0250, 0.0100],
};
/// Gull-wing leads with pitch at or below the threshold.
pub const GULLWING_LTE: Goals = Goals {
    toe: [0.0550, 0.0350, 0.0150],
    heel: [0.0450, 0.0350, 0.0250],
    side: [0.0010, -0.0020, -0.0040],
    courtyard: [0.0500, 0.0250, 0.0100],
};
/// Gull-wing pitch threshold.
pub const GULLWING_PITCH_TH: f64 = 0.0625;

/// No-lead packages.
pub const NOLEAD: Goals = Goals {
    toe: [0.0400, 0.0300, 0.0200],
    heel: [0.0, 0.0, 0.0],
    side: [-0.0040, -0.0040, -0.0040],
    courtyard: [0.0500, 0.0250, 0.0100],
};

/// Chip components at or above the body length threshold.
pub const CHIP_GTE: Goals = Goals {
    toe: [0.0550, 0.0350, 0.0150],
    heel: [0.0, 0.0, 0.0],
    side: [0.0050, 0.0, -0.0050],
    courtyard: [0.0500, 0.0250, 0.0100],
};
/// Chip components below the body length threshold.
pub const CHIP_LT: Goals = Goals {
    toe: [0.0300, 0.0200, 0.0100],
    heel: [0.0, 0.0, 0.0],
    side: [0.0050, 0.0, -0.0050],
    courtyard: [0.0200, 0.0150, 0.0100],
};
/// Chip body length threshold.
pub const CHIP_BODY_LENGTH_TH: f64 = 0.1608;

/// Chip arrays.
pub const CHIPARRAY: Goals = Goals {
    toe: [0.055, 0.045, 0.035],
    heel: [-0.005, -0.007, -0.01],
    side: [-0.005, -0.007, -0.01],
    courtyard: [0.05, 0.025, 0.01],
};

/// Molded bodies (toe and heel goals swapped).
pub const MOLDEDBODY: Goals = Goals {
    toe: [0.0800, 0.0500, 0.0200],
    heel: [0.0250, 0.0150, 0.0070],
    side: [0.0010, -0.0050, -0.0100],
    courtyard: [0.0500, 0.0250, 0.0100],
};

/// Cylindrical end caps.
pub const MELF: Goals = Goals {
    toe: [0.0600, 0.0400, 0.0200],
    heel: [0.0200, 0.0100, 0.0020],
    side: [0.0100, 0.0050, 0.0010],
    courtyard: [0.0500, 0.0250, 0.0100],
};

/// J-lead chip carriers.
pub const PLCC: Goals = Goals {
    toe: [0.0550, 0.0350, 0.0150],
    heel: [0.0100, 0.0, -0.0100],
    side: [0.0050, 0.0030, 0.0010],
    courtyard: [0.0500, 0.0250, 0.0100],
};

/// Small outline flat leads.
pub const SMALLOUTLINEFLATLEAD: Goals = Goals {
    toe: [0.0300, 0.0200, 0.0100],
    heel: [0.0, 0.0, 0.0],
    side: [0.0050, 0.0, -0.0050],
    courtyard: [0.0200, 0.0150, 0.0100],
};

/// Dual flat no-lead periphery goal.
pub const DFN_PERIPHERY: [f64; 3] = [0.005, 0.0, -0.005];
/// Dual flat no-lead courtyard excess.
pub const DFN_COURTYARD: [f64; 3] = [0.05, 0.025, 0.01];

/// Aluminium electrolytic capacitors at or above the height threshold.
pub const ALUMI_ELECTROLYTIC_GTE: Goals = Goals {
    toe: [0.1000, 0.0700, 0.0400],
    heel: [0.0, -0.0050, -0.0100],
    side: [0.0600, 0.0500, 0.0400],
    courtyard: [0.1000, 0.0500, 0.0250],
};
/// Aluminium electrolytic capacitors below the height threshold.
pub const ALUMI_ELECTROLYTIC_LT: Goals = Goals {
    toe: [0.0700, 0.0500, 0.0300],
    heel: [0.0, -0.0100, -0.0200],
    side: [0.0500, 0.0400, 0.0300],
    courtyard: [0.1000, 0.0500, 0.0250],
};
/// Aluminium electrolytic height threshold.
pub const ALUMI_ELECTROLYTIC_BODY_HEIGHT_TH: f64 = 1.0;

/// Corner-concave oscillators.
pub const OSCILLATOR_CORNERCONCAVE: Goals = Goals {
    toe: [0.035, 0.025, 0.015],
    heel: [0.01, 0.0, -0.005],
    side: [0.0, 0.0, 0.0],
    courtyard: [0.05, 0.025, 0.01],
};

/// J-lead oscillators.
pub const OSCILLATOR_JLEAD: Goals = Goals {
    toe: [0.0550, 0.0350, 0.0150],
    heel: [0.0100, 0.0, -0.0100],
    side: [0.0050, 0.0030, 0.0010],
    courtyard: [0.0500, 0.0250, 0.0100],
};

/// L-bend oscillators.
pub const OSCILLATOR_LBEND: Goals = Goals {
    toe: [0.0100, 0.0, -0.0100],
    heel: [0.0550, 0.0350, 0.0150],
    side: [0.0010, -0.0020, -0.0040],
    courtyard: [0.0500, 0.0250, 0.0100],
};

/// Small outline J-leads.
pub const SOJ: Goals = Goals {
    toe: [0.0550, 0.0350, 0.0150],
    heel: [0.0100, 0.0, -0.0100],
    side: [0.0050, 0.0030, 0.0010],
    courtyard: [0.0500, 0.0250, 0.0100],
};

/// Ball-grid land adjustment: nominal ball diameter (µm) → (fraction of the
/// nominal diameter, variation in µm, size increment in µm).
pub type BallTable = &'static [(i64, [f64; 3])];

/// Collapsing balls.
pub const BGA_COLLAPSIBLE_BALLDIA: BallTable = &[
    (150, [-0.15, 20.0, 10.0]),
    (170, [-0.15, 30.0, 50.0]),
    (200, [-0.15, 30.0, 10.0]),
    (250, [-0.2, 0.0, 10.0]),
    (300, [-0.2, 0.0, 50.0]),
    (350, [-0.2, 50.0, 10.0]),
    (400, [-0.2, 50.0, 50.0]),
    (450, [-0.2, 50.0, 50.0]),
    (500, [-0.2, 50.0, 50.0]),
    (550, [-0.25, 100.0, 50.0]),
    (600, [-0.25, 50.0, 50.0]),
    (650, [-0.25, 50.0, 50.0]),
    (750, [-0.25, 50.0, 50.0]),
];
/// Nominal ball diameter ranges (µm) of the collapsing table.
pub const BGA_COLLAPSIBLE_RANGE: &[[i64; 2]] = &[
    [150, 170],
    [170, 200],
    [200, 250],
    [250, 300],
    [300, 350],
    [350, 400],
    [400, 450],
    [450, 500],
    [500, 550],
    [550, 600],
    [600, 650],
    [650, 750],
];

/// Non-collapsing balls.
pub const BGA_NONCOLLAPSIBLE_BALLDIA: BallTable = &[
    (150, [0.05, 30.0, 10.0]),
    (170, [0.05, 30.0, 10.0]),
    (200, [0.05, 30.0, 10.0]),
    (250, [0.1, 50.0, 10.0]),
    (300, [0.1, 50.0, 10.0]),
    (400, [0.1, 50.0, 50.0]),
    (450, [0.1, 50.0, 50.0]),
    (500, [0.1, 50.0, 50.0]),
    (550, [0.15, 50.0, 50.0]),
    (600, [0.15, 50.0, 50.0]),
    (750, [0.15, 50.0, 50.0]),
];
/// Nominal ball diameter ranges (µm) of the non-collapsing table.
pub const BGA_NONCOLLAPSIBLE_RANGE: &[[i64; 2]] = &[
    [150, 170],
    [170, 200],
    [200, 250],
    [250, 300],
    [300, 400],
    [400, 450],
    [450, 500],
    [500, 550],
    [550, 600],
    [600, 750],
];
/// Non-collapsing ball courtyard excess (µm).
pub const BGA_NONCOLLAPSIBLE_COURTYARD: [f64; 3] = [2000.0, 1000.0, 500.0];

/// Plated hole over lead, by density level.
pub const PTH_HOLE_DIAMETER_FACTOR: [f64; 3] = [0.0250, 0.0200, 0.0150];

/// Axial lead diameter thresholds.
pub const AXIAL_THRESHOLDS: [f64; 2] = [0.0800, 0.1200];
/// Axial lead extensions (three densities) and bend radius factor, lead
/// diameter at or below the first threshold.
pub const AXIAL_RANGE1: [f64; 4] = [0.1200, 0.1000, 0.0800, 1.0];
/// Between the thresholds.
pub const AXIAL_RANGE2: [f64; 4] = [0.2200, 0.1800, 0.1500, 1.5];
/// Above the second threshold.
pub const AXIAL_RANGE3: [f64; 4] = [0.2800, 0.2400, 0.2000, 2.0];

/// Oblong pad corner radius, fraction of the smaller pad side.
pub const OBLONG_PAD_CORNER_RADIUS: f64 = 0.5;
/// Rounded pad corner radius limit.
pub const ROUNDED_PAD_CORNER_RADIUS_LIMIT: i64 = 250;

/// Assembly outline stroke width (µm).
pub const ASSEMBLY_STROKE_WIDTH: i64 = 120;

/// Silkscreen body mapping: maximum.
pub const MAP_MAX: &str = "Maximum";
/// Silkscreen body mapping: nominal.
pub const MAP_NOM: &str = "Nominal";
/// Silkscreen body mapping: minimum.
pub const MAP_MIN: &str = "Minimum";
/// Silkscreen stroke width.
pub const SILK_STROKE_WIDTH: f64 = 0.0120;
/// Gap between silkscreen and pad edge.
pub const SILK_CLEARANCE: f64 = 0.0254;
/// Gap between the pin marker dot and the pad edge.
pub const SILK_PIN_MARKER_DOT_CLEARANCE: f64 = 0.0254;
/// Pin marker dot size.
pub const SILK_DOT_PIN_MARKER_SIZE: f64 = 0.0500;
/// Silkscreen corner clip fraction.
pub const SILK_CORNER_CLIP_PERCENTAGE: f64 = 0.25;

/// Corner clip amount (fraction of body height) for no-lead packages.
pub const CORNER_CLIP_AMOUNT: f64 = 0.3;
/// Extended edge tolerance for power packages.
pub const EXTENDED_EDGE_TOL: f64 = 0.0165;

/// Name and value text font.
pub const TEXT_FONT: &str = "proportional";
/// Name and value text size.
pub const TEXT_FONT_SIZE: f64 = 0.1270;
/// Name and value text alignment.
pub const TEXT_ALIGNMENT: &str = "middle";
/// Gap between the footprint and its texts.
pub const TEXT_CLEARANCE: f64 = 0.0635;

/// Minimum annular ring width.
pub const MIN_ANNULAR_RING_WIDTH: f64 = 0.0050;
/// Fabrication allowance, by density level.
pub const FAB_ALLOWANCE: [f64; 3] = [0.0600, 0.0500, 0.0400];
