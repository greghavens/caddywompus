//! The local clearance-hole table (U-HO4/U-HO5), transcribed from the
//! shipped `clearance.json` configuration data (41 records).
//!
//! The product ships its own local table compiled from fastener standards;
//! this is that table, verbatim: record order is the file order, fit triples
//! are (close, normal, loose) — strictly ascending in every row — and `val`
//! is the head dimension as shipped (the countersink angle in degrees for
//! CounterSink records, the counterbore depth otherwise; the reader scales it
//! by the unit factor on query).

/// One clearance record: sizes in ascending normal-fit order, each with its
/// fit triple, head diameter and head value.
#[derive(Clone, Copy, Debug)]
pub struct ClearanceRecord {
    /// The size rows, in file order.
    pub sizes: &'static [ClearanceSize],
}

/// One fastener size: label, fit triple (close, normal, loose), head
/// diameter and head value.
#[derive(Clone, Copy, Debug)]
pub struct ClearanceSize {
    /// The size label (exact-match key; GOST sizes keep their comma).
    pub size: &'static str,
    /// The fit triple: `[close, normal, loose]`, strictly ascending.
    pub fit: [f64; 3],
    /// The head diameter as shipped (the reader scales it by the length factor).
    pub dia: f64,
    /// The head dimension as shipped: the countersink angle in degrees for
    /// CounterSink records, the counterbore depth otherwise.
    pub val: f64,
}

/// One standard family: its clearance fastener types and their records.
#[derive(Clone, Copy, Debug)]
pub struct ClearanceStandard {
    /// The standard key (the API string every lookup expects).
    pub standard: &'static str,
    /// The fastener types of this standard, in file order.
    pub fastener_types: &'static [ClearanceFastenerType],
}

/// One fastener type within a standard.
#[derive(Clone, Copy, Debug)]
pub struct ClearanceFastenerType {
    /// The fastener-type display name (exact-match key; one GOST name carries
    /// a double space before the standard designation).
    pub fastener_type: &'static str,
    /// The head type: `CounterSink` or `CounterBore`.
    pub head_type: &'static str,
    /// The record holding the type's size rows.
    pub record: &'static ClearanceRecord,
}

/// The whole table, in file order.
pub const CLEARANCE_HOLE_DATA: &[ClearanceStandard] = &[
    ClearanceStandard {
        standard: "ANSI Unified Screw Threads",
        fastener_types: &[
            ClearanceFastenerType {
                fastener_type: "Flat Head Machine Screw (82)",
                head_type: "CounterSink",
                record: &ClearanceRecord {
                    sizes: &[
                        ClearanceSize {
                            size: "#0",
                            fit: [0.0635, 0.07, 0.073],
                            dia: 0.119,
                            val: 82.0,
                        },
                        ClearanceSize {
                            size: "#1",
                            fit: [0.076, 0.081, 0.089],
                            dia: 0.146,
                            val: 82.0,
                        },
                        ClearanceSize {
                            size: "#2",
                            fit: [0.089, 0.096, 0.1065],
                            dia: 0.172,
                            val: 82.0,
                        },
                        ClearanceSize {
                            size: "#3",
                            fit: [0.104, 0.11, 0.12],
                            dia: 0.199,
                            val: 82.0,
                        },
                        ClearanceSize {
                            size: "#4",
                            fit: [0.116, 0.1285, 0.136],
                            dia: 0.225,
                            val: 82.0,
                        },
                        ClearanceSize {
                            size: "#5",
                            fit: [0.1285, 0.136, 0.154],
                            dia: 0.252,
                            val: 82.0,
                        },
                        ClearanceSize {
                            size: "#6",
                            fit: [0.144, 0.1495, 0.1695],
                            dia: 0.279,
                            val: 82.0,
                        },
                        ClearanceSize {
                            size: "#8",
                            fit: [0.1695, 0.177, 0.1935],
                            dia: 0.332,
                            val: 82.0,
                        },
                        ClearanceSize {
                            size: "#10",
                            fit: [0.196, 0.201, 0.221],
                            dia: 0.385,
                            val: 82.0,
                        },
                        ClearanceSize {
                            size: "#12",
                            fit: [0.221, 0.228, 0.246],
                            dia: 0.438,
                            val: 82.0,
                        },
                        ClearanceSize {
                            size: "1/4",
                            fit: [0.257, 0.266, 0.2812],
                            dia: 0.507,
                            val: 82.0,
                        },
                        ClearanceSize {
                            size: "5/16",
                            fit: [0.323, 0.332, 0.3437],
                            dia: 0.635,
                            val: 82.0,
                        },
                        ClearanceSize {
                            size: "3/8",
                            fit: [0.386, 0.397, 0.4062],
                            dia: 0.762,
                            val: 82.0,
                        },
                        ClearanceSize {
                            size: "7/16",
                            fit: [0.4531, 0.4687, 0.4844],
                            dia: 0.812,
                            val: 82.0,
                        },
                        ClearanceSize {
                            size: "1/2",
                            fit: [0.5156, 0.5312, 0.5469],
                            dia: 0.875,
                            val: 82.0,
                        },
                        ClearanceSize {
                            size: "9/16",
                            fit: [0.5781, 0.5937, 0.6094],
                            dia: 1.0,
                            val: 82.0,
                        },
                        ClearanceSize {
                            size: "5/8",
                            fit: [0.6406, 0.6562, 0.6719],
                            dia: 1.125,
                            val: 82.0,
                        },
                        ClearanceSize {
                            size: "3/4",
                            fit: [0.7656, 0.7812, 0.7969],
                            dia: 1.375,
                            val: 82.0,
                        },
                    ],
                },
            },
            ClearanceFastenerType {
                fastener_type: "Flat Head Machine Screw (100)",
                head_type: "CounterSink",
                record: &ClearanceRecord {
                    sizes: &[
                        ClearanceSize {
                            size: "#0",
                            fit: [0.0635, 0.07, 0.073],
                            dia: 0.119,
                            val: 100.0,
                        },
                        ClearanceSize {
                            size: "#1",
                            fit: [0.076, 0.081, 0.089],
                            dia: 0.146,
                            val: 100.0,
                        },
                        ClearanceSize {
                            size: "#2",
                            fit: [0.089, 0.096, 0.1065],
                            dia: 0.172,
                            val: 100.0,
                        },
                        ClearanceSize {
                            size: "#3",
                            fit: [0.104, 0.11, 0.12],
                            dia: 0.199,
                            val: 100.0,
                        },
                        ClearanceSize {
                            size: "#4",
                            fit: [0.116, 0.1285, 0.136],
                            dia: 0.225,
                            val: 100.0,
                        },
                        ClearanceSize {
                            size: "#6",
                            fit: [0.144, 0.1495, 0.1695],
                            dia: 0.279,
                            val: 100.0,
                        },
                        ClearanceSize {
                            size: "#8",
                            fit: [0.1695, 0.177, 0.1935],
                            dia: 0.332,
                            val: 100.0,
                        },
                        ClearanceSize {
                            size: "#10",
                            fit: [0.196, 0.201, 0.221],
                            dia: 0.385,
                            val: 100.0,
                        },
                        ClearanceSize {
                            size: "1/4",
                            fit: [0.257, 0.266, 0.2812],
                            dia: 0.507,
                            val: 100.0,
                        },
                        ClearanceSize {
                            size: "5/16",
                            fit: [0.323, 0.332, 0.3437],
                            dia: 0.635,
                            val: 100.0,
                        },
                        ClearanceSize {
                            size: "3/8",
                            fit: [0.386, 0.397, 0.4062],
                            dia: 0.762,
                            val: 100.0,
                        },
                        ClearanceSize {
                            size: "7/16",
                            fit: [0.4531, 0.4687, 0.4844],
                            dia: 0.89,
                            val: 100.0,
                        },
                        ClearanceSize {
                            size: "1/2",
                            fit: [0.5156, 0.5312, 0.5469],
                            dia: 1.017,
                            val: 100.0,
                        },
                        ClearanceSize {
                            size: "9/16",
                            fit: [0.5781, 0.5937, 0.6094],
                            dia: 1.145,
                            val: 100.0,
                        },
                        ClearanceSize {
                            size: "5/8",
                            fit: [0.6406, 0.6562, 0.6719],
                            dia: 1.272,
                            val: 100.0,
                        },
                    ],
                },
            },
            ClearanceFastenerType {
                fastener_type: "Hex Head Bolt",
                head_type: "CounterBore",
                record: &ClearanceRecord {
                    sizes: &[
                        ClearanceSize {
                            size: "1/4",
                            fit: [0.257, 0.266, 0.2812],
                            dia: 0.75,
                            val: 0.188,
                        },
                        ClearanceSize {
                            size: "5/16",
                            fit: [0.323, 0.332, 0.3437],
                            dia: 0.8125,
                            val: 0.235,
                        },
                        ClearanceSize {
                            size: "3/8",
                            fit: [0.386, 0.397, 0.4062],
                            dia: 0.875,
                            val: 0.268,
                        },
                        ClearanceSize {
                            size: "7/16",
                            fit: [0.4531, 0.4687, 0.4844],
                            dia: 1.0,
                            val: 0.316,
                        },
                        ClearanceSize {
                            size: "1/2",
                            fit: [0.5156, 0.5312, 0.5469],
                            dia: 1.125,
                            val: 0.364,
                        },
                        ClearanceSize {
                            size: "5/8",
                            fit: [0.6406, 0.6562, 0.6719],
                            dia: 1.375,
                            val: 0.444,
                        },
                        ClearanceSize {
                            size: "3/4",
                            fit: [0.7656, 0.7812, 0.7969],
                            dia: 1.625,
                            val: 0.524,
                        },
                        ClearanceSize {
                            size: "7/8",
                            fit: [0.8906, 0.9062, 0.9219],
                            dia: 2.0,
                            val: 0.604,
                        },
                        ClearanceSize {
                            size: "1",
                            fit: [1.0156, 1.0312, 1.0469],
                            dia: 2.25,
                            val: 0.7,
                        },
                        ClearanceSize {
                            size: "1-1/8",
                            fit: [1.1406, 1.1562, 1.1719],
                            dia: 2.531,
                            val: 0.78,
                        },
                        ClearanceSize {
                            size: "1-1/4",
                            fit: [1.2656, 1.2812, 1.2969],
                            dia: 2.8125,
                            val: 0.876,
                        },
                        ClearanceSize {
                            size: "1-3/8",
                            fit: [1.3906, 1.4062, 1.4219],
                            dia: 3.094,
                            val: 0.94,
                        },
                        ClearanceSize {
                            size: "1-1/2",
                            fit: [1.5156, 1.5312, 1.5469],
                            dia: 3.375,
                            val: 1.036,
                        },
                        ClearanceSize {
                            size: "1-3/4",
                            fit: [1.7656, 1.7812, 1.7969],
                            dia: 3.938,
                            val: 1.196,
                        },
                        ClearanceSize {
                            size: "2",
                            fit: [2.0156, 2.0312, 2.0469],
                            dia: 4.5,
                            val: 1.388,
                        },
                        ClearanceSize {
                            size: "2-1/4",
                            fit: [2.2656, 2.2812, 2.2969],
                            dia: 5.063,
                            val: 1.548,
                        },
                        ClearanceSize {
                            size: "2-1/2",
                            fit: [2.5156, 2.5312, 2.5469],
                            dia: 5.625,
                            val: 1.708,
                        },
                        ClearanceSize {
                            size: "2-3/4",
                            fit: [2.7656, 2.7812, 2.7969],
                            dia: 6.188,
                            val: 1.869,
                        },
                        ClearanceSize {
                            size: "3",
                            fit: [3.0156, 3.0312, 3.0469],
                            dia: 6.75,
                            val: 2.06,
                        },
                        ClearanceSize {
                            size: "3-1/4",
                            fit: [3.2656, 3.2812, 3.2969],
                            dia: 7.312,
                            val: 2.251,
                        },
                        ClearanceSize {
                            size: "3-1/2",
                            fit: [3.5156, 3.5312, 3.5469],
                            dia: 7.875,
                            val: 2.38,
                        },
                        ClearanceSize {
                            size: "3-3/4",
                            fit: [3.7656, 3.7812, 3.7969],
                            dia: 8.438,
                            val: 2.572,
                        },
                        ClearanceSize {
                            size: "4",
                            fit: [4.0156, 4.0312, 4.0469],
                            dia: 9.0,
                            val: 2.764,
                        },
                    ],
                },
            },
            ClearanceFastenerType {
                fastener_type: "Hex Machine Screw",
                head_type: "CounterBore",
                record: &ClearanceRecord {
                    sizes: &[
                        ClearanceSize {
                            size: "#1",
                            fit: [0.076, 0.081, 0.089],
                            dia: 0.25,
                            val: 0.044,
                        },
                        ClearanceSize {
                            size: "#2",
                            fit: [0.089, 0.096, 0.1065],
                            dia: 0.25,
                            val: 0.05,
                        },
                        ClearanceSize {
                            size: "#3",
                            fit: [0.104, 0.11, 0.12],
                            dia: 0.375,
                            val: 0.055,
                        },
                        ClearanceSize {
                            size: "#4",
                            fit: [0.116, 0.1285, 0.136],
                            dia: 0.375,
                            val: 0.06,
                        },
                        ClearanceSize {
                            size: "#5",
                            fit: [0.1285, 0.136, 0.154],
                            dia: 0.375,
                            val: 0.07,
                        },
                        ClearanceSize {
                            size: "#6",
                            fit: [0.144, 0.1495, 0.1695],
                            dia: 0.5,
                            val: 0.093,
                        },
                        ClearanceSize {
                            size: "#8",
                            fit: [0.1695, 0.177, 0.1935],
                            dia: 0.5,
                            val: 0.11,
                        },
                        ClearanceSize {
                            size: "#10",
                            fit: [0.196, 0.201, 0.221],
                            dia: 0.5625,
                            val: 0.12,
                        },
                        ClearanceSize {
                            size: "#12",
                            fit: [0.221, 0.228, 0.246],
                            dia: 0.5625,
                            val: 0.155,
                        },
                        ClearanceSize {
                            size: "1/4",
                            fit: [0.257, 0.266, 0.2812],
                            dia: 0.625,
                            val: 0.19,
                        },
                        ClearanceSize {
                            size: "5/16",
                            fit: [0.323, 0.332, 0.3437],
                            dia: 0.8125,
                            val: 0.23,
                        },
                        ClearanceSize {
                            size: "3/8",
                            fit: [0.386, 0.397, 0.4062],
                            dia: 0.875,
                            val: 0.295,
                        },
                    ],
                },
            },
            ClearanceFastenerType {
                fastener_type: "Oval Head Machine Screw",
                head_type: "CounterSink",
                record: &ClearanceRecord {
                    sizes: &[
                        ClearanceSize {
                            size: "#0",
                            fit: [0.0635, 0.07, 0.073],
                            dia: 0.119,
                            val: 82.0,
                        },
                        ClearanceSize {
                            size: "#1",
                            fit: [0.076, 0.081, 0.089],
                            dia: 0.146,
                            val: 82.0,
                        },
                        ClearanceSize {
                            size: "#2",
                            fit: [0.089, 0.096, 0.1065],
                            dia: 0.172,
                            val: 82.0,
                        },
                        ClearanceSize {
                            size: "#3",
                            fit: [0.104, 0.11, 0.12],
                            dia: 0.199,
                            val: 82.0,
                        },
                        ClearanceSize {
                            size: "#4",
                            fit: [0.116, 0.1285, 0.136],
                            dia: 0.225,
                            val: 82.0,
                        },
                        ClearanceSize {
                            size: "#5",
                            fit: [0.1285, 0.136, 0.154],
                            dia: 0.252,
                            val: 82.0,
                        },
                        ClearanceSize {
                            size: "#6",
                            fit: [0.144, 0.1495, 0.1695],
                            dia: 0.279,
                            val: 82.0,
                        },
                        ClearanceSize {
                            size: "#8",
                            fit: [0.1695, 0.177, 0.1935],
                            dia: 0.332,
                            val: 82.0,
                        },
                        ClearanceSize {
                            size: "#10",
                            fit: [0.196, 0.201, 0.221],
                            dia: 0.385,
                            val: 82.0,
                        },
                        ClearanceSize {
                            size: "#12",
                            fit: [0.221, 0.228, 0.246],
                            dia: 0.438,
                            val: 82.0,
                        },
                        ClearanceSize {
                            size: "1/4",
                            fit: [0.257, 0.266, 0.2812],
                            dia: 0.507,
                            val: 82.0,
                        },
                        ClearanceSize {
                            size: "5/16",
                            fit: [0.323, 0.332, 0.3437],
                            dia: 0.635,
                            val: 82.0,
                        },
                        ClearanceSize {
                            size: "3/8",
                            fit: [0.386, 0.397, 0.4062],
                            dia: 0.762,
                            val: 82.0,
                        },
                        ClearanceSize {
                            size: "7/16",
                            fit: [0.4531, 0.4687, 0.4844],
                            dia: 0.812,
                            val: 82.0,
                        },
                        ClearanceSize {
                            size: "1/2",
                            fit: [0.5156, 0.5312, 0.5469],
                            dia: 0.875,
                            val: 82.0,
                        },
                        ClearanceSize {
                            size: "9/16",
                            fit: [0.5781, 0.5937, 0.6094],
                            dia: 1.0,
                            val: 82.0,
                        },
                        ClearanceSize {
                            size: "5/8",
                            fit: [0.6406, 0.6562, 0.6719],
                            dia: 1.125,
                            val: 82.0,
                        },
                        ClearanceSize {
                            size: "3/4",
                            fit: [0.7656, 0.7812, 0.7969],
                            dia: 1.375,
                            val: 82.0,
                        },
                    ],
                },
            },
            ClearanceFastenerType {
                fastener_type: "Socket Head Cap Screw",
                head_type: "CounterBore",
                record: &ClearanceRecord {
                    sizes: &[
                        ClearanceSize {
                            size: "#0",
                            fit: [0.0635, 0.07, 0.073],
                            dia: 0.125,
                            val: 0.06,
                        },
                        ClearanceSize {
                            size: "#1",
                            fit: [0.076, 0.081, 0.089],
                            dia: 0.1563,
                            val: 0.073,
                        },
                        ClearanceSize {
                            size: "#2",
                            fit: [0.089, 0.096, 0.1065],
                            dia: 0.1875,
                            val: 0.086,
                        },
                        ClearanceSize {
                            size: "#3",
                            fit: [0.104, 0.11, 0.12],
                            dia: 0.2031,
                            val: 0.099,
                        },
                        ClearanceSize {
                            size: "#4",
                            fit: [0.116, 0.1285, 0.136],
                            dia: 0.2188,
                            val: 0.112,
                        },
                        ClearanceSize {
                            size: "#5",
                            fit: [0.1285, 0.136, 0.154],
                            dia: 0.25,
                            val: 0.125,
                        },
                        ClearanceSize {
                            size: "#6",
                            fit: [0.144, 0.1495, 0.1695],
                            dia: 0.2813,
                            val: 0.138,
                        },
                        ClearanceSize {
                            size: "#8",
                            fit: [0.1695, 0.177, 0.1935],
                            dia: 0.3125,
                            val: 0.164,
                        },
                        ClearanceSize {
                            size: "#10",
                            fit: [0.196, 0.201, 0.221],
                            dia: 0.375,
                            val: 0.19,
                        },
                        ClearanceSize {
                            size: "1/4",
                            fit: [0.257, 0.266, 0.2812],
                            dia: 0.4375,
                            val: 0.25,
                        },
                        ClearanceSize {
                            size: "5/16",
                            fit: [0.323, 0.332, 0.3437],
                            dia: 0.5313,
                            val: 0.3125,
                        },
                        ClearanceSize {
                            size: "3/8",
                            fit: [0.386, 0.397, 0.4062],
                            dia: 0.625,
                            val: 0.375,
                        },
                        ClearanceSize {
                            size: "7/16",
                            fit: [0.4531, 0.4687, 0.4844],
                            dia: 0.7188,
                            val: 0.4375,
                        },
                        ClearanceSize {
                            size: "1/2",
                            fit: [0.5156, 0.5312, 0.5469],
                            dia: 0.8125,
                            val: 0.5,
                        },
                        ClearanceSize {
                            size: "5/8",
                            fit: [0.6406, 0.6562, 0.6719],
                            dia: 1.0,
                            val: 0.625,
                        },
                        ClearanceSize {
                            size: "3/4",
                            fit: [0.7656, 0.7812, 0.7969],
                            dia: 1.1875,
                            val: 0.75,
                        },
                        ClearanceSize {
                            size: "7/8",
                            fit: [0.8906, 0.9062, 0.9219],
                            dia: 1.375,
                            val: 0.875,
                        },
                        ClearanceSize {
                            size: "1",
                            fit: [1.0156, 1.0312, 1.0469],
                            dia: 1.625,
                            val: 1.0,
                        },
                        ClearanceSize {
                            size: "1-1/8",
                            fit: [1.1406, 1.1562, 1.1719],
                            dia: 1.8125,
                            val: 1.125,
                        },
                        ClearanceSize {
                            size: "1-1/4",
                            fit: [1.2656, 1.2812, 1.2969],
                            dia: 2.0,
                            val: 1.25,
                        },
                        ClearanceSize {
                            size: "1-3/8",
                            fit: [1.3906, 1.4062, 1.4219],
                            dia: 2.1875,
                            val: 1.375,
                        },
                        ClearanceSize {
                            size: "1-1/2",
                            fit: [1.5156, 1.5312, 1.5469],
                            dia: 2.375,
                            val: 1.5,
                        },
                        ClearanceSize {
                            size: "1-3/4",
                            fit: [1.7656, 1.7812, 1.7969],
                            dia: 2.75,
                            val: 1.75,
                        },
                        ClearanceSize {
                            size: "2",
                            fit: [2.0156, 2.0312, 2.0469],
                            dia: 3.125,
                            val: 2.0,
                        },
                        ClearanceSize {
                            size: "2-1/4",
                            fit: [2.2656, 2.2812, 2.2969],
                            dia: 3.5,
                            val: 2.25,
                        },
                        ClearanceSize {
                            size: "2-1/2",
                            fit: [2.5156, 2.5312, 2.5469],
                            dia: 3.875,
                            val: 2.5,
                        },
                        ClearanceSize {
                            size: "2-3/4",
                            fit: [2.7656, 2.7812, 2.7969],
                            dia: 4.25,
                            val: 2.75,
                        },
                        ClearanceSize {
                            size: "3",
                            fit: [3.0156, 3.0312, 3.0469],
                            dia: 4.625,
                            val: 3.0,
                        },
                        ClearanceSize {
                            size: "3-1/2",
                            fit: [3.5156, 3.5312, 3.5469],
                            dia: 5.375,
                            val: 3.5,
                        },
                        ClearanceSize {
                            size: "3-1/4",
                            fit: [3.2656, 3.2812, 3.2969],
                            dia: 5.0,
                            val: 3.25,
                        },
                        ClearanceSize {
                            size: "3-3/4",
                            fit: [3.7656, 3.7812, 3.7969],
                            dia: 5.75,
                            val: 3.75,
                        },
                        ClearanceSize {
                            size: "4",
                            fit: [4.0156, 4.0312, 4.0469],
                            dia: 6.125,
                            val: 4.0,
                        },
                    ],
                },
            },
        ],
    },
    ClearanceStandard {
        standard: "ANSI Metric M Profile",
        fastener_types: &[
            ClearanceFastenerType {
                fastener_type: "Flat Head Machine Screw",
                head_type: "CounterSink",
                record: &ClearanceRecord {
                    sizes: &[
                        ClearanceSize {
                            size: "M2",
                            fit: [2.2, 2.4, 2.6],
                            dia: 4.4,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M2.5",
                            fit: [2.7, 2.9, 3.1],
                            dia: 5.5,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M3",
                            fit: [3.2, 3.4, 3.6],
                            dia: 6.3,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M3.5",
                            fit: [3.7, 3.9, 4.2],
                            dia: 8.2,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M4",
                            fit: [4.3, 4.5, 4.8],
                            dia: 9.4,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M5",
                            fit: [5.3, 5.5, 5.8],
                            dia: 10.4,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M6",
                            fit: [6.4, 6.6, 7.0],
                            dia: 12.6,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M8",
                            fit: [8.4, 9.0, 10.0],
                            dia: 17.3,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M10",
                            fit: [10.5, 11.0, 12.0],
                            dia: 20.0,
                            val: 90.0,
                        },
                    ],
                },
            },
            ClearanceFastenerType {
                fastener_type: "Hex Head Bolt",
                head_type: "CounterBore",
                record: &ClearanceRecord {
                    sizes: &[
                        ClearanceSize {
                            size: "M5",
                            fit: [5.3, 5.5, 5.8],
                            dia: 12.24,
                            val: 3.58,
                        },
                        ClearanceSize {
                            size: "M6",
                            fit: [6.4, 6.6, 7.0],
                            dia: 14.55,
                            val: 4.38,
                        },
                        ClearanceSize {
                            size: "M8",
                            fit: [8.4, 9.0, 10.0],
                            dia: 18.01,
                            val: 5.68,
                        },
                        ClearanceSize {
                            size: "M10",
                            fit: [10.5, 11.0, 12.0],
                            dia: 21.48,
                            val: 6.85,
                        },
                        ClearanceSize {
                            size: "M12",
                            fit: [13.0, 14.0, 15.0],
                            dia: 23.78,
                            val: 7.95,
                        },
                        ClearanceSize {
                            size: "M14",
                            fit: [15.0, 16.0, 17.0],
                            dia: 27.25,
                            val: 9.25,
                        },
                        ClearanceSize {
                            size: "M16",
                            fit: [17.0, 18.0, 19.0],
                            dia: 30.71,
                            val: 10.75,
                        },
                        ClearanceSize {
                            size: "M20",
                            fit: [21.0, 22.0, 24.0],
                            dia: 37.64,
                            val: 13.4,
                        },
                        ClearanceSize {
                            size: "M24",
                            fit: [25.0, 26.0, 28.0],
                            dia: 44.57,
                            val: 15.9,
                        },
                        ClearanceSize {
                            size: "M30",
                            fit: [31.0, 33.0, 35.0],
                            dia: 56.12,
                            val: 19.75,
                        },
                        ClearanceSize {
                            size: "M36",
                            fit: [37.0, 39.0, 42.0],
                            dia: 66.51,
                            val: 23.55,
                        },
                        ClearanceSize {
                            size: "M42",
                            fit: [43.0, 45.0, 48.0],
                            dia: 78.06,
                            val: 27.05,
                        },
                        ClearanceSize {
                            size: "M48",
                            fit: [50.0, 52.0, 56.0],
                            dia: 89.6,
                            val: 31.07,
                        },
                        ClearanceSize {
                            size: "M56",
                            fit: [58.0, 62.0, 66.0],
                            dia: 101.15,
                            val: 36.2,
                        },
                        ClearanceSize {
                            size: "M64",
                            fit: [66.0, 70.0, 74.0],
                            dia: 112.7,
                            val: 41.32,
                        },
                        ClearanceSize {
                            size: "M72",
                            fit: [74.0, 78.0, 82.0],
                            dia: 157.2,
                            val: 46.45,
                        },
                        ClearanceSize {
                            size: "M80",
                            fit: [82.0, 86.0, 91.0],
                            dia: 171.5,
                            val: 51.58,
                        },
                        ClearanceSize {
                            size: "M90",
                            fit: [93.0, 96.0, 101.0],
                            dia: 194.0,
                            val: 57.74,
                        },
                        ClearanceSize {
                            size: "M100",
                            fit: [104.0, 107.0, 112.0],
                            dia: 215.0,
                            val: 63.9,
                        },
                    ],
                },
            },
            ClearanceFastenerType {
                fastener_type: "Hex Head Cap Screw",
                head_type: "CounterBore",
                record: &ClearanceRecord {
                    sizes: &[
                        ClearanceSize {
                            size: "M5",
                            fit: [5.3, 5.5, 5.8],
                            dia: 12.24,
                            val: 3.65,
                        },
                        ClearanceSize {
                            size: "M6",
                            fit: [6.4, 6.6, 7.0],
                            dia: 14.55,
                            val: 4.15,
                        },
                        ClearanceSize {
                            size: "M8",
                            fit: [8.4, 9.0, 10.0],
                            dia: 18.01,
                            val: 5.5,
                        },
                        ClearanceSize {
                            size: "M10",
                            fit: [10.5, 11.0, 12.0],
                            dia: 21.48,
                            val: 6.63,
                        },
                        ClearanceSize {
                            size: "M12",
                            fit: [13.0, 14.0, 15.0],
                            dia: 23.78,
                            val: 7.76,
                        },
                        ClearanceSize {
                            size: "M14",
                            fit: [15.0, 16.0, 17.0],
                            dia: 27.25,
                            val: 9.09,
                        },
                        ClearanceSize {
                            size: "M16",
                            fit: [17.0, 18.0, 19.0],
                            dia: 30.71,
                            val: 10.32,
                        },
                        ClearanceSize {
                            size: "M20",
                            fit: [21.0, 22.0, 24.0],
                            dia: 37.64,
                            val: 12.88,
                        },
                        ClearanceSize {
                            size: "M24",
                            fit: [25.0, 26.0, 28.0],
                            dia: 44.57,
                            val: 15.44,
                        },
                        ClearanceSize {
                            size: "M30",
                            fit: [31.0, 33.0, 35.0],
                            dia: 56.12,
                            val: 19.48,
                        },
                        ClearanceSize {
                            size: "M36",
                            fit: [37.0, 39.0, 42.0],
                            dia: 66.51,
                            val: 23.38,
                        },
                        ClearanceSize {
                            size: "M42",
                            fit: [43.0, 45.0, 48.0],
                            dia: 78.06,
                            val: 26.97,
                        },
                        ClearanceSize {
                            size: "M48",
                            fit: [50.0, 52.0, 56.0],
                            dia: 89.6,
                            val: 31.07,
                        },
                        ClearanceSize {
                            size: "M56",
                            fit: [58.0, 62.0, 66.0],
                            dia: 101.15,
                            val: 36.2,
                        },
                        ClearanceSize {
                            size: "M64",
                            fit: [66.0, 70.0, 74.0],
                            dia: 112.7,
                            val: 41.32,
                        },
                        ClearanceSize {
                            size: "M72",
                            fit: [74.0, 78.0, 82.0],
                            dia: 157.2,
                            val: 46.45,
                        },
                        ClearanceSize {
                            size: "M80",
                            fit: [82.0, 86.0, 91.0],
                            dia: 171.5,
                            val: 51.58,
                        },
                        ClearanceSize {
                            size: "M90",
                            fit: [93.0, 96.0, 101.0],
                            dia: 194.0,
                            val: 57.74,
                        },
                        ClearanceSize {
                            size: "M100",
                            fit: [104.0, 107.0, 112.0],
                            dia: 215.0,
                            val: 63.9,
                        },
                    ],
                },
            },
            ClearanceFastenerType {
                fastener_type: "Hex Head Machine Screw",
                head_type: "CounterBore",
                record: &ClearanceRecord {
                    sizes: &[
                        ClearanceSize {
                            size: "M2",
                            fit: [2.2, 2.4, 2.6],
                            dia: 6.38,
                            val: 1.6,
                        },
                        ClearanceSize {
                            size: "M2.5",
                            fit: [2.7, 2.9, 3.1],
                            dia: 7.28,
                            val: 2.1,
                        },
                        ClearanceSize {
                            size: "M3",
                            fit: [3.2, 3.4, 3.6],
                            dia: 8.4,
                            val: 2.3,
                        },
                        ClearanceSize {
                            size: "M3.5",
                            fit: [3.7, 3.9, 4.2],
                            dia: 8.96,
                            val: 2.6,
                        },
                        ClearanceSize {
                            size: "M4",
                            fit: [4.3, 4.5, 4.8],
                            dia: 10.59,
                            val: 3.0,
                        },
                        ClearanceSize {
                            size: "M5",
                            fit: [5.3, 5.5, 5.8],
                            dia: 11.71,
                            val: 3.8,
                        },
                        ClearanceSize {
                            size: "M6",
                            fit: [6.4, 6.6, 7.0],
                            dia: 13.95,
                            val: 4.7,
                        },
                        ClearanceSize {
                            size: "M8",
                            fit: [8.4, 9.0, 10.0],
                            dia: 17.26,
                            val: 6.0,
                        },
                        ClearanceSize {
                            size: "M10",
                            fit: [10.5, 11.0, 12.0],
                            dia: 20.62,
                            val: 7.5,
                        },
                        ClearanceSize {
                            size: "M12",
                            fit: [13.0, 14.0, 15.0],
                            dia: 22.86,
                            val: 9.0,
                        },
                    ],
                },
            },
            ClearanceFastenerType {
                fastener_type: "Oval Head Machine Screw",
                head_type: "CounterSink",
                record: &ClearanceRecord {
                    sizes: &[
                        ClearanceSize {
                            size: "M2",
                            fit: [2.2, 2.4, 2.6],
                            dia: 4.4,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M2.5",
                            fit: [2.7, 2.9, 3.1],
                            dia: 5.5,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M3",
                            fit: [3.2, 3.4, 3.6],
                            dia: 6.3,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M3.5",
                            fit: [3.7, 3.9, 4.2],
                            dia: 8.2,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M4",
                            fit: [4.3, 4.5, 4.8],
                            dia: 9.4,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M5",
                            fit: [5.3, 5.5, 5.8],
                            dia: 10.4,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M6",
                            fit: [6.4, 6.6, 7.0],
                            dia: 12.6,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M8",
                            fit: [8.4, 9.0, 10.0],
                            dia: 17.3,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M10",
                            fit: [10.5, 11.0, 12.0],
                            dia: 20.0,
                            val: 90.0,
                        },
                    ],
                },
            },
            ClearanceFastenerType {
                fastener_type: "Socket Head Cap Screw",
                head_type: "CounterBore",
                record: &ClearanceRecord {
                    sizes: &[
                        ClearanceSize {
                            size: "M1.6",
                            fit: [1.7, 1.8, 2.0],
                            dia: 3.5,
                            val: 1.6,
                        },
                        ClearanceSize {
                            size: "M2",
                            fit: [2.2, 2.4, 2.6],
                            dia: 4.4,
                            val: 2.0,
                        },
                        ClearanceSize {
                            size: "M2.5",
                            fit: [2.7, 2.9, 3.1],
                            dia: 5.5,
                            val: 2.5,
                        },
                        ClearanceSize {
                            size: "M3",
                            fit: [3.2, 3.4, 3.6],
                            dia: 6.5,
                            val: 3.0,
                        },
                        ClearanceSize {
                            size: "M4",
                            fit: [4.3, 4.5, 4.8],
                            dia: 8.0,
                            val: 4.0,
                        },
                        ClearanceSize {
                            size: "M5",
                            fit: [5.3, 5.5, 5.8],
                            dia: 10.0,
                            val: 5.0,
                        },
                        ClearanceSize {
                            size: "M6",
                            fit: [6.4, 6.6, 7.0],
                            dia: 11.0,
                            val: 6.0,
                        },
                        ClearanceSize {
                            size: "M8",
                            fit: [8.4, 9.0, 10.0],
                            dia: 15.0,
                            val: 8.0,
                        },
                        ClearanceSize {
                            size: "M10",
                            fit: [10.5, 11.0, 12.0],
                            dia: 18.0,
                            val: 10.0,
                        },
                        ClearanceSize {
                            size: "M12",
                            fit: [13.0, 14.0, 15.0],
                            dia: 20.0,
                            val: 12.0,
                        },
                        ClearanceSize {
                            size: "M16",
                            fit: [17.0, 18.0, 19.0],
                            dia: 26.0,
                            val: 16.0,
                        },
                        ClearanceSize {
                            size: "M20",
                            fit: [21.0, 22.0, 24.0],
                            dia: 33.0,
                            val: 20.0,
                        },
                        ClearanceSize {
                            size: "M24",
                            fit: [25.0, 26.0, 28.0],
                            dia: 40.0,
                            val: 24.0,
                        },
                        ClearanceSize {
                            size: "M30",
                            fit: [31.0, 33.0, 35.0],
                            dia: 50.0,
                            val: 30.0,
                        },
                        ClearanceSize {
                            size: "M36",
                            fit: [37.0, 39.0, 42.0],
                            dia: 60.0,
                            val: 36.0,
                        },
                        ClearanceSize {
                            size: "M42",
                            fit: [43.0, 45.0, 48.0],
                            dia: 68.0,
                            val: 42.0,
                        },
                        ClearanceSize {
                            size: "M48",
                            fit: [50.0, 52.0, 56.0],
                            dia: 77.0,
                            val: 48.0,
                        },
                    ],
                },
            },
        ],
    },
    ClearanceStandard {
        standard: "DIN",
        fastener_types: &[
            ClearanceFastenerType {
                fastener_type: "Countersunk Flat Head Screw DIN EN ISO 2009",
                head_type: "CounterSink",
                record: &ClearanceRecord {
                    sizes: &[
                        ClearanceSize {
                            size: "M1.6",
                            fit: [1.7, 1.8, 2.0],
                            dia: 3.6,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M2",
                            fit: [2.2, 2.4, 2.6],
                            dia: 4.4,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M2.5",
                            fit: [2.7, 2.9, 3.1],
                            dia: 5.5,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M3",
                            fit: [3.2, 3.4, 3.6],
                            dia: 6.3,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M4",
                            fit: [4.3, 4.5, 4.8],
                            dia: 9.4,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M5",
                            fit: [5.3, 5.5, 5.8],
                            dia: 10.4,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M6",
                            fit: [6.4, 6.6, 7.0],
                            dia: 12.6,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M8",
                            fit: [8.4, 9.0, 10.0],
                            dia: 17.3,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M10",
                            fit: [10.5, 11.0, 12.0],
                            dia: 20.0,
                            val: 90.0,
                        },
                    ],
                },
            },
            ClearanceFastenerType {
                fastener_type: "Countersunk Raised Head Screw ISO 2010",
                head_type: "CounterSink",
                record: &ClearanceRecord {
                    sizes: &[
                        ClearanceSize {
                            size: "M1.6",
                            fit: [1.7, 1.8, 2.0],
                            dia: 3.6,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M2",
                            fit: [2.2, 2.4, 2.6],
                            dia: 4.4,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M2.5",
                            fit: [2.7, 2.9, 3.1],
                            dia: 5.5,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M3",
                            fit: [3.2, 3.4, 3.6],
                            dia: 6.3,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M4",
                            fit: [4.3, 4.5, 4.8],
                            dia: 9.4,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M5",
                            fit: [5.3, 5.5, 5.8],
                            dia: 10.4,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M6",
                            fit: [6.4, 6.6, 7.0],
                            dia: 12.6,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M8",
                            fit: [8.4, 9.0, 10.0],
                            dia: 17.3,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M10",
                            fit: [10.5, 11.0, 12.0],
                            dia: 20.0,
                            val: 90.0,
                        },
                    ],
                },
            },
            ClearanceFastenerType {
                fastener_type: "Hex Head Cap Screw DIN EN ISO 4017",
                head_type: "CounterBore",
                record: &ClearanceRecord {
                    sizes: &[
                        ClearanceSize {
                            size: "M3",
                            fit: [3.2, 3.4, 3.6],
                            dia: 11.0,
                            val: 2.6,
                        },
                        ClearanceSize {
                            size: "M4",
                            fit: [4.3, 4.5, 4.8],
                            dia: 13.0,
                            val: 3.4,
                        },
                        ClearanceSize {
                            size: "M5",
                            fit: [5.3, 5.5, 5.8],
                            dia: 15.0,
                            val: 4.3,
                        },
                        ClearanceSize {
                            size: "M6",
                            fit: [6.4, 6.6, 7.0],
                            dia: 18.0,
                            val: 4.8,
                        },
                        ClearanceSize {
                            size: "M8",
                            fit: [8.4, 9.0, 10.0],
                            dia: 24.0,
                            val: 6.3,
                        },
                        ClearanceSize {
                            size: "M10",
                            fit: [10.5, 11.0, 12.0],
                            dia: 28.0,
                            val: 7.5,
                        },
                        ClearanceSize {
                            size: "M12",
                            fit: [13.0, 13.5, 14.5],
                            dia: 33.0,
                            val: 8.6,
                        },
                        ClearanceSize {
                            size: "M14",
                            fit: [15.0, 15.5, 16.5],
                            dia: 36.0,
                            val: 10.0,
                        },
                        ClearanceSize {
                            size: "M16",
                            fit: [17.0, 17.5, 18.5],
                            dia: 40.0,
                            val: 11.5,
                        },
                        ClearanceSize {
                            size: "M18",
                            fit: [19.0, 20.0, 21.0],
                            dia: 43.0,
                            val: 13.5,
                        },
                        ClearanceSize {
                            size: "M20",
                            fit: [21.0, 22.0, 24.0],
                            dia: 46.0,
                            val: 14.0,
                        },
                        ClearanceSize {
                            size: "M22",
                            fit: [23.0, 24.0, 26.0],
                            dia: 50.0,
                            val: 15.5,
                        },
                        ClearanceSize {
                            size: "M24",
                            fit: [25.0, 26.0, 28.0],
                            dia: 58.0,
                            val: 17.0,
                        },
                        ClearanceSize {
                            size: "M27",
                            fit: [28.0, 30.0, 32.0],
                            dia: 61.0,
                            val: 18.5,
                        },
                        ClearanceSize {
                            size: "M30",
                            fit: [31.0, 33.0, 35.0],
                            dia: 73.0,
                            val: 21.0,
                        },
                        ClearanceSize {
                            size: "M33",
                            fit: [34.0, 36.0, 38.0],
                            dia: 76.0,
                            val: 23.0,
                        },
                        ClearanceSize {
                            size: "M36",
                            fit: [37.0, 39.0, 42.0],
                            dia: 82.0,
                            val: 25.0,
                        },
                        ClearanceSize {
                            size: "M42",
                            fit: [43.0, 45.0, 48.0],
                            dia: 98.0,
                            val: 28.0,
                        },
                        ClearanceSize {
                            size: "M48",
                            fit: [50.0, 52.0, 56.0],
                            dia: 112.0,
                            val: 32.0,
                        },
                        ClearanceSize {
                            size: "M56",
                            fit: [58.0, 62.0, 66.0],
                            dia: 125.0,
                            val: 38.0,
                        },
                        ClearanceSize {
                            size: "M64",
                            fit: [66.0, 70.0, 74.0],
                            dia: 140.0,
                            val: 43.0,
                        },
                    ],
                },
            },
            ClearanceFastenerType {
                fastener_type: "Hex Head Cap Screw DIN EN ISO 4014 (Spotface)",
                head_type: "CounterBore",
                record: &ClearanceRecord {
                    sizes: &[
                        ClearanceSize {
                            size: "M3",
                            fit: [3.2, 3.4, 3.6],
                            dia: 11.0,
                            val: 1.0,
                        },
                        ClearanceSize {
                            size: "M4",
                            fit: [4.3, 4.5, 4.8],
                            dia: 13.0,
                            val: 1.0,
                        },
                        ClearanceSize {
                            size: "M5",
                            fit: [5.3, 5.5, 5.8],
                            dia: 15.0,
                            val: 1.0,
                        },
                        ClearanceSize {
                            size: "M6",
                            fit: [6.4, 6.6, 7.0],
                            dia: 18.0,
                            val: 1.0,
                        },
                        ClearanceSize {
                            size: "M8",
                            fit: [8.4, 9.0, 10.0],
                            dia: 24.0,
                            val: 1.0,
                        },
                        ClearanceSize {
                            size: "M10",
                            fit: [10.5, 11.0, 12.0],
                            dia: 28.0,
                            val: 1.0,
                        },
                        ClearanceSize {
                            size: "M12",
                            fit: [13.0, 13.5, 14.5],
                            dia: 33.0,
                            val: 1.0,
                        },
                        ClearanceSize {
                            size: "M16",
                            fit: [17.0, 17.5, 18.5],
                            dia: 40.0,
                            val: 1.0,
                        },
                        ClearanceSize {
                            size: "M20",
                            fit: [21.0, 22.0, 24.0],
                            dia: 46.0,
                            val: 1.0,
                        },
                        ClearanceSize {
                            size: "M24",
                            fit: [25.0, 26.0, 28.0],
                            dia: 58.0,
                            val: 1.0,
                        },
                        ClearanceSize {
                            size: "M30",
                            fit: [31.0, 33.0, 35.0],
                            dia: 73.0,
                            val: 1.0,
                        },
                        ClearanceSize {
                            size: "M36",
                            fit: [37.0, 39.0, 42.0],
                            dia: 82.0,
                            val: 1.0,
                        },
                        ClearanceSize {
                            size: "M42",
                            fit: [43.0, 45.0, 48.0],
                            dia: 98.0,
                            val: 1.0,
                        },
                        ClearanceSize {
                            size: "M48",
                            fit: [50.0, 52.0, 56.0],
                            dia: 112.0,
                            val: 1.0,
                        },
                        ClearanceSize {
                            size: "M56",
                            fit: [58.0, 62.0, 66.0],
                            dia: 125.0,
                            val: 1.0,
                        },
                        ClearanceSize {
                            size: "M64",
                            fit: [66.0, 70.0, 74.0],
                            dia: 140.0,
                            val: 1.0,
                        },
                    ],
                },
            },
            ClearanceFastenerType {
                fastener_type: "Countersunk Flat Head Hex Socket Screw DIN EN ISO 10642",
                head_type: "CounterSink",
                record: &ClearanceRecord {
                    sizes: &[
                        ClearanceSize {
                            size: "M3",
                            fit: [3.2, 3.4, 3.6],
                            dia: 7.5,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M4",
                            fit: [4.3, 4.5, 4.8],
                            dia: 10.0,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M5",
                            fit: [5.3, 5.5, 5.8],
                            dia: 12.5,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M6",
                            fit: [6.4, 6.6, 7.0],
                            dia: 14.5,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M8",
                            fit: [8.4, 9.0, 10.0],
                            dia: 19.0,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M10",
                            fit: [10.5, 11.0, 12.0],
                            dia: 23.5,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M12",
                            fit: [13.0, 13.5, 14.5],
                            dia: 28.0,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M14",
                            fit: [15.0, 15.5, 16.5],
                            dia: 29.0,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M16",
                            fit: [17.0, 17.5, 18.5],
                            dia: 35.0,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M18",
                            fit: [19.0, 20.0, 21.0],
                            dia: 35.0,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M20",
                            fit: [21.0, 22.0, 24.0],
                            dia: 41.5,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M22",
                            fit: [23.0, 24.0, 26.0],
                            dia: 38.0,
                            val: 60.0,
                        },
                        ClearanceSize {
                            size: "M24",
                            fit: [25.0, 26.0, 28.0],
                            dia: 41.0,
                            val: 60.0,
                        },
                    ],
                },
            },
            ClearanceFastenerType {
                fastener_type: "Socket Head Cap Screw DIN EN ISO 4762",
                head_type: "CounterBore",
                record: &ClearanceRecord {
                    sizes: &[
                        ClearanceSize {
                            size: "M1.4",
                            fit: [1.5, 1.6, 1.8],
                            dia: 3.0,
                            val: 1.6,
                        },
                        ClearanceSize {
                            size: "M1.6",
                            fit: [1.7, 1.8, 2.0],
                            dia: 3.5,
                            val: 1.8,
                        },
                        ClearanceSize {
                            size: "M2",
                            fit: [2.2, 2.4, 2.6],
                            dia: 4.4,
                            val: 2.4,
                        },
                        ClearanceSize {
                            size: "M2.5",
                            fit: [2.7, 2.9, 3.1],
                            dia: 5.5,
                            val: 2.9,
                        },
                        ClearanceSize {
                            size: "M3",
                            fit: [3.2, 3.4, 3.6],
                            dia: 6.5,
                            val: 3.4,
                        },
                        ClearanceSize {
                            size: "M4",
                            fit: [4.3, 4.5, 4.8],
                            dia: 8.0,
                            val: 4.5,
                        },
                        ClearanceSize {
                            size: "M5",
                            fit: [5.3, 5.5, 5.8],
                            dia: 10.0,
                            val: 5.5,
                        },
                        ClearanceSize {
                            size: "M6",
                            fit: [6.4, 6.6, 7.0],
                            dia: 11.0,
                            val: 6.6,
                        },
                        ClearanceSize {
                            size: "M8",
                            fit: [8.4, 9.0, 10.0],
                            dia: 15.0,
                            val: 9.0,
                        },
                        ClearanceSize {
                            size: "M10",
                            fit: [10.5, 11.0, 12.0],
                            dia: 18.0,
                            val: 11.0,
                        },
                        ClearanceSize {
                            size: "M12",
                            fit: [13.0, 13.5, 14.5],
                            dia: 20.0,
                            val: 13.5,
                        },
                        ClearanceSize {
                            size: "M16",
                            fit: [17.0, 17.5, 18.5],
                            dia: 26.0,
                            val: 17.5,
                        },
                        ClearanceSize {
                            size: "M20",
                            fit: [21.0, 22.0, 24.0],
                            dia: 33.0,
                            val: 22.0,
                        },
                        ClearanceSize {
                            size: "M24",
                            fit: [25.0, 26.0, 28.0],
                            dia: 40.0,
                            val: 26.0,
                        },
                        ClearanceSize {
                            size: "M30",
                            fit: [31.0, 33.0, 35.0],
                            dia: 50.0,
                            val: 33.0,
                        },
                        ClearanceSize {
                            size: "M33",
                            fit: [34.0, 36.0, 38.0],
                            dia: 54.0,
                            val: 36.0,
                        },
                        ClearanceSize {
                            size: "M36",
                            fit: [37.0, 39.0, 42.0],
                            dia: 58.0,
                            val: 39.0,
                        },
                        ClearanceSize {
                            size: "M42",
                            fit: [43.0, 45.0, 48.0],
                            dia: 69.0,
                            val: 45.0,
                        },
                        ClearanceSize {
                            size: "M48",
                            fit: [50.0, 52.0, 56.0],
                            dia: 78.0,
                            val: 52.0,
                        },
                        ClearanceSize {
                            size: "M56",
                            fit: [58.0, 62.0, 66.0],
                            dia: 93.0,
                            val: 62.0,
                        },
                        ClearanceSize {
                            size: "M64",
                            fit: [66.0, 70.0, 74.0],
                            dia: 107.0,
                            val: 70.0,
                        },
                        ClearanceSize {
                            size: "M72",
                            fit: [74.0, 78.0, 82.0],
                            dia: 118.0,
                            val: 78.0,
                        },
                        ClearanceSize {
                            size: "M80",
                            fit: [82.0, 86.0, 91.0],
                            dia: 132.0,
                            val: 86.0,
                        },
                        ClearanceSize {
                            size: "M90",
                            fit: [93.0, 96.0, 101.0],
                            dia: 145.0,
                            val: 96.0,
                        },
                        ClearanceSize {
                            size: "M100",
                            fit: [104.0, 107.0, 112.0],
                            dia: 160.0,
                            val: 107.0,
                        },
                    ],
                },
            },
            ClearanceFastenerType {
                fastener_type: "Slotted Cheese Head Screw DIN 84",
                head_type: "CounterBore",
                record: &ClearanceRecord {
                    sizes: &[
                        ClearanceSize {
                            size: "M3",
                            fit: [3.2, 3.4, 3.6],
                            dia: 6.5,
                            val: 2.4,
                        },
                        ClearanceSize {
                            size: "M4",
                            fit: [4.3, 4.5, 4.8],
                            dia: 8.0,
                            val: 3.0,
                        },
                        ClearanceSize {
                            size: "M5",
                            fit: [5.3, 5.5, 5.8],
                            dia: 10.0,
                            val: 3.7,
                        },
                        ClearanceSize {
                            size: "M6",
                            fit: [6.4, 6.6, 7.0],
                            dia: 11.0,
                            val: 4.3,
                        },
                        ClearanceSize {
                            size: "M8",
                            fit: [8.4, 9.0, 10.0],
                            dia: 15.0,
                            val: 5.6,
                        },
                        ClearanceSize {
                            size: "M10",
                            fit: [10.5, 11.0, 12.0],
                            dia: 18.0,
                            val: 6.6,
                        },
                    ],
                },
            },
        ],
    },
    ClearanceStandard {
        standard: "ISO",
        fastener_types: &[
            ClearanceFastenerType {
                fastener_type: "Countersunk Flat Head Screw ISO 2009/7046",
                head_type: "CounterSink",
                record: &ClearanceRecord {
                    sizes: &[
                        ClearanceSize {
                            size: "M1.6",
                            fit: [1.7, 1.8, 2.0],
                            dia: 3.6,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M2",
                            fit: [2.2, 2.4, 2.6],
                            dia: 4.4,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M2.5",
                            fit: [2.7, 2.9, 3.1],
                            dia: 5.5,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M3",
                            fit: [3.2, 3.4, 3.6],
                            dia: 6.3,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M4",
                            fit: [4.3, 4.5, 4.8],
                            dia: 9.4,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M5",
                            fit: [5.3, 5.5, 5.8],
                            dia: 10.4,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M6",
                            fit: [6.4, 6.6, 7.0],
                            dia: 12.6,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M8",
                            fit: [8.4, 9.0, 10.0],
                            dia: 17.3,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M10",
                            fit: [10.5, 11.0, 12.0],
                            dia: 20.0,
                            val: 90.0,
                        },
                    ],
                },
            },
            ClearanceFastenerType {
                fastener_type: "Countersunk Raised Head Screw ISO 2010/7047",
                head_type: "CounterSink",
                record: &ClearanceRecord {
                    sizes: &[
                        ClearanceSize {
                            size: "M1.6",
                            fit: [1.7, 1.8, 2.0],
                            dia: 3.6,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M2",
                            fit: [2.2, 2.4, 2.6],
                            dia: 4.4,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M2.5",
                            fit: [2.7, 2.9, 3.1],
                            dia: 5.5,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M3",
                            fit: [3.2, 3.4, 3.6],
                            dia: 6.3,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M4",
                            fit: [4.3, 4.5, 4.8],
                            dia: 9.4,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M5",
                            fit: [5.3, 5.5, 5.8],
                            dia: 10.4,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M6",
                            fit: [6.4, 6.6, 7.0],
                            dia: 12.6,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M8",
                            fit: [8.4, 9.0, 10.0],
                            dia: 17.3,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M10",
                            fit: [10.5, 11.0, 12.0],
                            dia: 20.0,
                            val: 90.0,
                        },
                    ],
                },
            },
            ClearanceFastenerType {
                fastener_type: "Hex Head Cap Screw ISO 4017",
                head_type: "CounterBore",
                record: &ClearanceRecord {
                    sizes: &[
                        ClearanceSize {
                            size: "M3",
                            fit: [3.2, 3.4, 3.6],
                            dia: 11.0,
                            val: 2.6,
                        },
                        ClearanceSize {
                            size: "M4",
                            fit: [4.3, 4.5, 4.8],
                            dia: 13.0,
                            val: 3.4,
                        },
                        ClearanceSize {
                            size: "M5",
                            fit: [5.3, 5.5, 5.8],
                            dia: 15.0,
                            val: 4.3,
                        },
                        ClearanceSize {
                            size: "M6",
                            fit: [6.4, 6.6, 7.0],
                            dia: 18.0,
                            val: 4.8,
                        },
                        ClearanceSize {
                            size: "M8",
                            fit: [8.4, 9.0, 10.0],
                            dia: 24.0,
                            val: 6.3,
                        },
                        ClearanceSize {
                            size: "M10",
                            fit: [10.5, 11.0, 12.0],
                            dia: 28.0,
                            val: 7.5,
                        },
                        ClearanceSize {
                            size: "M12",
                            fit: [13.0, 13.5, 14.5],
                            dia: 33.0,
                            val: 8.6,
                        },
                        ClearanceSize {
                            size: "M14",
                            fit: [15.0, 15.5, 16.5],
                            dia: 36.0,
                            val: 10.0,
                        },
                        ClearanceSize {
                            size: "M16",
                            fit: [17.0, 17.5, 18.5],
                            dia: 40.0,
                            val: 11.5,
                        },
                        ClearanceSize {
                            size: "M18",
                            fit: [19.0, 20.0, 21.0],
                            dia: 43.0,
                            val: 13.5,
                        },
                        ClearanceSize {
                            size: "M20",
                            fit: [21.0, 22.0, 24.0],
                            dia: 46.0,
                            val: 14.0,
                        },
                        ClearanceSize {
                            size: "M22",
                            fit: [23.0, 24.0, 26.0],
                            dia: 50.0,
                            val: 15.5,
                        },
                        ClearanceSize {
                            size: "M24",
                            fit: [25.0, 26.0, 28.0],
                            dia: 58.0,
                            val: 17.0,
                        },
                        ClearanceSize {
                            size: "M27",
                            fit: [28.0, 30.0, 32.0],
                            dia: 61.0,
                            val: 18.5,
                        },
                        ClearanceSize {
                            size: "M30",
                            fit: [31.0, 33.0, 35.0],
                            dia: 73.0,
                            val: 21.0,
                        },
                        ClearanceSize {
                            size: "M33",
                            fit: [34.0, 36.0, 38.0],
                            dia: 76.0,
                            val: 23.0,
                        },
                        ClearanceSize {
                            size: "M36",
                            fit: [37.0, 39.0, 42.0],
                            dia: 82.0,
                            val: 25.0,
                        },
                        ClearanceSize {
                            size: "M42",
                            fit: [43.0, 45.0, 48.0],
                            dia: 98.0,
                            val: 28.0,
                        },
                        ClearanceSize {
                            size: "M48",
                            fit: [50.0, 52.0, 56.0],
                            dia: 112.0,
                            val: 32.0,
                        },
                        ClearanceSize {
                            size: "M56",
                            fit: [58.0, 62.0, 66.0],
                            dia: 125.0,
                            val: 38.0,
                        },
                        ClearanceSize {
                            size: "M64",
                            fit: [66.0, 70.0, 74.0],
                            dia: 140.0,
                            val: 43.0,
                        },
                    ],
                },
            },
            ClearanceFastenerType {
                fastener_type: "Hex Head Cap Screw ISO 4014 (Spotface)",
                head_type: "CounterBore",
                record: &ClearanceRecord {
                    sizes: &[
                        ClearanceSize {
                            size: "M3",
                            fit: [3.2, 3.4, 3.6],
                            dia: 11.0,
                            val: 1.0,
                        },
                        ClearanceSize {
                            size: "M4",
                            fit: [4.3, 4.5, 4.8],
                            dia: 13.0,
                            val: 1.0,
                        },
                        ClearanceSize {
                            size: "M5",
                            fit: [5.3, 5.5, 5.8],
                            dia: 15.0,
                            val: 1.0,
                        },
                        ClearanceSize {
                            size: "M6",
                            fit: [6.4, 6.6, 7.0],
                            dia: 18.0,
                            val: 1.0,
                        },
                        ClearanceSize {
                            size: "M8",
                            fit: [8.4, 9.0, 10.0],
                            dia: 24.0,
                            val: 1.0,
                        },
                        ClearanceSize {
                            size: "M10",
                            fit: [10.5, 11.0, 12.0],
                            dia: 28.0,
                            val: 1.0,
                        },
                        ClearanceSize {
                            size: "M12",
                            fit: [13.0, 13.5, 14.5],
                            dia: 33.0,
                            val: 1.0,
                        },
                        ClearanceSize {
                            size: "M16",
                            fit: [17.0, 17.5, 18.5],
                            dia: 40.0,
                            val: 1.0,
                        },
                        ClearanceSize {
                            size: "M20",
                            fit: [21.0, 22.0, 24.0],
                            dia: 46.0,
                            val: 1.0,
                        },
                        ClearanceSize {
                            size: "M24",
                            fit: [25.0, 26.0, 28.0],
                            dia: 58.0,
                            val: 1.0,
                        },
                        ClearanceSize {
                            size: "M30",
                            fit: [31.0, 33.0, 35.0],
                            dia: 73.0,
                            val: 1.0,
                        },
                        ClearanceSize {
                            size: "M36",
                            fit: [37.0, 39.0, 42.0],
                            dia: 82.0,
                            val: 1.0,
                        },
                        ClearanceSize {
                            size: "M42",
                            fit: [43.0, 45.0, 48.0],
                            dia: 98.0,
                            val: 1.0,
                        },
                        ClearanceSize {
                            size: "M48",
                            fit: [50.0, 52.0, 56.0],
                            dia: 112.0,
                            val: 1.0,
                        },
                        ClearanceSize {
                            size: "M56",
                            fit: [58.0, 62.0, 66.0],
                            dia: 125.0,
                            val: 1.0,
                        },
                        ClearanceSize {
                            size: "M64",
                            fit: [66.0, 70.0, 74.0],
                            dia: 140.0,
                            val: 1.0,
                        },
                    ],
                },
            },
            ClearanceFastenerType {
                fastener_type: "Countersunk Flat Head Hex Socket Screw ISO 10642",
                head_type: "CounterSink",
                record: &ClearanceRecord {
                    sizes: &[
                        ClearanceSize {
                            size: "M3",
                            fit: [3.2, 3.4, 3.6],
                            dia: 7.5,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M4",
                            fit: [4.3, 4.5, 4.8],
                            dia: 10.0,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M5",
                            fit: [5.3, 5.5, 5.8],
                            dia: 12.5,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M6",
                            fit: [6.4, 6.6, 7.0],
                            dia: 14.5,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M8",
                            fit: [8.4, 9.0, 10.0],
                            dia: 19.0,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M10",
                            fit: [10.5, 11.0, 12.0],
                            dia: 23.5,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M12",
                            fit: [13.0, 13.5, 14.5],
                            dia: 28.0,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M16",
                            fit: [17.0, 17.5, 18.5],
                            dia: 35.0,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M20",
                            fit: [21.0, 22.0, 24.0],
                            dia: 41.5,
                            val: 90.0,
                        },
                    ],
                },
            },
            ClearanceFastenerType {
                fastener_type: "Socket Head Cap Screw ISO 4762",
                head_type: "CounterBore",
                record: &ClearanceRecord {
                    sizes: &[
                        ClearanceSize {
                            size: "M1.4",
                            fit: [1.5, 1.6, 1.7],
                            dia: 3.1,
                            val: 1.6,
                        },
                        ClearanceSize {
                            size: "M1.6",
                            fit: [1.7, 1.8, 2.0],
                            dia: 3.5,
                            val: 1.8,
                        },
                        ClearanceSize {
                            size: "M2",
                            fit: [2.2, 2.4, 2.6],
                            dia: 4.4,
                            val: 2.3,
                        },
                        ClearanceSize {
                            size: "M2.5",
                            fit: [2.7, 2.9, 3.1],
                            dia: 5.5,
                            val: 2.9,
                        },
                        ClearanceSize {
                            size: "M3",
                            fit: [3.2, 3.4, 3.6],
                            dia: 6.5,
                            val: 3.4,
                        },
                        ClearanceSize {
                            size: "M4",
                            fit: [4.3, 4.5, 4.8],
                            dia: 8.0,
                            val: 4.6,
                        },
                        ClearanceSize {
                            size: "M5",
                            fit: [5.3, 5.5, 5.8],
                            dia: 10.0,
                            val: 5.7,
                        },
                        ClearanceSize {
                            size: "M6",
                            fit: [6.4, 6.6, 7.0],
                            dia: 11.0,
                            val: 6.8,
                        },
                        ClearanceSize {
                            size: "M8",
                            fit: [8.4, 9.0, 10.0],
                            dia: 15.0,
                            val: 9.0,
                        },
                        ClearanceSize {
                            size: "M10",
                            fit: [10.5, 11.0, 12.0],
                            dia: 18.0,
                            val: 11.0,
                        },
                        ClearanceSize {
                            size: "M12",
                            fit: [13.0, 13.5, 14.5],
                            dia: 20.0,
                            val: 13.0,
                        },
                        ClearanceSize {
                            size: "M14",
                            fit: [15.0, 15.5, 16.5],
                            dia: 24.0,
                            val: 15.0,
                        },
                        ClearanceSize {
                            size: "M16",
                            fit: [17.0, 17.5, 18.5],
                            dia: 26.0,
                            val: 17.5,
                        },
                        ClearanceSize {
                            size: "M18",
                            fit: [19.0, 20.0, 21.0],
                            dia: 30.0,
                            val: 19.5,
                        },
                        ClearanceSize {
                            size: "M20",
                            fit: [21.0, 22.0, 24.0],
                            dia: 33.0,
                            val: 21.5,
                        },
                        ClearanceSize {
                            size: "M22",
                            fit: [23.0, 24.0, 26.0],
                            dia: 36.0,
                            val: 23.5,
                        },
                        ClearanceSize {
                            size: "M24",
                            fit: [25.0, 26.0, 28.0],
                            dia: 40.0,
                            val: 25.5,
                        },
                        ClearanceSize {
                            size: "M27",
                            fit: [28.0, 30.0, 32.0],
                            dia: 43.0,
                            val: 28.5,
                        },
                        ClearanceSize {
                            size: "M30",
                            fit: [31.0, 33.0, 35.0],
                            dia: 50.0,
                            val: 32.0,
                        },
                        ClearanceSize {
                            size: "M33",
                            fit: [34.0, 36.0, 38.0],
                            dia: 53.0,
                            val: 35.0,
                        },
                        ClearanceSize {
                            size: "M36",
                            fit: [37.0, 39.0, 42.0],
                            dia: 58.0,
                            val: 38.0,
                        },
                        ClearanceSize {
                            size: "M42",
                            fit: [43.0, 45.0, 48.0],
                            dia: 68.0,
                            val: 44.0,
                        },
                        ClearanceSize {
                            size: "M48",
                            fit: [50.0, 52.0, 56.0],
                            dia: 77.0,
                            val: 50.0,
                        },
                        ClearanceSize {
                            size: "M56",
                            fit: [58.0, 62.0, 66.0],
                            dia: 89.0,
                            val: 60.0,
                        },
                        ClearanceSize {
                            size: "M64",
                            fit: [66.0, 70.0, 74.0],
                            dia: 101.0,
                            val: 68.0,
                        },
                    ],
                },
            },
            ClearanceFastenerType {
                fastener_type: "Slotted Cheese Head Screw ISO 1207",
                head_type: "CounterBore",
                record: &ClearanceRecord {
                    sizes: &[
                        ClearanceSize {
                            size: "M3",
                            fit: [3.2, 3.4, 3.6],
                            dia: 6.5,
                            val: 2.4,
                        },
                        ClearanceSize {
                            size: "M4",
                            fit: [4.3, 4.5, 4.8],
                            dia: 8.0,
                            val: 3.2,
                        },
                        ClearanceSize {
                            size: "M5",
                            fit: [5.3, 5.5, 5.8],
                            dia: 10.0,
                            val: 4.0,
                        },
                        ClearanceSize {
                            size: "M6",
                            fit: [6.4, 6.6, 7.0],
                            dia: 11.0,
                            val: 4.7,
                        },
                        ClearanceSize {
                            size: "M8",
                            fit: [8.4, 9.0, 10.0],
                            dia: 15.0,
                            val: 6.0,
                        },
                        ClearanceSize {
                            size: "M10",
                            fit: [10.5, 11.0, 12.0],
                            dia: 18.0,
                            val: 7.0,
                        },
                        ClearanceSize {
                            size: "M12",
                            fit: [13.0, 13.5, 14.5],
                            dia: 20.0,
                            val: 8.0,
                        },
                        ClearanceSize {
                            size: "M16",
                            fit: [17.0, 17.5, 18.5],
                            dia: 26.0,
                            val: 10.5,
                        },
                        ClearanceSize {
                            size: "M20",
                            fit: [21.0, 22.0, 24.0],
                            dia: 33.0,
                            val: 12.5,
                        },
                    ],
                },
            },
        ],
    },
    ClearanceStandard {
        standard: "JIS",
        fastener_types: &[
            ClearanceFastenerType {
                fastener_type: "Countersunk Flat Head Screw",
                head_type: "CounterSink",
                record: &ClearanceRecord {
                    sizes: &[
                        ClearanceSize {
                            size: "M1.6",
                            fit: [1.7, 1.8, 2.0],
                            dia: 3.6,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M2",
                            fit: [2.2, 2.4, 2.6],
                            dia: 4.4,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M2.5",
                            fit: [2.7, 2.9, 3.1],
                            dia: 5.5,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M3",
                            fit: [3.2, 3.4, 3.6],
                            dia: 6.3,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M4",
                            fit: [4.3, 4.5, 4.8],
                            dia: 9.4,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M5",
                            fit: [5.3, 5.5, 5.8],
                            dia: 10.4,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M6",
                            fit: [6.4, 6.6, 7.0],
                            dia: 12.6,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M8",
                            fit: [8.4, 9.0, 10.0],
                            dia: 17.3,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M10",
                            fit: [10.5, 11.0, 12.0],
                            dia: 20.0,
                            val: 90.0,
                        },
                    ],
                },
            },
            ClearanceFastenerType {
                fastener_type: "Countersunk Raised Head Screw",
                head_type: "CounterSink",
                record: &ClearanceRecord {
                    sizes: &[
                        ClearanceSize {
                            size: "M1.6",
                            fit: [1.7, 1.8, 2.0],
                            dia: 3.6,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M2",
                            fit: [2.2, 2.4, 2.6],
                            dia: 4.4,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M2.5",
                            fit: [2.7, 2.9, 3.1],
                            dia: 5.5,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M3",
                            fit: [3.2, 3.4, 3.6],
                            dia: 6.3,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M4",
                            fit: [4.3, 4.5, 4.8],
                            dia: 9.4,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M5",
                            fit: [5.3, 5.5, 5.8],
                            dia: 10.4,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M6",
                            fit: [6.4, 6.6, 7.0],
                            dia: 12.6,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M8",
                            fit: [8.4, 9.0, 10.0],
                            dia: 17.3,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M10",
                            fit: [10.5, 11.0, 12.0],
                            dia: 20.0,
                            val: 90.0,
                        },
                    ],
                },
            },
            ClearanceFastenerType {
                fastener_type: "Hex Head Cap Screw",
                head_type: "CounterBore",
                record: &ClearanceRecord {
                    sizes: &[
                        ClearanceSize {
                            size: "M1.6",
                            fit: [1.7, 1.8, 2.0],
                            dia: 6.695,
                            val: 1.1,
                        },
                        ClearanceSize {
                            size: "M2",
                            fit: [2.2, 2.4, 2.6],
                            dia: 7.619,
                            val: 1.4,
                        },
                        ClearanceSize {
                            size: "M2.5",
                            fit: [2.7, 2.9, 3.1],
                            dia: 8.774,
                            val: 1.7,
                        },
                        ClearanceSize {
                            size: "M3",
                            fit: [3.2, 3.4, 3.6],
                            dia: 9.351,
                            val: 2.0,
                        },
                        ClearanceSize {
                            size: "M4",
                            fit: [4.3, 4.5, 4.8],
                            dia: 11.038,
                            val: 2.8,
                        },
                        ClearanceSize {
                            size: "M5",
                            fit: [5.3, 5.5, 5.8],
                            dia: 12.238,
                            val: 3.5,
                        },
                        ClearanceSize {
                            size: "M6",
                            fit: [6.4, 6.6, 7.0],
                            dia: 14.547,
                            val: 4.0,
                        },
                        ClearanceSize {
                            size: "M8",
                            fit: [8.4, 9.0, 10.0],
                            dia: 18.011,
                            val: 5.3,
                        },
                        ClearanceSize {
                            size: "M10",
                            fit: [10.5, 11.0, 12.0],
                            dia: 21.475,
                            val: 6.4,
                        },
                        ClearanceSize {
                            size: "M12",
                            fit: [13.0, 13.5, 15.0],
                            dia: 23.785,
                            val: 7.5,
                        },
                        ClearanceSize {
                            size: "M16",
                            fit: [17.0, 17.5, 19.0],
                            dia: 30.713,
                            val: 10.0,
                        },
                        ClearanceSize {
                            size: "M20",
                            fit: [21.0, 22.0, 24.0],
                            dia: 37.641,
                            val: 12.5,
                        },
                        ClearanceSize {
                            size: "M24",
                            fit: [25.0, 26.0, 28.0],
                            dia: 44.569,
                            val: 15.0,
                        },
                    ],
                },
            },
            ClearanceFastenerType {
                fastener_type: "Hex Head Bolt",
                head_type: "CounterBore",
                record: &ClearanceRecord {
                    sizes: &[
                        ClearanceSize {
                            size: "M5",
                            fit: [5.3, 5.5, 5.8],
                            dia: 12.238,
                            val: 3.875,
                        },
                        ClearanceSize {
                            size: "M6",
                            fit: [6.4, 6.6, 7.0],
                            dia: 14.547,
                            val: 4.375,
                        },
                        ClearanceSize {
                            size: "M8",
                            fit: [8.4, 9.0, 10.0],
                            dia: 18.011,
                            val: 5.675,
                        },
                        ClearanceSize {
                            size: "M10",
                            fit: [10.5, 11.0, 12.0],
                            dia: 21.475,
                            val: 6.85,
                        },
                        ClearanceSize {
                            size: "M12",
                            fit: [13.0, 13.5, 15.0],
                            dia: 23.785,
                            val: 7.95,
                        },
                        ClearanceSize {
                            size: "M16",
                            fit: [17.0, 17.5, 19.0],
                            dia: 30.713,
                            val: 10.75,
                        },
                        ClearanceSize {
                            size: "M20",
                            fit: [21.0, 22.0, 24.0],
                            dia: 37.641,
                            val: 13.4,
                        },
                        ClearanceSize {
                            size: "M24",
                            fit: [25.0, 26.0, 28.0],
                            dia: 44.569,
                            val: 15.9,
                        },
                        ClearanceSize {
                            size: "M30",
                            fit: [31.0, 33.0, 35.0],
                            dia: 56.116,
                            val: 19.75,
                        },
                        ClearanceSize {
                            size: "M36",
                            fit: [37.0, 39.0, 42.0],
                            dia: 66.509,
                            val: 23.55,
                        },
                        ClearanceSize {
                            size: "M42",
                            fit: [43.0, 45.0, 48.0],
                            dia: 78.056,
                            val: 27.05,
                        },
                        ClearanceSize {
                            size: "M48",
                            fit: [50.0, 52.0, 56.0],
                            dia: 89.603,
                            val: 31.05,
                        },
                        ClearanceSize {
                            size: "M56",
                            fit: [58.0, 62.0, 66.0],
                            dia: 101.15,
                            val: 36.25,
                        },
                        ClearanceSize {
                            size: "M64",
                            fit: [66.0, 70.0, 74.0],
                            dia: 112.697,
                            val: 41.25,
                        },
                    ],
                },
            },
            ClearanceFastenerType {
                fastener_type: "Hex Head Screw",
                head_type: "CounterBore",
                record: &ClearanceRecord {
                    sizes: &[
                        ClearanceSize {
                            size: "M5",
                            fit: [5.3, 5.5, 5.8],
                            dia: 12.238,
                            val: 3.875,
                        },
                        ClearanceSize {
                            size: "M6",
                            fit: [6.4, 6.6, 7.0],
                            dia: 14.547,
                            val: 4.375,
                        },
                        ClearanceSize {
                            size: "M8",
                            fit: [8.4, 9.0, 10.0],
                            dia: 18.011,
                            val: 5.675,
                        },
                        ClearanceSize {
                            size: "M10",
                            fit: [10.5, 11.0, 12.0],
                            dia: 21.475,
                            val: 6.85,
                        },
                        ClearanceSize {
                            size: "M12",
                            fit: [13.0, 13.5, 15.0],
                            dia: 23.785,
                            val: 7.95,
                        },
                        ClearanceSize {
                            size: "M16",
                            fit: [17.0, 17.5, 19.0],
                            dia: 30.713,
                            val: 10.75,
                        },
                        ClearanceSize {
                            size: "M20",
                            fit: [21.0, 22.0, 24.0],
                            dia: 37.641,
                            val: 13.4,
                        },
                        ClearanceSize {
                            size: "M24",
                            fit: [25.0, 26.0, 28.0],
                            dia: 44.569,
                            val: 15.9,
                        },
                        ClearanceSize {
                            size: "M30",
                            fit: [31.0, 33.0, 35.0],
                            dia: 56.116,
                            val: 19.75,
                        },
                        ClearanceSize {
                            size: "M36",
                            fit: [37.0, 39.0, 42.0],
                            dia: 66.509,
                            val: 23.55,
                        },
                        ClearanceSize {
                            size: "M42",
                            fit: [43.0, 45.0, 48.0],
                            dia: 78.056,
                            val: 27.05,
                        },
                        ClearanceSize {
                            size: "M48",
                            fit: [50.0, 52.0, 56.0],
                            dia: 89.603,
                            val: 31.05,
                        },
                        ClearanceSize {
                            size: "M56",
                            fit: [58.0, 62.0, 66.0],
                            dia: 101.15,
                            val: 36.25,
                        },
                        ClearanceSize {
                            size: "M64",
                            fit: [66.0, 70.0, 74.0],
                            dia: 112.697,
                            val: 41.25,
                        },
                    ],
                },
            },
            ClearanceFastenerType {
                fastener_type: "Hex Socket Head Cap Screw",
                head_type: "CounterBore",
                record: &ClearanceRecord {
                    sizes: &[
                        ClearanceSize {
                            size: "M1.6",
                            fit: [1.7, 1.8, 2.0],
                            dia: 3.5,
                            val: 1.6,
                        },
                        ClearanceSize {
                            size: "M2",
                            fit: [2.2, 2.4, 2.6],
                            dia: 4.4,
                            val: 2.0,
                        },
                        ClearanceSize {
                            size: "M2.5",
                            fit: [2.7, 2.9, 3.1],
                            dia: 5.5,
                            val: 2.5,
                        },
                        ClearanceSize {
                            size: "M3",
                            fit: [3.2, 3.4, 3.6],
                            dia: 6.5,
                            val: 3.0,
                        },
                        ClearanceSize {
                            size: "M4",
                            fit: [4.3, 4.5, 4.8],
                            dia: 8.0,
                            val: 4.0,
                        },
                        ClearanceSize {
                            size: "M5",
                            fit: [5.3, 5.5, 5.8],
                            dia: 10.0,
                            val: 5.0,
                        },
                        ClearanceSize {
                            size: "M6",
                            fit: [6.4, 6.6, 7.0],
                            dia: 11.0,
                            val: 6.0,
                        },
                        ClearanceSize {
                            size: "M8",
                            fit: [8.4, 9.0, 10.0],
                            dia: 15.0,
                            val: 8.0,
                        },
                        ClearanceSize {
                            size: "M10",
                            fit: [10.5, 11.0, 12.0],
                            dia: 18.0,
                            val: 10.0,
                        },
                        ClearanceSize {
                            size: "M12",
                            fit: [13.0, 13.5, 15.0],
                            dia: 20.0,
                            val: 12.0,
                        },
                        ClearanceSize {
                            size: "M16",
                            fit: [17.0, 17.5, 19.0],
                            dia: 26.0,
                            val: 16.0,
                        },
                        ClearanceSize {
                            size: "M20",
                            fit: [21.0, 22.0, 24.0],
                            dia: 33.0,
                            val: 20.0,
                        },
                        ClearanceSize {
                            size: "M24",
                            fit: [25.0, 26.0, 28.0],
                            dia: 40.0,
                            val: 24.0,
                        },
                        ClearanceSize {
                            size: "M30",
                            fit: [31.0, 33.0, 35.0],
                            dia: 50.0,
                            val: 30.0,
                        },
                        ClearanceSize {
                            size: "M36",
                            fit: [37.0, 39.0, 42.0],
                            dia: 58.0,
                            val: 36.0,
                        },
                        ClearanceSize {
                            size: "M42",
                            fit: [43.0, 45.0, 48.0],
                            dia: 69.0,
                            val: 42.0,
                        },
                        ClearanceSize {
                            size: "M48",
                            fit: [50.0, 52.0, 56.0],
                            dia: 78.0,
                            val: 48.0,
                        },
                    ],
                },
            },
        ],
    },
    ClearanceStandard {
        standard: "GOST",
        fastener_types: &[
            ClearanceFastenerType {
                fastener_type: "Hex Head Bolt / Nut GOST 12876-67",
                head_type: "CounterBore",
                record: &ClearanceRecord {
                    sizes: &[
                        ClearanceSize {
                            size: "M1,6",
                            fit: [1.7, 1.8, 2.0],
                            dia: 5.0,
                            val: 0.5,
                        },
                        ClearanceSize {
                            size: "M2",
                            fit: [2.2, 2.4, 2.6],
                            dia: 6.0,
                            val: 0.6,
                        },
                        ClearanceSize {
                            size: "M2,5",
                            fit: [2.7, 2.9, 3.1],
                            dia: 7.5,
                            val: 0.8,
                        },
                        ClearanceSize {
                            size: "M3",
                            fit: [3.2, 3.4, 3.6],
                            dia: 8.0,
                            val: 1.0,
                        },
                        ClearanceSize {
                            size: "M4",
                            fit: [4.3, 4.5, 4.8],
                            dia: 10.0,
                            val: 1.2,
                        },
                        ClearanceSize {
                            size: "M5",
                            fit: [5.3, 5.5, 5.8],
                            dia: 11.0,
                            val: 1.6,
                        },
                        ClearanceSize {
                            size: "M6",
                            fit: [6.4, 6.6, 7.0],
                            dia: 13.5,
                            val: 2.0,
                        },
                        ClearanceSize {
                            size: "M8",
                            fit: [8.4, 9.0, 10.0],
                            dia: 18.0,
                            val: 2.5,
                        },
                        ClearanceSize {
                            size: "M10",
                            fit: [10.5, 11.0, 12.0],
                            dia: 22.0,
                            val: 3.0,
                        },
                        ClearanceSize {
                            size: "M12",
                            fit: [13.0, 14.0, 15.0],
                            dia: 26.0,
                            val: 4.0,
                        },
                        ClearanceSize {
                            size: "M14",
                            fit: [15.0, 16.0, 17.0],
                            dia: 30.0,
                            val: 4.5,
                        },
                        ClearanceSize {
                            size: "M16",
                            fit: [17.0, 18.0, 19.0],
                            dia: 33.0,
                            val: 5.0,
                        },
                        ClearanceSize {
                            size: "M18",
                            fit: [19.0, 20.0, 21.0],
                            dia: 36.0,
                            val: 6.0,
                        },
                        ClearanceSize {
                            size: "M20",
                            fit: [21.0, 22.0, 24.0],
                            dia: 40.0,
                            val: 6.5,
                        },
                        ClearanceSize {
                            size: "M22",
                            fit: [23.0, 24.0, 26.0],
                            dia: 43.0,
                            val: 7.0,
                        },
                        ClearanceSize {
                            size: "M24",
                            fit: [25.0, 26.0, 28.0],
                            dia: 48.0,
                            val: 8.0,
                        },
                        ClearanceSize {
                            size: "M27",
                            fit: [28.0, 30.0, 32.0],
                            dia: 52.0,
                            val: 9.0,
                        },
                        ClearanceSize {
                            size: "M30",
                            fit: [31.0, 33.0, 35.0],
                            dia: 61.0,
                            val: 10.0,
                        },
                        ClearanceSize {
                            size: "M33",
                            fit: [34.0, 36.0, 38.0],
                            dia: 67.0,
                            val: 11.0,
                        },
                        ClearanceSize {
                            size: "M36",
                            fit: [37.0, 39.0, 42.0],
                            dia: 71.0,
                            val: 12.0,
                        },
                        ClearanceSize {
                            size: "M39",
                            fit: [40.0, 42.0, 45.0],
                            dia: 75.0,
                            val: 13.0,
                        },
                        ClearanceSize {
                            size: "M42",
                            fit: [43.0, 45.0, 48.0],
                            dia: 80.0,
                            val: 14.0,
                        },
                        ClearanceSize {
                            size: "M45",
                            fit: [46.0, 48.0, 52.0],
                            dia: 90.0,
                            val: 15.0,
                        },
                        ClearanceSize {
                            size: "M48",
                            fit: [50.0, 52.0, 56.0],
                            dia: 95.0,
                            val: 16.0,
                        },
                    ],
                },
            },
            ClearanceFastenerType {
                fastener_type: "Hex Head Bolt / Nut (Reduced Size) GOST 12876-67",
                head_type: "CounterBore",
                record: &ClearanceRecord {
                    sizes: &[
                        ClearanceSize {
                            size: "M1,6",
                            fit: [1.7, 1.8, 2.0],
                            dia: 5.0,
                            val: 0.5,
                        },
                        ClearanceSize {
                            size: "M2",
                            fit: [2.2, 2.4, 2.6],
                            dia: 6.0,
                            val: 0.6,
                        },
                        ClearanceSize {
                            size: "M2,5",
                            fit: [2.7, 2.9, 3.1],
                            dia: 7.0,
                            val: 0.8,
                        },
                        ClearanceSize {
                            size: "M3",
                            fit: [3.2, 3.4, 3.6],
                            dia: 8.0,
                            val: 1.0,
                        },
                        ClearanceSize {
                            size: "M4",
                            fit: [4.3, 4.5, 4.8],
                            dia: 10.0,
                            val: 1.2,
                        },
                        ClearanceSize {
                            size: "M5",
                            fit: [5.3, 5.5, 5.8],
                            dia: 12.0,
                            val: 1.6,
                        },
                        ClearanceSize {
                            size: "M6",
                            fit: [6.4, 6.6, 7.0],
                            dia: 13.5,
                            val: 2.0,
                        },
                        ClearanceSize {
                            size: "M8",
                            fit: [8.4, 9.0, 10.0],
                            dia: 18.0,
                            val: 2.5,
                        },
                        ClearanceSize {
                            size: "M10",
                            fit: [10.5, 11.0, 12.0],
                            dia: 20.0,
                            val: 3.0,
                        },
                        ClearanceSize {
                            size: "M12",
                            fit: [13.0, 14.0, 15.0],
                            dia: 24.0,
                            val: 4.0,
                        },
                        ClearanceSize {
                            size: "M14",
                            fit: [15.0, 16.0, 17.0],
                            dia: 26.0,
                            val: 4.5,
                        },
                        ClearanceSize {
                            size: "M16",
                            fit: [17.0, 18.0, 19.0],
                            dia: 30.0,
                            val: 5.0,
                        },
                        ClearanceSize {
                            size: "M18",
                            fit: [19.0, 20.0, 21.0],
                            dia: 32.0,
                            val: 6.0,
                        },
                        ClearanceSize {
                            size: "M20",
                            fit: [21.0, 22.0, 24.0],
                            dia: 36.0,
                            val: 6.5,
                        },
                        ClearanceSize {
                            size: "M22",
                            fit: [23.0, 24.0, 26.0],
                            dia: 40.0,
                            val: 7.0,
                        },
                        ClearanceSize {
                            size: "M24",
                            fit: [25.0, 26.0, 28.0],
                            dia: 42.0,
                            val: 8.0,
                        },
                        ClearanceSize {
                            size: "M27",
                            fit: [28.0, 30.0, 32.0],
                            dia: 48.0,
                            val: 9.0,
                        },
                        ClearanceSize {
                            size: "M30",
                            fit: [31.0, 33.0, 35.0],
                            dia: 55.0,
                            val: 10.0,
                        },
                        ClearanceSize {
                            size: "M33",
                            fit: [34.0, 36.0, 38.0],
                            dia: 60.0,
                            val: 11.0,
                        },
                        ClearanceSize {
                            size: "M36",
                            fit: [37.0, 39.0, 42.0],
                            dia: 65.0,
                            val: 12.0,
                        },
                        ClearanceSize {
                            size: "M39",
                            fit: [40.0, 42.0, 45.0],
                            dia: 71.0,
                            val: 13.0,
                        },
                        ClearanceSize {
                            size: "M42",
                            fit: [43.0, 45.0, 48.0],
                            dia: 75.0,
                            val: 14.0,
                        },
                        ClearanceSize {
                            size: "M45",
                            fit: [46.0, 48.0, 52.0],
                            dia: 85.0,
                            val: 15.0,
                        },
                        ClearanceSize {
                            size: "M48",
                            fit: [50.0, 52.0, 56.0],
                            dia: 90.0,
                            val: 16.0,
                        },
                    ],
                },
            },
            ClearanceFastenerType {
                fastener_type: "Hex Head Bolt / Nut (Enlarged Washer) GOST 12876-67",
                head_type: "CounterBore",
                record: &ClearanceRecord {
                    sizes: &[
                        ClearanceSize {
                            size: "M1,6",
                            fit: [1.7, 1.8, 2.0],
                            dia: 6.0,
                            val: 0.5,
                        },
                        ClearanceSize {
                            size: "M2",
                            fit: [2.2, 2.4, 2.6],
                            dia: 7.0,
                            val: 0.6,
                        },
                        ClearanceSize {
                            size: "M2,5",
                            fit: [2.7, 2.9, 3.1],
                            dia: 10.0,
                            val: 0.8,
                        },
                        ClearanceSize {
                            size: "M3",
                            fit: [3.2, 3.4, 3.6],
                            dia: 12.0,
                            val: 1.0,
                        },
                        ClearanceSize {
                            size: "M4",
                            fit: [4.3, 4.5, 4.8],
                            dia: 14.0,
                            val: 1.2,
                        },
                        ClearanceSize {
                            size: "M5",
                            fit: [5.3, 5.5, 5.8],
                            dia: 18.0,
                            val: 1.6,
                        },
                        ClearanceSize {
                            size: "M6",
                            fit: [6.4, 6.6, 7.0],
                            dia: 20.0,
                            val: 2.0,
                        },
                        ClearanceSize {
                            size: "M8",
                            fit: [8.4, 9.0, 10.0],
                            dia: 26.0,
                            val: 2.5,
                        },
                        ClearanceSize {
                            size: "M10",
                            fit: [10.5, 11.0, 12.0],
                            dia: 34.0,
                            val: 3.0,
                        },
                        ClearanceSize {
                            size: "M12",
                            fit: [13.0, 14.0, 15.0],
                            dia: 40.0,
                            val: 4.0,
                        },
                        ClearanceSize {
                            size: "M14",
                            fit: [15.0, 16.0, 17.0],
                            dia: 45.0,
                            val: 4.5,
                        },
                        ClearanceSize {
                            size: "M16",
                            fit: [17.0, 18.0, 19.0],
                            dia: 52.0,
                            val: 5.0,
                        },
                        ClearanceSize {
                            size: "M18",
                            fit: [19.0, 20.0, 21.0],
                            dia: 60.0,
                            val: 6.0,
                        },
                        ClearanceSize {
                            size: "M20",
                            fit: [21.0, 22.0, 24.0],
                            dia: 65.0,
                            val: 6.5,
                        },
                        ClearanceSize {
                            size: "M22",
                            fit: [23.0, 24.0, 26.0],
                            dia: 70.0,
                            val: 7.0,
                        },
                        ClearanceSize {
                            size: "M24",
                            fit: [25.0, 26.0, 28.0],
                            dia: 75.0,
                            val: 8.0,
                        },
                        ClearanceSize {
                            size: "M27",
                            fit: [28.0, 30.0, 32.0],
                            dia: 85.0,
                            val: 9.0,
                        },
                        ClearanceSize {
                            size: "M30",
                            fit: [31.0, 33.0, 35.0],
                            dia: 95.0,
                            val: 10.0,
                        },
                        ClearanceSize {
                            size: "M33",
                            fit: [34.0, 36.0, 38.0],
                            dia: 100.0,
                            val: 11.0,
                        },
                        ClearanceSize {
                            size: "M36",
                            fit: [37.0, 39.0, 42.0],
                            dia: 105.0,
                            val: 12.0,
                        },
                        ClearanceSize {
                            size: "M39",
                            fit: [40.0, 42.0, 45.0],
                            dia: 115.0,
                            val: 13.0,
                        },
                        ClearanceSize {
                            size: "M42",
                            fit: [43.0, 45.0, 48.0],
                            dia: 125.0,
                            val: 14.0,
                        },
                        ClearanceSize {
                            size: "M45",
                            fit: [46.0, 48.0, 52.0],
                            dia: 135.0,
                            val: 15.0,
                        },
                        ClearanceSize {
                            size: "M48",
                            fit: [50.0, 52.0, 56.0],
                            dia: 150.0,
                            val: 16.0,
                        },
                    ],
                },
            },
            ClearanceFastenerType {
                fastener_type: "Cylindrical Head Hex Socket Screw GOST 12876-67",
                head_type: "CounterBore",
                record: &ClearanceRecord {
                    sizes: &[
                        ClearanceSize {
                            size: "M3",
                            fit: [3.2, 3.4, 3.6],
                            dia: 6.0,
                            val: 3.4,
                        },
                        ClearanceSize {
                            size: "M3,5",
                            fit: [3.7, 3.9, 4.2],
                            dia: 6.5,
                            val: 4.0,
                        },
                        ClearanceSize {
                            size: "M4",
                            fit: [4.3, 4.5, 4.8],
                            dia: 8.0,
                            val: 4.6,
                        },
                        ClearanceSize {
                            size: "M5",
                            fit: [5.3, 5.5, 5.8],
                            dia: 10.0,
                            val: 5.7,
                        },
                        ClearanceSize {
                            size: "M6",
                            fit: [6.4, 6.6, 7.0],
                            dia: 11.0,
                            val: 6.8,
                        },
                        ClearanceSize {
                            size: "M8",
                            fit: [8.4, 9.0, 10.0],
                            dia: 15.0,
                            val: 9.0,
                        },
                        ClearanceSize {
                            size: "M10",
                            fit: [10.5, 11.0, 12.0],
                            dia: 18.0,
                            val: 11.0,
                        },
                        ClearanceSize {
                            size: "M12",
                            fit: [13.0, 14.0, 15.0],
                            dia: 20.0,
                            val: 13.0,
                        },
                        ClearanceSize {
                            size: "M14",
                            fit: [15.0, 16.0, 17.0],
                            dia: 24.0,
                            val: 15.0,
                        },
                        ClearanceSize {
                            size: "M16",
                            fit: [17.0, 18.0, 19.0],
                            dia: 26.0,
                            val: 17.5,
                        },
                        ClearanceSize {
                            size: "M18",
                            fit: [19.0, 20.0, 21.0],
                            dia: 30.0,
                            val: 19.5,
                        },
                        ClearanceSize {
                            size: "M20",
                            fit: [21.0, 22.0, 24.0],
                            dia: 34.0,
                            val: 21.5,
                        },
                        ClearanceSize {
                            size: "M22",
                            fit: [23.0, 24.0, 26.0],
                            dia: 36.0,
                            val: 23.5,
                        },
                        ClearanceSize {
                            size: "M24",
                            fit: [25.0, 26.0, 28.0],
                            dia: 40.0,
                            val: 25.5,
                        },
                        ClearanceSize {
                            size: "M27",
                            fit: [28.0, 30.0, 32.0],
                            dia: 45.0,
                            val: 28.5,
                        },
                        ClearanceSize {
                            size: "M30",
                            fit: [31.0, 33.0, 35.0],
                            dia: 48.0,
                            val: 32.0,
                        },
                        ClearanceSize {
                            size: "M33",
                            fit: [34.0, 36.0, 38.0],
                            dia: 53.0,
                            val: 35.0,
                        },
                        ClearanceSize {
                            size: "M36",
                            fit: [37.0, 39.0, 42.0],
                            dia: 57.0,
                            val: 38.0,
                        },
                        ClearanceSize {
                            size: "M39",
                            fit: [40.0, 42.0, 45.0],
                            dia: 60.0,
                            val: 41.0,
                        },
                        ClearanceSize {
                            size: "M42",
                            fit: [43.0, 45.0, 48.0],
                            dia: 65.0,
                            val: 44.0,
                        },
                        ClearanceSize {
                            size: "M45",
                            fit: [46.0, 48.0, 52.0],
                            dia: 71.0,
                            val: 47.0,
                        },
                        ClearanceSize {
                            size: "M48",
                            fit: [50.0, 52.0, 56.0],
                            dia: 75.0,
                            val: 50.0,
                        },
                    ],
                },
            },
            ClearanceFastenerType {
                fastener_type: "Cylindrical Head Hex Socket Screw + Washer GOST 12876-67",
                head_type: "CounterBore",
                record: &ClearanceRecord {
                    sizes: &[
                        ClearanceSize {
                            size: "M3",
                            fit: [3.2, 3.4, 3.6],
                            dia: 6.0,
                            val: 4.3,
                        },
                        ClearanceSize {
                            size: "M4",
                            fit: [4.3, 4.5, 4.8],
                            dia: 8.0,
                            val: 5.5,
                        },
                        ClearanceSize {
                            size: "M5",
                            fit: [5.3, 5.5, 5.8],
                            dia: 10.0,
                            val: 7.0,
                        },
                        ClearanceSize {
                            size: "M6",
                            fit: [6.4, 6.6, 7.0],
                            dia: 11.0,
                            val: 8.5,
                        },
                        ClearanceSize {
                            size: "M8",
                            fit: [8.4, 9.0, 10.0],
                            dia: 15.0,
                            val: 11.0,
                        },
                        ClearanceSize {
                            size: "M10",
                            fit: [10.5, 11.0, 12.0],
                            dia: 18.0,
                            val: 13.5,
                        },
                        ClearanceSize {
                            size: "M12",
                            fit: [13.0, 14.0, 15.0],
                            dia: 20.0,
                            val: 16.0,
                        },
                        ClearanceSize {
                            size: "M14",
                            fit: [15.0, 16.0, 17.0],
                            dia: 24.0,
                            val: 18.5,
                        },
                        ClearanceSize {
                            size: "M16",
                            fit: [17.0, 18.0, 19.0],
                            dia: 26.0,
                            val: 21.0,
                        },
                        ClearanceSize {
                            size: "M18",
                            fit: [19.0, 20.0, 21.0],
                            dia: 30.0,
                            val: 23.0,
                        },
                        ClearanceSize {
                            size: "M20",
                            fit: [21.0, 22.0, 24.0],
                            dia: 34.0,
                            val: 25.5,
                        },
                        ClearanceSize {
                            size: "M22",
                            fit: [23.0, 24.0, 26.0],
                            dia: 36.0,
                            val: 27.5,
                        },
                        ClearanceSize {
                            size: "M24",
                            fit: [25.0, 26.0, 28.0],
                            dia: 40.0,
                            val: 30.5,
                        },
                        ClearanceSize {
                            size: "M27",
                            fit: [28.0, 30.0, 32.0],
                            dia: 45.0,
                            val: 33.5,
                        },
                        ClearanceSize {
                            size: "M30",
                            fit: [31.0, 33.0, 35.0],
                            dia: 48.0,
                            val: 38.0,
                        },
                        ClearanceSize {
                            size: "M33",
                            fit: [34.0, 36.0, 38.0],
                            dia: 53.0,
                            val: 41.0,
                        },
                        ClearanceSize {
                            size: "M36",
                            fit: [37.0, 39.0, 42.0],
                            dia: 57.0,
                            val: 44.0,
                        },
                        ClearanceSize {
                            size: "M39",
                            fit: [40.0, 42.0, 45.0],
                            dia: 60.0,
                            val: 49.0,
                        },
                        ClearanceSize {
                            size: "M42",
                            fit: [43.0, 45.0, 48.0],
                            dia: 65.0,
                            val: 52.0,
                        },
                        ClearanceSize {
                            size: "M45",
                            fit: [46.0, 48.0, 52.0],
                            dia: 71.0,
                            val: 55.0,
                        },
                        ClearanceSize {
                            size: "M48",
                            fit: [50.0, 52.0, 56.0],
                            dia: 75.0,
                            val: 59.0,
                        },
                    ],
                },
            },
            ClearanceFastenerType {
                fastener_type: "Cylindrical Head Slotted Screw  GOST 12876-67",
                head_type: "CounterBore",
                record: &ClearanceRecord {
                    sizes: &[
                        ClearanceSize {
                            size: "M1",
                            fit: [1.1, 1.2, 1.3],
                            dia: 2.2,
                            val: 0.8,
                        },
                        ClearanceSize {
                            size: "M1,2",
                            fit: [1.3, 1.4, 1.5],
                            dia: 2.5,
                            val: 0.9,
                        },
                        ClearanceSize {
                            size: "M1,4",
                            fit: [1.5, 1.6, 1.8],
                            dia: 2.8,
                            val: 1.0,
                        },
                        ClearanceSize {
                            size: "M1,6",
                            fit: [1.7, 1.8, 2.0],
                            dia: 3.3,
                            val: 1.2,
                        },
                        ClearanceSize {
                            size: "M1,8",
                            fit: [2.0, 2.1, 2.2],
                            dia: 3.8,
                            val: 1.5,
                        },
                        ClearanceSize {
                            size: "M2",
                            fit: [2.2, 2.4, 2.6],
                            dia: 4.3,
                            val: 1.6,
                        },
                        ClearanceSize {
                            size: "M2,5",
                            fit: [2.7, 2.9, 3.1],
                            dia: 5.0,
                            val: 2.0,
                        },
                        ClearanceSize {
                            size: "M3",
                            fit: [3.2, 3.4, 3.6],
                            dia: 6.0,
                            val: 2.4,
                        },
                        ClearanceSize {
                            size: "M3,5",
                            fit: [3.7, 3.9, 4.2],
                            dia: 6.5,
                            val: 2.9,
                        },
                        ClearanceSize {
                            size: "M4",
                            fit: [4.3, 4.5, 4.8],
                            dia: 8.0,
                            val: 3.2,
                        },
                        ClearanceSize {
                            size: "M5",
                            fit: [5.3, 5.5, 5.8],
                            dia: 10.0,
                            val: 4.0,
                        },
                        ClearanceSize {
                            size: "M6",
                            fit: [6.4, 6.6, 7.0],
                            dia: 11.0,
                            val: 4.7,
                        },
                        ClearanceSize {
                            size: "M8",
                            fit: [8.4, 9.0, 10.0],
                            dia: 15.0,
                            val: 6.0,
                        },
                        ClearanceSize {
                            size: "M10",
                            fit: [10.5, 11.0, 12.0],
                            dia: 18.0,
                            val: 7.0,
                        },
                        ClearanceSize {
                            size: "M12",
                            fit: [13.0, 14.0, 15.0],
                            dia: 20.0,
                            val: 8.0,
                        },
                        ClearanceSize {
                            size: "M14",
                            fit: [15.0, 16.0, 17.0],
                            dia: 24.0,
                            val: 9.0,
                        },
                        ClearanceSize {
                            size: "M16",
                            fit: [17.0, 18.0, 19.0],
                            dia: 26.0,
                            val: 10.5,
                        },
                        ClearanceSize {
                            size: "M18",
                            fit: [19.0, 20.0, 21.0],
                            dia: 30.0,
                            val: 11.5,
                        },
                        ClearanceSize {
                            size: "M20",
                            fit: [21.0, 22.0, 24.0],
                            dia: 34.0,
                            val: 12.5,
                        },
                        ClearanceSize {
                            size: "M22",
                            fit: [23.0, 24.0, 26.0],
                            dia: 36.0,
                            val: 13.5,
                        },
                        ClearanceSize {
                            size: "M24",
                            fit: [25.0, 26.0, 28.0],
                            dia: 40.0,
                            val: 14.5,
                        },
                    ],
                },
            },
            ClearanceFastenerType {
                fastener_type: "Cylindrical Head Slotted Screw + Washer GOST 12876-67",
                head_type: "CounterBore",
                record: &ClearanceRecord {
                    sizes: &[
                        ClearanceSize {
                            size: "M2",
                            fit: [2.2, 2.4, 2.6],
                            dia: 4.3,
                            val: 2.2,
                        },
                        ClearanceSize {
                            size: "M2,5",
                            fit: [2.7, 2.9, 3.1],
                            dia: 5.0,
                            val: 2.7,
                        },
                        ClearanceSize {
                            size: "M3",
                            fit: [3.2, 3.4, 3.6],
                            dia: 6.0,
                            val: 3.3,
                        },
                        ClearanceSize {
                            size: "M3,5",
                            fit: [3.7, 3.9, 4.2],
                            dia: 6.5,
                            val: 3.8,
                        },
                        ClearanceSize {
                            size: "M4",
                            fit: [4.3, 4.5, 4.8],
                            dia: 8.0,
                            val: 4.5,
                        },
                        ClearanceSize {
                            size: "M5",
                            fit: [5.3, 5.5, 5.8],
                            dia: 10.0,
                            val: 5.5,
                        },
                        ClearanceSize {
                            size: "M6",
                            fit: [6.4, 6.6, 7.0],
                            dia: 11.0,
                            val: 6.5,
                        },
                        ClearanceSize {
                            size: "M8",
                            fit: [8.4, 9.0, 10.0],
                            dia: 15.0,
                            val: 8.0,
                        },
                        ClearanceSize {
                            size: "M10",
                            fit: [10.5, 11.0, 12.0],
                            dia: 18.0,
                            val: 9.5,
                        },
                        ClearanceSize {
                            size: "M12",
                            fit: [13.0, 14.0, 15.0],
                            dia: 20.0,
                            val: 11.0,
                        },
                        ClearanceSize {
                            size: "M14",
                            fit: [15.0, 16.0, 17.0],
                            dia: 24.0,
                            val: 12.5,
                        },
                        ClearanceSize {
                            size: "M16",
                            fit: [17.0, 18.0, 19.0],
                            dia: 26.0,
                            val: 14.0,
                        },
                        ClearanceSize {
                            size: "M18",
                            fit: [19.0, 20.0, 21.0],
                            dia: 30.0,
                            val: 15.0,
                        },
                        ClearanceSize {
                            size: "M20",
                            fit: [21.0, 22.0, 24.0],
                            dia: 34.0,
                            val: 16.5,
                        },
                        ClearanceSize {
                            size: "M22",
                            fit: [23.0, 24.0, 26.0],
                            dia: 36.0,
                            val: 17.5,
                        },
                        ClearanceSize {
                            size: "M24",
                            fit: [25.0, 26.0, 28.0],
                            dia: 40.0,
                            val: 19.5,
                        },
                    ],
                },
            },
            ClearanceFastenerType {
                fastener_type: "Countersunk Head GOST 12876-67",
                head_type: "CounterSink",
                record: &ClearanceRecord {
                    sizes: &[
                        ClearanceSize {
                            size: "M1",
                            fit: [1.1, 1.2, 1.3],
                            dia: 2.4,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M1,2",
                            fit: [1.3, 1.4, 1.5],
                            dia: 2.8,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M1,4",
                            fit: [1.5, 1.6, 1.8],
                            dia: 3.2,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M1,6",
                            fit: [1.7, 1.8, 2.3],
                            dia: 3.7,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M2",
                            fit: [2.2, 2.4, 2.6],
                            dia: 4.6,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M2,5",
                            fit: [2.7, 2.9, 3.1],
                            dia: 5.7,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M3",
                            fit: [3.2, 3.4, 3.6],
                            dia: 6.6,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M3,5",
                            fit: [3.7, 3.9, 4.2],
                            dia: 7.6,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M4",
                            fit: [4.3, 4.5, 4.8],
                            dia: 8.6,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M5",
                            fit: [5.3, 5.5, 5.8],
                            dia: 10.4,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M6",
                            fit: [6.4, 6.6, 7.0],
                            dia: 12.4,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M8",
                            fit: [8.4, 9.0, 10.0],
                            dia: 16.4,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M10",
                            fit: [10.5, 11.0, 12.0],
                            dia: 20.4,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M12",
                            fit: [13.0, 14.0, 15.0],
                            dia: 24.4,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M14",
                            fit: [15.0, 16.0, 17.0],
                            dia: 28.4,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M16",
                            fit: [17.0, 18.0, 19.0],
                            dia: 32.4,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M18",
                            fit: [19.0, 20.0, 21.0],
                            dia: 36.4,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M20",
                            fit: [21.0, 22.0, 24.0],
                            dia: 40.4,
                            val: 90.0,
                        },
                    ],
                },
            },
            ClearanceFastenerType {
                fastener_type: "Countersunk Head + Washer GOST 12876-67",
                head_type: "CounterSink",
                record: &ClearanceRecord {
                    sizes: &[
                        ClearanceSize {
                            size: "M3",
                            fit: [3.2, 3.4, 3.6],
                            dia: 7.0,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M4",
                            fit: [4.3, 4.5, 4.8],
                            dia: 9.0,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M5",
                            fit: [5.3, 5.5, 5.8],
                            dia: 11.5,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M6",
                            fit: [6.4, 6.6, 7.0],
                            dia: 14.5,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M8",
                            fit: [8.4, 9.0, 10.0],
                            dia: 18.5,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M10",
                            fit: [10.5, 11.0, 12.0],
                            dia: 22.0,
                            val: 90.0,
                        },
                        ClearanceSize {
                            size: "M12",
                            fit: [13.0, 14.0, 15.0],
                            dia: 26.0,
                            val: 90.0,
                        },
                    ],
                },
            },
        ],
    },
];

// ---------------------------------------------------------------------------
// Query layer (§6.5 `ClearanceHoleDataQuery`, §6.6 `ClearanceHoleInfo`,
// §6.7 the native lookup, §6.8 the reader's ordering and unit rules).
// ---------------------------------------------------------------------------

use crate::error::FeatureError;
use crate::feature::FeatureId;

/// The degrees-to-radians factor the reader applies to a CounterSink head
/// value (§6.7).
const ANGLE_FACTOR: f64 = 0.017453292519943295;

/// The length factor of an `mm` family (§6.8): the table ships millimetres
/// for every standard except the ANSI Unified one.
const MM_FACTOR: f64 = 0.1;

/// The length factor of an `inch` family (§6.8).
const INCH_FACTOR: f64 = 2.54;

/// The one standard whose family unit is inch, compared without regard to
/// case; every other standard is `mm` (§6.8, U-HO5).
const INCH_STANDARD: &str = "ANSI Unified Screw Threads";

/// The fit names the reader matches without regard to case (§6.7), in
/// `ClearanceHoleFits` numeric order.
const FIT_NAMES: [&str; 3] = ["Close", "Normal", "Loose"];

/// `ClearanceHoleFits`: the fit of a clearance key. The numeric values are the
/// wire values the creator compares as unsigned (a value greater than 2 fails
/// at `create`; the typed enum makes that automatic).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
#[repr(i32)]
pub enum ClearanceHoleFits {
    /// Close fit (index 0).
    Close = 0,
    /// Normal fit (index 1).
    Normal = 1,
    /// Loose fit (index 2).
    Loose = 2,
}

impl ClearanceHoleFits {
    /// The fit name the reader matches without regard to case.
    #[must_use]
    pub const fn name(self) -> &'static str {
        match self {
            Self::Close => "Close",
            Self::Normal => "Normal",
            Self::Loose => "Loose",
        }
    }
}

/// The fit index of a name (compared without regard to case), or `None` when
/// the name is none of the three (§6.7).
fn fit_index(fit_name: &str) -> Option<usize> {
    FIT_NAMES
        .iter()
        .position(|name| name.eq_ignore_ascii_case(fit_name))
}

/// The length factor of a family (§6.8): inch for the ANSI Unified standard
/// (compared without regard to case), `mm` for every other standard.
fn length_factor(standard: &str) -> f64 {
    if standard.eq_ignore_ascii_case(INCH_STANDARD) {
        INCH_FACTOR
    } else {
        MM_FACTOR
    }
}

/// Resolve a standard (§6.8 lookup rules): an exact map lookup first, then a
/// linear scan without regard to case taking the first match in map order.
/// The map iterates in ascending code-unit order, which for the shipped ASCII
/// keys is byte order; the const table is in file order, so the fallback
/// scan walks a sorted view of it.
fn resolve_standard<'a>(standard: &str) -> Option<&'a ClearanceStandard> {
    let mut ordered: Vec<&'a ClearanceStandard> = CLEARANCE_HOLE_DATA.iter().collect();
    ordered.sort_unstable_by_key(|record| record.standard);
    // Exact map lookup first.
    if let Some(record) = ordered.iter().find(|record| record.standard == standard) {
        return Some(*record);
    }
    // Case-insensitive fallback: first match in map order.
    ordered
        .into_iter()
        .find(|record| record.standard.eq_ignore_ascii_case(standard))
}

/// Resolve a fastener type within a standard: exact first, then case-insensitive
/// first match in map (code-unit ascending) order.
fn resolve_fastener_type<'a>(
    record: &'a ClearanceStandard,
    fastener_type: &str,
) -> Option<&'a ClearanceFastenerType> {
    let mut ordered: Vec<&'a ClearanceFastenerType> = record.fastener_types.iter().collect();
    ordered.sort_unstable_by_key(|fastener| fastener.fastener_type);
    // Exact map lookup first.
    if let Some(fastener) = ordered
        .iter()
        .find(|fastener| fastener.fastener_type == fastener_type)
    {
        return Some(*fastener);
    }
    // Case-insensitive fallback: first match in map order.
    ordered
        .into_iter()
        .find(|fastener| fastener.fastener_type.eq_ignore_ascii_case(fastener_type))
}

/// Resolve a size within a fastener type: exact only (case and separators
/// matter; GOST sizes keep their comma).
fn resolve_size<'a>(fastener: &'a ClearanceFastenerType, size: &str) -> Option<&'a ClearanceSize> {
    fastener.record.sizes.iter().find(|row| row.size == size)
}

/// The three numbers `Ns::HoleDataReader::getFastenerParameter` writes (§6.7),
/// in internal units. The reader writes the head diameter and the head value
/// first and the hole diameter last, so a lookup that finds the fastener key
/// but not the fit name leaves only the first two written.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct FastenerParameter {
    /// The hole diameter: the selected fit entry times the length factor.
    /// Written last; `None` when the fastener key was not found or the fit
    /// name matched none of the three.
    pub hole_diameter: Option<f64>,
    /// The head diameter: the row's `dia` times the length factor.
    pub head_diameter: Option<f64>,
    /// The head value: the row's `val` times the angle factor (degrees to
    /// radians) for a CounterSink record, otherwise times the length factor
    /// (a counterbore depth).
    pub head_value: Option<f64>,
}

/// `Ns::HoleDataReader::getFastenerParameter` (§6.7): the (standard, fastener
/// type, size, fit name) lookup. Standard and fastener type resolve exactly
/// first then case-insensitively in map order; size resolves exactly only. A
/// key that is not found writes nothing.
#[must_use]
pub fn get_fastener_parameter(
    standard: &str,
    fastener_type: &str,
    size: &str,
    fit_name: &str,
) -> FastenerParameter {
    let mut out = FastenerParameter {
        hole_diameter: None,
        head_diameter: None,
        head_value: None,
    };
    let Some(std_record) = resolve_standard(standard) else {
        return out;
    };
    let Some(fastener) = resolve_fastener_type(std_record, fastener_type) else {
        return out;
    };
    let Some(row) = resolve_size(fastener, size) else {
        return out;
    };
    // The three keys are found: the head diameter and the head value are
    // written first.
    let factor = length_factor(std_record.standard);
    out.head_diameter = Some(row.dia * factor);
    out.head_value = Some(if fastener.head_type.eq_ignore_ascii_case("CounterSink") {
        row.val * ANGLE_FACTOR
    } else {
        row.val * factor
    });
    // Only then does the fit name match (without regard to case).
    if let Some(index) = fit_index(fit_name) {
        out.hole_diameter = Some(row.fit[index] * factor);
    }
    out
}

/// `ClearanceHoleInfo` (§6.6): a lookup key into the clearance tables. The
/// three key strings are stored exactly as supplied (a lowercase key stays
/// lowercase; the size is unchanged). An info taken from a hole carries the
/// hole's [`FeatureId`], so [`ClearanceHoleInfo::redefine`] on it edits the
/// feature instead of replacing the standalone record.
#[derive(Clone, Debug)]
pub struct ClearanceHoleInfo {
    standard: String,
    fastener_type: String,
    size: String,
    fit: ClearanceHoleFits,
    valid: bool,
    owner: Option<FeatureId>,
}

impl ClearanceHoleInfo {
    /// `ClearanceHoleInfo.create(standard, fastenerType, size, fit)` (§6.6):
    /// builds a lookup key. Invalid strings fail at `create`, not later.
    /// Checks in order, each failing with code 3 and an invalid-argument
    /// message naming the argument: `standard`, then `fastenerType`, then
    /// `size` must each be present as a non-null string (an empty string
    /// passes this check); `fit` is compared as unsigned and must be at most
    /// 2 (the typed enum makes that automatic). Then the combination is looked
    /// up with [`get_fastener_parameter`] after converting the fit to its
    /// name; when the lookup fails, `create` fails with code 3 (a not-found
    /// message). Only then is the object built (an internal failure there is
    /// code 2 — the local build cannot fail, so it is not modelled).
    pub fn create(
        standard: Option<&str>,
        fastener_type: Option<&str>,
        size: Option<&str>,
        fit: ClearanceHoleFits,
    ) -> Result<Self, FeatureError> {
        let standard = standard.ok_or(FeatureError::NullArgument("standard"))?;
        let fastener_type = fastener_type.ok_or(FeatureError::NullArgument("fastenerType"))?;
        let size = size.ok_or(FeatureError::NullArgument("size"))?;
        Self::build(standard, fastener_type, size, fit, None)
    }

    /// The shared build path of `create` and `redefine`: the table lookup (whose
    /// numbers are discarded — §6.7) then the record. A failed lookup fails
    /// with code 3; the object is then built with the valid flag set.
    fn build(
        standard: &str,
        fastener_type: &str,
        size: &str,
        fit: ClearanceHoleFits,
        owner: Option<FeatureId>,
    ) -> Result<Self, FeatureError> {
        let parameter = get_fastener_parameter(standard, fastener_type, size, fit.name());
        // Through `create` the fit name is always one of the three, so a
        // missing hole diameter here is a fastener key the table does not
        // carry.
        if parameter.hole_diameter.is_none() {
            return Err(FeatureError::RequestFailedRuntime(format!(
                "clearance fastener not found: {standard} / {fastener_type} / {size}"
            )));
        }
        Ok(Self {
            standard: standard.to_owned(),
            fastener_type: fastener_type.to_owned(),
            size: size.to_owned(),
            fit,
            valid: true,
            owner,
        })
    }

    /// `standard`: the supplied string, unchanged.
    #[must_use]
    pub fn standard(&self) -> &str {
        &self.standard
    }

    /// `fastenerType`: the supplied string, unchanged.
    #[must_use]
    pub fn fastener_type(&self) -> &str {
        &self.fastener_type
    }

    /// `size`: the supplied string, unchanged.
    #[must_use]
    pub fn size(&self) -> &str {
        &self.size
    }

    /// `fit`: the stored fit.
    #[must_use]
    pub const fn fit(&self) -> ClearanceHoleFits {
        self.fit
    }

    /// The valid flag `HoleFeatureInput.setToClearanceHole` checks (§6.7): an
    /// info that built successfully is valid.
    #[must_use]
    pub const fn is_valid(&self) -> bool {
        self.valid
    }

    /// The hole this info was taken from, when it came from a feature (§6.6);
    /// `None` for a standalone info.
    #[must_use]
    pub const fn owner(&self) -> Option<FeatureId> {
        self.owner
    }

    /// Sets the hole this info belongs to (§6.6): an info stored on a hole
    /// feature carries the hole's [`FeatureId`], so a later
    /// [`ClearanceHoleInfo::redefine`] edits the feature instead of replacing
    /// the standalone record.
    pub fn set_owner(&mut self, owner: Option<FeatureId>) {
        self.owner = owner;
    }

    /// `ClearanceHoleInfo.redefine(standard, fastenerType, size, fit)` (§6.6,
    /// §6.7). On a standalone info (no hole) it validates the arguments in the
    /// same order as `create` (null standard, fastener type, size: code 3
    /// each; lookup failure: code 3) and replaces its own record. On an info
    /// taken from a hole it applies the roll-back gate first — only when the
    /// hole is parametric — then the same validation, then rebuilds a hole
    /// input from the feature, calls `setToClearanceHole` on it and re-executes
    /// it as an edit with its own undo label: the stored key changes, the
    /// geometry does not.
    pub fn redefine(
        &mut self,
        component: &mut crate::component::Component,
        standard: Option<&str>,
        fastener_type: Option<&str>,
        size: Option<&str>,
        fit: ClearanceHoleFits,
    ) -> Result<bool, FeatureError> {
        if let Some(hole) = self.owner {
            // The hole-owned path: the gate runs first (§6.7), before the
            // argument checks.
            return crate::hole::redefine_hole_clearance_info(
                component,
                hole,
                standard,
                fastener_type,
                size,
                fit,
            );
        }
        let standard = standard.ok_or(FeatureError::NullArgument("standard"))?;
        let fastener_type = fastener_type.ok_or(FeatureError::NullArgument("fastenerType"))?;
        let size = size.ok_or(FeatureError::NullArgument("size"))?;
        let rebuilt = Self::build(standard, fastener_type, size, fit, None)?;
        *self = rebuilt;
        Ok(true)
    }
}

/// `ClearanceHoleDataQuery` (§6.5): a utility with no model side effects. It
/// reads the local table compiled from fastener standards.
#[derive(Clone, Copy, Debug, Default)]
pub struct ClearanceHoleDataQuery;

impl ClearanceHoleDataQuery {
    /// `ClearanceHoleDataQuery.create()`: the query object. The original reports
    /// code 2 on construction failure; the local table always constructs, so
    /// this cannot fail.
    pub fn create() -> Result<Self, FeatureError> {
        Ok(Self)
    }

    /// `allStandards`: the untranslated standard keys from the table — the
    /// strings every other call expects. Map (code-unit ascending) order, not
    /// file order (§6.8, U-HO8).
    #[must_use]
    pub fn all_standards(&self) -> Vec<String> {
        let mut ordered: Vec<&'static ClearanceStandard> = CLEARANCE_HOLE_DATA.iter().collect();
        ordered.sort_unstable_by_key(|record| record.standard);
        ordered
            .into_iter()
            .map(|record| record.standard.to_owned())
            .collect()
    }

    /// `standardCustomName`: the localized name for the current UI language;
    /// empty string for an unknown standard. The local table carries no
    /// localization layer, so a known standard resolves to its own key.
    #[must_use]
    pub fn standard_custom_name(&self, standard: &str) -> String {
        resolve_standard(standard).map_or_else(String::new, |record| record.standard.to_owned())
    }

    /// `allFastenerTypes`: the fastener-type display names of a standard, in
    /// map (code-unit ascending) order; empty for an unknown standard.
    #[must_use]
    pub fn all_fastener_types(&self, standard: &str) -> Vec<String> {
        resolve_standard(standard).map_or_else(Vec::new, |record| {
            let mut ordered: Vec<&'static ClearanceFastenerType> =
                record.fastener_types.iter().collect();
            ordered.sort_unstable_by_key(|fastener| fastener.fastener_type);
            ordered
                .into_iter()
                .map(|fastener| fastener.fastener_type.to_owned())
                .collect()
        })
    }

    /// `allSizes`: the size labels of a (standard, fastener type) pair, in
    /// ascending normal-fit diameter order; empty for an unknown standard or
    /// fastener type. The shipped file has no two sizes of one type sharing a
    /// normal-fit value, so the size-string tie-break the reader applies is
    /// not observable here; it is kept for parity.
    #[must_use]
    pub fn all_sizes(&self, standard: &str, fastener_type: &str) -> Vec<String> {
        let Some(record) = resolve_standard(standard) else {
            return Vec::new();
        };
        let Some(fastener) = resolve_fastener_type(record, fastener_type) else {
            return Vec::new();
        };
        let mut ordered: Vec<&'static ClearanceSize> = fastener.record.sizes.iter().collect();
        // Ascending normal fit (index 1 of the triple); size-string order
        // breaks ties.
        ordered.sort_by(|left, right| {
            left.fit[1]
                .total_cmp(&right.fit[1])
                .then_with(|| left.size.cmp(right.size))
        });
        ordered.into_iter().map(|row| row.size.to_owned()).collect()
    }
}
