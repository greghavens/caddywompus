//! The electronics entity classes and their queryable properties (§8.2).
//!
//! The tool lists 60 classes in a fixed order. Every property carries a numeric id
//! that only orders the class's properties (ascending); it is never output. A
//! property's flag says whether it can be filtered and how:
//!
//! - [`Flag::Eq`]: filterable with `eq` only, no unit;
//! - [`Flag::Range`]: filterable with `eq`, `lt` and `gt`, no unit;
//! - [`Flag::RangeUnit`]: as `Range`, in the document grid unit;
//! - [`Flag::None`]: not filterable, no operators.

/// The value type of a property.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    /// `integer`.
    Int,
    /// `number`.
    Num,
    /// `string`.
    Str,
    /// `boolean`.
    Bool,
}

impl Kind {
    /// The `type` string of the schema resource.
    #[must_use]
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Int => "integer",
            Self::Num => "number",
            Self::Str => "string",
            Self::Bool => "boolean",
        }
    }
}

/// How a property can be filtered, and whether it is in the document grid unit.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Flag {
    /// Filterable with `eq`.
    Eq,
    /// Filterable with `eq`, `lt` and `gt`.
    Range,
    /// Filterable with `eq`, `lt` and `gt`; in the document grid unit.
    RangeUnit,
    /// Not filterable.
    None,
}

impl Flag {
    /// Whether the property can be filtered.
    #[must_use]
    pub const fn filterable(self) -> bool {
        !matches!(self, Self::None)
    }

    /// Whether the property supports `lt`/`gt`.
    #[must_use]
    pub const fn range(self) -> bool {
        matches!(self, Self::Range | Self::RangeUnit)
    }

    /// Whether the property is reported and filtered in the document grid unit.
    #[must_use]
    pub const fn grid_unit(self) -> bool {
        matches!(self, Self::RangeUnit)
    }

    /// The `operators` list of the schema resource.
    #[must_use]
    pub const fn operators(self) -> &'static [&'static str] {
        match self {
            Self::Eq => &["eq"],
            Self::Range | Self::RangeUnit => &["eq", "lt", "gt"],
            Self::None => &[],
        }
    }
}

/// One queryable property.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Prop {
    /// The ordering id (never output).
    pub id: u16,
    /// The property name.
    pub name: &'static str,
    /// The value type.
    pub kind: Kind,
    /// The filter flag.
    pub flag: Flag,
    /// What the property holds.
    pub description: &'static str,
}

/// One entity class.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct EntityClass {
    /// The class name (without the `electronics.` prefix).
    pub name: &'static str,
    /// What the class is.
    pub description: &'static str,
    /// The properties, in ascending id order.
    pub props: &'static [Prop],
}

impl EntityClass {
    /// The property with this exact name.
    #[must_use]
    pub fn prop(&self, name: &str) -> Option<&'static Prop> {
        self.props.iter().find(|p| p.name == name)
    }
}

/// The class with this exact name.
#[must_use]
pub fn class(name: &str) -> Option<&'static EntityClass> {
    CLASSES.iter().find(|c| c.name == name)
}

const fn p(id: u16, name: &'static str, kind: Kind, flag: Flag, description: &'static str) -> Prop {
    Prop {
        id,
        name,
        kind,
        flag,
        description,
    }
}

use Flag::{Eq as F, None as X, Range as R, RangeUnit as RU};
use Kind::{Bool as B, Int as I, Num as N, Str as S};

const OBJECT_ID: Prop = p(0, "object_id", I, F, "The object's own id.");
const SHEET_OID: Prop = p(
    2,
    "sheet_object_id",
    I,
    F,
    "Id of the sheet holding the object.",
);
const NAME: Prop = p(3, "name", S, F, "The name.");
const NAME_FIXED: Prop = p(3, "name", S, X, "The document's file path.");
const DESCRIPTION: Prop = p(4, "description", S, X, "The full description text.");
const DESCRIPTION_F: Prop = p(4, "description", S, F, "The full description text.");
const VALUE: Prop = p(5, "value", S, F, "The value text.");
const X_POS: Prop = p(8, "x", N, RU, "X coordinate.");
const Y_POS: Prop = p(9, "y", N, RU, "Y coordinate.");
const X_INT: Prop = p(8, "x", I, RU, "X coordinate.");
const Y_INT: Prop = p(9, "y", I, RU, "Y coordinate.");
const ANGLE: Prop = p(10, "angle", N, R, "Rotation in degrees.");
const MIRROR: Prop = p(11, "mirror", B, F, "Whether the object is mirrored.");
const LAYER: Prop = p(26, "layer", I, R, "Layer number.");
const SPIN: Prop = p(
    43,
    "spin",
    B,
    F,
    "Whether text keeps its reading direction.",
);
const SYMBOL_OID: Prop = p(51, "symbol_object_id", I, F, "Id of the owning symbol.");
const PACKAGE_OID: Prop = p(60, "package_object_id", I, F, "Id of the owning package.");
const HEADLINE: Prop = p(85, "headline", S, X, "First line of the description.");
const HEADLINE_F: Prop = p(85, "headline", S, F, "First line of the description.");
const COLUMN: Prop = p(87, "column", S, F, "Frame column label; '?' when unknown.");
const ROW: Prop = p(88, "row", S, F, "Frame row label; '?' when unknown.");
const LIBRARY_URN: Prop = p(92, "library_urn", S, F, "Reference of the parent library.");
const LIBRARY_VERSION: Prop = p(
    93,
    "library_version",
    I,
    R,
    "Version of the parent library.",
);
const LOCALLY_MODIFIED: Prop = p(
    94,
    "locally_modified",
    B,
    F,
    "Whether the object was changed locally.",
);
const LIBRARY_LOCALLY_MODIFIED: Prop = p(
    95,
    "library_locally_modified",
    B,
    F,
    "Whether the parent library was changed locally.",
);
const URN: Prop = p(96, "urn", S, F, "The object's own storage reference.");
const MODULE_OID: Prop = p(98, "module_object_id", I, F, "Id of the owning module.");
const LIBRARY: Prop = p(136, "library", S, F, "Name of the parent library.");
const BOARD_OID: Prop = p(137, "board_object_id", I, F, "Id of the owning board.");
const LIBRARY_OID: Prop = p(139, "library_object_id", I, F, "Id of the parent library.");
const LOCKED: Prop = p(140, "locked", B, F, "Whether the object itself is locked.");
const SIGNAL_OID: Prop = p(141, "signal_object_id", I, F, "Id of the connected signal.");
const EDITABLE: Prop = p(
    150,
    "editable",
    B,
    F,
    "False when the object or its layer is locked.",
);
const IS_LOCAL: Prop = p(
    158,
    "is_local",
    B,
    F,
    "Whether it exists only in this document.",
);
const X1: Prop = p(16, "x1", N, RU, "Minimum X of the bounds.");
const Y1: Prop = p(17, "y1", N, RU, "Minimum Y of the bounds.");
const X2: Prop = p(18, "x2", N, RU, "Maximum X of the bounds.");
const Y2: Prop = p(19, "y2", N, RU, "Maximum Y of the bounds.");
const X1I: Prop = p(16, "x1", I, RU, "Minimum X of the bounds.");
const Y1I: Prop = p(17, "y1", I, RU, "Minimum Y of the bounds.");
const X2I: Prop = p(18, "x2", I, RU, "Maximum X of the bounds.");
const Y2I: Prop = p(19, "y2", I, RU, "Maximum Y of the bounds.");
const ATTR_OID: Prop = p(
    0,
    "object_id",
    I,
    F,
    "Id derived from the owner and the name.",
);
const ATTR_DISPLAY: Prop = p(89, "display", I, X, "Display mode; always 0.");
const ATTR_CONSTANT: Prop = p(
    90,
    "constant",
    B,
    F,
    "Whether parts must ask before overriding.",
);
const ATTR_DEFAULT: Prop = p(
    91,
    "default_value",
    S,
    X,
    "The value of the next broader level, or empty.",
);
const ATTR_FROM_DEVICE: Prop = p(
    190,
    "from_device",
    B,
    X,
    "Whether the device defines the attribute.",
);
const ATTR_LEVEL: Prop = p(204, "level", I, X, "Level the shown value comes from.");
const DRILL_SYMBOL: Prop = p(67, "drill_symbol", I, R, "Drill-chart symbol code.");

/// Every class in the order the tool lists them.
pub static CLASSES: &[EntityClass] = &[
    EntityClass {
        name: "Bus",
        description: "A multi-signal bus drawn on a schematic sheet.",
        props: &[
            OBJECT_ID,
            SHEET_OID,
            NAME,
            p(
                169,
                "definition_object_id",
                I,
                F,
                "Id of the bus definition.",
            ),
        ],
    },
    EntityClass {
        name: "BusDefinition",
        description: "The logical identity shared by the bus wires of one scope.",
        props: &[
            OBJECT_ID,
            MODULE_OID,
            p(
                138,
                "schematic_object_id",
                I,
                F,
                "Id of the owning schematic.",
            ),
            p(167, "alias", S, F, "Alias; empty when anonymous."),
            p(168, "spec", S, F, "The full bus specification."),
        ],
    },
    EntityClass {
        name: "Circle",
        description: "A circle on a sheet, board, symbol or package.",
        props: &[
            OBJECT_ID,
            SHEET_OID,
            p(8, "x", N, RU, "Centre X."),
            p(9, "y", N, RU, "Centre Y."),
            p(22, "radius", N, RU, "Radius."),
            LAYER,
            p(27, "width", N, RU, "Outline width."),
            SYMBOL_OID,
            p(53, "diameter", N, RU, "Twice the radius."),
            PACKAGE_OID,
            BOARD_OID,
            EDITABLE,
        ],
    },
    EntityClass {
        name: "Contact",
        description: "A pad or contact point of a package.",
        props: &[
            OBJECT_ID,
            p(3, "name", S, F, "Pad name."),
            p(8, "x", N, RU, "X in package coordinates."),
            p(9, "y", N, RU, "Y in package coordinates."),
            PACKAGE_OID,
            p(66, "signal", S, F, "Name of the attached signal."),
        ],
    },
    EntityClass {
        name: "Element",
        description: "A component placed on the board.",
        props: &[
            OBJECT_ID,
            p(3, "name", S, F, "Reference designator."),
            VALUE,
            X_INT,
            Y_INT,
            ANGLE,
            MIRROR,
            SPIN,
            p(60, "package_object_id", I, F, "Id of the footprint."),
            p(
                86,
                "smashed",
                B,
                F,
                "Whether its texts were moved from their defaults.",
            ),
            COLUMN,
            ROW,
            p(103, "populate", B, F, "Whether it is fitted in assembly."),
            LOCKED,
            EDITABLE,
            p(
                156,
                "package3d_object_id",
                I,
                F,
                "Id of the linked 3D model.",
            ),
        ],
    },
    EntityClass {
        name: "Frame",
        description: "A drawing frame or title block.",
        props: &[
            OBJECT_ID,
            SHEET_OID,
            X1I,
            Y1I,
            X2I,
            Y2I,
            LAYER,
            p(27, "width", I, RU, "Width (x2 - x1)."),
            SYMBOL_OID,
            PACKAGE_OID,
            p(
                100,
                "border",
                I,
                R,
                "Visible edges: 1 bottom, 2 right, 4 top, 8 left.",
            ),
            p(
                107,
                "columns",
                I,
                R,
                "Column count; negative reverses the numbering.",
            ),
            p(
                108,
                "rows",
                I,
                R,
                "Row count; negative reverses the labelling.",
            ),
            BOARD_OID,
            EDITABLE,
            p(188, "height", I, RU, "Height (y2 - y1)."),
        ],
    },
    EntityClass {
        name: "Gate",
        description: "A gate of a device set.",
        props: &[
            OBJECT_ID,
            p(3, "name", S, F, "Gate name."),
            p(8, "x", N, RU, "Origin X."),
            p(9, "y", N, RU, "Origin Y."),
            p(14, "swap_level", I, R, "Swap level."),
            p(
                15,
                "add_level",
                I,
                R,
                "0 must, 1 can, 2 next, 3 request, 4 always.",
            ),
            p(51, "symbol_object_id", I, F, "Id of the gate's symbol."),
            p(152, "deviceset_object_id", I, F, "Id of the device set."),
            p(
                158,
                "is_local",
                B,
                F,
                "Whether the gate exists only in this schematic.",
            ),
            p(
                193,
                "position",
                S,
                X,
                "Origin as \"x,y\" in internal units.",
            ),
        ],
    },
    EntityClass {
        name: "Hole",
        description: "A drilled hole without plating.",
        props: &[
            OBJECT_ID,
            p(8, "x", N, RU, "Centre X."),
            p(9, "y", N, RU, "Centre Y."),
            p(53, "diameter", I, RU, "Diameter; equals the drill."),
            p(54, "drill", N, RU, "Drill diameter."),
            PACKAGE_OID,
            DRILL_SYMBOL,
            BOARD_OID,
            LOCKED,
            EDITABLE,
        ],
    },
    EntityClass {
        name: "Grid",
        description: "The drawing grid of the document.",
        props: &[
            OBJECT_ID,
            p(34, "grid_on", B, F, "Whether the grid is shown."),
            p(35, "grid_distance", N, RU, "Grid spacing."),
            p(
                36,
                "grid_unit",
                I,
                R,
                "Display unit: 0 mic, 1 mm, 2 mil, 3 inch.",
            ),
            p(
                37,
                "grid_unit_dist",
                I,
                R,
                "Unit of the spacing: 0 mic, 1 mm, 2 mil, 3 inch.",
            ),
            p(38, "grid_dots", B, F, "Dots instead of lines."),
            p(39, "grid_multiple", I, R, "Highlight every n-th line."),
        ],
    },
    EntityClass {
        name: "Instance",
        description: "A gate of a part placed on a sheet.",
        props: &[
            OBJECT_ID,
            p(1, "part_object_id", I, F, "Id of the part."),
            SHEET_OID,
            p(3, "name", S, F, "Part designator."),
            p(5, "value", S, F, "Part value."),
            p(7, "sheet", I, R, "Sheet number, counting from 1."),
            X_INT,
            Y_INT,
            ANGLE,
            MIRROR,
            p(13, "gate_object_id", I, F, "Id of the gate."),
            p(
                86,
                "smashed",
                B,
                F,
                "Whether its texts were moved from their defaults.",
            ),
            COLUMN,
            ROW,
        ],
    },
    EntityClass {
        name: "Junction",
        description: "A junction dot joining net wires.",
        props: &[
            OBJECT_ID,
            SHEET_OID,
            X_POS,
            Y_POS,
            p(53, "diameter", I, RU, "Dot diameter."),
            p(74, "net_object_id", I, F, "Id of the net."),
            p(75, "segment_object_id", I, F, "Id of the segment."),
        ],
    },
    EntityClass {
        name: "Label",
        description: "A net or bus name label on a segment.",
        props: &[
            OBJECT_ID,
            p(8, "x", N, RU, "Anchor X."),
            p(9, "y", N, RU, "Anchor Y."),
            ANGLE,
            MIRROR,
            LAYER,
            SPIN,
            p(74, "net_object_id", I, F, "Id of the net it names."),
            p(75, "segment_object_id", I, F, "Id of the segment."),
            p(84, "bus_object_id", I, F, "Id of the bus it names."),
            p(171, "xref", B, F, "Whether it shows a cross-reference."),
        ],
    },
    EntityClass {
        name: "Layer",
        description: "A drawing layer.",
        props: &[
            OBJECT_ID,
            p(3, "name", S, F, "Layer name."),
            p(6, "number", I, R, "Layer number."),
            p(30, "color", S, F, "Palette colour as ARGB hex."),
            p(31, "fill", I, R, "Fill pattern code."),
            p(32, "visible", B, F, "Whether the layer is shown."),
            p(33, "used", B, F, "Whether the layer holds objects."),
            p(120, "code", S, F, "Short layer code."),
            LOCKED,
        ],
    },
    EntityClass {
        name: "Module",
        description: "A hierarchical schematic block.",
        props: &[
            OBJECT_ID,
            NAME,
            DESCRIPTION,
            p(63, "dx", N, RU, "Block width."),
            p(64, "dy", N, RU, "Block height."),
            HEADLINE,
            p(97, "prefix", S, F, "Designator prefix of the parts inside."),
        ],
    },
    EntityClass {
        name: "ModuleInstance",
        description: "A module block placed on a sheet.",
        props: &[
            OBJECT_ID,
            SHEET_OID,
            NAME,
            p(7, "sheet", I, R, "Sheet number, counting from 1."),
            X_INT,
            Y_INT,
            ANGLE,
            MIRROR,
            p(16, "x1", I, RU, "Outline minimum X."),
            p(17, "y1", I, RU, "Outline minimum Y."),
            p(18, "x2", I, RU, "Outline maximum X."),
            p(19, "y2", I, RU, "Outline maximum Y."),
            COLUMN,
            ROW,
            p(98, "module_object_id", I, F, "Id of the module definition."),
            p(101, "module_variant", S, F, "Assembly variant used."),
            p(102, "offset", I, RU, "Name offset used in the hierarchy."),
        ],
    },
    EntityClass {
        name: "Net",
        description: "A schematic net.",
        props: &[
            OBJECT_ID,
            SHEET_OID,
            NAME,
            p(87, "column", S, F, "Frame columns of both ends."),
            p(88, "row", S, F, "Frame rows of both ends."),
            p(143, "net_class_number", I, R, "Net class number."),
        ],
    },
    EntityClass {
        name: "Signal",
        description: "A board signal.",
        props: &[
            OBJECT_ID,
            NAME,
            BOARD_OID,
            p(
                142,
                "airwires_hidden",
                B,
                F,
                "Whether its air wires are hidden.",
            ),
            p(143, "net_class_number", I, R, "Net class number."),
            p(180, "total_length", I, RU, "Routed copper length."),
            p(
                191,
                "air_wire_count",
                I,
                R,
                "Unrouted connections; 0 when fully routed.",
            ),
        ],
    },
    EntityClass {
        name: "Pad",
        description: "A through-hole pad.",
        props: &[
            OBJECT_ID,
            p(3, "name", S, F, "Pad name in the package."),
            p(8, "x", N, RU, "Centre X."),
            p(9, "y", N, RU, "Centre Y."),
            p(10, "angle", N, R, "Rotation, 0 to below 360 degrees."),
            p(49, "thermals", B, F, "Whether thermals are generated."),
            p(
                53,
                "diameter",
                I,
                RU,
                "Outer copper diameter; 0 takes the design rules.",
            ),
            p(54, "drill", I, RU, "Drill (slot width for a slot pad)."),
            p(
                55,
                "shape",
                I,
                R,
                "0 square, 1 round, 2 octagon, 3 long, 4 offset, 5 slot, 6 annulus, 7 thermal.",
            ),
            PACKAGE_OID,
            p(
                62,
                "contact_object_id",
                I,
                F,
                "Id of the contact (same as the pad).",
            ),
            p(65, "flags", I, R, "Bits: 1 stop, 2 thermals, 4 first."),
            p(66, "signal", S, F, "Connected signal name."),
            DRILL_SYMBOL,
            LOCKED,
            p(
                141,
                "signal_object_id",
                I,
                F,
                "Id of the signal, for a pad placed on a board.",
            ),
            EDITABLE,
            p(194, "center", S, X, "Centre as \"x,y\" in internal units."),
            p(197, "first", B, F, "Whether it is the package's first pad."),
            p(198, "slot_length", I, RU, "Slot length for the slot shape."),
            p(199, "solder_mask", I, R, "0 auto, 1 off, 2 offset."),
        ],
    },
    EntityClass {
        name: "Part",
        description: "A schematic part.",
        props: &[
            OBJECT_ID,
            p(3, "name", S, F, "Designator."),
            p(5, "value", S, F, "Value, or the net name for supply parts."),
            MODULE_OID,
            p(152, "deviceset_object_id", I, F, "Id of the device set."),
            p(153, "device_object_id", I, F, "Id of the device."),
            p(156, "package3d_object_id", I, F, "Id of the 3D package."),
        ],
    },
    EntityClass {
        name: "Pin",
        description: "A pin of a library symbol.",
        props: &[
            OBJECT_ID,
            NAME,
            p(8, "x", N, RU, "X relative to the symbol."),
            p(9, "y", N, RU, "Y relative to the symbol."),
            ANGLE,
            p(14, "swap_level", I, R, "Swap level."),
            p(
                32,
                "visible",
                I,
                R,
                "Label visibility: 0 off, 1 pad, 2 pin, 3 both.",
            ),
            SYMBOL_OID,
            p(62, "contact_object_id", I, F, "First mapped contact, or 0."),
            p(
                69,
                "direction",
                I,
                R,
                "0 nc, 1 in, 2 out, 3 io, 4 oc, 5 pwr, 6 pas, 7 hiz, 8 sup.",
            ),
            p(
                70,
                "function",
                I,
                R,
                "0 none, 1 dot, 2 clock, 3 dot and clock.",
            ),
            p(71, "length", I, RU, "Pin line length."),
            p(72, "net", S, F, "Connected net on the current schematic."),
            p(148, "route", I, R, "Route value of the connect map."),
            p(
                157,
                "pin_contact_ids",
                S,
                F,
                "Comma-separated mapped contact ids.",
            ),
            p(193, "position", S, X, "Connection point as \"x,y\"."),
        ],
    },
    EntityClass {
        name: "PinRef",
        description: "A link from a segment to an instance pin.",
        props: &[
            OBJECT_ID,
            p(1, "part_object_id", I, F, "Id of the part."),
            p(52, "parent_object_id", I, F, "Id of the immediate parent."),
            p(73, "pin_object_id", I, F, "Id of the pin."),
            p(74, "net_object_id", I, F, "Id of the net."),
            p(75, "segment_object_id", I, F, "Id of the segment."),
            p(76, "instance_object_id", I, F, "Id of the instance."),
        ],
    },
    EntityClass {
        name: "PolyCutout",
        description: "A cut-out polygon.",
        props: &[OBJECT_ID, LAYER, SYMBOL_OID, PACKAGE_OID, BOARD_OID],
    },
    EntityClass {
        name: "Spline",
        description: "A curved board trace.",
        props: &[
            OBJECT_ID,
            LAYER,
            p(27, "width", N, RU, "Trace width."),
            BOARD_OID,
            LOCKED,
            EDITABLE,
        ],
    },
    EntityClass {
        name: "PolyPour",
        description: "A filled copper pour.",
        props: &[
            OBJECT_ID,
            LAYER,
            p(27, "width", N, RU, "Outline width."),
            p(45, "isolate", N, RU, "Clearance to other copper."),
            p(46, "spacing", N, RU, "Hatch spacing."),
            p(47, "rank", I, R, "Priority among overlapping pours."),
            p(49, "thermals", B, F, "Whether thermals are generated."),
            p(50, "orphans", B, F, "Whether orphan islands are kept."),
            SYMBOL_OID,
            p(77, "hatched", B, F, "Whether the fill is hatched."),
            p(78, "thermal_width", N, RU, "Thermal spoke width."),
            SIGNAL_OID,
            EDITABLE,
            p(
                166,
                "fastfill",
                B,
                F,
                "Whether the sliver clean-up is skipped.",
            ),
            p(
                170,
                "fill_visible",
                B,
                F,
                "Whether the computed fill is drawn.",
            ),
            p(
                205,
                "fill_style",
                I,
                F,
                "0 solid, 1 orthogonal hatch, 2 diagonal hatch.",
            ),
            p(
                206,
                "connection_style",
                I,
                F,
                "0 thermal, 1 thermal at 45 degrees, 2 direct.",
            ),
        ],
    },
    EntityClass {
        name: "PolyShape",
        description: "A plain polygon.",
        props: &[
            OBJECT_ID,
            SHEET_OID,
            LAYER,
            SYMBOL_OID,
            PACKAGE_OID,
            BOARD_OID,
            EDITABLE,
        ],
    },
    EntityClass {
        name: "Port",
        description: "A port of a module block.",
        props: &[
            OBJECT_ID,
            NAME,
            p(8, "x", N, RU, "Graphic origin X, from the first instance."),
            p(9, "y", N, RU, "Graphic origin Y, from the first instance."),
            p(
                69,
                "direction",
                I,
                R,
                "0 nc, 1 in, 2 out, 3 io, 4 oc, 5 pwr, 6 pas, 7 hiz.",
            ),
            MODULE_OID,
            p(
                100,
                "border",
                I,
                R,
                "Block edge: 0 bottom, 1 right, 2 top, 3 left.",
            ),
            p(
                161,
                "side",
                I,
                R,
                "Outline side: 0 bottom, 1 right, 2 top, 3 left.",
            ),
            p(
                162,
                "port_side_coord",
                I,
                RU,
                "Offset from the centre of the side.",
            ),
            p(163, "is_bus", B, F, "Whether it exports a bus."),
        ],
    },
    EntityClass {
        name: "PortInst",
        description: "A port drawn on a placed module block.",
        props: &[
            OBJECT_ID,
            X_INT,
            Y_INT,
            p(84, "bus_object_id", I, F, "Id of the connected bus."),
            p(
                110,
                "module_inst_object_id",
                I,
                F,
                "Id of the module instance.",
            ),
            p(111, "port_object_id", I, F, "Id of the port."),
            p(161, "side", I, R, "0 bottom, 1 right, 2 top, 3 left."),
            p(162, "port_side_coord", I, RU, "Position along the side."),
        ],
    },
    EntityClass {
        name: "PortRef",
        description: "A link from a port to a segment.",
        props: &[
            OBJECT_ID,
            p(
                74,
                "net_object_id",
                I,
                F,
                "Id of the net on the other side.",
            ),
            p(75, "segment_object_id", I, F, "Id of the segment."),
            p(
                110,
                "module_inst_object_id",
                I,
                F,
                "Id of the module instance.",
            ),
            p(111, "port_object_id", I, F, "Id of the port."),
            p(160, "port_inst_object_id", I, F, "Id of the port instance."),
        ],
    },
    EntityClass {
        name: "Rectangle",
        description: "A rectangle.",
        props: &[
            OBJECT_ID,
            SHEET_OID,
            p(8, "x", N, RU, "Centre X."),
            p(9, "y", N, RU, "Centre Y."),
            ANGLE,
            p(16, "x1", N, RU, "First corner X."),
            p(17, "y1", N, RU, "First corner Y."),
            p(18, "x2", N, RU, "Second corner X."),
            p(19, "y2", N, RU, "Second corner Y."),
            LAYER,
            p(27, "width", N, RU, "Width before rotation."),
            SYMBOL_OID,
            PACKAGE_OID,
            BOARD_OID,
            EDITABLE,
            p(188, "height", N, RU, "Height before rotation."),
        ],
    },
    EntityClass {
        name: "Segment",
        description: "One connected piece of a net or bus on a sheet.",
        props: &[
            OBJECT_ID,
            p(74, "net_object_id", I, F, "Id of the net."),
            p(84, "bus_object_id", I, F, "Id of the bus."),
            p(180, "total_length", I, RU, "Sum of its wire lengths."),
        ],
    },
    EntityClass {
        name: "Sheet",
        description: "A schematic sheet.",
        props: &[
            OBJECT_ID,
            NAME,
            DESCRIPTION,
            p(6, "number", I, R, "Sheet number."),
            X1,
            Y1,
            X2,
            Y2,
            HEADLINE,
            p(
                98,
                "module_object_id",
                I,
                F,
                "Id of the module holding the sheet.",
            ),
        ],
    },
    EntityClass {
        name: "Schematic",
        description: "The schematic document.",
        props: &[
            p(0, "objectId", I, F, "The object's own id."),
            NAME_FIXED,
            DESCRIPTION,
            HEADLINE,
            p(131, "checked", B, F, "Whether it was checked recently."),
            p(132, "xrefLabel", S, X, "Cross-reference label format."),
            p(133, "xrefPart", S, X, "Cross-reference part format."),
            p(
                134,
                "alwaysVectorFont",
                I,
                F,
                "Bit 0 persistent, bit 1 session.",
            ),
            p(135, "verticalText", I, F, "Vertical text mode."),
        ],
    },
    EntityClass {
        name: "Board",
        description: "The board document.",
        props: &[
            OBJECT_ID,
            NAME_FIXED,
            DESCRIPTION,
            HEADLINE,
            p(131, "checked", B, F, "Whether it was checked recently."),
        ],
    },
    EntityClass {
        name: "Library",
        description: "A component library.",
        props: &[
            OBJECT_ID,
            p(3, "name", S, F, "Path or name."),
            DESCRIPTION,
            HEADLINE,
            p(
                139,
                "library_object_id",
                S,
                F,
                "The library's reference id.",
            ),
            p(
                150,
                "editable",
                B,
                F,
                "Whether the user can edit the library.",
            ),
        ],
    },
    EntityClass {
        name: "Smd",
        description: "A surface-mount pad.",
        props: &[
            OBJECT_ID,
            p(3, "name", S, F, "Pad name in the package."),
            p(8, "x", N, RU, "Centre X."),
            p(9, "y", N, RU, "Centre Y."),
            p(10, "angle", N, R, "Rotation, 0 to below 360 degrees."),
            p(26, "layer", I, R, "Top or bottom copper layer."),
            p(49, "thermals", B, F, "Whether thermals are generated."),
            p(59, "roundness", I, R, "Corner rounding in percent."),
            PACKAGE_OID,
            p(
                62,
                "contact_object_id",
                I,
                F,
                "Id of the contact (same as the pad).",
            ),
            p(63, "dx", I, RU, "Size along X before rotation."),
            p(64, "dy", I, RU, "Size along Y before rotation."),
            p(65, "flags", I, R, "Bits: 1 stop, 2 thermals, 4 cream."),
            p(66, "signal", S, F, "Connected signal name."),
            LOCKED,
            EDITABLE,
            p(194, "center", S, X, "Centre as \"x,y\" in internal units."),
            p(195, "stop", B, F, "Solder-mask opening."),
            p(196, "cream", B, F, "Solder paste."),
        ],
    },
    EntityClass {
        name: "Symbol",
        description: "A library symbol.",
        props: &[
            OBJECT_ID,
            NAME,
            DESCRIPTION,
            X1,
            Y1,
            X2,
            Y2,
            HEADLINE,
            LIBRARY_URN,
            LIBRARY_VERSION,
            LOCALLY_MODIFIED,
            LIBRARY_LOCALLY_MODIFIED,
            URN,
            LIBRARY,
            LIBRARY_OID,
            p(
                158,
                "is_local",
                B,
                F,
                "Whether the symbol exists only in this schematic.",
            ),
        ],
    },
    EntityClass {
        name: "DeviceSet",
        description: "A library device set.",
        props: &[
            OBJECT_ID,
            NAME,
            DESCRIPTION_F,
            p(16, "x1", I, RU, "Preview minimum X."),
            p(17, "y1", I, RU, "Preview minimum Y."),
            p(18, "x2", I, RU, "Preview maximum X."),
            p(19, "y2", I, RU, "Preview maximum Y."),
            HEADLINE_F,
            LIBRARY_URN,
            LIBRARY_VERSION,
            LOCALLY_MODIFIED,
            LIBRARY_LOCALLY_MODIFIED,
            URN,
            p(97, "prefix", S, F, "Designator prefix."),
            LIBRARY,
            LIBRARY_OID,
            p(151, "user_value", B, F, "Whether parts take a user value."),
        ],
    },
    EntityClass {
        name: "Device",
        description: "A device of a device set.",
        props: &[
            OBJECT_ID,
            NAME,
            p(4, "description", S, F, "The device set's description."),
            p(16, "x1", I, RU, "Preview minimum X."),
            p(17, "y1", I, RU, "Preview minimum Y."),
            p(18, "x2", I, RU, "Preview maximum X."),
            p(19, "y2", I, RU, "Preview maximum Y."),
            p(
                60,
                "package_object_id",
                I,
                F,
                "Id of the assigned package, or 0.",
            ),
            HEADLINE_F,
            LIBRARY_URN,
            LIBRARY_VERSION,
            p(97, "prefix", S, F, "Designator prefix."),
            LIBRARY,
            LIBRARY_OID,
            p(152, "device_set_object_id", I, F, "Id of the device set."),
            IS_LOCAL,
            p(
                159,
                "package_3d_object_ids",
                S,
                F,
                "Comma-separated 3D package ids.",
            ),
        ],
    },
    EntityClass {
        name: "Package",
        description: "A 2D footprint.",
        props: &[
            OBJECT_ID,
            NAME,
            DESCRIPTION,
            X1,
            Y1,
            X2,
            Y2,
            HEADLINE,
            LIBRARY_URN,
            LIBRARY_VERSION,
            LOCALLY_MODIFIED,
            LIBRARY_LOCALLY_MODIFIED,
            URN,
            LIBRARY,
            LIBRARY_OID,
        ],
    },
    EntityClass {
        name: "Package3D",
        description: "A 3D package model.",
        props: &[
            OBJECT_ID,
            NAME,
            DESCRIPTION,
            HEADLINE,
            LIBRARY_URN,
            LIBRARY_VERSION,
            LOCALLY_MODIFIED,
            LIBRARY_LOCALLY_MODIFIED,
            URN,
            p(136, "library", S, F, "Name of the parent container."),
            LIBRARY_OID,
            p(
                153,
                "device_object_id",
                I,
                F,
                "Id of the attached device, or 0.",
            ),
        ],
    },
    EntityClass {
        name: "Technology",
        description: "A technology of a device.",
        props: &[
            OBJECT_ID,
            NAME,
            p(153, "device_object_id", I, F, "Id of the device."),
            p(
                203,
                "part_name",
                S,
                F,
                "Name given to parts made in this technology.",
            ),
        ],
    },
    EntityClass {
        name: "Text",
        description: "A text object.",
        props: &[
            OBJECT_ID,
            SHEET_OID,
            p(5, "value", S, F, "The text."),
            p(8, "x", I, RU, "Origin X."),
            p(9, "y", I, RU, "Origin Y."),
            ANGLE,
            MIRROR,
            LAYER,
            p(
                41,
                "font",
                I,
                R,
                "0 vector, 1 proportional, 2 fixed, 3 custom.",
            ),
            p(
                42,
                "ratio",
                I,
                R,
                "Vector stroke width, percent of the size.",
            ),
            SPIN,
            p(44, "size", I, RU, "Character height."),
            SYMBOL_OID,
            PACKAGE_OID,
            p(75, "segment_object_id", I, F, "Id of the segment."),
            p(82, "align", I, R, "Alignment code 0 to 8."),
            p(
                83,
                "line_distance",
                I,
                R,
                "Line spacing, percent of the size.",
            ),
            BOARD_OID,
            EDITABLE,
        ],
    },
    EntityClass {
        name: "VariantDef",
        description: "An assembly variant definition.",
        props: &[
            OBJECT_ID,
            p(3, "name", S, F, "Variant name."),
            MODULE_OID,
            BOARD_OID,
            p(
                138,
                "schematic_object_id",
                I,
                F,
                "Id of the owning schematic.",
            ),
            p(219, "active", B, F, "Whether it is the current variant."),
        ],
    },
    EntityClass {
        name: "Variant",
        description: "A part's settings in one assembly variant.",
        props: &[
            OBJECT_ID,
            p(1, "part_object_id", I, F, "Id of the part."),
            p(3, "name", S, F, "Variant name."),
            VALUE,
            p(103, "populate", B, F, "False means do not populate."),
            p(104, "technology", S, F, "Technology."),
            p(
                106,
                "variant_def_object_id",
                I,
                F,
                "Id of the variant definition.",
            ),
        ],
    },
    EntityClass {
        name: "Via",
        description: "A via.",
        props: &[
            OBJECT_ID,
            p(8, "x", N, RU, "Centre X."),
            p(9, "y", N, RU, "Centre Y."),
            p(
                53,
                "diameter",
                N,
                RU,
                "Diameter; 0 takes the minimum annular ring.",
            ),
            p(54, "drill", N, RU, "Drill."),
            p(
                55,
                "shape",
                I,
                R,
                "Outer-layer shape: 0 square, 1 round, 2 octagon.",
            ),
            p(65, "flags", I, R, "Mask flag: 0 tented, 1 stop."),
            DRILL_SYMBOL,
            LOCKED,
            SIGNAL_OID,
            p(146, "start_layer", I, R, "Upper layer of the span."),
            p(147, "end_layer", I, R, "Lower layer of the span."),
            EDITABLE,
            p(199, "solder_mask", I, R, "0 auto, 1 tented, 2 offset."),
        ],
    },
    EntityClass {
        name: "ContactRef",
        description: "A link from a placed contact to a board signal.",
        props: &[
            OBJECT_ID,
            p(8, "x", I, RU, "Board X after placement."),
            p(9, "y", I, RU, "Board Y after placement."),
            p(61, "element_object_id", I, F, "Id of the element."),
            p(62, "contact_object_id", I, F, "Id of the contact."),
            SIGNAL_OID,
            p(148, "route", I, R, "Routing mode."),
            p(149, "route_tag", S, F, "Route tag."),
            p(211, "name", S, F, "Element and contact joined with a dot."),
        ],
    },
    EntityClass {
        name: "Wire",
        description: "A wire on a sheet, board, symbol or package.",
        props: &[
            OBJECT_ID,
            SHEET_OID,
            p(16, "x1", I, RU, "Start X."),
            p(17, "y1", I, RU, "Start Y."),
            p(18, "x2", I, RU, "End X."),
            p(19, "y2", I, RU, "End Y."),
            p(20, "xc", I, RU, "Arc centre X."),
            p(21, "yc", I, RU, "Arc centre Y."),
            p(22, "radius", I, RU, "Arc radius."),
            p(23, "angle1", N, R, "Arc start angle."),
            p(24, "angle2", N, R, "Arc end angle."),
            p(25, "curve", N, R, "0 straight, otherwise the arc angle."),
            LAYER,
            p(27, "width", I, RU, "Width."),
            p(28, "cap", I, R, "0 flat, 1 round."),
            p(
                29,
                "style",
                I,
                R,
                "0 continuous, 1 long dash, 2 short dash, 3 dash-dot.",
            ),
            SYMBOL_OID,
            p(52, "parent_object_id", I, F, "Id of the direct parent."),
            PACKAGE_OID,
            p(71, "length", I, RU, "Length (arc length when curved)."),
            p(75, "segment_object_id", I, F, "Id of the segment."),
            p(79, "poly_shape_object_id", I, F, "Id of the polygon shape."),
            p(80, "poly_pour_object_id", I, F, "Id of the copper pour."),
            p(81, "poly_cutout_object_id", I, F, "Id of the cut-out."),
            BOARD_OID,
            SIGNAL_OID,
            EDITABLE,
            p(176, "start_point_x", I, RU, "Start X."),
            p(177, "start_point_y", I, RU, "Start Y."),
            p(178, "end_point_x", I, RU, "End X."),
            p(179, "end_point_y", I, RU, "End Y."),
        ],
    },
    EntityClass {
        name: "AirWire",
        description: "An unrouted connection.",
        props: &[
            OBJECT_ID,
            p(71, "length", I, RU, "Straight distance."),
            BOARD_OID,
            SIGNAL_OID,
            p(176, "start_point_x", I, RU, "Start X."),
            p(177, "start_point_y", I, RU, "Start Y."),
            p(178, "end_point_x", I, RU, "End X."),
            p(179, "end_point_y", I, RU, "End Y."),
            p(
                216,
                "start_contact",
                I,
                X,
                "Contact reference at the start, or 0.",
            ),
            p(
                217,
                "end_contact",
                I,
                X,
                "Contact reference at the end, or 0.",
            ),
        ],
    },
    EntityClass {
        name: "Dimension",
        description: "A dimension annotation.",
        props: &[
            OBJECT_ID,
            SHEET_OID,
            p(16, "x1", I, RU, "First point X."),
            p(17, "y1", I, RU, "First point Y."),
            p(18, "x2", I, RU, "Second point X."),
            p(19, "y2", I, RU, "Second point Y."),
            LAYER,
            p(27, "width", I, RU, "Line and arrow width."),
            p(42, "ratio", I, R, "Text stroke, percent of the size."),
            p(44, "size", I, RU, "Text height."),
            SYMBOL_OID,
            PACKAGE_OID,
            p(
                112,
                "dimension_type",
                I,
                R,
                "0 parallel, 1 horizontal, 2 vertical, 3 radius, 4 diameter, 5 angle, 6 leader.",
            ),
            p(
                113,
                "extension_width",
                I,
                RU,
                "Extension line width; 0 uses the width.",
            ),
            p(114, "extension_length", I, RU, "Overshoot; 0 is automatic."),
            p(
                115,
                "extension_offset",
                I,
                RU,
                "Gap from the measured point.",
            ),
            p(116, "x3", I, RU, "Third point X."),
            p(117, "y3", I, RU, "Third point Y."),
            p(
                118,
                "unit",
                I,
                R,
                "Displayed unit: 0 mic, 1 mm, 2 mil, 3 inch.",
            ),
            p(119, "precision", I, R, "Decimals, 0 to 9."),
            BOARD_OID,
            EDITABLE,
            p(192, "unit_visible", B, F, "Whether the unit name is shown."),
        ],
    },
    EntityClass {
        name: "UnconnectMark",
        description: "A no-connect mark on a pin.",
        props: &[
            OBJECT_ID,
            SHEET_OID,
            X_POS,
            Y_POS,
            p(73, "pin_object_id", I, F, "Id of the pin."),
            p(76, "instance_object_id", I, F, "Id of the instance."),
        ],
    },
    EntityClass {
        name: "NetClass",
        description: "A net class.",
        props: &[
            OBJECT_ID,
            NAME,
            p(6, "number", I, R, "Class index; 0 is the default class."),
            p(27, "width", I, RU, "Default trace width."),
            p(54, "drill", I, RU, "Minimum drill."),
            p(189, "clearance", I, RU, "Clearance within the class."),
        ],
    },
    EntityClass {
        name: "Error",
        description: "An electrical or design rule check finding.",
        props: &[
            p(0, "object_id", I, F, "The finding's handle."),
            p(4, "description", S, F, "The full message."),
            p(7, "sheet", I, R, "Sheet number; 0 without a schematic."),
            p(8, "x", I, RU, "Location X."),
            p(9, "y", I, RU, "Location Y."),
            p(26, "layer", I, R, "Layer; 0 on a schematic."),
            p(120, "code", I, R, "Error code."),
            p(121, "module_name", S, F, "Module name."),
            p(122, "s1", S, F, "Context parameter 1."),
            p(123, "s2", S, F, "Context parameter 2."),
            p(124, "s3", S, F, "Context parameter 3."),
            p(125, "s4", S, F, "Context parameter 4."),
            p(126, "s5", S, F, "Context parameter 5."),
            p(127, "s6", S, F, "Context parameter 6."),
            p(128, "signature", S, F, "Stable de-duplication key."),
            p(129, "state", I, R, "0 active, 1 processed, 2 approved."),
            p(
                130,
                "type",
                I,
                R,
                "0 warning, 1 failure, 2 consistency, 3 airwire.",
            ),
        ],
    },
    EntityClass {
        name: "PortNetMappingEntry",
        description: "How a bus inside a module meets a bus on the parent sheet.",
        props: &[
            p(
                164,
                "internal_bus_spec",
                S,
                X,
                "Bus specification inside the module.",
            ),
            p(
                165,
                "external_bus_spec",
                S,
                X,
                "Bus specification on the parent sheet.",
            ),
        ],
    },
    EntityClass {
        name: "InstancePin",
        description: "A pin of a placed gate.",
        props: &[
            NAME,
            p(8, "x", N, RU, "X on the sheet."),
            p(9, "y", N, RU, "Y on the sheet."),
            p(72, "net", S, F, "Connected net; empty when unconnected."),
            p(73, "pin_object_id", I, F, "Id of the pin."),
            p(
                74,
                "net_object_id",
                I,
                F,
                "Id of the net; 0 when unconnected.",
            ),
            p(76, "instance_object_id", I, F, "Id of the instance."),
            p(186, "pad_numbers", S, X, "Space-separated mapped pads."),
            p(
                187,
                "unconnect_marked",
                B,
                F,
                "Whether a no-connect mark sits on it.",
            ),
        ],
    },
    EntityClass {
        name: "PartAttribute",
        description: "An attribute of a schematic part.",
        props: &[
            ATTR_OID,
            p(1, "part_object_id", I, F, "Id of the part."),
            NAME,
            p(5, "value", S, F, "The part's own value."),
            ATTR_DISPLAY,
            p(90, "constant", B, F, "Whether the device fixes the value."),
            p(91, "default_value", S, X, "The library's value."),
            p(190, "from_device", B, X, "Whether the device defines it."),
            p(204, "level", I, X, "Always 0."),
        ],
    },
    EntityClass {
        name: "TechnologyAttribute",
        description: "An attribute of a technology.",
        props: &[
            ATTR_OID,
            NAME,
            VALUE,
            ATTR_DISPLAY,
            ATTR_CONSTANT,
            ATTR_DEFAULT,
            p(155, "technology_object_id", I, F, "Id of the technology."),
            p(190, "from_device", B, X, "Always true."),
            p(
                204,
                "level",
                I,
                X,
                "1 technology, 2 device, 3 device set, 4 library.",
            ),
        ],
    },
    EntityClass {
        name: "DocumentAttribute",
        description: "An attribute of a board or schematic.",
        props: &[
            p(0, "object_id", I, F, "Id derived from the name."),
            NAME,
            VALUE,
            ATTR_DISPLAY,
            p(90, "constant", B, F, "Always false."),
            p(91, "default_value", S, X, "Always empty."),
            p(190, "from_device", B, X, "Always false."),
            p(204, "level", I, X, "Always 0."),
        ],
    },
    EntityClass {
        name: "LibraryAttribute",
        description: "An attribute of a library.",
        props: &[
            ATTR_OID,
            NAME,
            VALUE,
            ATTR_CONSTANT,
            ATTR_DEFAULT,
            p(139, "owner_object_id", I, F, "Id of the owning library."),
            ATTR_FROM_DEVICE,
            ATTR_LEVEL,
        ],
    },
    EntityClass {
        name: "DeviceSetAttribute",
        description: "An attribute of a device set.",
        props: &[
            ATTR_OID,
            NAME,
            VALUE,
            ATTR_CONSTANT,
            ATTR_DEFAULT,
            p(152, "owner_object_id", I, F, "Id of the owning device set."),
            ATTR_FROM_DEVICE,
            ATTR_LEVEL,
        ],
    },
    EntityClass {
        name: "DeviceAttribute",
        description: "An attribute of a device.",
        props: &[
            ATTR_OID,
            NAME,
            VALUE,
            ATTR_CONSTANT,
            ATTR_DEFAULT,
            p(153, "owner_object_id", I, F, "Id of the owning device."),
            ATTR_FROM_DEVICE,
            ATTR_LEVEL,
        ],
    },
];

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sixty_classes_with_ascending_unique_ids() {
        assert_eq!(CLASSES.len(), 60);
        assert_eq!(CLASSES[0].name, "Bus");
        assert_eq!(CLASSES[59].name, "DeviceAttribute");
        for class in CLASSES {
            for pair in class.props.windows(2) {
                assert!(pair[0].id < pair[1].id, "{} {}", class.name, pair[1].name);
            }
        }
    }
}
