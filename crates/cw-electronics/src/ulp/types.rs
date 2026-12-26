//! Data types, object types and the member tables of the object types.

/// Object types of the drawing model.
#[allow(missing_docs)]
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum ObjType {
    Arc,
    Area,
    Attribute,
    Board,
    Bus,
    Circle,
    Class,
    Contact,
    ContactRef,
    Device,
    DeviceSet,
    Dimension,
    Element,
    Error,
    Footprint,
    Frame,
    Gate,
    Grid,
    Hole,
    Instance,
    Junction,
    Label,
    Layer,
    Library,
    Module,
    ModuleInst,
    Net,
    Package3d,
    Pad,
    Part,
    Pin,
    PinRef,
    Polygon,
    Port,
    PortRef,
    Rectangle,
    Schematic,
    Segment,
    Sheet,
    Signal,
    Smd,
    Symbol,
    Text,
    Variant,
    VariantDef,
    Via,
    Wire,
}

impl ObjType {
    /// The type for a `UL_...` name (`UL_PACKAGE` is the legacy name of `UL_FOOTPRINT`).
    pub fn from_name(name: &str) -> Option<Self> {
        use ObjType::*;
        Some(match name {
            "UL_ARC" => Arc,
            "UL_AREA" => Area,
            "UL_ATTRIBUTE" => Attribute,
            "UL_BOARD" => Board,
            "UL_BUS" => Bus,
            "UL_CIRCLE" => Circle,
            "UL_CLASS" => Class,
            "UL_CONTACT" => Contact,
            "UL_CONTACTREF" => ContactRef,
            "UL_DEVICE" => Device,
            "UL_DEVICESET" => DeviceSet,
            "UL_DIMENSION" => Dimension,
            "UL_ELEMENT" => Element,
            "UL_ERROR" => Error,
            "UL_FOOTPRINT" | "UL_PACKAGE" => Footprint,
            "UL_FRAME" => Frame,
            "UL_GATE" => Gate,
            "UL_GRID" => Grid,
            "UL_HOLE" => Hole,
            "UL_INSTANCE" => Instance,
            "UL_JUNCTION" => Junction,
            "UL_LABEL" => Label,
            "UL_LAYER" => Layer,
            "UL_LIBRARY" => Library,
            "UL_MODULE" => Module,
            "UL_MODULEINST" => ModuleInst,
            "UL_NET" => Net,
            "UL_PACKAGE3D" => Package3d,
            "UL_PAD" => Pad,
            "UL_PART" => Part,
            "UL_PIN" => Pin,
            "UL_PINREF" => PinRef,
            "UL_POLYGON" => Polygon,
            "UL_PORT" => Port,
            "UL_PORTREF" => PortRef,
            "UL_RECTANGLE" => Rectangle,
            "UL_SCHEMATIC" => Schematic,
            "UL_SEGMENT" => Segment,
            "UL_SHEET" => Sheet,
            "UL_SIGNAL" => Signal,
            "UL_SMD" => Smd,
            "UL_SYMBOL" => Symbol,
            "UL_TEXT" => Text,
            "UL_VARIANT" => Variant,
            "UL_VARIANTDEF" => VariantDef,
            "UL_VIA" => Via,
            "UL_WIRE" => Wire,
            _ => return None,
        })
    }

    /// The `UL_...` name.
    pub fn name(self) -> &'static str {
        use ObjType::*;
        match self {
            Arc => "UL_ARC",
            Area => "UL_AREA",
            Attribute => "UL_ATTRIBUTE",
            Board => "UL_BOARD",
            Bus => "UL_BUS",
            Circle => "UL_CIRCLE",
            Class => "UL_CLASS",
            Contact => "UL_CONTACT",
            ContactRef => "UL_CONTACTREF",
            Device => "UL_DEVICE",
            DeviceSet => "UL_DEVICESET",
            Dimension => "UL_DIMENSION",
            Element => "UL_ELEMENT",
            Error => "UL_ERROR",
            Footprint => "UL_FOOTPRINT",
            Frame => "UL_FRAME",
            Gate => "UL_GATE",
            Grid => "UL_GRID",
            Hole => "UL_HOLE",
            Instance => "UL_INSTANCE",
            Junction => "UL_JUNCTION",
            Label => "UL_LABEL",
            Layer => "UL_LAYER",
            Library => "UL_LIBRARY",
            Module => "UL_MODULE",
            ModuleInst => "UL_MODULEINST",
            Net => "UL_NET",
            Package3d => "UL_PACKAGE3D",
            Pad => "UL_PAD",
            Part => "UL_PART",
            Pin => "UL_PIN",
            PinRef => "UL_PINREF",
            Polygon => "UL_POLYGON",
            Port => "UL_PORT",
            PortRef => "UL_PORTREF",
            Rectangle => "UL_RECTANGLE",
            Schematic => "UL_SCHEMATIC",
            Segment => "UL_SEGMENT",
            Sheet => "UL_SHEET",
            Signal => "UL_SIGNAL",
            Smd => "UL_SMD",
            Symbol => "UL_SYMBOL",
            Text => "UL_TEXT",
            Variant => "UL_VARIANT",
            VariantDef => "UL_VARIANTDEF",
            Via => "UL_VIA",
            Wire => "UL_WIRE",
        }
    }
}

/// Base data types.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Base {
    /// No value (function results only).
    Void,
    /// 8-bit unsigned character.
    Char,
    /// 32-bit signed integer.
    Int,
    /// 64-bit floating point.
    Real,
    /// Byte string.
    Str,
    /// An object of the drawing model.
    Obj(ObjType),
}

impl Base {
    /// Rank among the arithmetic types (`char` < `int` < `real`).
    pub fn rank(self) -> Option<u8> {
        match self {
            Base::Char => Some(0),
            Base::Int => Some(1),
            Base::Real => Some(2),
            _ => None,
        }
    }

    /// True for char, int and real.
    pub fn is_arith(self) -> bool {
        self.rank().is_some()
    }

    /// True for char and int.
    pub fn is_integral(self) -> bool {
        matches!(self, Base::Char | Base::Int)
    }
}

/// A full type: base type and whether it is an array.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Ty {
    /// Element type.
    pub base: Base,
    /// Array of `base`.
    pub array: bool,
}

impl Ty {
    /// A scalar type.
    pub const fn scalar(base: Base) -> Self {
        Self { base, array: false }
    }

    /// An array type.
    pub const fn array(base: Base) -> Self {
        Self { base, array: true }
    }

    /// `void`.
    pub const VOID: Ty = Ty::scalar(Base::Void);
    /// `char`.
    pub const CHAR: Ty = Ty::scalar(Base::Char);
    /// `int`.
    pub const INT: Ty = Ty::scalar(Base::Int);
    /// `real`.
    pub const REAL: Ty = Ty::scalar(Base::Real);
    /// `string`.
    pub const STR: Ty = Ty::scalar(Base::Str);
}

/// How a data member takes an index in square brackets.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Idx {
    /// No index.
    No,
    /// An optional integer index (layer or class number).
    OptInt,
    /// An optional string index (text parameter name).
    OptStr,
    /// A required string index (attribute name).
    ReqStr,
}

/// A data member of an object type.
#[derive(Clone, Copy, Debug)]
pub struct DataMember {
    /// Member name.
    pub name: &'static str,
    /// Result type.
    pub ty: Base,
    /// Index form.
    pub idx: Idx,
}

/// Extra argument of a loop member after the loop variable.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum LoopArg {
    /// No extra argument.
    No,
    /// An optional int (polygon contour index).
    OptInt,
    /// An optional string (device technology).
    OptStr,
}

/// A loop member of an object type.
#[derive(Clone, Copy, Debug)]
pub struct LoopMember {
    /// Member name.
    pub name: &'static str,
    /// Type of the loop variable.
    pub elem: ObjType,
    /// Extra argument.
    pub arg: LoopArg,
}

const fn d(name: &'static str, ty: Base) -> DataMember {
    DataMember {
        name,
        ty,
        idx: Idx::No,
    }
}

const fn di(name: &'static str, ty: Base, idx: Idx) -> DataMember {
    DataMember { name, ty, idx }
}

const fn l(name: &'static str, elem: ObjType) -> LoopMember {
    LoopMember {
        name,
        elem,
        arg: LoopArg::No,
    }
}

const I: Base = Base::Int;
const R: Base = Base::Real;
const S: Base = Base::Str;

const fn o(t: ObjType) -> Base {
    Base::Obj(t)
}

/// Data members of an object type.
pub fn data_members(t: ObjType) -> &'static [DataMember] {
    use ObjType as T;
    match t {
        T::Arc => {
            &const {
                [
                    d("angle1", R),
                    d("angle2", R),
                    d("cap", I),
                    d("layer", I),
                    d("radius", I),
                    d("width", I),
                    d("x1", I),
                    d("y1", I),
                    d("x2", I),
                    d("y2", I),
                    d("xc", I),
                    d("yc", I),
                ]
            }
        }
        T::Area => &const { [d("x1", I), d("y1", I), d("x2", I), d("y2", I)] },
        T::Attribute => {
            &const {
                [
                    d("constant", I),
                    d("defaultvalue", S),
                    d("display", I),
                    d("name", S),
                    d("text", o(T::Text)),
                    d("value", S),
                ]
            }
        }
        T::Board => {
            &const {
                [
                    d("alwaysvectorfont", I),
                    d("area", o(T::Area)),
                    d("checked", I),
                    d("description", S),
                    d("grid", o(T::Grid)),
                    d("headline", S),
                    d("name", S),
                    d("verticaltext", I),
                ]
            }
        }
        T::Bus => &const { [d("name", S)] },
        T::Circle => {
            &const {
                [
                    d("layer", I),
                    d("radius", I),
                    d("width", I),
                    d("x", I),
                    d("y", I),
                ]
            }
        }
        T::Class => {
            &const {
                [
                    di("clearance", I, Idx::OptInt),
                    d("drill", I),
                    d("name", S),
                    d("number", I),
                    d("width", I),
                ]
            }
        }
        T::Contact => {
            &const {
                [
                    d("name", S),
                    d("pad", o(T::Pad)),
                    d("signal", S),
                    d("smd", o(T::Smd)),
                    d("x", I),
                    d("y", I),
                ]
            }
        }
        T::ContactRef => {
            &const {
                [
                    d("contact", o(T::Contact)),
                    d("element", o(T::Element)),
                    d("route", I),
                    d("routetag", S),
                ]
            }
        }
        T::Device => {
            &const {
                [
                    d("activetechnology", S),
                    d("area", o(T::Area)),
                    d("description", S),
                    d("headline", S),
                    d("library", S),
                    d("libraryurn", S),
                    d("libraryversion", I),
                    d("name", S),
                    d("footprint", o(T::Footprint)),
                    d("package", o(T::Footprint)),
                    d("prefix", S),
                    d("technologies", S),
                    d("value", S),
                ]
            }
        }
        T::DeviceSet => {
            &const {
                [
                    d("activedevice", o(T::Device)),
                    d("area", o(T::Area)),
                    d("description", S),
                    d("headline", S),
                    d("library", S),
                    d("libraryurn", S),
                    d("libraryversion", I),
                    d("locallymodified", I),
                    d("librarylocallymodified", I),
                    d("name", S),
                    d("prefix", S),
                    d("urn", S),
                    d("value", S),
                ]
            }
        }
        T::Dimension => {
            &const {
                [
                    d("dtype", I),
                    d("layer", I),
                    d("extlength", I),
                    d("extoffset", I),
                    d("extwidth", I),
                    d("precision", I),
                    d("ratio", I),
                    d("size", I),
                    d("unit", I),
                    d("visible", I),
                    d("width", I),
                    d("x1", I),
                    d("y1", I),
                    d("x2", I),
                    d("y2", I),
                    d("x3", I),
                    d("y3", I),
                ]
            }
        }
        T::Element => {
            &const {
                [
                    d("angle", R),
                    di("attribute", S, Idx::ReqStr),
                    d("column", S),
                    d("locked", I),
                    d("mirror", I),
                    d("name", S),
                    d("footprint", o(T::Footprint)),
                    d("package", o(T::Footprint)),
                    d("package3d", o(T::Package3d)),
                    d("populate", I),
                    d("row", S),
                    di("smashed", I, Idx::OptStr),
                    d("spin", I),
                    d("value", S),
                    d("x", I),
                    d("y", I),
                ]
            }
        }
        T::Error => {
            &const {
                [
                    d("area", o(T::Area)),
                    d("area2", o(T::Area)),
                    d("code", I),
                    d("description", S),
                    d("layer", I),
                    d("modulename", S),
                    d("s1", S),
                    d("s2", S),
                    d("s3", S),
                    d("s4", S),
                    d("s5", S),
                    d("s6", S),
                    d("sheet", I),
                    d("signature", S),
                    d("state", I),
                    d("type", I),
                    d("x", I),
                    d("y", I),
                ]
            }
        }
        T::Footprint => {
            &const {
                [
                    d("area", o(T::Area)),
                    d("description", S),
                    d("headline", S),
                    d("library", S),
                    d("libraryurn", S),
                    d("libraryversion", I),
                    d("locallymodified", I),
                    d("librarylocallymodified", I),
                    d("name", S),
                    d("urn", S),
                ]
            }
        }
        T::Frame => {
            &const {
                [
                    d("columns", I),
                    d("rows", I),
                    d("border", I),
                    d("layer", I),
                    d("x1", I),
                    d("y1", I),
                    d("x2", I),
                    d("y2", I),
                ]
            }
        }
        T::Gate => {
            &const {
                [
                    d("addlevel", I),
                    d("name", S),
                    d("swaplevel", I),
                    d("symbol", o(T::Symbol)),
                    d("x", I),
                    d("y", I),
                ]
            }
        }
        T::Grid => {
            &const {
                [
                    d("distance", R),
                    d("dots", I),
                    d("multiple", I),
                    d("on", I),
                    d("unit", I),
                    d("unitdist", I),
                ]
            }
        }
        T::Hole => {
            &const {
                [
                    di("diameter", I, Idx::OptInt),
                    d("drill", I),
                    d("drillsymbol", I),
                    d("x", I),
                    d("y", I),
                ]
            }
        }
        T::Instance => {
            &const {
                [
                    d("angle", R),
                    d("column", S),
                    d("gate", o(T::Gate)),
                    d("mirror", I),
                    d("name", S),
                    d("part", o(T::Part)),
                    d("row", S),
                    d("sheet", I),
                    di("smashed", I, Idx::OptStr),
                    d("value", S),
                    d("x", I),
                    d("y", I),
                ]
            }
        }
        T::Junction => &const { [d("diameter", I), d("x", I), d("y", I)] },
        T::Label => {
            &const {
                [
                    d("angle", R),
                    d("layer", I),
                    d("mirror", I),
                    d("spin", I),
                    d("text", o(T::Text)),
                    d("x", I),
                    d("y", I),
                    d("xref", I),
                ]
            }
        }
        T::Layer => {
            &const {
                [
                    d("color", I),
                    d("fill", I),
                    d("name", S),
                    d("number", I),
                    d("used", I),
                    d("visible", I),
                ]
            }
        }
        T::Library => {
            &const {
                [
                    d("editable", I),
                    d("description", S),
                    d("grid", o(T::Grid)),
                    d("headline", S),
                    d("id", S),
                    d("name", S),
                ]
            }
        }
        T::Module => {
            &const {
                [
                    d("dx", I),
                    d("dy", I),
                    d("description", S),
                    d("headline", S),
                    d("name", S),
                    d("prefix", S),
                ]
            }
        }
        T::ModuleInst => {
            &const {
                [
                    d("angle", R),
                    d("column", S),
                    d("mirror", I),
                    d("module", o(T::Module)),
                    d("modulevariant", S),
                    d("name", S),
                    d("offset", I),
                    d("row", S),
                    d("sheet", I),
                    di("smashed", I, Idx::OptStr),
                    d("x", I),
                    d("y", I),
                ]
            }
        }
        T::Net => {
            &const {
                [
                    d("class", o(T::Class)),
                    d("column", S),
                    d("name", S),
                    d("row", S),
                ]
            }
        }
        T::Package3d => {
            &const {
                [
                    d("description", S),
                    d("headline", S),
                    d("library", S),
                    d("libraryurn", S),
                    d("libraryversion", I),
                    d("name", S),
                    d("urn", S),
                ]
            }
        }
        T::Pad => {
            &const {
                [
                    d("angle", R),
                    di("diameter", I, Idx::OptInt),
                    d("drill", I),
                    d("drillsymbol", I),
                    d("elongation", I),
                    d("flags", I),
                    d("name", S),
                    di("shape", I, Idx::OptInt),
                    d("signal", S),
                    d("x", I),
                    d("y", I),
                ]
            }
        }
        T::Part => {
            &const {
                [
                    di("attribute", S, Idx::ReqStr),
                    d("device", o(T::Device)),
                    d("deviceset", o(T::DeviceSet)),
                    d("module", o(T::Module)),
                    d("modulepart", o(T::Part)),
                    d("modulepath", S),
                    d("name", S),
                    d("package3d", o(T::Package3d)),
                    d("populate", I),
                    d("value", S),
                ]
            }
        }
        T::Pin => {
            &const {
                [
                    d("angle", R),
                    d("contact", o(T::Contact)),
                    d("direction", I),
                    d("function", I),
                    d("length", I),
                    d("name", S),
                    d("net", S),
                    d("route", I),
                    d("swaplevel", I),
                    d("visible", I),
                    d("x", I),
                    d("y", I),
                ]
            }
        }
        T::PinRef => {
            &const {
                [
                    d("instance", o(T::Instance)),
                    d("part", o(T::Part)),
                    d("pin", o(T::Pin)),
                ]
            }
        }
        T::Polygon => {
            &const {
                [
                    d("isolate", I),
                    d("layer", I),
                    d("orphans", I),
                    d("pour", I),
                    d("rank", I),
                    d("spacing", I),
                    d("thermals", I),
                    d("width", I),
                ]
            }
        }
        T::Port => {
            &const {
                [
                    d("border", I),
                    d("bus", S),
                    d("direction", I),
                    d("name", S),
                    d("net", S),
                    d("x", I),
                    d("y", I),
                ]
            }
        }
        T::PortRef => &const { [d("moduleinst", o(T::ModuleInst)), d("port", o(T::Port))] },
        T::Rectangle => {
            &const {
                [
                    d("angle", R),
                    d("layer", I),
                    d("x1", I),
                    d("y1", I),
                    d("x2", I),
                    d("y2", I),
                ]
            }
        }
        T::Schematic => {
            &const {
                [
                    d("alwaysvectorfont", I),
                    d("checked", I),
                    d("description", S),
                    d("grid", o(T::Grid)),
                    d("headline", S),
                    d("name", S),
                    d("verticaltext", I),
                    d("xreflabel", S),
                    d("xrefpart", S),
                ]
            }
        }
        T::Segment => &const { [] },
        T::Sheet => {
            &const {
                [
                    d("area", o(T::Area)),
                    d("description", S),
                    d("headline", S),
                    d("number", I),
                ]
            }
        }
        T::Signal => {
            &const {
                [
                    d("airwireshidden", I),
                    d("class", o(T::Class)),
                    d("name", S),
                ]
            }
        }
        T::Smd => {
            &const {
                [
                    d("angle", R),
                    di("dx", I, Idx::OptInt),
                    di("dy", I, Idx::OptInt),
                    d("flags", I),
                    d("layer", I),
                    d("name", S),
                    d("roundness", I),
                    d("signal", S),
                    d("x", I),
                    d("y", I),
                ]
            }
        }
        T::Symbol => {
            &const {
                [
                    d("area", o(T::Area)),
                    d("description", S),
                    d("headline", S),
                    d("library", S),
                    d("libraryurn", S),
                    d("libraryversion", I),
                    d("locallymodified", I),
                    d("librarylocallymodified", I),
                    d("name", S),
                    d("urn", S),
                ]
            }
        }
        T::Text => {
            &const {
                [
                    d("align", I),
                    d("angle", R),
                    d("font", I),
                    d("layer", I),
                    d("linedistance", I),
                    d("mirror", I),
                    d("ratio", I),
                    d("size", I),
                    d("spin", I),
                    d("value", S),
                    d("x", I),
                    d("y", I),
                ]
            }
        }
        T::Variant => {
            &const {
                [
                    d("populate", I),
                    d("value", S),
                    d("technology", S),
                    d("variantdef", o(T::VariantDef)),
                ]
            }
        }
        T::VariantDef => &const { [d("name", S)] },
        T::Via => {
            &const {
                [
                    di("diameter", I, Idx::OptInt),
                    d("drill", I),
                    d("drillsymbol", I),
                    d("end", I),
                    d("flags", I),
                    di("shape", I, Idx::OptInt),
                    d("start", I),
                    d("x", I),
                    d("y", I),
                ]
            }
        }
        T::Wire => {
            &const {
                [
                    d("arc", o(T::Arc)),
                    d("cap", I),
                    d("curve", R),
                    d("layer", I),
                    d("style", I),
                    d("width", I),
                    d("x1", I),
                    d("y1", I),
                    d("x2", I),
                    d("y2", I),
                ]
            }
        }
    }
}

/// Loop members of an object type.
pub fn loop_members(t: ObjType) -> &'static [LoopMember] {
    use ObjType as T;
    match t {
        T::Board => {
            &const {
                [
                    l("attributes", T::Attribute),
                    l("circles", T::Circle),
                    l("classes", T::Class),
                    l("dimensions", T::Dimension),
                    l("elements", T::Element),
                    l("errors", T::Error),
                    l("frames", T::Frame),
                    l("holes", T::Hole),
                    l("layers", T::Layer),
                    l("libraries", T::Library),
                    l("polygons", T::Polygon),
                    l("rectangles", T::Rectangle),
                    l("signals", T::Signal),
                    l("texts", T::Text),
                    l("variantdefs", T::VariantDef),
                    l("wires", T::Wire),
                ]
            }
        }
        T::Bus => &const { [l("segments", T::Segment)] },
        T::Contact => &const { [l("polygons", T::Polygon), l("wires", T::Wire)] },
        T::Device => {
            &const {
                [
                    LoopMember {
                        name: "attributes",
                        elem: T::Attribute,
                        arg: LoopArg::OptStr,
                    },
                    l("gates", T::Gate),
                    l("packages3d", T::Package3d),
                ]
            }
        }
        T::DeviceSet => &const { [l("devices", T::Device), l("gates", T::Gate)] },
        T::Dimension => &const { [l("texts", T::Text), l("wires", T::Wire)] },
        T::Element => &const { [l("attributes", T::Attribute), l("texts", T::Text)] },
        T::Error => &const { [l("contours", T::Wire)] },
        T::Footprint => {
            &const {
                [
                    l("circles", T::Circle),
                    l("contacts", T::Contact),
                    l("dimensions", T::Dimension),
                    l("frames", T::Frame),
                    l("holes", T::Hole),
                    l("polyShapes", T::Polygon),
                    l("polygons", T::Polygon),
                    l("rectangles", T::Rectangle),
                    l("texts", T::Text),
                    l("wires", T::Wire),
                ]
            }
        }
        T::Frame => &const { [l("texts", T::Text), l("wires", T::Wire)] },
        T::Instance => {
            &const {
                [
                    l("attributes", T::Attribute),
                    l("texts", T::Text),
                    l("xrefs", T::Gate),
                ]
            }
        }
        T::Label => &const { [l("wires", T::Wire)] },
        T::Library => {
            &const {
                [
                    l("devices", T::Device),
                    l("devicesets", T::DeviceSet),
                    l("layers", T::Layer),
                    l("footprints", T::Footprint),
                    l("packages", T::Footprint),
                    l("packages3d", T::Package3d),
                    l("symbols", T::Symbol),
                ]
            }
        }
        T::Module => {
            &const {
                [
                    l("parts", T::Part),
                    l("ports", T::Port),
                    l("sheets", T::Sheet),
                    l("variantdefs", T::VariantDef),
                ]
            }
        }
        T::ModuleInst => &const { [l("texts", T::Text), l("wires", T::Wire)] },
        T::Net => {
            &const {
                [
                    l("portrefs", T::PortRef),
                    l("pinrefs", T::PinRef),
                    l("segments", T::Segment),
                ]
            }
        }
        T::Part => {
            &const {
                [
                    l("attributes", T::Attribute),
                    l("instances", T::Instance),
                    l("variants", T::Variant),
                ]
            }
        }
        T::Pin => {
            &const {
                [
                    l("circles", T::Circle),
                    l("contacts", T::Contact),
                    l("texts", T::Text),
                    l("wires", T::Wire),
                ]
            }
        }
        T::Polygon => {
            &const {
                [
                    LoopMember {
                        name: "contours",
                        elem: T::Wire,
                        arg: LoopArg::OptInt,
                    },
                    l("fillings", T::Wire),
                    l("wires", T::Wire),
                ]
            }
        }
        T::Port => &const { [l("nets", T::Net), l("texts", T::Text), l("wires", T::Wire)] },
        T::Schematic => {
            &const {
                [
                    l("allnets", T::Net),
                    l("allparts", T::Part),
                    l("attributes", T::Attribute),
                    l("classes", T::Class),
                    l("errors", T::Error),
                    l("layers", T::Layer),
                    l("libraries", T::Library),
                    l("modules", T::Module),
                    l("nets", T::Net),
                    l("parts", T::Part),
                    l("sheets", T::Sheet),
                    l("variantdefs", T::VariantDef),
                ]
            }
        }
        T::Segment => {
            &const {
                [
                    l("junctions", T::Junction),
                    l("labels", T::Label),
                    l("pinrefs", T::PinRef),
                    l("portrefs", T::PortRef),
                    l("texts", T::Text),
                    l("wires", T::Wire),
                ]
            }
        }
        T::Sheet => {
            &const {
                [
                    l("busses", T::Bus),
                    l("circles", T::Circle),
                    l("dimensions", T::Dimension),
                    l("frames", T::Frame),
                    l("instances", T::Instance),
                    l("moduleinsts", T::ModuleInst),
                    l("nets", T::Net),
                    l("polygons", T::Polygon),
                    l("rectangles", T::Rectangle),
                    l("texts", T::Text),
                    l("wires", T::Wire),
                ]
            }
        }
        T::Signal => {
            &const {
                [
                    l("contactrefs", T::ContactRef),
                    l("polyPours", T::Polygon),
                    l("polygons", T::Polygon),
                    l("vias", T::Via),
                    l("wires", T::Wire),
                ]
            }
        }
        T::Symbol => {
            &const {
                [
                    l("circles", T::Circle),
                    l("dimensions", T::Dimension),
                    l("frames", T::Frame),
                    l("rectangles", T::Rectangle),
                    l("pins", T::Pin),
                    l("polygons", T::Polygon),
                    l("texts", T::Text),
                    l("wires", T::Wire),
                ]
            }
        }
        T::Text => &const { [l("wires", T::Wire)] },
        T::Wire => &const { [l("pieces", T::Wire)] },
        _ => &const { [] },
    }
}

/// Looks up a data member.
pub fn data_member(t: ObjType, name: &str) -> Option<&'static DataMember> {
    data_members(t).iter().find(|m| m.name == name)
}

/// Looks up a loop member.
pub fn loop_member(t: ObjType, name: &str) -> Option<&'static LoopMember> {
    loop_members(t).iter().find(|m| m.name == name)
}
