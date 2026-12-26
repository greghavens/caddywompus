//! Builtin functions: names, argument forms and result types.

use super::types::{Base, Ty};

macro_rules! builtins {
    ($($v:ident = $n:literal),* $(,)?) => {
        /// Builtin functions.
        #[allow(missing_docs)]
        #[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
        pub enum Builtin { $($v),* }

        impl Builtin {
            /// The builtin with this name.
            pub fn from_name(n: &str) -> Option<Self> {
                match n { $($n => Some(Self::$v),)* _ => None }
            }

            /// Its name.
            pub fn name(self) -> &'static str {
                match self { $(Self::$v => $n),* }
            }
        }
    };
}

builtins! {
    IsAlnum = "isalnum", IsAlpha = "isalpha", IsCntrl = "iscntrl", IsDigit = "isdigit",
    IsGraph = "isgraph", IsLower = "islower", IsPrint = "isprint", IsPunct = "ispunct",
    IsSpace = "isspace", IsUpper = "isupper", IsXdigit = "isxdigit", ToLower = "tolower",
    ToUpper = "toupper",
    FdlSignature = "fdlsignature", FileDir = "filedir", FileError = "fileerror", FileExt = "fileext",
    FileGlob = "fileglob", FileName = "filename", FileRead = "fileread", FileSetExt = "filesetext",
    FileSize = "filesize", FileTime = "filetime",
    Abs = "abs", Acos = "acos", Asin = "asin", Atan = "atan", Ceil = "ceil", Cos = "cos",
    Exp = "exp", Floor = "floor", Frac = "frac", Log = "log", Log10 = "log10", Max = "max",
    Min = "min", Pow = "pow", Round = "round", Sin = "sin", Sqrt = "sqrt", Tan = "tan",
    Trunc = "trunc",
    CfgGet = "cfgget", CfgSet = "cfgset", Country = "country", Exit = "exit", Language = "language",
    Lookup = "lookup", Palette = "palette", Sleep = "sleep", Sort = "sort", Status = "status",
    System = "system",
    Inch2u = "inch2u", Mic2u = "mic2u", Mil2u = "mil2u", Mm2u = "mm2u", U2inch = "u2inch",
    U2mic = "u2mic", U2mil = "u2mil", U2mm = "u2mm",
    NetError = "neterror", NetGet = "netget", NetPost = "netpost",
    Printf = "printf", Sprintf = "sprintf",
    StrChr = "strchr", StrJoin = "strjoin", StrLen = "strlen", StrLwr = "strlwr", StrRchr = "strrchr",
    StrRstr = "strrstr", StrSplit = "strsplit", StrStr = "strstr", StrSub = "strsub", StrTod = "strtod",
    StrTol = "strtol", StrUpr = "strupr", StrXstr = "strxstr", UrnBase = "urnbase",
    UrnVersion = "urnversion",
    T2Day = "t2day", T2DayOfWeek = "t2dayofweek", T2Hour = "t2hour", T2Minute = "t2minute",
    T2Month = "t2month", T2Second = "t2second", T2String = "t2string", T2Year = "t2year",
    Time = "time", TimeMs = "timems",
    ClrGroup = "clrgroup", InGroup = "ingroup", SetGroup = "setgroup", SetVariant = "setvariant",
    Variant = "variant",
    XmlAttribute = "xmlattribute", XmlAttributes = "xmlattributes", XmlElement = "xmlelement",
    XmlElements = "xmlelements", XmlTags = "xmltags", XmlText = "xmltext",
    DlgDirectory = "dlgDirectory", DlgFileOpen = "dlgFileOpen", DlgFileSave = "dlgFileSave",
    DlgMessageBox = "dlgMessageBox", DlgAccept = "dlgAccept", DlgRedisplay = "dlgRedisplay",
    DlgReset = "dlgReset", DlgReject = "dlgReject", DlgSelectionChanged = "dlgSelectionChanged",
}

/// How an argument is passed.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ArgForm {
    /// By value.
    Val,
    /// A variable that receives a result (scalar or array).
    Ref,
    /// An array passed for reading.
    Arr,
    /// An object.
    Obj,
}

/// Argument forms and counts of a builtin: (minimum, maximum, form of each position;
/// the last form repeats for variadic builtins).
pub fn signature(b: Builtin) -> (usize, usize, &'static [ArgForm]) {
    use ArgForm::*;
    use Builtin as B;
    const V1: &[ArgForm] = &[Val];
    const V2: &[ArgForm] = &[Val, Val];
    const V3: &[ArgForm] = &[Val, Val, Val];
    const V5: &[ArgForm] = &[Val, Val, Val, Val, Val];
    match b {
        B::IsAlnum
        | B::IsAlpha
        | B::IsCntrl
        | B::IsDigit
        | B::IsGraph
        | B::IsLower
        | B::IsPrint
        | B::IsPunct
        | B::IsSpace
        | B::IsUpper
        | B::IsXdigit
        | B::ToLower
        | B::ToUpper => (1, 1, V1),
        B::FdlSignature => (2, 2, V2),
        B::FileDir | B::FileExt | B::FileName | B::FileSize | B::FileTime => (1, 1, V1),
        B::FileError => (0, 0, &[]),
        B::FileGlob => (2, 2, &[Ref, Val]),
        B::FileRead => (2, 2, &[Ref, Val]),
        B::FileSetExt => (2, 2, V2),
        B::Abs
        | B::Acos
        | B::Asin
        | B::Atan
        | B::Ceil
        | B::Cos
        | B::Exp
        | B::Floor
        | B::Frac
        | B::Log
        | B::Log10
        | B::Round
        | B::Sin
        | B::Sqrt
        | B::Tan
        | B::Trunc => (1, 1, V1),
        B::Max | B::Min | B::Pow => (2, 2, V2),
        B::CfgGet => (1, 2, V2),
        B::CfgSet => (2, 2, V2),
        B::Country | B::Language => (0, 0, &[]),
        B::Exit => (1, 1, V1),
        B::Lookup => (3, 4, &[Arr, Val, Val, Val]),
        B::Palette => (1, 2, V2),
        B::Sleep | B::Status | B::System => (1, 1, V1),
        B::Sort => (2, usize::MAX, &[Val, Ref]),
        B::Inch2u | B::Mic2u | B::Mil2u | B::Mm2u | B::U2inch | B::U2mic | B::U2mil | B::U2mm => {
            (1, 1, V1)
        }
        B::NetError => (0, 0, &[]),
        B::NetGet => (2, 3, &[Ref, Val, Val]),
        B::NetPost => (3, 5, &[Ref, Val, Val, Val, Val]),
        B::Printf => (1, usize::MAX, V1),
        B::Sprintf => (2, usize::MAX, &[Ref, Val]),
        B::StrChr | B::StrRchr | B::StrRstr | B::StrStr => (2, 3, V3),
        B::StrJoin => (2, 2, &[Arr, Val]),
        B::StrLen | B::StrLwr | B::StrUpr | B::StrTod | B::StrTol | B::UrnBase | B::UrnVersion => {
            (1, 1, V1)
        }
        B::StrSplit => (3, 3, &[Ref, Val, Val]),
        B::StrSub => (2, 3, V3),
        B::StrXstr => (2, 4, &[Val, Val, Val, Ref]),
        B::T2Day
        | B::T2DayOfWeek
        | B::T2Hour
        | B::T2Minute
        | B::T2Month
        | B::T2Second
        | B::T2Year => (1, 1, V1),
        B::T2String => (1, 2, V2),
        B::Time | B::TimeMs => (0, 0, &[]),
        B::ClrGroup | B::InGroup => (1, 1, &[Obj]),
        B::SetGroup => (1, 2, &[Obj, Val]),
        B::SetVariant => (1, 1, V1),
        B::Variant => (0, 0, &[]),
        B::XmlAttribute => (3, 3, V3),
        B::XmlAttributes | B::XmlElements | B::XmlTags => (3, 3, &[Ref, Val, Val]),
        B::XmlElement | B::XmlText => (2, 2, V2),
        B::DlgDirectory => (1, 2, V2),
        B::DlgFileOpen | B::DlgFileSave => (1, 3, V3),
        B::DlgMessageBox => (1, usize::MAX, V5),
        B::DlgAccept | B::DlgReject => (0, 1, V1),
        B::DlgRedisplay | B::DlgReset | B::DlgSelectionChanged => (0, 0, &[]),
    }
}

/// Result type of a builtin given its argument types.
pub fn result_type(b: Builtin, args: &[Ty]) -> Ty {
    use Builtin as B;
    match b {
        B::ToLower | B::ToUpper => Ty::CHAR,
        B::Abs => Ty::scalar(args.first().map(|t| t.base).unwrap_or(Base::Int)),
        B::Max | B::Min => {
            let r = args.iter().filter_map(|t| t.base.rank()).max().unwrap_or(1);
            Ty::scalar(match r {
                0 => Base::Char,
                1 => Base::Int,
                _ => Base::Real,
            })
        }
        B::Acos
        | B::Asin
        | B::Atan
        | B::Ceil
        | B::Cos
        | B::Exp
        | B::Floor
        | B::Frac
        | B::Log
        | B::Log10
        | B::Pow
        | B::Round
        | B::Sin
        | B::Sqrt
        | B::Tan
        | B::Trunc
        | B::StrTod
        | B::U2inch
        | B::U2mic
        | B::U2mil
        | B::U2mm => Ty::REAL,
        B::FdlSignature
        | B::FileDir
        | B::FileExt
        | B::FileName
        | B::FileSetExt
        | B::CfgGet
        | B::Country
        | B::Language
        | B::Lookup
        | B::NetError
        | B::StrJoin
        | B::StrLwr
        | B::StrUpr
        | B::StrSub
        | B::UrnBase
        | B::T2String
        | B::Variant
        | B::XmlAttribute
        | B::XmlElement
        | B::XmlText
        | B::DlgDirectory
        | B::DlgFileOpen
        | B::DlgFileSave => Ty::STR,
        B::CfgSet
        | B::Exit
        | B::Sleep
        | B::Sort
        | B::Status
        | B::ClrGroup
        | B::SetGroup
        | B::DlgAccept
        | B::DlgRedisplay
        | B::DlgReset
        | B::DlgReject => Ty::VOID,
        _ => Ty::INT,
    }
}
