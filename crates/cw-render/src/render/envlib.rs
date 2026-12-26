//! The environment library: the lighting environments the render workspace offers and the
//! display environments of the canvas, with their radiance maps.
//!
//! `data/environments/environments.txt` holds one section per environment, opened by a line
//! `@<Id>`. Each following line is one element: its indentation gives the nesting, then the
//! element name and its `Name="value"` attributes. The section's top element `Environment`
//! carries the display name and the map file; below it are the image placement
//! (`Position CenterAngle`, degrees about the up axis), the tone-mapping base exposure, the
//! backgrounds, the lights of the display and of the renderer and the canvas colours. The maps
//! are `.cwenv` files (see [`super::trace::env`]).

use std::collections::HashMap;
use std::sync::{Arc, Mutex, OnceLock};

use super::trace::env::{EnvError, LatLong};

/// The library text.
pub const DATA: &str = include_str!("../../data/environments/environments.txt");

/// The maps, by file name.
const MAPS: [(&str, &[u8]); 12] = [
    (
        "DarkSky.cwenv",
        include_bytes!("../../data/environments/DarkSky.cwenv"),
    ),
    (
        "GreyRoom.cwenv",
        include_bytes!("../../data/environments/GreyRoom.cwenv"),
    ),
    (
        "InfinityPool.cwenv",
        include_bytes!("../../data/environments/InfinityPool.cwenv"),
    ),
    (
        "PhotoBooth.cwenv",
        include_bytes!("../../data/environments/PhotoBooth.cwenv"),
    ),
    (
        "RiverRubicon.cwenv",
        include_bytes!("../../data/environments/RiverRubicon.cwenv"),
    ),
    (
        "Studio1.cwenv",
        include_bytes!("../../data/environments/Studio1.cwenv"),
    ),
    (
        "Studio2.cwenv",
        include_bytes!("../../data/environments/Studio2.cwenv"),
    ),
    (
        "Studio3.cwenv",
        include_bytes!("../../data/environments/Studio3.cwenv"),
    ),
    (
        "Studio5.cwenv",
        include_bytes!("../../data/environments/Studio5.cwenv"),
    ),
    (
        "Studio6.cwenv",
        include_bytes!("../../data/environments/Studio6.cwenv"),
    ),
    (
        "Studio7.cwenv",
        include_bytes!("../../data/environments/Studio7.cwenv"),
    ),
    (
        "TranquilityBlue.cwenv",
        include_bytes!("../../data/environments/TranquilityBlue.cwenv"),
    ),
];

/// The render workspace's lighting environments in library order.
pub const RENDER_LIBRARY: [&str; 6] = [
    "Studio1", "Studio2", "Studio3", "Studio5", "Studio6", "Studio7",
];

/// The id of the library's custom-environment slot.
pub const CUSTOM_SLOT_ID: &str = "CustomLoadedEnvironment";
/// The name of the custom-environment slot.
pub const CUSTOM_SLOT_NAME: &str = "Custom...";

/// One element of an environment definition.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Node {
    /// Element name.
    pub element: String,
    /// Attributes in file order.
    pub attrs: Vec<(String, String)>,
    /// Nested elements.
    pub children: Vec<Node>,
}

impl Node {
    /// An attribute's value.
    #[must_use]
    pub fn attr(&self, name: &str) -> Option<&str> {
        self.attrs
            .iter()
            .find(|(k, _)| k == name)
            .map(|(_, v)| v.as_str())
    }

    /// The first child element named `element`.
    #[must_use]
    pub fn child(&self, element: &str) -> Option<&Self> {
        self.children.iter().find(|c| c.element == element)
    }

    /// An attribute read as whitespace-separated numbers.
    #[must_use]
    pub fn numbers(&self, name: &str) -> Option<Vec<f64>> {
        self.attr(name).map(parse_numbers)
    }
}

/// Whitespace- or comma-separated numbers; a part that is not a number is skipped.
#[must_use]
pub fn parse_numbers(s: &str) -> Vec<f64> {
    s.split(|c: char| c.is_whitespace() || c == ',')
        .filter(|p| !p.is_empty())
        .filter_map(|p| p.parse().ok())
        .collect()
}

fn parse_line(line: &str) -> (usize, Node) {
    let depth = (line.len() - line.trim_start().len()) / 2;
    let text = line.trim();
    let (element, mut rest) = text.split_once(' ').unwrap_or((text, ""));
    let mut attrs = Vec::new();
    while let Some(eq) = rest.find("=\"") {
        let key = rest[..eq].trim().to_owned();
        let after = &rest[eq + 2..];
        let end = after.find('"').unwrap_or(after.len());
        attrs.push((key, after[..end].to_owned()));
        rest = after.get(end + 1..).unwrap_or("");
    }
    (
        depth,
        Node {
            element: element.to_owned(),
            attrs,
            children: Vec::new(),
        },
    )
}

/// Pops the open elements down to `depth` open ones, attaching each to its parent; a
/// finished top element goes to `out` under `id`.
fn close_to(depth: usize, stack: &mut Vec<Node>, id: &str, out: &mut Vec<(String, Node)>) {
    while stack.len() > depth {
        let Some(n) = stack.pop() else { break };
        match stack.last_mut() {
            Some(parent) => parent.children.push(n),
            None => out.push((id.to_owned(), n)),
        }
    }
}

/// Parses library text into `(id, top element)` pairs in file order.
#[must_use]
pub fn parse(text: &str) -> Vec<(String, Node)> {
    let mut out = Vec::new();
    let mut stack: Vec<Node> = Vec::new();
    let mut id = String::new();
    for line in text.lines() {
        if line.trim().is_empty() {
            continue;
        }
        if let Some(rest) = line.strip_prefix('@') {
            close_to(0, &mut stack, &id, &mut out);
            rest.clone_into(&mut id);
            continue;
        }
        let (depth, node) = parse_line(line);
        close_to(depth, &mut stack, &id, &mut out);
        stack.push(node);
    }
    close_to(0, &mut stack, &id, &mut out);
    out
}

/// A light of an environment's lighting set.
#[derive(Clone, Debug, PartialEq)]
pub struct EnvLight {
    /// Colour.
    pub color: [f64; 3],
    /// Gain.
    pub gain: f64,
    /// `View` (camera frame) or `GroundPlane` (scene frame).
    pub space: String,
    /// The direction the light travels.
    pub direction: [f64; 3],
    /// Whether it is on.
    pub enabled: bool,
    /// Label (`Default`, `Back`, ...).
    pub label: String,
}

/// An environment of the library.
#[derive(Clone, Debug, PartialEq)]
pub struct EnvironmentDef {
    /// Id (`Studio1`, `DarkSky`, ...).
    pub id: String,
    /// Display name.
    pub name: String,
    /// Map file name.
    pub map: String,
    /// The map's rotation about the up axis (degrees).
    pub center_angle: f64,
    /// The tone mapper's base exposure, when the environment sets one.
    pub exposure_base: Option<f64>,
    /// The canvas background colour.
    pub background: Option<[f64; 3]>,
    /// The render background colour.
    pub render_background: Option<[f64; 3]>,
    /// The definition tree.
    pub tree: Node,
}

fn rgb(n: Option<&Node>) -> Option<[f64; 3]> {
    let v = n?.numbers("RGB")?;
    (v.len() >= 3).then(|| [v[0], v[1], v[2]])
}

impl EnvironmentDef {
    fn from_tree(id: String, tree: Node) -> Self {
        let number = |el: &str, at: &str| {
            tree.child(el)
                .and_then(|n| n.numbers(at))
                .and_then(|v| v.first().copied())
        };
        Self {
            name: tree.attr("Name").unwrap_or(&id).to_owned(),
            map: tree.attr("Map").unwrap_or_default().to_owned(),
            center_angle: number("Position", "CenterAngle").unwrap_or(0.0),
            exposure_base: number("ToneMapping", "ExposureBase"),
            background: rgb(tree.child("Background")),
            render_background: rgb(tree.child("RenderBackground")),
            id,
            tree,
        }
    }

    fn lights(&self, set: &str) -> Vec<EnvLight> {
        let Some(n) = self.tree.child(set) else {
            return Vec::new();
        };
        n.children
            .iter()
            .filter(|c| c.element == "Light")
            .map(|c| {
                let v3 = |k: &str, d: [f64; 3]| {
                    c.numbers(k)
                        .filter(|v| v.len() >= 3)
                        .map_or(d, |v| [v[0], v[1], v[2]])
                };
                EnvLight {
                    color: v3("Color", [1.0; 3]),
                    gain: c
                        .numbers("Gain")
                        .and_then(|v| v.first().copied())
                        .unwrap_or(1.0),
                    space: c.attr("Space").unwrap_or("View").to_owned(),
                    direction: v3("Direction", [0.0, 0.0, -1.0]),
                    enabled: c.attr("Enable").is_none_or(|e| e.trim() != "0"),
                    label: c.attr("Label").unwrap_or_default().to_owned(),
                }
            })
            .collect()
    }

    /// The renderer's lights.
    #[must_use]
    pub fn render_lights(&self) -> Vec<EnvLight> {
        self.lights("RenderLighting")
    }

    /// The canvas's lights.
    #[must_use]
    pub fn display_lights(&self) -> Vec<EnvLight> {
        self.lights("DisplayLighting")
    }

    /// The radiance map (decoded once, then shared).
    ///
    /// # Errors
    /// A map missing from the library or one that does not decode.
    pub fn radiance_map(&self) -> Result<Arc<LatLong>, EnvError> {
        map(&self.map)
    }
}

/// Every environment of the library, in file order.
#[must_use]
pub fn library() -> &'static [EnvironmentDef] {
    static LIB: OnceLock<Vec<EnvironmentDef>> = OnceLock::new();
    LIB.get_or_init(|| {
        parse(DATA)
            .into_iter()
            .map(|(id, tree)| EnvironmentDef::from_tree(id, tree))
            .collect()
    })
}

/// The environment with `id`.
#[must_use]
pub fn find(id: &str) -> Option<&'static EnvironmentDef> {
    library().iter().find(|e| e.id == id)
}

/// The decoded map with file name `file` (cached).
///
/// # Errors
/// A map missing from the library or one that does not decode.
pub fn map(file: &str) -> Result<Arc<LatLong>, EnvError> {
    static CACHE: OnceLock<Mutex<HashMap<String, Arc<LatLong>>>> = OnceLock::new();
    let cache = CACHE.get_or_init(|| Mutex::new(HashMap::new()));
    if let Some(m) = cache.lock().ok().and_then(|c| c.get(file).cloned()) {
        return Ok(m);
    }
    let bytes = MAPS
        .iter()
        .find(|(n, _)| *n == file)
        .map(|(_, b)| *b)
        .ok_or_else(|| EnvError::Format(format!("no environment map {file}")))?;
    let m = Arc::new(LatLong::from_cwenv(bytes)?);
    if let Ok(mut c) = cache.lock() {
        c.insert(file.to_owned(), Arc::clone(&m));
    }
    Ok(m)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn library_holds_every_environment() {
        let lib = library();
        let ids: Vec<&str> = lib.iter().map(|e| e.id.as_str()).collect();
        assert_eq!(
            ids,
            [
                "DarkSky",
                "GreyRoom",
                "InfinityPool",
                "PhotoBooth",
                "RiverRubicon",
                "Studio1",
                "Studio2",
                "Studio3",
                "Studio5",
                "Studio6",
                "Studio7",
                "TranquilityBlue"
            ]
        );
        let s1 = find("Studio1").unwrap();
        assert_eq!(s1.name, "Sharp Highlights");
        assert_eq!(s1.center_angle, 135.0);
        assert_eq!(s1.exposure_base, Some(9.526));
        assert_eq!(s1.render_background, Some([0.9, 0.9, 0.9]));
        let lights = s1.render_lights();
        assert_eq!(lights.len(), 4);
        assert_eq!(lights[1].label, "Back");
        assert_eq!(lights[1].space, "GroundPlane");
        assert!(!lights[0].enabled);
        assert_eq!(find("Studio3").unwrap().center_angle, -150.0);
        assert_eq!(find("DarkSky").unwrap().exposure_base, None);
        assert_eq!(find("DarkSky").unwrap().display_lights().len(), 1);
        for id in RENDER_LIBRARY {
            assert!(find(id).is_some(), "{id}");
        }
        for e in lib {
            assert!(MAPS.iter().any(|(n, _)| *n == e.map), "{}", e.map);
        }
    }

    #[test]
    fn maps_decode() {
        let m = find("DarkSky").unwrap().radiance_map().unwrap();
        assert_eq!((m.width, m.height), (1024, 512));
        assert!(m.texels.iter().all(|t| t.x.is_finite() && t.x >= 0.0));
        let again = find("DarkSky").unwrap().radiance_map().unwrap();
        assert!(Arc::ptr_eq(&m, &again));
    }

    #[test]
    fn parses_nesting() {
        let t = parse("@A\nTop X=\"1\"\n  B Y=\"2 3\"\n    C\n  D\n@B\nTop\n");
        assert_eq!(t.len(), 2);
        assert_eq!(t[0].1.children.len(), 2);
        assert_eq!(t[0].1.children[0].children[0].element, "C");
        assert_eq!(t[0].1.children[0].numbers("Y"), Some(vec![2.0, 3.0]));
        assert_eq!(t[1].0, "B");
    }
}
