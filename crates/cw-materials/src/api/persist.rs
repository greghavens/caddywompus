//! Saving and loading a design's materials and appearances.
//!
//! Everything a reload needs is stored: every registered asset by value with its full
//! property set, connected textures and material parts, its key (unused entries included);
//! the body, face and occurrence assignments; every body's texture mapping; and the bytes
//! of every image a texture refers to. On load the images are written to a cache folder and
//! the texture paths are pointed at those files, so a texture getter returns a local cache
//! path after a reload rather than the path originally set.
//!
//! The document is JSON (UTF-8) with a `format` tag and a `version`.

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::path::Path;

use cw_math::{Matrix4, Point3, Vector3};

use super::appearance::texture_props;
use super::asset::{
    ApiAsset, ApiProperty, Aspect, AssetKind, Choice, Connection, PropKind, PropValue,
};
use super::design::{BodyRecord, DesignEntry, DesignState};
use super::texmap::{BodyKind, Layer2d, TextureMapping, WoodLayer};
use super::wide::Wide;
use crate::error::{MaterialsError, Result};
use crate::physical::json::{self, Json};

/// The `format` tag of the document.
pub const FORMAT: &str = "cw-materials-design";
/// The document version.
pub const VERSION: i64 = 1;

fn err(m: &str) -> MaterialsError {
    MaterialsError::Json(m.to_string())
}

// ---------------------------------------------------------------- writing

fn w_str(out: &mut String, s: &str) {
    json::push_string(out, s);
}

fn w_f64(out: &mut String, v: f64) {
    if v.is_finite() {
        let _ = write!(out, "{v:?}");
    } else if v.is_nan() {
        out.push_str("\"nan\"");
    } else if v > 0.0 {
        out.push_str("\"inf\"");
    } else {
        out.push_str("\"-inf\"");
    }
}

fn w_list<T>(out: &mut String, items: &[T], mut f: impl FnMut(&mut String, &T)) {
    out.push('[');
    for (i, item) in items.iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        f(out, item);
    }
    out.push(']');
}

fn hex(bytes: &[u8]) -> String {
    let mut s = String::with_capacity(bytes.len() * 2);
    for b in bytes {
        let _ = write!(s, "{b:02x}");
    }
    s
}

fn unhex(s: &str) -> Result<Vec<u8>> {
    if !s.len().is_multiple_of(2) {
        return Err(err("odd hex length"));
    }
    (0..s.len())
        .step_by(2)
        .map(|i| u8::from_str_radix(&s[i..i + 2], 16).map_err(|_| err("bad hex")))
        .collect()
}

const fn kind_name(k: AssetKind) -> &'static str {
    match k {
        AssetKind::Appearance => "appearance",
        AssetKind::Material => "material",
        AssetKind::Texture => "texture",
    }
}

const fn prop_kind_name(k: PropKind) -> &'static str {
    match k {
        PropKind::String => "string",
        PropKind::Filename => "filename",
        PropKind::Boolean => "boolean",
        PropKind::Integer => "integer",
        PropKind::Float => "float",
        PropKind::Color => "color",
        PropKind::Texture => "texture",
        PropKind::Choice => "choice",
        PropKind::Hidden => "hidden",
    }
}

fn w_value(out: &mut String, v: &PropValue) {
    match v {
        PropValue::Str(s) => {
            out.push_str("{\"str\":");
            w_str(out, s);
        }
        PropValue::Bool(b) => {
            let _ = write!(out, "{{\"bool\":{b}");
        }
        PropValue::Ints(v) => {
            out.push_str("{\"ints\":");
            w_list(out, v, |o, i| {
                let _ = write!(o, "{i}");
            });
        }
        PropValue::Floats(v) => {
            out.push_str("{\"floats\":");
            w_list(out, v, |o, f| w_f64(o, *f));
        }
        PropValue::Colors(v) => {
            out.push_str("{\"colors\":");
            w_list(out, v, |o, c| w_list(o, c, |o2, f| w_f64(o2, *f)));
        }
        PropValue::Vectors(v) => {
            out.push_str("{\"vectors\":");
            w_list(out, v, |o, c| w_list(o, c, |o2, f| w_f64(o2, *f)));
        }
        PropValue::Choice(c) => {
            let _ = write!(out, "{{\"choice\":{c}");
        }
        PropValue::None => out.push_str("{\"none\":null"),
    }
    out.push('}');
}

fn w_property(out: &mut String, p: &ApiProperty) {
    out.push_str("{\"id\":");
    w_str(out, &p.id);
    out.push_str(",\"label\":");
    w_str(out, &p.label);
    out.push_str(",\"kind\":");
    w_str(out, prop_kind_name(p.kind));
    out.push_str(",\"value\":");
    w_value(out, &p.value);
    out.push_str(",\"unit\":");
    match &p.unit {
        Some(u) => w_str(out, u),
        None => out.push_str("null"),
    }
    let _ = write!(
        out,
        ",\"public\":{},\"read_only\":{},\"percentage\":{}",
        p.public, p.read_only, p.percentage
    );
    out.push_str(",\"limits\":");
    match p.limits {
        Some((lo, hi)) => w_list(out, &[lo, hi], |o, f| w_f64(o, *f)),
        None => out.push_str("null"),
    }
    out.push_str(",\"choices\":");
    w_list(out, &p.choices, |o, c| {
        o.push('[');
        w_str(o, &c.identifier);
        o.push(',');
        w_str(o, &c.label);
        let _ = write!(o, ",{}]", c.stored);
    });
    out.push_str(",\"connection\":");
    match &p.connection {
        Some(c) => {
            let _ = write!(out, "{{\"enabled\":{},\"assets\":", c.enabled);
            w_list(out, &c.assets, w_asset);
            out.push('}');
        }
        None => out.push_str("null"),
    }
    out.push('}');
}

fn w_asset(out: &mut String, a: &ApiAsset) {
    out.push_str("{\"kind\":");
    w_str(out, kind_name(a.kind));
    for (k, v) in [
        ("schema", &a.schema),
        ("id", &a.id),
        ("description", &a.description),
        ("version_guid", &a.version_guid),
        ("library_id", &a.library_id),
    ] {
        let _ = write!(out, ",\"{k}\":");
        w_str(out, v);
    }
    for (k, list) in [
        ("keywords", &a.keywords),
        ("categories", &a.categories),
        ("thumbnail_paths", &a.thumbnail_paths),
    ] {
        let _ = write!(out, ",\"{k}\":");
        w_list(out, list, |o, s| w_str(o, s));
    }
    // The display name is UTF-16 and may hold a lone surrogate, so it is stored as its code
    // units.
    out.push_str(",\"name\":");
    w_list(out, a.name.units(), |o, u| {
        let _ = write!(o, "{u}");
    });
    let _ = write!(
        out,
        ",\"version\":{},\"revision\":{},\"hidden\":{}",
        a.version, a.revision, a.hidden
    );
    out.push_str(",\"thumbnail\":");
    match &a.thumbnail {
        Some(t) => w_str(out, &hex(t)),
        None => out.push_str("null"),
    }
    out.push_str(",\"properties\":");
    w_list(out, &a.properties, w_property);
    out.push_str(",\"other_aspects\":");
    w_list(out, &a.other_aspects, w_asset);
    out.push_str(",\"parts\":");
    w_list(out, &a.parts, w_asset);
    out.push_str(",\"aspects\":");
    w_list(out, &a.aspects, |o, x| match x {
        Aspect::Appearance => o.push_str("\"appearance\""),
        Aspect::Part(i) => {
            let _ = write!(o, "{i}");
        }
        Aspect::Other(i) => {
            let _ = write!(o, "\"other:{i}\"");
        }
    });
    out.push_str(",\"appearance\":");
    match &a.appearance {
        Some(app) => w_asset(out, app),
        None => out.push_str("null"),
    }
    out.push('}');
}

fn w_vec(out: &mut String, v: Vector3) {
    w_list(out, &[v.x, v.y, v.z], |o, f| w_f64(o, *f));
}

fn w_matrix(out: &mut String, m: &Matrix4) {
    w_list(out, &m.as_array(), |o, f| w_f64(o, *f));
}

fn w_mapping(out: &mut String, m: &TextureMapping) {
    let kind = match m.kind {
        BodyKind::BRep => "brep",
        BodyKind::TSpline => "tspline",
        BodyKind::Mesh => "mesh",
    };
    out.push_str("{\"kind\":");
    w_str(out, kind);
    let _ = write!(out, ",\"mode\":{},\"axis\":", m.layer.mode);
    w_vec(out, m.layer.axis);
    out.push_str(",\"user\":");
    w_matrix(out, &m.layer.user);
    let _ = write!(
        out,
        ",\"capped\":{},\"square_caps\":{},\"wood_origin\":",
        m.layer.capped, m.layer.square_caps
    );
    let o = m.wood.origin;
    w_vec(out, Vector3::new(o.x, o.y, o.z));
    let _ = write!(out, ",\"wood_origin_set\":{},\"grain\":", m.wood.origin_set);
    w_vec(out, m.wood.grain);
    out.push_str(",\"board_face\":");
    w_vec(out, m.wood.board_face);
    out.push_str(",\"wood_user\":");
    w_matrix(out, &m.wood.user);
    out.push_str(",\"baked\":");
    w_matrix(out, &m.baked);
    out.push('}');
}

fn opt_key(out: &mut String, k: Option<u64>) {
    match k {
        Some(k) => {
            let _ = write!(out, "{k}");
        }
        None => out.push_str("null"),
    }
}

fn collect_images(a: &ApiAsset, paths: &mut Vec<String>) {
    for p in &a.properties {
        if let Some(c) = &p.connection {
            for t in &c.assets {
                for id in [texture_props::UNIFIED_BITMAP, texture_props::BUMP_BITMAP] {
                    if let Some(path) = t.property(id).and_then(ApiProperty::text)
                        && !path.is_empty()
                        && !paths.iter().any(|x| x == path)
                    {
                        paths.push(path.to_string());
                    }
                }
                collect_images(t, paths);
            }
        }
    }
    for part in a.parts.iter().chain(&a.other_aspects) {
        collect_images(part, paths);
    }
    if let Some(app) = &a.appearance {
        collect_images(app, paths);
    }
}

/// Save the design state. `read_image` supplies the bytes of each image a texture refers
/// to; an image it cannot read is saved without bytes.
#[must_use]
pub fn save(state: &DesignState, read_image: &dyn Fn(&str) -> Option<Vec<u8>>) -> String {
    let mut out = String::new();
    out.push_str("{\"format\":");
    w_str(&mut out, FORMAT);
    let _ = write!(
        out,
        ",\"version\":{VERSION},\"next_key\":{},\"entries\":",
        state.next_key
    );
    w_list(&mut out, &state.entries, |o, e| {
        let _ = write!(o, "{{\"key\":{},\"asset\":", e.key);
        w_asset(o, &e.asset);
        o.push('}');
    });
    out.push_str(",\"bodies\":");
    w_list(&mut out, &state.bodies, |o, b| {
        let _ = write!(o, "{{\"id\":{},\"appearance\":", b.id);
        opt_key(o, b.appearance);
        o.push_str(",\"material\":");
        opt_key(o, b.material);
        o.push_str(",\"faces\":");
        w_list(o, &b.faces, |o2, (f, k)| {
            let _ = write!(o2, "[{f},{k}]");
        });
        let _ = write!(o, ",\"disposed\":{},\"mapping\":", b.disposed);
        w_mapping(o, &b.mapping);
        o.push('}');
    });
    out.push_str(",\"occurrences\":");
    w_list(&mut out, &state.occurrences, |o, (p, k)| {
        o.push('[');
        w_str(o, p);
        let _ = write!(o, ",{k}]");
    });
    let mut paths = Vec::new();
    for e in &state.entries {
        collect_images(&e.asset, &mut paths);
    }
    out.push_str(",\"images\":");
    w_list(&mut out, &paths, |o, p| {
        o.push_str("{\"path\":");
        w_str(o, p);
        o.push_str(",\"bytes\":");
        match read_image(p) {
            Some(b) => w_str(o, &hex(&b)),
            None => o.push_str("null"),
        }
        o.push('}');
    });
    out.push('}');
    out
}

// ---------------------------------------------------------------- reading

fn get<'a>(j: &'a Json, k: &str) -> Result<&'a Json> {
    j.get(k).ok_or_else(|| err(&format!("missing member {k}")))
}

fn r_str(j: &Json, k: &str) -> Result<String> {
    get(j, k)?
        .as_str()
        .map(str::to_string)
        .ok_or_else(|| err(&format!("{k} is not a string")))
}

fn r_wide(j: &Json, k: &str) -> Result<Wide> {
    arr(j, k)?
        .iter()
        .map(|u| match u {
            Json::UInt(v) => u16::try_from(*v).map_err(|_| err(&format!("{k} unit out of range"))),
            _ => Err(err(&format!("{k} unit is not a number"))),
        })
        .collect::<Result<Vec<u16>>>()
        .map(Wide::from_units)
}

fn r_bool(j: &Json, k: &str) -> Result<bool> {
    match get(j, k)? {
        Json::Bool(b) => Ok(*b),
        _ => Err(err(&format!("{k} is not a boolean"))),
    }
}

fn num(j: &Json) -> Result<f64> {
    #[allow(clippy::cast_precision_loss)]
    match j {
        Json::Float(f) => Ok(*f),
        Json::Int(i) => Ok(*i as f64),
        Json::UInt(u) => Ok(*u as f64),
        Json::Str(s) if s == "nan" => Ok(f64::NAN),
        Json::Str(s) if s == "inf" => Ok(f64::INFINITY),
        Json::Str(s) if s == "-inf" => Ok(f64::NEG_INFINITY),
        _ => Err(err("not a number")),
    }
}

fn int(j: &Json) -> Result<i64> {
    match j {
        Json::Int(i) => Ok(*i),
        Json::UInt(u) => i64::try_from(*u).map_err(|_| err("integer out of range")),
        _ => Err(err("not an integer")),
    }
}

fn uint(j: &Json) -> Result<u64> {
    match j {
        Json::UInt(u) => Ok(*u),
        Json::Int(i) => u64::try_from(*i).map_err(|_| err("negative key")),
        _ => Err(err("not an unsigned integer")),
    }
}

fn r_strs(j: &Json, k: &str) -> Result<Vec<String>> {
    arr(j, k)?
        .iter()
        .map(|v| match v {
            Json::Str(s) => Ok(s.clone()),
            _ => Err(err(k)),
        })
        .collect()
}

fn arr<'a>(j: &'a Json, k: &str) -> Result<&'a [Json]> {
    match get(j, k)? {
        Json::Arr(v) => Ok(v),
        _ => Err(err(&format!("{k} is not an array"))),
    }
}

fn as_arr(j: &Json) -> Result<&[Json]> {
    match j {
        Json::Arr(v) => Ok(v),
        _ => Err(err("not an array")),
    }
}

fn r_kind(s: &str) -> Result<AssetKind> {
    Ok(match s {
        "appearance" => AssetKind::Appearance,
        "material" => AssetKind::Material,
        "texture" => AssetKind::Texture,
        _ => return Err(err("unknown asset kind")),
    })
}

fn r_prop_kind(s: &str) -> Result<PropKind> {
    Ok(match s {
        "string" => PropKind::String,
        "filename" => PropKind::Filename,
        "boolean" => PropKind::Boolean,
        "integer" => PropKind::Integer,
        "float" => PropKind::Float,
        "color" => PropKind::Color,
        "texture" => PropKind::Texture,
        "choice" => PropKind::Choice,
        "hidden" => PropKind::Hidden,
        _ => return Err(err("unknown property kind")),
    })
}

fn r_value(j: &Json) -> Result<PropValue> {
    if let Some(v) = j.get("str") {
        return Ok(PropValue::Str(
            v.as_str().ok_or_else(|| err("str"))?.to_string(),
        ));
    }
    if let Some(Json::Bool(b)) = j.get("bool") {
        return Ok(PropValue::Bool(*b));
    }
    if let Some(v) = j.get("ints") {
        return Ok(PropValue::Ints(
            as_arr(v)?.iter().map(int).collect::<Result<_>>()?,
        ));
    }
    if let Some(v) = j.get("floats") {
        return Ok(PropValue::Floats(
            as_arr(v)?.iter().map(num).collect::<Result<_>>()?,
        ));
    }
    if let Some(v) = j.get("colors") {
        let colors = as_arr(v)?
            .iter()
            .map(|c| {
                let c = as_arr(c)?;
                if c.len() != 4 {
                    return Err(err("colour needs four channels"));
                }
                Ok([num(&c[0])?, num(&c[1])?, num(&c[2])?, num(&c[3])?])
            })
            .collect::<Result<_>>()?;
        return Ok(PropValue::Colors(colors));
    }
    if let Some(v) = j.get("vectors") {
        let vectors = as_arr(v)?
            .iter()
            .map(|c| {
                let c = as_arr(c)?;
                if c.len() != 3 {
                    return Err(err("vector needs three components"));
                }
                Ok([num(&c[0])?, num(&c[1])?, num(&c[2])?])
            })
            .collect::<Result<_>>()?;
        return Ok(PropValue::Vectors(vectors));
    }
    if let Some(v) = j.get("choice") {
        return Ok(PropValue::Choice(int(v)?));
    }
    if j.get("none").is_some() {
        return Ok(PropValue::None);
    }
    Err(err("unknown value"))
}

fn r_property(j: &Json) -> Result<ApiProperty> {
    let unit = match get(j, "unit")? {
        Json::Null => None,
        Json::Str(s) => Some(s.clone()),
        _ => return Err(err("unit")),
    };
    let limits = match get(j, "limits")? {
        Json::Null => None,
        v => {
            let v = as_arr(v)?;
            if v.len() != 2 {
                return Err(err("limits"));
            }
            Some((num(&v[0])?, num(&v[1])?))
        }
    };
    let choices = arr(j, "choices")?
        .iter()
        .map(|c| {
            let c = as_arr(c)?;
            if c.len() != 3 {
                return Err(err("choice"));
            }
            Ok(Choice {
                identifier: c[0].as_str().ok_or_else(|| err("choice id"))?.to_string(),
                label: c[1]
                    .as_str()
                    .ok_or_else(|| err("choice label"))?
                    .to_string(),
                stored: int(&c[2])?,
            })
        })
        .collect::<Result<_>>()?;
    let connection = match get(j, "connection")? {
        Json::Null => None,
        c => Some(Connection {
            enabled: r_bool(c, "enabled")?,
            assets: arr(c, "assets")?
                .iter()
                .map(r_asset)
                .collect::<Result<_>>()?,
        }),
    };
    Ok(ApiProperty {
        id: r_str(j, "id")?,
        label: r_str(j, "label")?,
        kind: r_prop_kind(&r_str(j, "kind")?)?,
        value: r_value(get(j, "value")?)?,
        unit,
        public: r_bool(j, "public")?,
        read_only: r_bool(j, "read_only")?,
        limits,
        percentage: r_bool(j, "percentage")?,
        choices,
        connection,
    })
}

fn r_u32(j: &Json, k: &str) -> Result<u32> {
    u32::try_from(uint(get(j, k)?)?).map_err(|_| err(&format!("{k} out of range")))
}

fn r_asset(j: &Json) -> Result<ApiAsset> {
    let thumbnail = match get(j, "thumbnail")? {
        Json::Null => None,
        Json::Str(s) => Some(unhex(s)?),
        _ => return Err(err("thumbnail")),
    };
    let appearance = match get(j, "appearance")? {
        Json::Null => None,
        a => Some(Box::new(r_asset(a)?)),
    };
    Ok(ApiAsset {
        kind: r_kind(&r_str(j, "kind")?)?,
        schema: r_str(j, "schema")?,
        id: r_str(j, "id")?,
        name: r_wide(j, "name")?,
        description: r_str(j, "description")?,
        keywords: r_strs(j, "keywords")?,
        categories: r_strs(j, "categories")?,
        version_guid: r_str(j, "version_guid")?,
        version: r_u32(j, "version")?,
        revision: r_u32(j, "revision")?,
        library_id: r_str(j, "library_id")?,
        thumbnail,
        thumbnail_paths: r_strs(j, "thumbnail_paths")?,
        hidden: matches!(get(j, "hidden")?, Json::Bool(true)),
        properties: arr(j, "properties")?
            .iter()
            .map(r_property)
            .collect::<Result<_>>()?,
        other_aspects: arr(j, "other_aspects")?
            .iter()
            .map(r_asset)
            .collect::<Result<_>>()?,
        parts: arr(j, "parts")?
            .iter()
            .map(r_asset)
            .collect::<Result<_>>()?,
        appearance,
        aspects: arr(j, "aspects")?
            .iter()
            .map(|x| match x {
                Json::Str(s) if s == "appearance" => Ok(Aspect::Appearance),
                Json::Str(s) if s.starts_with("other:") => {
                    Ok(Aspect::Other(s[6..].parse().map_err(|_| err("aspect"))?))
                }
                n => Ok(Aspect::Part(
                    usize::try_from(int(n)?).map_err(|_| err("aspect"))?,
                )),
            })
            .collect::<Result<_>>()?,
    })
}

fn r_vec(j: &Json) -> Result<Vector3> {
    let v = as_arr(j)?;
    if v.len() != 3 {
        return Err(err("vector needs three values"));
    }
    Ok(Vector3::new(num(&v[0])?, num(&v[1])?, num(&v[2])?))
}

fn r_matrix(j: &Json) -> Result<Matrix4> {
    let cells: Vec<f64> = as_arr(j)?.iter().map(num).collect::<Result<_>>()?;
    Matrix4::from_array(&cells).map_err(|_| err("matrix needs sixteen values"))
}

fn r_mapping(j: &Json) -> Result<TextureMapping> {
    let kind = match r_str(j, "kind")?.as_str() {
        "brep" => BodyKind::BRep,
        "tspline" => BodyKind::TSpline,
        "mesh" => BodyKind::Mesh,
        _ => return Err(err("unknown body kind")),
    };
    let o = r_vec(get(j, "wood_origin")?)?;
    Ok(TextureMapping {
        kind,
        layer: Layer2d {
            mode: u8::try_from(uint(get(j, "mode")?)?).map_err(|_| err("mode"))?,
            axis: r_vec(get(j, "axis")?)?,
            user: r_matrix(get(j, "user")?)?,
            capped: r_bool(j, "capped")?,
            square_caps: r_bool(j, "square_caps")?,
        },
        wood: WoodLayer {
            origin: Point3::new(o.x, o.y, o.z),
            origin_set: r_bool(j, "wood_origin_set")?,
            grain: r_vec(get(j, "grain")?)?,
            board_face: r_vec(get(j, "board_face")?)?,
            user: r_matrix(get(j, "wood_user")?)?,
        },
        baked: r_matrix(get(j, "baked")?)?,
    })
}

fn opt_uint(j: &Json) -> Result<Option<u64>> {
    match j {
        Json::Null => Ok(None),
        v => uint(v).map(Some),
    }
}

fn rewrite_images(a: &mut ApiAsset, map: &BTreeMap<String, String>) {
    for p in &mut a.properties {
        if let Some(c) = &mut p.connection {
            for t in &mut c.assets {
                for id in [texture_props::UNIFIED_BITMAP, texture_props::BUMP_BITMAP] {
                    if let Some(q) = t.property_mut(id)
                        && let PropValue::Str(s) = &mut q.value
                        && let Some(new) = map.get(s.as_str())
                    {
                        s.clone_from(new);
                    }
                }
                rewrite_images(t, map);
            }
        }
    }
    for part in a.parts.iter_mut().chain(&mut a.other_aspects) {
        rewrite_images(part, map);
    }
    if let Some(app) = &mut a.appearance {
        rewrite_images(app, map);
    }
}

/// Load a saved design state. Embedded images are written to `cache_dir` (as
/// `image-<n>.<extension>`) and the texture paths are pointed at those files.
///
/// # Errors
/// A malformed document (the whole load fails), or an image that cannot be written.
pub fn load(text: &str, cache_dir: &Path) -> Result<DesignState> {
    let root = json::parse(text)?;
    if r_str(&root, "format")? != FORMAT {
        return Err(err("not a design materials document"));
    }
    if int(get(&root, "version")?)? != VERSION {
        return Err(err("unsupported version"));
    }
    let entries = arr(&root, "entries")?
        .iter()
        .map(|e| {
            Ok(DesignEntry {
                key: uint(get(e, "key")?)?,
                asset: r_asset(get(e, "asset")?)?,
            })
        })
        .collect::<Result<Vec<_>>>()?;
    let bodies = arr(&root, "bodies")?
        .iter()
        .map(|b| {
            let faces = arr(b, "faces")?
                .iter()
                .map(|f| {
                    let f = as_arr(f)?;
                    if f.len() != 2 {
                        return Err(err("face override"));
                    }
                    Ok((uint(&f[0])?, uint(&f[1])?))
                })
                .collect::<Result<_>>()?;
            Ok(BodyRecord {
                id: uint(get(b, "id")?)?,
                appearance: opt_uint(get(b, "appearance")?)?,
                material: opt_uint(get(b, "material")?)?,
                faces,
                disposed: r_bool(b, "disposed")?,
                mapping: r_mapping(get(b, "mapping")?)?,
            })
        })
        .collect::<Result<Vec<_>>>()?;
    let occurrences = arr(&root, "occurrences")?
        .iter()
        .map(|o| {
            let o = as_arr(o)?;
            if o.len() != 2 {
                return Err(err("occurrence override"));
            }
            Ok((
                o[0].as_str()
                    .ok_or_else(|| err("occurrence path"))?
                    .to_string(),
                uint(&o[1])?,
            ))
        })
        .collect::<Result<Vec<_>>>()?;
    let mut map = BTreeMap::new();
    for (n, img) in arr(&root, "images")?.iter().enumerate() {
        let path = r_str(img, "path")?;
        let Json::Str(h) = get(img, "bytes")? else {
            continue;
        };
        let bytes = unhex(h)?;
        let ext = Path::new(&path)
            .extension()
            .map(|e| format!(".{}", e.to_string_lossy()))
            .unwrap_or_default();
        let target = cache_dir.join(format!("image-{n}{ext}"));
        std::fs::create_dir_all(cache_dir).map_err(|e| err(&e.to_string()))?;
        std::fs::write(&target, bytes).map_err(|e| err(&e.to_string()))?;
        map.insert(path, target.to_string_lossy().into_owned());
    }
    let mut state = DesignState {
        entries,
        next_key: uint(get(&root, "next_key")?)?,
        bodies,
        occurrences,
    };
    for e in &mut state.entries {
        rewrite_images(&mut e.asset, &map);
    }
    Ok(state)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::api::appearance::{self, ImageSlot};
    use crate::api::builtin;
    use crate::api::design::{DesignMaterials, Entity};
    use crate::api::starter::SurfaceType;
    use crate::api::texmap;

    #[test]
    fn round_trip_restores_everything() {
        let mut d = DesignMaterials::new();
        d.add_body(1, BodyKind::BRep);
        d.add_body(2, BodyKind::Mesh);
        let mut a = builtin::starter(SurfaceType::Opaque);
        a.name = "Used".into();
        a.thumbnail = Some(vec![1, 2, 255]);
        let templates = appearance::TextureTemplates {
            bitmap: Some(builtin::bitmap_template()),
            bump: Some(builtin::bump_template()),
        };
        appearance::set_texture(&mut a, ImageSlot::Color, Some("/orig/wood.png"), &templates)
            .unwrap();
        let used = d
            .assign_appearance(&Entity::Body(1), Some(&a))
            .unwrap()
            .unwrap();
        d.assign_appearance(&Entity::Face { body: 2, face: 4 }, Some(&a))
            .unwrap();
        d.assign_appearance(&Entity::Occurrence("o:1".into()), Some(&a))
            .unwrap();
        let mut unused = builtin::starter(SurfaceType::Metallic);
        unused.name = "Unused".into();
        let free = d.add_entry(unused).unwrap();
        d.edit_mapping(1, |m| {
            texmap::set_projected_type(m, false, 2)?;
            m.layer.user.set_translation(Vector3::new(1.0, 2.0, 3.0));
            Ok(())
        })
        .unwrap();
        let text = save(d.state(), &|p| {
            (p == "/orig/wood.png").then(|| b"PNGDATA".to_vec())
        });
        let dir = std::env::temp_dir().join(format!("cw-materials-persist-{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        let state = load(&text, &dir).unwrap();
        let restored = DesignMaterials::from_state(state.clone());
        assert_eq!(restored.used_by(used), d.used_by(used));
        assert!(restored.entry(free).is_some());
        assert!(!restored.is_used(free));
        assert_eq!(
            restored.body(1).unwrap().mapping,
            d.body(1).unwrap().mapping
        );
        let path = appearance::texture_path(&restored.entry(used).unwrap().asset, ImageSlot::Color);
        assert_ne!(path, "/orig/wood.png");
        assert_eq!(std::fs::read(&path).unwrap(), b"PNGDATA");
        // Apart from the image path, the state is identical.
        let mut expected = d.state().clone();
        for e in &mut expected.entries {
            let mut map = BTreeMap::new();
            map.insert("/orig/wood.png".to_string(), path.clone());
            rewrite_images(&mut e.asset, &map);
        }
        assert_eq!(state, expected);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[test]
    fn malformed_documents_fail() {
        let dir = std::env::temp_dir();
        assert!(load("{}", &dir).is_err());
        assert!(load("{\"format\":\"other\",\"version\":1}", &dir).is_err());
        assert!(load("not json", &dir).is_err());
    }

    #[test]
    fn non_finite_numbers_survive() {
        let mut out = String::new();
        w_f64(&mut out, f64::NAN);
        assert!(num(&json::parse(&out).unwrap()).unwrap().is_nan());
        let mut out = String::new();
        w_f64(&mut out, -0.0);
        assert!(num(&json::parse(&out).unwrap()).unwrap().is_sign_negative());
    }
}
