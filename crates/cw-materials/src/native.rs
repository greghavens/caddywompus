//! The native library catalogue: the four content stores behind the built-in libraries
//! (`advancedphysical`, `advancedappearance`, `physical`, `appearance`), each with its
//! localisation tables and its info index, kept in our own `.matlib` layout.
//!
//! Members:
//!
//! - `native.json`: `{"format": FORMAT, "version": VERSION, "stores": [<name>...]}`;
//! - `stores/<name>/records.json`: the store's records in file order (see [`store`]);
//! - `stores/<name>/info.json`: the info index (`master` and `detail` rows);
//! - `stores/<name>/localization/<code>.json`: one table per language, `[[id, text]...]`
//!   sorted by id;
//! - `packages/<name>/library.json`: a decoded library package (see [`crate::libpackage`]):
//!   its library id, stream version table, schemas, assets and resource names;
//! - `packages/<name>/resources/<path>`: the package's resource files, as stored.
//!
//! Numbers are written with Rust's shortest round-trip spelling, so every value reads back
//! to the same bits; [`NativeStore::store`] writes back the original `data` file byte for
//! byte.
//!
//! [`store`]: crate::store

use crate::error::{MaterialsError, Result};
use crate::libpackage::{PackageAsset, PackageLibrary, TocEntry};
use crate::localization::Localization;
use crate::matlib::{MatLib, Member};
use crate::physical::json::{self, Json};
use crate::store::{Connection, Record, Schema, Store, StoreAsset, StoreProperty, StoreValue};

/// The `format` value of `native.json`.
pub const FORMAT: &str = "cw-native-libraries";

/// The layout version this build writes and reads.
pub const VERSION: i64 = 1;

/// The header member.
pub const HEADER: &str = "native.json";

/// The embedded native library catalogue.
pub const NATIVE_CATALOG: &[u8] = include_bytes!("../data/native.matlib");

/// One row of an info index's master table.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct InfoMaster {
    /// The asset path (`slib/content/<store>/<id>`).
    pub material_id: String,
    /// The stored status.
    pub status: i64,
    /// The stored timestamp (seconds since 1970).
    pub timestamp: i64,
    /// The stored version text.
    pub version: String,
    /// The stored UI name.
    pub ui_name: String,
    /// The stored thumbnail URI.
    pub thumbnail_uri: String,
}

/// One row of an info index's detail table.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct InfoDetail {
    /// The row id.
    pub id: i64,
    /// The asset path.
    pub material_id: String,
    /// The position within the asset's values of this type.
    pub seqnum: i64,
    /// The value.
    pub value: String,
    /// The value type (`Textures`).
    pub kind: String,
}

/// A store's info index.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct InfoIndex {
    /// Master rows, in row order.
    pub master: Vec<InfoMaster>,
    /// Detail rows, in id order.
    pub detail: Vec<InfoDetail>,
}

impl InfoIndex {
    /// The detail values of `material_id` with this `kind`, in `seqnum` order.
    #[must_use]
    pub fn values(&self, material_id: &str, kind: &str) -> Vec<&str> {
        let mut v: Vec<_> = self
            .detail
            .iter()
            .filter(|d| d.material_id == material_id && d.kind == kind)
            .collect();
        v.sort_by_key(|d| d.seqnum);
        v.into_iter().map(|d| d.value.as_str()).collect()
    }
}

/// One content store with its tables.
#[derive(Debug, Clone, PartialEq)]
pub struct NativeStore {
    /// The store's folder name.
    pub name: String,
    /// The records.
    pub store: Store,
    /// The info index.
    pub info: InfoIndex,
    /// Localisation tables by language code, in code order.
    pub localizations: Vec<(String, Localization)>,
}

impl NativeStore {
    /// The table for a language code.
    #[must_use]
    pub fn localization(&self, code: &str) -> Option<&Localization> {
        self.localizations
            .iter()
            .find(|(c, _)| c == code)
            .map(|(_, l)| l)
    }
}

/// The whole native catalogue.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct NativeCatalog {
    /// The stores, in stored order.
    pub stores: Vec<NativeStore>,
    /// The library packages, in stored order.
    pub packages: Vec<NativePackage>,
}

/// One library package, decoded, with its resource files.
#[derive(Debug, Clone, PartialEq)]
pub struct NativePackage {
    /// The package's file name without extension.
    pub name: String,
    /// The decoded library.
    pub library: PackageLibrary,
    /// Resource files (thumbnails), by path inside the library folder's `Resources/`.
    pub resources: Vec<(String, Vec<u8>)>,
}

fn err(msg: &str) -> MaterialsError {
    MaterialsError::Json(msg.to_owned())
}

fn key(out: &mut String, k: &str) {
    json::push_string(out, k);
    out.push(':');
}

fn list<T>(out: &mut String, items: &[T], mut f: impl FnMut(&mut String, &T)) {
    out.push('[');
    for (i, item) in items.iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        f(out, item);
    }
    out.push(']');
}

fn strings(out: &mut String, items: &[String]) {
    list(out, items, |o, s| json::push_string(o, s));
}

fn number(out: &mut String, v: f64) -> Result<()> {
    if !v.is_finite() {
        return Err(err("a stored number is not finite"));
    }
    out.push_str(&format!("{v:?}"));
    Ok(())
}

fn value_json(out: &mut String, v: &StoreValue) -> Result<()> {
    out.push('{');
    match v {
        StoreValue::Text(s) => {
            key(out, "text");
            json::push_string(out, s);
        }
        StoreValue::TextList(l) => {
            key(out, "texts");
            strings(out, l);
        }
        StoreValue::Int(i) => {
            key(out, "int");
            out.push_str(&i.to_string());
        }
        StoreValue::Bool(b) => {
            key(out, "bool");
            out.push_str(&b.to_string());
        }
        StoreValue::Number(f) => {
            key(out, "number");
            number(out, *f)?;
        }
        StoreValue::Measured { unit, value } => {
            key(out, "unit");
            out.push_str(&unit.to_string());
            out.push(',');
            key(out, "value");
            number(out, *value)?;
        }
        StoreValue::Color(c) => {
            key(out, "color");
            numbers(out, c)?;
        }
        StoreValue::Vector(c) => {
            key(out, "vector");
            numbers(out, c)?;
        }
        StoreValue::PackageTexture(l) => {
            key(out, "package_texture");
            strings(out, l);
        }
        StoreValue::Multi(l) => {
            key(out, "multi");
            out.push('[');
            for (i, x) in l.iter().enumerate() {
                if i > 0 {
                    out.push(',');
                }
                value_json(out, x)?;
            }
            out.push(']');
        }
    }
    out.push('}');
    Ok(())
}

fn numbers(out: &mut String, c: &[f64]) -> Result<()> {
    out.push('[');
    for (i, f) in c.iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        number(out, *f)?;
    }
    out.push(']');
    Ok(())
}

fn asset_json(out: &mut String, a: &StoreAsset) -> Result<()> {
    out.push('{');
    for (k, v) in [
        ("id", &a.id),
        ("base_schema", &a.base_schema),
        ("ui_name", &a.ui_name),
        ("description", &a.description),
        ("version_guid", &a.version_guid),
    ] {
        key(out, k);
        json::push_string(out, v);
        out.push(',');
    }
    for (k, v) in [
        ("keywords", &a.keywords),
        ("categories", &a.categories),
        ("thumbnails", &a.thumbnails),
    ] {
        key(out, k);
        strings(out, v);
        out.push(',');
    }
    key(out, "hidden");
    out.push_str(&a.hidden.to_string());
    out.push(',');
    key(out, "properties");
    properties_json(out, &a.properties)?;
    out.push('}');
    Ok(())
}

fn properties_json(out: &mut String, props: &[StoreProperty]) -> Result<()> {
    out.push('[');
    for (i, p) in props.iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        out.push('{');
        key(out, "id");
        json::push_string(out, &p.id);
        if let Some(v) = &p.value {
            out.push(',');
            key(out, "value");
            value_json(out, v)?;
        }
        if let Some(c) = &p.connection {
            out.push(',');
            key(out, "connection");
            out.push('{');
            key(out, "enabled");
            out.push_str(&c.enabled.to_string());
            out.push(',');
            key(out, "assets");
            strings(out, &c.assets);
            out.push('}');
        }
        out.push('}');
    }
    out.push(']');
    Ok(())
}

fn records_json(store: &Store) -> Result<String> {
    let mut out = String::from("[");
    for (i, r) in store.records.iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        out.push('{');
        match r {
            Record::Schema(s) => {
                key(&mut out, "schema");
                let text =
                    std::str::from_utf8(&s.source).map_err(|_| err("a schema is not UTF-8"))?;
                json::push_string(&mut out, text);
            }
            Record::Asset(a) => {
                key(&mut out, "asset");
                asset_json(&mut out, a)?;
            }
            Record::LibInfo(g) => {
                key(&mut out, "libinfo");
                json::push_string(&mut out, g);
            }
        }
        out.push('}');
    }
    out.push(']');
    Ok(out)
}

fn info_json(info: &InfoIndex) -> String {
    let mut out = String::from("{");
    key(&mut out, "master");
    list(&mut out, &info.master, |o, m| {
        o.push('[');
        json::push_string(o, &m.material_id);
        o.push_str(&format!(",{},{},", m.status, m.timestamp));
        json::push_string(o, &m.version);
        o.push(',');
        json::push_string(o, &m.ui_name);
        o.push(',');
        json::push_string(o, &m.thumbnail_uri);
        o.push(']');
    });
    out.push(',');
    key(&mut out, "detail");
    list(&mut out, &info.detail, |o, d| {
        o.push_str(&format!("[{},", d.id));
        json::push_string(o, &d.material_id);
        o.push_str(&format!(",{},", d.seqnum));
        json::push_string(o, &d.value);
        o.push(',');
        json::push_string(o, &d.kind);
        o.push(']');
    });
    out.push('}');
    out
}

fn localization_json(l: &Localization) -> String {
    let mut out = String::new();
    list(&mut out, &l.sorted(), |o, (a, b)| {
        o.push('[');
        json::push_string(o, a);
        o.push(',');
        json::push_string(o, b);
        o.push(']');
    });
    out
}

fn as_str(j: &Json) -> Result<&str> {
    j.as_str().ok_or_else(|| err("expected text"))
}

fn field<'a>(j: &'a Json, k: &str) -> Result<&'a Json> {
    j.get(k).ok_or_else(|| err(&format!("{k} is missing")))
}

fn arr(j: &Json) -> Result<&[Json]> {
    match j {
        Json::Arr(a) => Ok(a),
        _ => Err(err("expected a list")),
    }
}

fn int(j: &Json) -> Result<i64> {
    match j {
        Json::Int(i) => Ok(*i),
        Json::UInt(u) => i64::try_from(*u).map_err(|_| err("integer out of range")),
        _ => Err(err("expected an integer")),
    }
}

fn float(j: &Json) -> Result<f64> {
    match j {
        Json::Float(f) => Ok(*f),
        #[allow(clippy::cast_precision_loss)]
        Json::Int(i) => Ok(*i as f64),
        #[allow(clippy::cast_precision_loss)]
        Json::UInt(u) => Ok(*u as f64),
        _ => Err(err("expected a number")),
    }
}

fn texts(j: &Json) -> Result<Vec<String>> {
    arr(j)?
        .iter()
        .map(|s| as_str(s).map(str::to_owned))
        .collect()
}

fn small<T: TryFrom<i64>>(j: &Json) -> Result<T> {
    T::try_from(int(j)?).map_err(|_| err("integer out of range"))
}

fn floats<const N: usize>(j: &Json) -> Result<[f64; N]> {
    let a = arr(j)?;
    if a.len() != N {
        return Err(err("wrong number of components"));
    }
    let mut out = [0.0; N];
    for (o, x) in out.iter_mut().zip(a) {
        *o = float(x)?;
    }
    Ok(out)
}

fn read_value(j: &Json) -> Result<StoreValue> {
    let Json::Obj(m) = j else {
        return Err(err("a value is not an object"));
    };
    let (k, v) = m.first().ok_or_else(|| err("an empty value"))?;
    Ok(match k.as_str() {
        "text" => StoreValue::Text(as_str(v)?.to_owned()),
        "texts" => StoreValue::TextList(texts(v)?),
        "int" => StoreValue::Int(small(v)?),
        "bool" => StoreValue::Bool(small(v)?),
        "number" => StoreValue::Number(float(v)?),
        "unit" => StoreValue::Measured {
            unit: small(v)?,
            value: float(field(j, "value")?)?,
        },
        "color" => StoreValue::Color(floats(v)?),
        "vector" => StoreValue::Vector(floats(v)?),
        "package_texture" => StoreValue::PackageTexture(texts(v)?),
        "multi" => StoreValue::Multi(arr(v)?.iter().map(read_value).collect::<Result<_>>()?),
        other => return Err(err(&format!("unknown value kind {other}"))),
    })
}

fn read_asset(j: &Json) -> Result<StoreAsset> {
    let s = |k: &str| -> Result<String> { Ok(as_str(field(j, k)?)?.to_owned()) };
    let properties = read_properties(field(j, "properties")?)?;
    Ok(StoreAsset {
        id: s("id")?,
        base_schema: s("base_schema")?,
        ui_name: s("ui_name")?,
        keywords: texts(field(j, "keywords")?)?,
        categories: texts(field(j, "categories")?)?,
        description: s("description")?,
        thumbnails: texts(field(j, "thumbnails")?)?,
        version_guid: s("version_guid")?,
        hidden: small(field(j, "hidden")?)?,
        properties,
    })
}

fn read_properties(j: &Json) -> Result<Vec<StoreProperty>> {
    let mut properties = Vec::new();
    for p in arr(j)? {
        let connection = match p.get("connection") {
            Some(c) => Some(Connection {
                enabled: small(field(c, "enabled")?)?,
                assets: texts(field(c, "assets")?)?,
            }),
            None => None,
        };
        properties.push(StoreProperty {
            id: as_str(field(p, "id")?)?.to_owned(),
            value: p.get("value").map(read_value).transpose()?,
            connection,
        });
    }
    Ok(properties)
}

fn package_json(p: &NativePackage) -> Result<String> {
    let mut out = String::from("{");
    key(&mut out, "library_id");
    json::push_string(&mut out, &p.library.library_id);
    out.push(',');
    key(&mut out, "version_table");
    json::push_string(&mut out, &p.library.version_table);
    out.push(',');
    key(&mut out, "schemas");
    out.push('[');
    for (i, s) in p.library.schemas.values().enumerate() {
        if i > 0 {
            out.push(',');
        }
        json::push_string(
            &mut out,
            std::str::from_utf8(&s.source).map_err(|_| err("a schema is not UTF-8"))?,
        );
    }
    out.push_str("],");
    key(&mut out, "assets");
    out.push('[');
    for (i, a) in p.library.assets.iter().enumerate() {
        if i > 0 {
            out.push(',');
        }
        out.push('{');
        for (k, v) in [
            ("id", &a.entry.id),
            ("kind", &a.entry.kind),
            ("schema", &a.entry.schema),
        ] {
            key(&mut out, k);
            json::push_string(&mut out, v);
            out.push(',');
        }
        out.push_str(&format!(
            "\"definition_block\":{},\"instance_block\":{},",
            a.entry.definition_block, a.entry.instance_block
        ));
        key(&mut out, "definition");
        properties_json(&mut out, &a.definition)?;
        out.push(',');
        key(&mut out, "instance");
        properties_json(&mut out, &a.instance)?;
        out.push('}');
    }
    out.push_str("],");
    key(&mut out, "resources");
    let names: Vec<String> = p.resources.iter().map(|(n, _)| n.clone()).collect();
    strings(&mut out, &names);
    out.push('}');
    Ok(out)
}

fn read_package(name: &str, j: &Json, c: &MatLib, dir: &str) -> Result<NativePackage> {
    let mut schemas = std::collections::BTreeMap::new();
    for s in arr(field(j, "schemas")?)? {
        let s = Schema::parse(as_str(s)?.as_bytes())?;
        schemas.insert(s.uid.clone(), s);
    }
    let mut assets = Vec::new();
    for a in arr(field(j, "assets")?)? {
        let t = |k: &str| -> Result<String> { Ok(as_str(field(a, k)?)?.to_owned()) };
        assets.push(PackageAsset {
            entry: TocEntry {
                id: t("id")?,
                kind: t("kind")?,
                definition_block: small(field(a, "definition_block")?)?,
                instance_block: small(field(a, "instance_block")?)?,
                schema: t("schema")?,
            },
            definition: read_properties(field(a, "definition")?)?,
            instance: read_properties(field(a, "instance")?)?,
        });
    }
    let mut resources = Vec::new();
    for r in texts(field(j, "resources")?)? {
        let data = c
            .member(&format!("{dir}resources/{r}"))
            .ok_or_else(|| err(&format!("resource {r} is missing")))?
            .to_vec();
        resources.push((r, data));
    }
    Ok(NativePackage {
        name: name.to_owned(),
        library: PackageLibrary {
            library_id: as_str(field(j, "library_id")?)?.to_owned(),
            schemas,
            assets,
            version_table: as_str(field(j, "version_table")?)?.to_owned(),
        },
        resources,
    })
}

fn read_records(j: &Json) -> Result<Store> {
    let mut records = Vec::new();
    for r in arr(j)? {
        records.push(if let Some(s) = r.get("schema") {
            Record::Schema(Schema::parse(as_str(s)?.as_bytes())?)
        } else if let Some(a) = r.get("asset") {
            Record::Asset(read_asset(a)?)
        } else if let Some(g) = r.get("libinfo") {
            Record::LibInfo(as_str(g)?.to_owned())
        } else {
            return Err(err("unknown record"));
        });
    }
    Ok(Store { records })
}

fn read_info(j: &Json) -> Result<InfoIndex> {
    let mut info = InfoIndex::default();
    for m in arr(field(j, "master")?)? {
        let m = arr(m)?;
        let [id, status, ts, ver, name, thumb] = m else {
            return Err(err("a master row has the wrong width"));
        };
        info.master.push(InfoMaster {
            material_id: as_str(id)?.to_owned(),
            status: int(status)?,
            timestamp: int(ts)?,
            version: as_str(ver)?.to_owned(),
            ui_name: as_str(name)?.to_owned(),
            thumbnail_uri: as_str(thumb)?.to_owned(),
        });
    }
    for d in arr(field(j, "detail")?)? {
        let d = arr(d)?;
        let [id, mid, seq, value, kind] = d else {
            return Err(err("a detail row has the wrong width"));
        };
        info.detail.push(InfoDetail {
            id: int(id)?,
            material_id: as_str(mid)?.to_owned(),
            seqnum: int(seq)?,
            value: as_str(value)?.to_owned(),
            kind: as_str(kind)?.to_owned(),
        });
    }
    Ok(info)
}

fn member_json(c: &MatLib, name: &str) -> Result<Json> {
    let data = c
        .member(name)
        .ok_or_else(|| err(&format!("no {name} member")))?;
    json::parse(std::str::from_utf8(data).map_err(|_| err(&format!("{name} is not UTF-8")))?)
}

impl NativeCatalog {
    /// Store the catalogue as a `.matlib` container.
    ///
    /// # Errors
    /// A stored number is not finite, or a schema is not UTF-8.
    pub fn write(&self) -> Result<Vec<u8>> {
        let mut header = String::from("{");
        key(&mut header, "format");
        json::push_string(&mut header, FORMAT);
        header.push(',');
        key(&mut header, "version");
        header.push_str(&VERSION.to_string());
        header.push(',');
        key(&mut header, "stores");
        list(&mut header, &self.stores, |o, s| {
            json::push_string(o, &s.name)
        });
        header.push_str(",\"languages\":{");
        for (i, s) in self.stores.iter().enumerate() {
            if i > 0 {
                header.push(',');
            }
            key(&mut header, &s.name);
            let codes: Vec<String> = s.localizations.iter().map(|(c, _)| c.clone()).collect();
            strings(&mut header, &codes);
        }
        header.push_str("},");
        key(&mut header, "packages");
        list(&mut header, &self.packages, |o, p| {
            json::push_string(o, &p.name)
        });
        header.push('}');
        let mut members = vec![Member {
            name: HEADER.to_owned(),
            data: header.into_bytes(),
        }];
        for s in &self.stores {
            let dir = format!("stores/{}/", s.name);
            members.push(Member {
                name: format!("{dir}records.json"),
                data: records_json(&s.store)?.into_bytes(),
            });
            members.push(Member {
                name: format!("{dir}info.json"),
                data: info_json(&s.info).into_bytes(),
            });
            for (code, l) in &s.localizations {
                members.push(Member {
                    name: format!("{dir}localization/{code}.json"),
                    data: localization_json(l).into_bytes(),
                });
            }
        }
        for p in &self.packages {
            let dir = format!("packages/{}/", p.name);
            members.push(Member {
                name: format!("{dir}library.json"),
                data: package_json(p)?.into_bytes(),
            });
            for (r, data) in &p.resources {
                members.push(Member {
                    name: format!("{dir}resources/{r}"),
                    data: data.clone(),
                });
            }
        }
        MatLib { members }.write()
    }

    /// Load a catalogue from a `.matlib` container.
    ///
    /// # Errors
    /// The container is not a native catalogue of this version, or a member is missing or
    /// malformed.
    pub fn read(data: &[u8]) -> Result<Self> {
        let c = MatLib::parse(data)?;
        let header = member_json(&c, HEADER)?;
        if as_str(field(&header, "format")?)? != FORMAT {
            return Err(err("not a native library catalogue"));
        }
        if int(field(&header, "version")?)? != VERSION {
            return Err(err("unsupported native catalogue version"));
        }
        let languages = field(&header, "languages")?;
        let mut stores = Vec::new();
        for name in arr(field(&header, "stores")?)? {
            let name = as_str(name)?;
            let dir = format!("stores/{name}/");
            let store = read_records(&member_json(&c, &format!("{dir}records.json"))?)?;
            let info = read_info(&member_json(&c, &format!("{dir}info.json"))?)?;
            let mut localizations = Vec::new();
            for code in texts(field(languages, name)?)? {
                let table = member_json(&c, &format!("{dir}localization/{code}.json"))?;
                let pairs = arr(&table)?
                    .iter()
                    .map(|p| match arr(p)? {
                        [a, b] => Ok((as_str(a)?.to_owned(), as_str(b)?.to_owned())),
                        _ => Err(err("a localisation entry is not a pair")),
                    })
                    .collect::<Result<Vec<_>>>()?;
                localizations.push((code, Localization::from_pairs(pairs)));
            }
            stores.push(NativeStore {
                name: name.to_owned(),
                store,
                info,
                localizations,
            });
        }
        let mut packages = Vec::new();
        for name in arr(field(&header, "packages")?)? {
            let name = as_str(name)?;
            let dir = format!("packages/{name}/");
            let j = member_json(&c, &format!("{dir}library.json"))?;
            packages.push(read_package(name, &j, &c, &dir)?);
        }
        Ok(Self { stores, packages })
    }

    /// Replace text everywhere: schema documents, every asset string and property text,
    /// connection names, info rows and both sides of every localisation table. `pairs` are
    /// `(old, new)` substrings, applied in order.
    ///
    /// # Errors
    /// A schema no longer parses after replacement.
    pub fn replace_text(&mut self, pairs: &[(String, String)]) -> Result<()> {
        let fix = |s: &mut String| {
            for (a, b) in pairs {
                if s.contains(a.as_str()) {
                    *s = s.replace(a.as_str(), b);
                }
            }
        };
        fn value(v: &mut StoreValue, fix: &impl Fn(&mut String)) {
            match v {
                StoreValue::Text(s) => fix(s),
                StoreValue::TextList(l) => l.iter_mut().for_each(fix),
                StoreValue::Multi(l) => l.iter_mut().for_each(|x| value(x, fix)),
                StoreValue::PackageTexture(l) => l.iter_mut().for_each(fix),
                _ => {}
            }
        }
        for s in &mut self.stores {
            for r in &mut s.store.records {
                match r {
                    Record::Schema(schema) => {
                        let mut text = String::from_utf8(schema.source.clone())
                            .map_err(|_| err("a schema is not UTF-8"))?;
                        fix(&mut text);
                        *schema = Schema::parse(text.as_bytes())?;
                    }
                    Record::Asset(a) => {
                        for t in [
                            &mut a.id,
                            &mut a.base_schema,
                            &mut a.ui_name,
                            &mut a.description,
                            &mut a.version_guid,
                        ] {
                            fix(t);
                        }
                        a.keywords.iter_mut().for_each(fix);
                        a.categories.iter_mut().for_each(fix);
                        a.thumbnails.iter_mut().for_each(fix);
                        for p in &mut a.properties {
                            fix(&mut p.id);
                            if let Some(v) = &mut p.value {
                                value(v, &fix);
                            }
                            if let Some(c) = &mut p.connection {
                                c.assets.iter_mut().for_each(fix);
                            }
                        }
                    }
                    Record::LibInfo(g) => fix(g),
                }
            }
            for m in &mut s.info.master {
                for t in [
                    &mut m.material_id,
                    &mut m.version,
                    &mut m.ui_name,
                    &mut m.thumbnail_uri,
                ] {
                    fix(t);
                }
            }
            for d in &mut s.info.detail {
                for t in [&mut d.material_id, &mut d.value, &mut d.kind] {
                    fix(t);
                }
            }
            for (_, l) in &mut s.localizations {
                let pairs = l
                    .sorted()
                    .into_iter()
                    .map(|(a, b)| {
                        let (mut a, mut b) = (a.to_owned(), b.to_owned());
                        fix(&mut a);
                        fix(&mut b);
                        (a, b)
                    })
                    .collect::<Vec<_>>();
                *l = Localization::from_pairs(pairs);
            }
        }
        let props = |list: &mut Vec<StoreProperty>| {
            for p in list {
                fix(&mut p.id);
                if let Some(v) = &mut p.value {
                    value(v, &fix);
                }
                if let Some(c) = &mut p.connection {
                    c.assets.iter_mut().for_each(fix);
                }
            }
        };
        for p in &mut self.packages {
            fix(&mut p.name);
            fix(&mut p.library.version_table);
            let mut schemas = std::collections::BTreeMap::new();
            for s in p.library.schemas.values() {
                let mut text = String::from_utf8(s.source.clone())
                    .map_err(|_| err("a schema is not UTF-8"))?;
                fix(&mut text);
                let s = Schema::parse(text.as_bytes())?;
                schemas.insert(s.uid.clone(), s);
            }
            p.library.schemas = schemas;
            for a in &mut p.library.assets {
                fix(&mut a.entry.id);
                fix(&mut a.entry.kind);
                fix(&mut a.entry.schema);
                props(&mut a.definition);
                props(&mut a.instance);
            }
            for (r, _) in &mut p.resources {
                fix(r);
            }
        }
        Ok(())
    }

    /// The package with this name.
    #[must_use]
    pub fn package(&self, name: &str) -> Option<&NativePackage> {
        self.packages.iter().find(|p| p.name == name)
    }

    /// The store with this folder name.
    #[must_use]
    pub fn store(&self, name: &str) -> Option<&NativeStore> {
        self.stores.iter().find(|s| s.name == name)
    }
}

/// The embedded native library catalogue.
///
/// # Errors
/// The embedded container is malformed (a build defect).
pub fn native_catalog() -> Result<NativeCatalog> {
    NativeCatalog::read(NATIVE_CATALOG)
}
