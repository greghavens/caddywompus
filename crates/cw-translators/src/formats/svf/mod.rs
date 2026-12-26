//! Local SVF viewer packages. The scene and property streams are siblings
//! of the model archive. Only the manifest and viewing metadata live in it.

mod geometry;
pub mod pack;
mod properties;
mod scene;

use crate::error::{Result, TranslatorError};
use crate::neutron::LocalDesign;
use cw_zip::{Method, WriterOptions, ZipWriter};
use flate2::{Compression, write::GzEncoder};
use pack::PackWriter;
use serde_json::{Value, json};
use std::{collections::BTreeMap, io::Write, path::Path};
use uuid::Uuid;

const DOMAIN: &str = "Autodesk.CloudPlatform.";

#[derive(Clone, Copy)]
enum Stream {
    Camera,
    Light,
    Geometry,
    Metadata,
    Fragment,
    Instance,
    Tree,
    Set,
}

impl Stream {
    fn description(self) -> (&'static str, &'static str, u32) {
        match self {
            Self::Camera => ("Camera", "CameraDefinition", 2),
            Self::Light => ("Light", "LightDefinition", 1),
            Self::Geometry => ("Geometry", "OpenCTM", 1),
            Self::Metadata => ("GeometryMetadata", "GeometryMetadataData", 3),
            Self::Fragment => ("Fragment", "FragmentData", 5),
            Self::Instance => ("Instance", "InstanceData", 2),
            Self::Tree => ("InstanceTreeNode", "InstanceTreeNodeData", 5),
            Self::Set => ("Set", "SetData", 1),
        }
    }
    fn begin(self, w: &mut PackWriter) {
        let (class, kind, version) = self.description();
        w.begin_entry(
            &format!("{DOMAIN}{class}"),
            &format!("{DOMAIN}{kind}"),
            version,
        );
    }
    fn typeset(self) -> Value {
        let (class, kind, version) = self.description();
        json!({"id":(self as usize).to_string(),"types":[{"class":format!("{DOMAIN}{class}"),"type":format!("{DOMAIN}{kind}"),"version":version}]})
    }
}

struct Node {
    name: String,
    guid: Uuid,
    parent: Option<usize>,
    children: Vec<usize>,
    material: Option<String>,
    fragment: Option<u32>,
}

impl Node {
    fn new(name: String, parent: Option<usize>) -> Self {
        Self {
            name,
            guid: Uuid::new_v4(),
            parent,
            children: vec![],
            material: None,
            fragment: None,
        }
    }
}

#[derive(Default)]
struct Package {
    files: BTreeMap<String, Vec<u8>>,
    assets: Vec<Value>,
}

fn failed(e: impl std::fmt::Display) -> TranslatorError {
    TranslatorError::failed(format!("SVF package: {e}"))
}

impl Package {
    fn asset(&mut self, id: &str, kind: &str, stream: Option<Stream>, raw: &[u8]) -> Result<()> {
        let uri = if id.ends_with(".json") {
            format!("{id}.gz")
        } else {
            id.to_owned()
        };
        let mut gzip = GzEncoder::new(Vec::new(), Compression::default());
        gzip.write_all(raw).map_err(failed)?;
        let data = gzip.finish().map_err(failed)?;
        let mut asset = json!({"id":id,"type":format!("{DOMAIN}{kind}"),"URI":uri,"size":data.len(),"usize":if id.starts_with("objects_"){0}else{raw.len()}});
        if let Some(s) = stream {
            asset["typeset"] = json!((s as usize).to_string())
        }
        self.assets.push(asset);
        self.files.insert(format!("1/{uri}"), data);
        Ok(())
    }
    fn json_asset(&mut self, id: &str, kind: &str, value: Value) -> Result<()> {
        self.asset(id, kind, None, &serde_json::to_vec(&value).map_err(failed)?)
    }
    fn pack(&mut self, id: &str, stream: Stream, w: PackWriter) -> Result<()> {
        let kind = match stream {
            Stream::Metadata => "GeometryMetadataList",
            Stream::Fragment => "FragmentList",
            Stream::Tree => "InstanceTree",
            _ => "PackFile",
        };
        if w.len() > u32::MAX as usize {
            return Err(failed("scene stream exceeds 32-bit offsets"));
        }
        self.asset(id, kind, Some(stream), &w.finish())
    }
    fn archive(&mut self, metadata: Value, views: Vec<Value>) -> Result<()> {
        let mut zip = ZipWriter::new(Vec::new(), WriterOptions::default());
        for folder in ["scene/", "geometry/", "material/"] {
            zip.add_file_with_method(folder, &[], Method::Stored)
                .map_err(failed)?;
        }
        let metadata = serde_json::to_vec(&metadata).map_err(failed)?;
        let mut deflate = flate2::write::DeflateEncoder::new(Vec::new(), Compression::default());
        deflate.write_all(&metadata).map_err(failed)?;
        let raw = deflate.finish().map_err(failed)?;
        self.assets.push(json!({"id":"metadata.json","type":format!("{DOMAIN}ViewingMetadata"),"URI":"embed:/metadata.json","size":raw.len(),"usize":metadata.len()}));
        use Stream::*;
        let types = [
            Camera, Light, Geometry, Metadata, Fragment, Instance, Tree, Set,
        ]
        .map(Stream::typeset);
        let manifest = json!({"name":"LMV Manifest","toolkitversion":env!("CARGO_PKG_VERSION"),"manifestversion":2,
            "adskID":{"sourceSystem":"","type":"","id":"","version":""},"assets":self.assets,"typesets":types});
        zip.add_file_with_method(
            "manifest.json",
            &serde_json::to_vec(&manifest).map_err(failed)?,
            Method::Deflated,
        )
        .map_err(failed)?;
        zip.add_raw_file(
            "metadata.json",
            Method::Deflated,
            crc32fast::hash(&metadata),
            metadata.len() as u64,
            &raw,
        )
        .map_err(failed)?;
        self.files
            .insert("1/model.svf".into(), zip.finish().map_err(failed)?);
        let guid = || Uuid::new_v4().to_string();
        let mut children = vec![
            json!({"type":"resource","guid":guid(),"urn":"$file$/1/model.svf","role":"graphics","mime":"application/autodesk-svf"}),
        ];
        children.extend(views);
        let bubble = json!({"version":"2.0","type":"design","guid":guid(),"urn":"$file$","children":[
            {"type":"folder","name":"Scenes","guid":guid(),"role":"viewable","children":[
                {"type":"geometry","role":"3d","name":"Scene","guid":guid(),"status":"success","children":children}]}]});
        self.files.insert(
            "bubble.json".into(),
            serde_json::to_vec(&bubble).map_err(failed)?,
        );
        self.files.insert("1/lmv.log".into(), vec![]);
        Ok(())
    }
}

/// Write a local scene and return the paths relative to its output folder.
/// The bubble is written last, after all its resources are present.
pub fn write(design: &LocalDesign, folder: &Path) -> Result<Vec<String>> {
    let package = scene::build(design)?;
    let dir = folder.join("1");
    std::fs::create_dir_all(&dir).map_err(|e| TranslatorError::io(&dir, &e, true))?;
    let mut names = vec![];
    for (name, bytes) in package.files {
        let path = folder.join(&name);
        std::fs::write(&path, bytes).map_err(|e| TranslatorError::io(&path, &e, true))?;
        names.push(name);
    }
    names.sort_by_cached_key(|s| s.to_ascii_lowercase());
    Ok(names)
}
