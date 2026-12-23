//! Build the default material catalogue from a folder holding the source library files
//! (`library.spdc`, `prism_library.spdc`, `PhysicalMaterials.xml`, `VisualMaterials.xml`,
//! `MaterialLibraryHistory.xml`):
//!
//! `cargo run -p cw-materials --example build_catalog -- <source folder> <output .matlib>
//! [<replacement table>]`
//!
//! The optional replacement table holds one `old<TAB>new` pair per line; every pair is
//! replaced in all catalogue text (see `Catalog::replace_text`).

use cw_materials::catalog::{Catalog, convert_spd};
use cw_materials::xmlcars::{
    MaterialLibraryHistory, parse_physical_materials, parse_visual_materials,
};
use std::path::Path;

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<String> = std::env::args().collect();
    let (source, output, table) = match args.as_slice() {
        [_, source, output] => (source, output, None),
        [_, source, output, table] => (source, output, Some(table)),
        _ => {
            return Err(
                "usage: build_catalog <source folder> <output .matlib> [<replacement table>]"
                    .into(),
            );
        }
    };
    let source = Path::new(source);
    let read = |name: &str| std::fs::read(source.join(name));
    let mut catalog = Catalog {
        libraries: vec![
            convert_spd("ProteinLibrary", &read("library.spdc")?)?,
            convert_spd("PrismLibrary", &read("prism_library.spdc")?)?,
        ],
        physical_names: parse_physical_materials(&read("PhysicalMaterials.xml")?)?,
        visual_names: parse_visual_materials(&read("VisualMaterials.xml")?)?,
        history: MaterialLibraryHistory::parse(&read("MaterialLibraryHistory.xml")?)?,
    };
    if let Some(table) = table {
        let text = std::fs::read_to_string(table)?;
        let pairs: Vec<(String, String)> = text
            .lines()
            .filter_map(|l| l.split_once('\t'))
            .map(|(a, b)| (a.to_string(), b.to_string()))
            .collect();
        catalog.replace_text(&pairs);
    }
    std::fs::write(output, catalog.write()?)?;
    Ok(())
}
