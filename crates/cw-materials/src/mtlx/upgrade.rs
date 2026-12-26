//! The document upgrade from version 1.38 to 1.39, run after reading.
//!
//! Only 1.38 documents are ever upgraded in this product: the shipped node libraries are 1.38
//! or 1.39 and every generated document is written at 1.39. An older document is refused.
//!
//! The 1.38 to 1.39 step, in order:
//! 1. every `channels` attribute on a port becomes an explicit `swizzle` node inserted before
//!    the port's element;
//! 2. every node is visited once, in document order:
//!    - a `layer` whose top is a `thin_film_bsdf` moves the film's `thickness` and `ior` onto
//!      the dielectric, conductor and generalized-Schlick BSDFs upstream of it (unless their
//!      scatter mode is `T`), reconnects its downstream ports to its base, and is removed
//!      together with the film node;
//!    - a `subsurface_bsdf` with a `vector3` radius gets a `convert` to `color3`;
//!    - a `switch` with a constant `which` of 5 or more selects 0;
//!    - a `swizzle` becomes a `constant`, `extract`, `convert`, `combineN` or a `separateN`
//!      feeding a `combineN`, by its channel string and the input and output types;
//!    - `atan2` renames `in1` to `iny` and `in2` to `inx`;
//!    - an object-space `normalmap` becomes `normalize(in * 2 - 1)`; any other loses its
//!      `space` input and, when `normal` or `tangent` is bound but `bitangent` is not, gets
//!      `bitangent = normalize(cross(normal, tangent))`; nodedef `ND_normalmap` becomes
//!      `ND_normalmap_float`.

use super::document::{CURRENT_VERSION, Document, ElemId};
use super::{MtlxError, Result};

/// Upgrade a document to the current version.
///
/// # Errors
/// A document older than 1.38.
pub fn upgrade_version(doc: &mut Document) -> Result<()> {
    let version = doc.version();
    if version >= CURRENT_VERSION {
        return Ok(());
    }
    if version != (1, 38) {
        return Err(MtlxError::Exception(format!(
            "Unsupported document version {}.{}: only 1.38 documents are upgraded",
            version.0, version.1
        )));
    }
    upgrade_channels(doc)?;
    upgrade_nodes(doc)?;
    doc.set_version(CURRENT_VERSION);
    Ok(())
}

fn channel_index(c: u8) -> Option<usize> {
    match c {
        b'r' | b'x' => Some(0),
        b'g' | b'y' => Some(1),
        b'b' | b'z' => Some(2),
        b'a' | b'w' => Some(3),
        _ => None,
    }
}

fn channel_constant(c: u8) -> Option<f32> {
    match c {
        b'0' => Some(0.0),
        b'1' => Some(1.0),
        _ => None,
    }
}

fn channel_count(ty: &str) -> Option<usize> {
    match ty {
        "float" => Some(1),
        "color3" | "vector3" => Some(3),
        "color4" | "vector4" => Some(4),
        "vector2" => Some(2),
        _ => None,
    }
}

const CONVERT_PATTERNS: [(&str, usize); 10] = [
    ("rgb", 3),
    ("rgb", 4),
    ("rgba", 4),
    ("xyz", 3),
    ("xyz", 4),
    ("xyzw", 4),
    ("rr", 1),
    ("rrr", 1),
    ("xx", 1),
    ("xxx", 1),
];

/// The input-port connection rules: an interface input that is itself connected, a root-level
/// node for inputs of a node graph, the node behind a connected output, else the node of the
/// enclosing graph named by `nodename`.
#[must_use]
pub fn connected_node(doc: &Document, port: ElemId) -> Option<ElemId> {
    connected_node_depth(doc, port, 0)
}

fn connected_node_depth(doc: &Document, port: ElemId, depth: usize) -> Option<ElemId> {
    if depth > 64 {
        return None;
    }
    if doc.category(port) == "input" {
        if let Some(gi) = interface_input(doc, port)
            && (doc.has_attribute(gi, "nodename") || doc.has_attribute(gi, "nodegraph"))
        {
            return connected_node_depth(doc, gi, depth + 1);
        }
        if let Some(p) = doc.parent(port)
            && doc.category(p) == "nodegraph"
            && let Some(n) = doc.node(doc.root(), doc.attribute(port, "nodename"))
        {
            return Some(n);
        }
        if let Some(out) = connected_output(doc, port)
            && let Some(n) = port_node(doc, out)
        {
            return Some(n);
        }
    }
    port_node(doc, port)
}

fn port_node(doc: &Document, port: ElemId) -> Option<ElemId> {
    let graph = doc.graph_ancestor(port)?;
    doc.node(graph, doc.attribute(port, "nodename"))
}

fn interface_input(doc: &Document, port: ElemId) -> Option<ElemId> {
    let name = doc.attribute(port, "interfacename");
    if name.is_empty() {
        return None;
    }
    let graph = doc.graph_ancestor(port)?;
    doc.input(graph, name)
}

fn resolve(
    doc: &Document,
    from: ElemId,
    name: &str,
    scope: ElemId,
    category: &str,
) -> Option<ElemId> {
    let pick = |n: &str| {
        doc.child(scope, n).filter(|&c| {
            if category == "node" {
                doc.is_node(c)
            } else {
                doc.category(c) == category
            }
        })
    };
    pick(&doc.qualified_name(from, name)).or_else(|| pick(name))
}

fn connected_output(doc: &Document, port: ElemId) -> Option<ElemId> {
    let output = doc.attribute(port, "output");
    let scope = doc.parent(port).and_then(|p| doc.parent(p));
    let outputs_of = |owner: ElemId| -> Option<ElemId> {
        let outs = doc.children_of(owner, "output");
        if outs.is_empty() {
            None
        } else if output.is_empty() {
            Some(outs[0])
        } else {
            doc.child(owner, output)
                .filter(|&c| doc.category(c) == "output")
        }
    };
    let mut result = None;
    if doc.has_attribute(port, "nodegraph") {
        let ng = doc.attribute(port, "nodegraph");
        let graph = scope
            .and_then(|s| resolve(doc, port, ng, s, "nodegraph"))
            .or_else(|| resolve(doc, port, ng, doc.root(), "nodegraph"));
        result = graph.and_then(outputs_of);
    } else if doc.has_attribute(port, "nodename") {
        let nn = doc.attribute(port, "nodename");
        let node = scope
            .and_then(|s| resolve(doc, port, nn, s, "node"))
            .or_else(|| resolve(doc, port, nn, doc.root(), "node"));
        result = node.and_then(outputs_of);
    }
    result.or_else(|| {
        doc.child(doc.root(), output)
            .filter(|&c| doc.category(c) == "output")
    })
}

/// Add a node of a category, name and type to a graph.
fn add_node(
    doc: &mut Document,
    graph: ElemId,
    category: &str,
    name: &str,
    ty: &str,
) -> Result<ElemId> {
    let n = doc.add_child(graph, category, name)?;
    doc.set_attribute(n, "type", ty);
    Ok(n)
}

/// Connect a port to a node: `nodename` set; `value`, `nodegraph` and `interfacename` removed.
fn set_connected_node(doc: &mut Document, port: ElemId, node: ElemId) {
    let name = doc.name(node).to_string();
    doc.set_attribute(port, "nodename", &name);
    doc.remove_attribute(port, "value");
    doc.remove_attribute(port, "nodegraph");
    doc.remove_attribute(port, "interfacename");
}

/// Set (adding when absent) a typed input value.
fn set_input_value(
    doc: &mut Document,
    node: ElemId,
    name: &str,
    ty: &str,
    value: &str,
) -> Result<()> {
    let input = match doc.input(node, name) {
        Some(i) => i,
        None => doc.add_input(node, name, ty)?,
    };
    doc.set_attribute(input, "type", ty);
    doc.set_attribute(input, "value", value);
    Ok(())
}

/// Copy an input with its bindings onto another node's input (created with the source type).
fn copy_input_with_bindings(
    doc: &mut Document,
    src_node: ElemId,
    src_input: &str,
    dst_node: ElemId,
    dst_input: &str,
) -> Result<()> {
    let Some(si) = doc.input(src_node, src_input) else {
        return Ok(());
    };
    let di = match doc.input(dst_node, dst_input) {
        Some(d) => d,
        None => {
            let ty = doc.attribute(si, "type").to_string();
            doc.add_input(dst_node, dst_input, &ty)?
        }
    };
    doc.copy_content_within(di, si);
    Ok(())
}

fn float_string(v: f32) -> String {
    super::value::format_float(v)
}

fn upgrade_channels(doc: &mut Document) -> Result<()> {
    for port in doc.traverse(doc.root()) {
        if !doc.is_port(port) || doc.parent(port).is_none() {
            continue;
        }
        let channels = doc.attribute(port, "channels").to_string();
        if channels.is_empty() {
            continue;
        }
        let Some(parent) = doc.parent(port) else {
            continue;
        };
        let graph = doc.graph_ancestor(port);
        let upstream = connected_node(doc, port);
        let mut upstream_type = upstream
            .map(|n| doc.attribute(n, "type").to_string())
            .unwrap_or_default();
        if upstream_type.is_empty() || upstream_type == "multioutput" {
            upstream_type = match channels.as_str() {
                "xx" | "xxx" | "xxxx" => "float".into(),
                "xyz" | "x" | "y" | "z" => "vector3".into(),
                "rgba" | "a" => "color4".into(),
                _ => String::new(),
            };
            if upstream_type.is_empty() {
                upstream_type = if doc.attribute(port, "type") == "color3" {
                    "color4".into()
                } else {
                    "color3".into()
                };
            }
        }
        let port_type = doc.attribute(port, "type").to_string();
        if upstream_type == "float" && port_type == "float" {
            doc.remove_attribute(port, "channels");
            continue;
        }
        let Some(graph) = graph else {
            continue;
        };
        let name = doc.create_valid_child_name(graph, "swizzle");
        let swizzle = add_node(doc, graph, "swizzle", &name, &port_type)?;
        let anchor = if doc.parent(parent) == Some(graph) {
            doc.name(parent).to_string()
        } else {
            doc.name(port).to_string()
        };
        if let Some(index) = doc.child_index(graph, &anchor) {
            doc.set_child_index(graph, &name, index);
        }
        let input = doc.add_input(swizzle, "in", "color3")?;
        doc.copy_content_within(input, port);
        doc.remove_attribute(input, "channels");
        doc.set_attribute(input, "type", &upstream_type);
        set_input_value(doc, swizzle, "channels", "string", &channels)?;
        set_connected_node(doc, port, swizzle);
        doc.remove_attribute(port, "output");
        doc.remove_attribute(port, "interfacename");
        doc.remove_attribute(port, "channels");
        let graph_string = doc.attribute(port, "nodegraph").to_string();
        if !graph_string.is_empty() {
            let graph_name = doc.name(graph).to_string();
            if graph_name.is_empty() {
                doc.remove_attribute(port, "nodegraph");
            } else if graph_name != graph_string {
                doc.set_attribute(port, "nodegraph", &graph_name);
            }
        }
    }
    Ok(())
}

/// Every node upstream of `node`, depth first.
fn upstream_nodes(doc: &Document, node: ElemId) -> Vec<ElemId> {
    let mut out = Vec::new();
    let mut stack = vec![node];
    let mut seen = vec![node];
    while let Some(n) = stack.pop() {
        for i in doc.children_of(n, "input") {
            if let Some(up) = connected_node(doc, i)
                && !seen.contains(&up)
            {
                seen.push(up);
                out.push(up);
                stack.push(up);
            }
        }
    }
    out
}

fn upgrade_nodes(doc: &mut Document) -> Result<()> {
    let mut unused: Vec<ElemId> = Vec::new();
    for node in doc.traverse(doc.root()) {
        if !doc.is_node(node) {
            continue;
        }
        match doc.category(node).to_string().as_str() {
            "layer" => upgrade_layer(doc, node, &mut unused)?,
            "subsurface_bsdf" => {
                if let Some(radius) = doc.input(node, "radius")
                    && doc.attribute(radius, "type") == "vector3"
                    && let Some(graph) = doc.graph_ancestor(node)
                {
                    let name = doc.create_valid_child_name(graph, "convert");
                    let convert = add_node(doc, graph, "convert", &name, "color3")?;
                    copy_input_with_bindings(doc, node, "radius", convert, "in")?;
                    set_connected_node(doc, radius, convert);
                    doc.set_attribute(radius, "type", "color3");
                }
            }
            "switch" => {
                if let Some(which) = doc.input(node, "which")
                    && doc.has_attribute(which, "value")
                {
                    let ty = doc.attribute(which, "type").to_string();
                    let v = doc.attribute(which, "value").trim().to_string();
                    if ty == "integer" {
                        if v.parse::<i32>().is_ok_and(|w| w >= 5) {
                            doc.set_attribute(which, "type", "integer");
                            doc.set_attribute(which, "value", "0");
                        }
                    } else if ty == "float" && v.parse::<f32>().is_ok_and(|w| w >= 5.0) {
                        doc.set_attribute(which, "type", "float");
                        doc.set_attribute(which, "value", "0");
                    }
                }
            }
            "swizzle" => upgrade_swizzle(doc, node)?,
            "atan2" => {
                if let Some(i1) = doc.input(node, "in1") {
                    doc.set_name(i1, "iny");
                }
                if let Some(i2) = doc.input(node, "in2") {
                    doc.set_name(i2, "inx");
                }
            }
            "normalmap" => upgrade_normalmap(doc, node)?,
            _ => {}
        }
    }
    for node in unused {
        if let Some(p) = doc.parent(node) {
            let name = doc.name(node).to_string();
            doc.remove_child(p, &name);
        }
    }
    Ok(())
}

fn upgrade_layer(doc: &mut Document, node: ElemId, unused: &mut Vec<ElemId>) -> Result<()> {
    let top = doc.input(node, "top").and_then(|i| connected_node(doc, i));
    let base = doc.input(node, "base").and_then(|i| connected_node(doc, i));
    let (Some(top), Some(base)) = (top, base) else {
        return Ok(());
    };
    if doc.category(top) != "thin_film_bsdf" {
        return Ok(());
    }
    for up in upstream_nodes(doc, node) {
        if matches!(
            doc.category(up),
            "dielectric_bsdf" | "conductor_bsdf" | "generalized_schlick_bsdf"
        ) {
            let transmit = doc
                .input(up, "scatter_mode")
                .is_some_and(|s| doc.attribute(s, "value") == "T");
            if !transmit {
                copy_input_with_bindings(doc, top, "thickness", up, "thinfilm_thickness")?;
                copy_input_with_bindings(doc, top, "ior", up, "thinfilm_ior")?;
            }
        }
    }
    let base_name = doc.name(base).to_string();
    let qualified = doc.qualified_name(node, doc.name(node));
    let mut ports: Vec<ElemId> = doc
        .traverse(doc.root())
        .into_iter()
        .filter(|&p| {
            doc.is_port(p)
                && doc.parent(p).is_some()
                && doc.attribute(p, "nodename") == qualified
                && connected_node(doc, p) == Some(node)
        })
        .collect();
    ports.sort_by(|&a, &b| doc.name(b).cmp(doc.name(a)));
    for p in ports {
        doc.set_attribute(p, "nodename", &base_name);
    }
    unused.push(node);
    unused.push(top);
    Ok(())
}

fn upgrade_swizzle(doc: &mut Document, node: ElemId) -> Result<()> {
    let input = doc.input(node, "in");
    let channels_input = doc.input(node, "channels");
    let Some(input) = input else {
        return Ok(());
    };
    let source_type = doc.attribute(input, "type").to_string();
    let dest_type = doc.attribute(node, "type").to_string();
    let (Some(source_count), Some(dest_count)) =
        (channel_count(&source_type), channel_count(&dest_type))
    else {
        return Ok(());
    };
    let channels = channels_input
        .map(|c| doc.attribute(c, "value").to_string())
        .unwrap_or_default();
    let ch = channels.as_bytes();
    let has_nodedef = doc.has_attribute(node, "nodedef");
    if doc.has_attribute(input, "value")
        && (doc.has_attribute(input, "nodename")
            || doc.has_attribute(input, "nodegraph")
            || doc.has_attribute(input, "interfacename"))
    {
        doc.remove_attribute(input, "value");
    }
    if doc.has_attribute(input, "value") {
        doc.set_category(node, "constant");
        if has_nodedef {
            doc.set_attribute(node, "nodedef", &format!("ND_constant_{dest_type}"));
        }
        let value = doc.attribute(input, "value").to_string();
        let tokens: Vec<&str> = value
            .split([',', ';'])
            .map(str::trim)
            .filter(|t| !t.is_empty())
            .collect();
        let first = tokens.first().copied().unwrap_or("");
        let mut out: Vec<String> = Vec::new();
        for i in 0..dest_count {
            if i < ch.len() {
                if let Some(idx) = channel_index(ch[i]) {
                    if let Some(t) = tokens.get(idx) {
                        out.push((*t).to_string());
                    }
                } else if let Some(c) = channel_constant(ch[i]) {
                    out.push(format!("{c:.6}"));
                } else {
                    out.push(first.to_string());
                }
            } else {
                out.push(first.to_string());
            }
        }
        let v = doc.add_input(node, "value", &dest_type)?;
        doc.set_attribute(v, "value", &out.join(", "));
        let name = doc.name(input).to_string();
        doc.remove_child(node, &name);
    } else if dest_count == 1 {
        doc.set_category(node, "extract");
        if has_nodedef {
            doc.set_attribute(node, "nodedef", &format!("ND_extract_{source_type}"));
        }
        if let Some(&c) = ch.first()
            && let Some(idx) = channel_index(c)
        {
            set_input_value(doc, node, "index", "integer", &idx.to_string())?;
        }
    } else if source_type != dest_type
        && CONVERT_PATTERNS.contains(&(channels.as_str(), source_count))
    {
        doc.set_category(node, "convert");
        if has_nodedef {
            doc.set_attribute(
                node,
                "nodedef",
                &format!("ND_convert_{source_type}_{dest_type}"),
            );
        }
    } else if source_count == 1 {
        doc.set_category(node, &format!("combine{dest_count}"));
        if has_nodedef {
            doc.set_attribute(
                node,
                "nodedef",
                &format!("ND_combine{dest_count}_{dest_type}"),
            );
        }
        let in_name = doc.name(input).to_string();
        for i in 0..dest_count {
            let n = format!("in{}", i + 1);
            let ci = doc.add_input(node, &n, "float")?;
            if let Some(c) = ch.get(i).and_then(|&c| channel_constant(c)) {
                doc.set_attribute(ci, "type", "float");
                doc.set_attribute(ci, "value", &float_string(c));
            } else {
                copy_input_with_bindings(doc, node, &in_name, node, &n)?;
            }
        }
        doc.remove_child(node, &in_name);
    } else {
        let Some(graph) = doc.graph_ancestor(node) else {
            return Ok(());
        };
        let sep_name = doc.create_valid_child_name(graph, "separate");
        let separate = add_node(
            doc,
            graph,
            &format!("separate{source_count}"),
            &sep_name,
            "multioutput",
        )?;
        let node_name = doc.name(node).to_string();
        if let Some(index) = doc.child_index(graph, &node_name) {
            doc.set_child_index(graph, &sep_name, index);
        }
        doc.set_category(node, &format!("combine{dest_count}"));
        if has_nodedef {
            doc.set_attribute(
                node,
                "nodedef",
                &format!("ND_combine{dest_count}_{dest_type}"),
            );
        }
        let color = matches!(dest_type.as_str(), "color3" | "color4");
        for i in 0..dest_count {
            let n = format!("in{}", i + 1);
            let ci = doc.add_input(node, &n, "float")?;
            if let Some(&c) = ch.get(i) {
                if channel_index(c).is_some() {
                    set_connected_node(doc, ci, separate);
                    doc.set_attribute(ci, "output", &format!("out{}", char::from(c)));
                } else if let Some(k) = channel_constant(c) {
                    doc.set_attribute(ci, "type", "float");
                    doc.set_attribute(ci, "value", &float_string(k));
                }
            } else {
                set_connected_node(doc, ci, separate);
                // The new input is a float, so it is never a colour type.
                let _ = color;
                doc.set_attribute(ci, "output", "outx");
            }
        }
        let in_name = doc.name(input).to_string();
        copy_input_with_bindings(doc, node, &in_name, separate, "in")?;
        doc.remove_child(node, &in_name);
    }
    if let Some(c) = channels_input {
        let name = doc.name(c).to_string();
        doc.remove_child(node, &name);
    }
    Ok(())
}

fn upgrade_normalmap(doc: &mut Document, node: ElemId) -> Result<()> {
    let object_space = doc
        .input(node, "space")
        .is_some_and(|s| doc.attribute(s, "value") == "object");
    let Some(graph) = doc.graph_ancestor(node) else {
        return Ok(());
    };
    if object_space {
        let mname = doc.create_valid_child_name(graph, "multiply");
        let multiply = add_node(doc, graph, "multiply", &mname, "vector3")?;
        copy_input_with_bindings(doc, node, "in", multiply, "in1")?;
        set_input_value(doc, multiply, "in2", "float", "2")?;
        let sname = doc.create_valid_child_name(graph, "subtract");
        let subtract = add_node(doc, graph, "subtract", &sname, "vector3")?;
        let i1 = doc.add_input(subtract, "in1", "vector3")?;
        set_connected_node(doc, i1, multiply);
        set_input_value(doc, subtract, "in2", "float", "1")?;
        doc.set_category(node, "normalize");
        for i in doc.children_of(node, "input") {
            let n = doc.name(i).to_string();
            doc.remove_child(node, &n);
        }
        let i = doc.add_input(node, "in", "vector3")?;
        set_connected_node(doc, i, subtract);
        if doc.has_attribute(node, "nodedef") {
            doc.set_attribute(node, "nodedef", "ND_normalize_vector3");
        }
    } else {
        doc.remove_child(node, "space");
        let normal = doc.input(node, "normal");
        let tangent = doc.input(node, "tangent");
        let bitangent = doc.input(node, "bitangent");
        if (normal.is_some() || tangent.is_some()) && bitangent.is_none() {
            let cname = doc.create_valid_child_name(graph, "normalmap_cross");
            let cross = add_node(doc, graph, "crossproduct", &cname, "vector3")?;
            copy_input_with_bindings(doc, node, "normal", cross, "in1")?;
            copy_input_with_bindings(doc, node, "tangent", cross, "in2")?;
            let nname = doc.create_valid_child_name(graph, "normalmap_cross_norm");
            let normalize = add_node(doc, graph, "normalize", &nname, "vector3")?;
            let i = doc.add_input(normalize, "in", "vector3")?;
            set_connected_node(doc, i, cross);
            let b = doc.add_input(node, "bitangent", "vector3")?;
            set_connected_node(doc, b, normalize);
        }
        if doc.attribute(node, "nodedef") == "ND_normalmap" {
            doc.set_attribute(node, "nodedef", "ND_normalmap_float");
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mtlx::document::ReadOptions;

    fn read(src: &str) -> Document {
        Document::read(src.as_bytes(), &ReadOptions::default()).unwrap()
    }

    #[test]
    fn atan2_switch_and_normalmap() {
        let d = read(
            r#"<materialx version="1.38">
  <nodegraph name="NG">
    <input name="n" type="vector3" />
    <atan2 name="a" type="float"><input name="in1" type="float" value="1" /><input name="in2" type="float" value="2" /></atan2>
    <switch name="s" type="float"><input name="which" type="float" value="7" /></switch>
    <normalmap name="nm" type="vector3"><input name="in" type="vector3" value="0.5, 0.5, 1" /><input name="normal" type="vector3" interfacename="n" /></normalmap>
    <output name="out" type="vector3" nodename="nm" />
  </nodegraph>
</materialx>"#,
        );
        assert_eq!(d.version(), (1, 39));
        let out = d.write(false);
        assert!(out.contains("<input name=\"iny\" type=\"float\" value=\"1\" />"));
        assert!(out.contains("<input name=\"inx\" type=\"float\" value=\"2\" />"));
        assert!(out.contains("<input name=\"which\" type=\"float\" value=\"0\" />"));
        assert!(out.contains(
            "<crossproduct name=\"normalmap_cross\" type=\"vector3\">\n      \
             <input name=\"in1\" type=\"vector3\" interfacename=\"n\" />"
        ));
        assert!(out.contains(
            "<normalize name=\"normalmap_cross_norm\" type=\"vector3\">\n      \
             <input name=\"in\" type=\"vector3\" nodename=\"normalmap_cross\" />"
        ));
        assert!(out.contains(
            "<input name=\"bitangent\" type=\"vector3\" nodename=\"normalmap_cross_norm\" />"
        ));
    }

    #[test]
    fn channels_become_swizzles_then_modern_nodes() {
        let d = read(
            r#"<materialx version="1.38">
  <nodegraph name="NG">
    <constant name="c" type="color3"><input name="value" type="color3" value="0.1, 0.2, 0.3" /></constant>
    <multiply name="m" type="float"><input name="in1" type="float" nodename="c" channels="g" /></multiply>
    <output name="out" type="float" nodename="m" />
  </nodegraph>
</materialx>"#,
        );
        let out = d.write(false);
        assert!(out.contains("<extract name=\"swizzle\" type=\"float\">"));
        assert!(out.contains("<input name=\"index\" type=\"integer\" value=\"1\" />"));
        assert!(out.contains("<input name=\"in1\" type=\"float\" nodename=\"swizzle\" />"));
    }

    #[test]
    fn older_documents_are_refused() {
        assert!(
            Document::read(br#"<materialx version="1.37" />"#, &ReadOptions::default()).is_err()
        );
    }
}
