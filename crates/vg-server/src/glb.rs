//! Checks a link mesh before a web page gets it.
//!
//! A mesh in a cell folder is a file that somebody else may have made. A page that loads a glTF
//! file also loads what the file refers to, from any address, and draws whatever number of
//! points it asks for. So the server offers a mesh only when the file holds everything itself
//! and stays within some limits. Whether its content makes sense is left to the page, which
//! draws a simplified arm when a mesh does not load.

use std::fs::File;
use std::io::{Cursor, Read, Seek, SeekFrom};
use std::path::Path;

use serde_json::Value;

/// Largest mesh file. The server sends it from memory.
const MAX_BYTES: u64 = 64 * 1024 * 1024;
/// Largest description (the JSON part) of a mesh file.
const MAX_JSON_BYTES: u32 = 4 * 1024 * 1024;
/// Most numbers of all accessors of a file: a page reserves memory for them even when the file has
/// no data for them.
const MAX_NUMBERS: u64 = 30_000_000;
/// Most characters of the path of a field in a message.
const MAX_SHOWN_CHARS: usize = 80;
/// Most nodes inside each other. Pages walk through them by recursion.
const MAX_NODE_DEPTH: usize = 64;

const JSON_CHUNK: &[u8] = b"JSON";

/// The content of the mesh file, or why it is not given to a page.
pub(crate) fn read(file: &Path) -> Result<Vec<u8>, String> {
    let bytes = read_limited(file, MAX_BYTES)?;
    // What is checked is what is sent, even when somebody writes the file meanwhile.
    check(Cursor::new(&bytes), bytes.len() as u64)?;
    Ok(bytes)
}

/// Check the mesh file without reading its points. Gives its size.
pub(crate) fn check_file(file: &Path) -> Result<u64, String> {
    let file = File::open(file).map_err(|_| unreadable())?;
    let size = file.metadata().map_err(|_| unreadable())?.len();
    if size > MAX_BYTES {
        return Err(too_large(MAX_BYTES));
    }
    check(file, size)?;
    Ok(size)
}

/// The content of a file of at most `limit` bytes.
pub(crate) fn read_limited(file: &Path, limit: u64) -> Result<Vec<u8>, String> {
    let mut bytes = Vec::new();
    File::open(file)
        .and_then(|f| f.take(limit + 1).read_to_end(&mut bytes))
        .map_err(|_| unreadable())?;
    if bytes.len() as u64 > limit {
        return Err(too_large(limit));
    }
    Ok(bytes)
}

fn unreadable() -> String {
    "cannot be read".to_owned()
}

fn too_large(limit: u64) -> String {
    format!("is larger than {} MB", limit / (1024 * 1024))
}

fn check(mut file: impl Read + Seek, size: u64) -> Result<(), String> {
    let broken = |_| "is not a complete glTF binary file".to_owned();
    let words = |file: &mut dyn Read| {
        let mut word = [[0_u8; 4]; 2];
        for w in &mut word {
            file.read_exact(w).map_err(broken)?;
        }
        Ok::<_, String>(word)
    };
    let [magic, version] = words(&mut file)?;
    let mut length = [0_u8; 4];
    file.read_exact(&mut length).map_err(broken)?;
    if &magic != b"glTF" || version != 2_u32.to_le_bytes() {
        return Err("is not a glTF 2.0 binary file".to_owned());
    }
    if u64::from(u32::from_le_bytes(length)) != size {
        return Err("is not a complete glTF binary file".to_owned());
    }
    let mut described = false;
    let mut at = 12;
    while at < size {
        let [length, kind] = words(&mut file)?;
        let length = u32::from_le_bytes(length);
        at += 8 + u64::from(length);
        if at > size {
            return Err("is not a complete glTF binary file".to_owned());
        }
        if kind != JSON_CHUNK {
            file.seek(SeekFrom::Current(i64::from(length)))
                .map_err(broken)?;
            continue;
        }
        // With two of them, a page could read the one that was not checked.
        if described {
            return Err("has more than one description".to_owned());
        }
        described = true;
        if length > MAX_JSON_BYTES {
            let limit = MAX_JSON_BYTES / (1024 * 1024);
            return Err(format!("has a description of more than {limit} MB"));
        }
        let mut json = vec![0; length as usize];
        file.read_exact(&mut json).map_err(broken)?;
        let json: Value = serde_json::from_slice(&json)
            .map_err(|e| format!("has a description that cannot be read: {e}"))?;
        if let Some(path) = reference(&json) {
            return Err(format!(
                "refers to another file or address (`{}`); a mesh must hold all its data",
                shortened(path.trim_start_matches('.'))
            ));
        }
        check_numbers(&json)?;
        check_nodes(&json)?;
    }
    if described {
        Ok(())
    } else {
        Err("has no description of the mesh".to_owned())
    }
}

/// Path of a field `uri`. Buffers and images name another file or address by it, and extensions
/// do the same elsewhere. A binary file has room for all data, so it needs none.
fn reference(json: &Value) -> Option<String> {
    match json {
        Value::Object(fields) => fields.iter().find_map(|(key, value)| {
            if key == "uri" {
                return Some(".uri".to_owned());
            }
            reference(value).map(|below| format!(".{key}{below}"))
        }),
        Value::Array(items) => {
            let mut items = items.iter().enumerate();
            items.find_map(|(i, item)| reference(item).map(|below| format!("[{i}]{below}")))
        }
        _ => None,
    }
}

/// The start of a text whose length the file decides, short enough for a message.
fn shortened(text: &str) -> String {
    match text.char_indices().nth(MAX_SHOWN_CHARS) {
        Some((end, _)) => format!("{}…", &text[..end]),
        None => text.to_owned(),
    }
}

fn list<'a>(json: &'a Value, field: &str) -> &'a [Value] {
    json[field].as_array().map_or(&[], Vec::as_slice)
}

fn check_numbers(json: &Value) -> Result<(), String> {
    let mut numbers = 0_u64;
    for (i, accessor) in list(json, "accessors").iter().enumerate() {
        let of_one = match accessor["type"].as_str() {
            Some("SCALAR") => 1,
            Some("VEC2") => 2,
            Some("VEC3") => 3,
            Some("VEC4" | "MAT2") => 4,
            Some("MAT3") => 9,
            Some("MAT4") => 16,
            _ => return Err(format!("has a wrong `accessors[{i}].type`")),
        };
        let Some(count) = accessor["count"].as_u64() else {
            return Err(format!(
                "has a wrong `accessors[{i}].count`; it must be a whole number of 0 or more"
            ));
        };
        numbers = numbers.saturating_add(count.saturating_mul(of_one));
    }
    if numbers > MAX_NUMBERS {
        return Err(format!("has more than {MAX_NUMBERS} numbers"));
    }
    Ok(())
}

/// The nodes must form trees, as glTF demands: a page waits for ever for a node inside itself.
fn check_nodes(json: &Value) -> Result<(), String> {
    let nodes = list(json, "nodes");
    let mut parent = vec![None; nodes.len()];
    for (i, node) in nodes.iter().enumerate() {
        for child in list(node, "children") {
            let child = child.as_u64().and_then(|c| usize::try_from(c).ok());
            let Some(slot) = child.and_then(|c| parent.get_mut(c)) else {
                return Err(format!(
                    "names a node that is not there (`nodes[{i}].children`)"
                ));
            };
            if slot.replace(i).is_some() {
                return Err(format!(
                    "has a node with two parents (`nodes[{i}].children`)"
                ));
            }
        }
    }
    for (i, first) in parent.iter().enumerate() {
        let mut above = *first;
        for depth in 1.. {
            let Some(node) = above else { break };
            if depth >= MAX_NODE_DEPTH {
                return Err(format!(
                    "has more than {MAX_NODE_DEPTH} nodes inside each other (`nodes[{i}]`)"
                ));
            }
            above = parent[node];
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use serde_json::json;

    use super::*;

    fn glb(chunks: &[(&[u8], &[u8])]) -> Vec<u8> {
        let mut body = Vec::new();
        for (kind, data) in chunks {
            body.extend((data.len() as u32).to_le_bytes());
            body.extend(*kind);
            body.extend(*data);
        }
        let mut out = b"glTF".to_vec();
        out.extend(2_u32.to_le_bytes());
        out.extend((12 + body.len() as u32).to_le_bytes());
        out.extend(body);
        out
    }

    fn result(bytes: &[u8]) -> Result<(), String> {
        check(Cursor::new(bytes), bytes.len() as u64)
    }

    fn of_json(json: &Value) -> Result<(), String> {
        result(&glb(&[
            (JSON_CHUNK, json.to_string().as_bytes()),
            (b"BIN\0", &[0; 8]),
        ]))
    }

    #[test]
    fn a_mesh_that_holds_its_data_is_accepted() {
        let chain: Vec<Value> = (1..=MAX_NODE_DEPTH)
            .map(|i| {
                if i < MAX_NODE_DEPTH {
                    json!({ "children": [i] })
                } else {
                    json!({})
                }
            })
            .collect();
        let mesh = json!({
            "buffers": [{ "byteLength": 8 }],
            "images": [{ "bufferView": 0 }],
            "accessors": [{ "type": "VEC3", "count": MAX_NUMBERS / 3 }],
            "nodes": chain,
        });
        assert_eq!(of_json(&mesh), Ok(()));
    }

    #[test]
    fn a_mesh_that_loads_something_else_is_refused() {
        for uri in [
            "https://example.com/a.bin",
            "//example.com/a.png",
            "../a.bin",
            "blob:x",
            "",
            "data:/../../api/runs",
            "da\nta:image/png;base64,AAAA",
            "data:image/png;base64,AAAA",
        ] {
            for (mesh, field) in [
                (json!({ "buffers": [{}, { "uri": uri }] }), "buffers[1].uri"),
                (json!({ "images": [{ "uri": uri }] }), "images[0].uri"),
                (
                    json!({ "extensions": { "X": { "uri": uri } } }),
                    "extensions.X.uri",
                ),
            ] {
                let error = of_json(&mesh).unwrap_err();
                assert!(error.contains(&format!("(`{field}`)")), "{error}");
            }
        }
        let long = of_json(&json!({ "ü".repeat(100_000): { "uri": "" } })).unwrap_err();
        assert!(long.contains("üü…`)") && long.len() < 400, "{long}");
        // The name of the field written another way.
        let hidden = br#"{"buffers":[{"\u0075ri":"https://example.com/a.bin"}]}"#;
        assert!(result(&glb(&[(JSON_CHUNK, hidden)])).is_err());
        let two: [(&[u8], &[u8]); 2] = [(JSON_CHUNK, b"{}"), (JSON_CHUNK, hidden)];
        assert!(result(&glb(&two)).unwrap_err().contains("more than one"));
    }

    #[test]
    fn a_mesh_that_would_stop_the_page_is_refused() {
        let chain: Vec<Value> = (1..=MAX_NODE_DEPTH + 1)
            .map(|i| json!({ "children": [i] }))
            .collect();
        let deep: Vec<Value> = chain.into_iter().chain([json!({})]).collect();
        for (mesh, text) in [
            (json!({ "nodes": deep }), "nodes inside each other"),
            (
                json!({ "nodes": [{ "children": [0] }] }),
                "nodes inside each other",
            ),
            (
                json!({ "nodes": [{ "children": [1, 1] }, {}] }),
                "two parents",
            ),
            (json!({ "nodes": [{ "children": [7] }] }), "not there"),
            (
                json!({ "accessors": [{ "type": "MAT4", "count": MAX_NUMBERS / 16 + 1 }] }),
                "more than 30000000 numbers",
            ),
            // Together more than fits in the sum.
            (
                json!({ "accessors": [{ "type": "SCALAR", "count": u64::MAX }, { "type": "SCALAR", "count": 2 }] }),
                "more than 30000000 numbers",
            ),
            (
                json!({ "accessors": [{ "type": "SCALAR", "count": 1 }, { "type": "SCALAR", "count": -9e9 }] }),
                "wrong `accessors[1].count`",
            ),
            (
                json!({ "accessors": [{ "type": "VEC3", "count": 1e12 }] }),
                "whole number",
            ),
            (json!({ "accessors": [{ "type": "VEC3" }] }), "whole number"),
            (
                json!({ "accessors": [{ "count": 1 }] }),
                "wrong `accessors[0].type`",
            ),
        ] {
            let error = of_json(&mesh).unwrap_err();
            assert!(error.contains(text), "{error}");
        }
    }

    #[test]
    fn a_broken_file_is_refused() {
        let whole = glb(&[(JSON_CHUNK, b"{}")]);
        assert_eq!(result(&whole), Ok(()));
        for cut in 0..whole.len() {
            assert!(result(&whole[..cut]).is_err(), "{cut} bytes");
        }
        // A page takes a file without the first word for a text file, which may refer to others.
        for bytes in [
            &b"{}"[..],
            b"glTF of an arm",
            &glb(&[]),
            &glb(&[(JSON_CHUNK, b"{")]),
        ] {
            assert!(result(bytes).is_err());
        }
        // A chunk that is longer than the file.
        let mut long = whole;
        long[12..16].copy_from_slice(&u32::MAX.to_le_bytes());
        assert!(result(&long).is_err());
    }
}
