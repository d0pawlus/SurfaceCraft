//! The codes of failures: every message has a unique stable code, the JSON of a failure carries
//! `kind`, `message`, `code` and `args`, the text is the template with the values in it, and
//! `docs/error-codes.md` lists exactly the codes the engine has.
use serde_json::{Value, json};
use std::collections::BTreeMap;
use surfacecraft_engine::message::catalogue;
use surfacecraft_engine::{EngineError, Session, registry};

const DOC: &str = include_str!("../../../docs/error-codes.md");

fn is_snake_case(code: &str) -> bool {
    let mut chars = code.chars();
    chars.next().is_some_and(|c| c.is_ascii_lowercase())
        && code.chars().all(|c| c.is_ascii_lowercase() || c.is_ascii_digit() || c == '_')
        && !code.ends_with('_')
        && !code.contains("__")
}

#[test]
fn every_message_has_a_snake_case_code_and_a_template_of_its_own() {
    let all = catalogue();
    assert!(all.len() > 100, "the catalogue was read: {} messages", all.len());
    let mut codes: BTreeMap<&str, &str> = BTreeMap::new();
    let mut templates: BTreeMap<&str, &str> = BTreeMap::new();
    for m in &all {
        assert!(is_snake_case(m.code), "`{}` is not a snake_case code", m.code);
        assert!(!m.template.is_empty(), "`{}` has no text", m.code);
        if let Some(other) = codes.insert(m.code, m.template) {
            panic!("the code `{}` names two messages: {other:?} and {:?}", m.code, m.template);
        }
        if let Some(other) = templates.insert(m.template, m.code) {
            panic!("the text {:?} has two codes: `{other}` and `{}`", m.template, m.code);
        }
    }
}

/// The codes and templates of the table rows under "Codes" in `docs/error-codes.md`
/// (`| \`code\` | text |`).
fn documented() -> BTreeMap<String, String> {
    let mut rows = BTreeMap::new();
    // the field table above the heading is not a table of codes
    let codes = DOC.split_once("\n## Codes\n").map_or("", |(_, rest)| rest);
    for line in codes.lines() {
        let Some(rest) = line.strip_prefix("| `") else { continue };
        let Some((code, text)) = rest.split_once("` | ") else { continue };
        let Some(text) = text.strip_suffix(" |") else { continue };
        rows.insert(code.to_string(), text.replace("\\|", "|"));
    }
    rows
}

#[test]
fn the_documentation_lists_exactly_the_codes_the_engine_has() {
    let rows = documented();
    let mut missing = Vec::new();
    for m in catalogue() {
        match rows.get(m.code) {
            None => missing.push(format!("{} is not documented", m.code)),
            Some(text) if text.replace('\n', " ") != m.template.replace('\n', " ") => {
                missing.push(format!("{}: documented as {text:?}, the engine says {:?}", m.code, m.template));
            }
            Some(_) => {}
        }
    }
    let known: Vec<&str> = catalogue().iter().map(|m| m.code).collect();
    for code in rows.keys() {
        if !known.contains(&code.as_str()) {
            missing.push(format!("{code} is documented but the engine has no such code"));
        }
    }
    assert!(missing.is_empty(), "docs/error-codes.md is out of step:\n{}", missing.join("\n"));
}

#[test]
fn a_failure_serialises_with_kind_message_code_and_args() {
    let mut s = Session::new();
    let unknown = serde_json::to_value(s.execute("no.such", Value::Null).unwrap_err()).unwrap();
    assert_eq!(
        unknown,
        json!({"kind": "unknown_command", "message": "no.such", "code": "unknown_command", "args": ["no.such"]})
    );
    let params = serde_json::to_value(s.execute("body.box", json!({"size": "x"})).unwrap_err()).unwrap();
    assert_eq!(params["kind"], "invalid_params");
    assert_eq!(params["code"], "kernel_error", "free text has the one code for it");
    assert_eq!(params["args"], json!([params["message"].clone()]), "its text is its one value");
    let undo = serde_json::to_value(s.execute("edit.undo", Value::Null).unwrap_err()).unwrap();
    assert_eq!(undo["kind"], "unavailable");
    assert_eq!(undo["message"], "nothing to undo");
    assert_eq!(undo["code"], "nothing_to_undo");
    let cancelled = serde_json::to_value(EngineError::Cancelled).unwrap();
    assert_eq!(cancelled, json!({"kind": "failed", "message": "cancelled", "code": "cancelled", "args": []}));
    let internal = serde_json::to_value(EngineError::Internal("a.b".into())).unwrap();
    assert_eq!(internal["code"], "internal");
    assert_eq!(internal["args"], json!(["a.b"]));
}

#[test]
fn a_coded_failure_keeps_its_values_apart_from_the_words() {
    let mut s = Session::new();
    let e = s.execute("mesh.info", json!({"object": 41})).unwrap_err();
    let EngineError::InvalidParams(detail) = &e else { panic!("{e:?}") };
    assert_eq!(detail.code(), Some("no_object"));
    assert_eq!(detail.args().len(), 1, "{detail:?}");
    assert!(detail.text().contains(&detail.args()[0]), "{detail:?}");
    assert_eq!(e.to_string(), format!("invalid parameters: {}", detail.text()));
}

/// Parameters that make most commands fail one way or another.
fn probes() -> Vec<Value> {
    vec![
        Value::Null,
        json!({}),
        json!("x"),
        json!({"object": 41}),
        json!({"mesh": 41}),
        json!({"object": "nothing"}),
        json!({"region": 41}),
        json!({"body": 41}),
        json!({"scan": 41}),
        json!({"objects": [41, 42]}),
        json!({"tolerance": -1.0}),
        json!({"mesh": 0, "triangles": [999999]}),
    ]
}

/// Every failure any command gives on the probes is a well-formed one: its code is the generic
/// one of its kind or a known message, and a known message with its values is its text.
#[test]
fn every_failure_a_command_gives_is_well_formed() {
    let known: BTreeMap<&str, usize> = catalogue().iter().map(|m| (m.code, m.placeholders())).collect();
    let templates: BTreeMap<&str, &str> = catalogue().iter().map(|m| (m.code, m.template)).collect();
    let (mut coded, mut generic) = (0usize, 0usize);
    for spec in registry() {
        for p in probes() {
            let mut s = Session::new();
            s.allow_files = false;
            s.execute("mesh.synth", json!({"shape": "box", "resolution": 8})).unwrap();
            s.execute("body.box", json!({"size": [1.0, 1.0, 1.0]})).unwrap();
            let Err(e) = s.execute(spec.id, p.clone()) else { continue };
            let v = serde_json::to_value(&e).unwrap();
            let (kind, message, code) = (v["kind"].as_str(), v["message"].as_str(), v["code"].as_str());
            let (Some(kind), Some(message), Some(code)) = (kind, message, code) else {
                panic!("{} {p}: a field is missing: {v}", spec.id)
            };
            let args: Vec<String> = v["args"]
                .as_array()
                .unwrap_or_else(|| panic!("{} {p}: no args: {v}", spec.id))
                .iter()
                .map(|a| a.as_str().unwrap_or_default().to_string())
                .collect();
            if code == "kernel_error" {
                generic += 1;
                assert_eq!(args, [message], "{} {p}: free text is its own value: {v}", spec.id);
                continue;
            }
            let Some(&holes) = known.get(code) else {
                panic!("{} {p}: the code `{code}` is not in the catalogue", spec.id)
            };
            coded += 1;
            assert_eq!(args.len(), holes, "{} {p}: `{code}` takes {holes} values: {v}", spec.id);
            let template = templates.get(code).copied().unwrap_or_default();
            if kind != "unknown_command" && kind != "internal" {
                assert_eq!(surfacecraft_engine::message::fill(template, &args), message, "{} {p}", spec.id);
            }
            assert!(["invalid_params", "failed", "unavailable", "unknown_command", "internal"].contains(&kind));
        }
    }
    assert!(coded >= 10, "the probes reached {coded} coded failures ({generic} generic)");
}

// ---- the sites in the source: arity and the lists --------------------------------------------

use std::path::{Path, PathBuf};

fn rust_files(dir: &Path, out: &mut Vec<PathBuf>) {
    let Ok(entries) = std::fs::read_dir(dir) else { return };
    for entry in entries.flatten() {
        let path = entry.path();
        if path.is_dir() {
            rust_files(&path, out);
        } else if path.extension().is_some_and(|e| e == "rs") {
            out.push(path);
        }
    }
}

fn crate_sources(krate: &str) -> Vec<(PathBuf, String)> {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("..").join(krate).join("src");
    let mut files = Vec::new();
    rust_files(&root, &mut files);
    files.sort();
    files.into_iter().filter_map(|p| std::fs::read_to_string(&p).ok().map(|t| (p, t))).collect()
}

/// The index just past the string or char literal that starts at `i` (a lifetime is one char).
fn skip_literal(s: &[u8], i: usize) -> usize {
    match s.get(i) {
        Some(b'"') => {
            let mut k = i + 1;
            while let Some(&c) = s.get(k) {
                match c {
                    b'\\' => k += 2,
                    b'"' => return k + 1,
                    _ => k += 1,
                }
            }
            s.len()
        }
        Some(b'\'') if s.get(i + 2) == Some(&b'\'') => i + 3,
        Some(b'\'') if s.get(i + 1) == Some(&b'\\') => {
            s[i + 2..].iter().position(|&c| c == b'\'').map_or(s.len(), |p| i + 3 + p)
        }
        _ => i + 1,
    }
}

/// The number of top-level values in the bracket list that opens at `open` (`s[open] == '['`).
fn values_in(s: &[u8], open: usize) -> Option<usize> {
    let (mut depth, mut commas, mut any, mut i) = (0usize, 0usize, false, open);
    while i < s.len() {
        match s[i] {
            b'"' | b'\'' => {
                any |= depth == 1;
                i = skip_literal(s, i);
                continue;
            }
            b'(' | b'[' | b'{' => depth += 1,
            b')' | b'}' => depth = depth.checked_sub(1)?,
            b']' => {
                depth = depth.checked_sub(1)?;
                if depth == 0 {
                    return Some(if any { commas + 1 } else { commas });
                }
            }
            b',' if depth == 1 => {
                commas += 1;
                any = false;
            }
            c if depth >= 1 && !c.is_ascii_whitespace() => any = true,
            _ => {}
        }
        i += 1;
    }
    None
}

/// The constants of the messages files: name, template and whether the file's `ALL` lists it.
fn declared() -> Vec<(String, String, bool)> {
    let mut out = Vec::new();
    for (path, text) in crate_sources("engine") {
        if !path.components().any(|c| c.as_os_str() == "messages") || path.ends_with("mod.rs") {
            continue;
        }
        let all_at = text.find("pub const ALL:").unwrap_or(text.len());
        let mut rest = text.as_str();
        while let Some(at) = rest.find("pub const ") {
            rest = &rest[at + "pub const ".len()..];
            let name: String =
                rest.chars().take_while(|c| c.is_ascii_uppercase() || c.is_ascii_digit() || *c == '_').collect();
            if name == "ALL" || !rest[name.len()..].trim_start().starts_with(": Message") {
                continue;
            }
            let call = rest.find("Message::new(").map(|p| &rest[p..]).unwrap_or_default();
            // the template itself may hold escaped quotes: the code is the safe key
            let code = call.split('"').nth(1).unwrap_or_default();
            let template =
                catalogue().iter().find(|m| m.code == code).map(|m| m.template.to_string()).unwrap_or_default();
            let listed = text[all_at..].split(|c: char| !(c.is_ascii_alphanumeric() || c == '_')).any(|w| w == name);
            out.push((name, template, listed));
        }
    }
    out
}

#[test]
fn every_declared_message_is_in_the_all_list_of_its_file() {
    let all = declared();
    assert!(all.len() > 100, "the declarations were read: {}", all.len());
    let unlisted: Vec<&str> = all.iter().filter(|(_, _, listed)| !listed).map(|(n, _, _)| n.as_str()).collect();
    for (path, text) in crate_sources("engine") {
        if path.components().any(|c| c.as_os_str() == "messages") && !path.ends_with("mod.rs") {
            let last = text.rfind(": Message =").unwrap_or(0);
            let all_at = text.find("pub const ALL:").unwrap_or(0);
            assert!(all_at > last, "{}: `ALL` must come after the last message", path.display());
        }
    }
    assert!(unlisted.is_empty(), "declared but not in `ALL`: {unlisted:?}");
    assert_eq!(all.len(), catalogue().len(), "the declarations and the catalogue agree");
}

/// Every site that builds a failure from a message gives as many values as its template has
/// placeholders (the text would silently lose or gain a hole otherwise).
#[test]
fn every_site_gives_as_many_values_as_the_template_has_placeholders() {
    let holes: BTreeMap<String, usize> = declared().into_iter().map(|(n, t, _)| (n, t.matches("{}").count())).collect();
    let mut checked = 0usize;
    let mut wrong = Vec::new();
    let mut unchecked = Vec::new();
    for krate in ["engine", "ui-egui", "mcp", "ai"] {
        for (path, text) in crate_sources(krate) {
            if path.components().any(|c| c.as_os_str() == "messages") {
                continue;
            }
            let bytes = text.as_bytes();
            let mut from = 0;
            while let Some(at) = text[from..].find("msg::") {
                let start = from + at;
                from = start + 5;
                let path_text: String =
                    text[start..].chars().take_while(|c| c.is_ascii_alphanumeric() || *c == '_' || *c == ':').collect();
                let Some(name) = path_text.rsplit("::").next().filter(|n| holes.contains_key(*n)) else { continue };
                let after = start + path_text.len();
                let tail = text[after..].trim_start();
                let open = text.len() - tail.strip_prefix(',').map_or(0, |t| t.trim_start().len());
                if !tail.starts_with(',') || bytes.get(open) != Some(&b'[') {
                    let line = text[..start].matches('\n').count() + 1;
                    unchecked.push(format!("{}:{line}", path.file_name().and_then(|f| f.to_str()).unwrap_or("?")));
                    continue;
                }
                checked += 1;
                match values_in(bytes, open) {
                    Some(n) if n == holes[name] => {}
                    got => wrong.push(format!(
                        "{}: {name} takes {} values, the site gives {got:?}",
                        path.display(),
                        holes[name]
                    )),
                }
            }
        }
    }
    assert!(checked > 100, "the sites were read: {checked}");
    // the uses of a message that are not a failure built in place: the combining of two errors and
    // the two helpers that take a message as a parameter
    let allowed = ["stream.rs", "mod.rs"];
    let stray: Vec<&String> = unchecked.iter().filter(|u| !allowed.iter().any(|a| u.starts_with(a))).collect();
    assert!(stray.is_empty(), "uses of a message that the scan could not check: {stray:?}");
    assert!(unchecked.len() <= 4, "the allowlist is small: {unchecked:?}");
    assert!(wrong.is_empty(), "wrong number of values:\n{}", wrong.join("\n"));
}

/// `Detail::coded` is the one way a coded failure is made; it is called from the engine's
/// constructors only.
#[test]
fn coded_details_are_made_in_the_engine_only() {
    for krate in ["mcp", "ai", "ui-egui"] {
        for (path, text) in crate_sources(krate) {
            assert!(!text.contains("Detail::coded"), "{} builds a coded detail itself", path.display());
        }
    }
}

#[test]
fn the_value_counter_reads_lists_with_nested_commas_and_strings() {
    let s = br#"[a.to_string(), format!("{}, {}", x, y), v.join(", "), c(',', 1)]"#;
    assert_eq!(values_in(s, 0), Some(4));
    assert_eq!(values_in(b"[]", 0), Some(0));
    assert_eq!(values_in(b"[ one ]", 0), Some(1));
    assert_eq!(values_in(b"[a, b,]", 0), Some(2));
}
