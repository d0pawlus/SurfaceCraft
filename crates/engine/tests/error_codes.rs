//! The codes of failures: every message has a unique stable code, the JSON of a failure carries
//! `kind`, `message`, `code` and `args`, the text is the template with the values in it, and
//! `docs/error-codes.md` lists exactly the codes the engine has.
use serde_json::{Value, json};
use std::collections::BTreeMap;
use surfacecraft_engine::error::{CODE_FAILED, CODE_INVALID_PARAMS, CODE_UNAVAILABLE};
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
        assert!(
            ![CODE_FAILED, CODE_INVALID_PARAMS, CODE_UNAVAILABLE].contains(&m.code),
            "`{}` is the generic code of a kind",
            m.code
        );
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
    let generic = [CODE_FAILED, CODE_INVALID_PARAMS, CODE_UNAVAILABLE];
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
        if !known.contains(&code.as_str()) && !generic.contains(&code.as_str()) {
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
    assert_eq!(params["code"], CODE_INVALID_PARAMS, "free text has the generic code of its kind");
    assert_eq!(params["args"], json!([]));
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
            if [CODE_FAILED, CODE_INVALID_PARAMS, CODE_UNAVAILABLE].contains(&code) {
                generic += 1;
                assert!(args.is_empty(), "{} {p}: free text with values: {v}", spec.id);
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
