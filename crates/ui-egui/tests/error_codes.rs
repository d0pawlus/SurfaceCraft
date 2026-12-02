//! The failures of commands reach the interface by their code: every code the engine has is in each
//! locale (English and Polish), with the same values, with no entry left over, and a failure is shown
//! in Polish from the template of its code with its values in it.
use serde_json::json;
use std::collections::BTreeSet;
use surfacecraft_engine::message::catalogue;
use surfacecraft_engine::{EngineError, Session};
use surfacecraft_ui_egui::i18n::{
    Failure, Lang, engine_messages_pl, error_text, failure_message, messages_en, messages_pl, set_lang,
};

fn codes() -> BTreeSet<String> {
    catalogue().iter().map(|m| m.code.to_string()).collect()
}

fn keys(map: &std::collections::HashMap<String, String>) -> BTreeSet<String> {
    map.keys().cloned().collect()
}

#[test]
fn every_code_has_an_entry_in_each_locale_and_no_entry_is_left_over() {
    let engine = codes();
    assert!(engine.len() > 100, "the catalogue was read: {} codes", engine.len());
    let (en, pl) = (keys(messages_en()), keys(messages_pl()));
    let gap = |a: &BTreeSet<String>, b: &BTreeSet<String>| a.difference(b).cloned().collect::<Vec<_>>();
    assert!(gap(&engine, &en).is_empty(), "codes without an English entry: {:?}", gap(&engine, &en));
    assert!(gap(&en, &engine).is_empty(), "stale English entries: {:?}", gap(&en, &engine));
    assert!(gap(&engine, &pl).is_empty(), "codes without a Polish entry: {:?}", gap(&engine, &pl));
    assert!(gap(&pl, &engine).is_empty(), "stale Polish entries: {:?}", gap(&pl, &engine));
}

#[test]
fn the_english_entries_are_the_engines_own_texts_and_the_polish_ones_take_the_same_values() {
    for m in catalogue() {
        assert_eq!(messages_en().get(m.code).map(String::as_str), Some(m.template), "{}", m.code);
        let polish = &messages_pl()[m.code];
        assert_eq!(polish.matches("{}").count(), m.placeholders(), "{}: {} / {polish}", m.code, m.template);
        assert!(!polish.trim().is_empty(), "{} has an empty Polish text", m.code);
    }
}

#[test]
fn no_template_of_the_older_catalogue_repeats_a_coded_message() {
    let older = engine_messages_pl();
    let repeated: Vec<&str> = catalogue().iter().map(|m| m.template).filter(|t| older.contains_key(*t)).collect();
    assert!(repeated.is_empty(), "in errors.pl.json and in messages.pl.json: {repeated:?}");
}

fn polish<T>(f: impl FnOnce() -> T) -> T {
    set_lang(Lang::Pl);
    let out = f();
    set_lang(Lang::En);
    out
}

#[test]
fn a_failure_is_shown_in_polish_from_the_template_of_its_code() {
    let mut s = Session::new();
    let e = s.execute("mesh.info", json!({"object": 41})).unwrap_err();
    let english = error_text(&e);
    assert!(english.starts_with("invalid parameters: no object"), "{english}");
    let shown = polish(|| error_text(&e));
    assert!(shown.starts_with("nieprawidłowe parametry"), "{shown}");
    assert!(shown.contains("41"), "the value is in the Polish text: {shown}");
    assert!(!shown.contains("no object"), "{shown}");
}

#[test]
fn the_failure_in_a_log_entry_is_translated_by_its_code_too() {
    let mut s = Session::new();
    let _ = s.execute("edit.undo", serde_json::Value::Null);
    let outcome = s.log.last().expect("the failure is logged").outcome.clone();
    assert_eq!(failure_message(&outcome), "not available: nothing to undo");
    let shown = polish(|| failure_message(&outcome));
    assert!(shown.contains("nie ma czego cofnąć"), "{shown}");
}

#[test]
fn the_kinds_the_engine_words_itself_are_translated() {
    let unknown = EngineError::UnknownCommand("no.such".into());
    assert_eq!(error_text(&unknown), "unknown command `no.such`");
    let shown = polish(|| error_text(&unknown));
    assert!(shown.contains("no.such") && !shown.contains("unknown command"), "{shown}");
    let cancelled = polish(|| error_text(&EngineError::Cancelled));
    assert_ne!(cancelled, "cancelled");
}

#[test]
fn free_text_is_shown_as_the_engine_wrote_it_when_no_template_knows_it() {
    let failure = Failure { kind: "failed".into(), message: "the solver went astray".into(), code: None, args: vec![] };
    assert_eq!(failure.text(Lang::Pl), "the solver went astray");
    assert_eq!(failure.text(Lang::En), "the solver went astray");
    // an entry written before codes existed still goes through the older templates
    let old = Failure { kind: "invalid_params".into(), message: "no mesh 5".into(), code: None, args: vec![] };
    let shown = old.text(Lang::Pl);
    assert!(shown.contains('5') && !shown.contains("no mesh"), "{shown}");
}

#[test]
fn a_wrong_count_of_values_never_panics_the_translation() {
    let f = Failure { kind: "failed".into(), message: "x".into(), code: Some("no_mesh_id".into()), args: vec![] };
    assert!(!f.text(Lang::Pl).is_empty());
    let many = Failure { args: vec!["1".into(), "2".into(), "3".into()], ..f };
    assert!(many.text(Lang::Pl).contains('1'));
}

#[test]
fn free_text_with_the_code_kernel_error_is_translated_through_the_older_templates() {
    let outcome = json!({"kind": "failed", "message": "no mesh 5", "code": "kernel_error", "args": ["no mesh 5"]});
    assert_eq!(failure_message(&outcome), "no mesh 5");
    let shown = polish(|| failure_message(&outcome));
    assert!(shown.contains('5') && !shown.contains("no mesh"), "{shown}");
    let unknown = json!({"kind": "failed", "message": "the solver went astray", "code": "kernel_error", "args": ["the solver went astray"]});
    assert_eq!(polish(|| failure_message(&unknown)), "the solver went astray");
}

#[test]
fn values_that_are_not_strings_keep_their_place_and_data_values_are_not_translated() {
    let outcome = json!({"kind": "failed", "message": "x", "code": "no_mesh_id", "args": [7, "b"]});
    let f = Failure::from_json(&outcome).expect("a failure");
    assert_eq!(f.args, ["7".to_string(), "b".to_string()]);
    // a name that happens to read like an engine message is shown as it is
    let named = json!({"kind": "invalid_params", "message": "x", "code": "no_mesh_id", "args": ["no mesh 5"]});
    let shown = polish(|| failure_message(&named));
    assert!(shown.contains("no mesh 5"), "{shown}");
}

#[test]
fn an_error_followed_by_a_failed_restore_keeps_both_texts_and_its_code() {
    let outcome = json!({"kind": "failed", "message": "a; b", "code": "error_then_restore_failed", "args": ["a", "b"]});
    assert_eq!(failure_message(&outcome), "a; b");
    assert_eq!(polish(|| failure_message(&outcome)), "a; b");
}
