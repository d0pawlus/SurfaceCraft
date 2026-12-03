//! `align.pair_coarse` through the engine on the pair that used to hang (P9-M5): the noise-free
//! bracket and a copy of it 300 mm away turned inside out. Noise-free scans make RANSAC triples
//! whose motion is an exact half-turn, and the rotation of such a motion was re-orthonormalised by an
//! iteration without a bound that never returned. The command now returns, refuses to move the
//! copy without `choose`, and says why.
use serde_json::{Value, json};
use std::sync::mpsc;
use std::thread;
use std::time::Duration;
use surfacecraft_engine::Session;
use surfacecraft_geom::{Mesh, Transform, Vec3, synth};

/// Far above the run time (under a second in the `ci` profile): what is tested is that it returns.
const BUDGET: Duration = Duration::from_secs(300);

fn session() -> Session {
    let good = synth::bracket();
    let mut inverted: Mesh = good.transformed(&Transform::translation(Vec3::new(300.0, 0.0, 0.0)));
    inverted.triangles.iter_mut().for_each(|t| t.swap(1, 2));
    let mut s = Session::new();
    s.doc.add_mesh("good", good);
    s.doc.add_mesh("inside_out", inverted);
    s
}

fn within_budget<T: Send + 'static>(f: impl FnOnce() -> T + Send + 'static) -> T {
    let (tx, rx) = mpsc::channel();
    thread::spawn(move || {
        let _ = tx.send(f());
    });
    rx.recv_timeout(BUDGET).expect("align.pair_coarse did not return within the budget")
}

#[test]
fn p9_pair_of_a_noise_free_inside_out_copy_returns_and_moves_nothing() {
    let (out, moved) = within_budget(|| {
        let mut s = session();
        let before = s.doc.meshes.get(1).map(|m| m.mesh.positions.clone());
        let out = s.execute("align.pair_coarse", json!({"object": "inside_out", "target": "good", "apply": true}));
        let after = s.doc.meshes.get(1).map(|m| m.mesh.positions.clone());
        (out, before != after)
    });
    let out: Value = out.unwrap();
    eprintln!("verdict {} refused {} orientation {}", out["verdict"], out["refused"], out["orientation_issue"]);
    assert_ne!(out["verdict"], "unique");
    assert!(out["orientation_issue"].is_string(), "the reason is given: {out}");
    assert_eq!(out["refused"], true);
    assert!(!moved, "nothing moves without `choose`");
}
