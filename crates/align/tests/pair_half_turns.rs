//! Noise-free scans make RANSAC triples whose motion is an exact half-turn (two congruent
//! triangles on one flat face, one the mirror image of the other, are a half-turn apart). The
//! rotation of such a motion used to be re-orthonormalised by `nalgebra::Rotation3::from_matrix`,
//! which never returns on some half-turns: `align.pair_coarse` between the synthetic bracket and a
//! translated inside-out copy of it ran for over 20 minutes. These tests run the commands on such
//! pairs and on `align.global`, with a generous budget, and check the outcome.
use std::sync::mpsc;
use std::thread;
use std::time::{Duration, Instant};
use surfacecraft_align::{
    AlignError, GlobalOptions, GlobalVerdict, PairOptions, PairVerdict, align_global, pair_coarse,
};
use surfacecraft_geom::{Cancel, Mesh, Transform, Vec3, synth};

/// Far above the run time (under a second in the `ci` profile, a few seconds in `dev`): what is
/// tested is that the run returns.
const BUDGET: Duration = Duration::from_secs(300);

fn within_budget<T: Send + 'static>(what: &str, f: impl FnOnce() -> T + Send + 'static) -> T {
    let (tx, rx) = mpsc::channel();
    thread::spawn(move || {
        let _ = tx.send(f());
    });
    match rx.recv_timeout(BUDGET) {
        Ok(v) => v,
        Err(e) => panic!("{what} did not return within {BUDGET:?}: {e}"),
    }
}

fn inside_out(m: &Mesh) -> Mesh {
    let mut out = m.clone();
    out.triangles.iter_mut().for_each(|t| t.swap(1, 2));
    out
}

/// The noise-free bracket, and a copy of it 300 mm away (`inside out`: its triangles reversed).
fn bracket_and_copy(inverted: bool) -> (Mesh, Mesh) {
    let good = synth::bracket();
    let copy = good.transformed(&Transform::translation(Vec3::new(300.0, 0.0, 0.0)));
    (good, if inverted { inside_out(&copy) } else { copy })
}

/// The inside-out copy is placed but never trusted: the orientation of its triangles contradicts
/// the target where they meet, so the verdict is not `unique` and the reason is given.
#[test]
fn a_noise_free_inside_out_copy_is_placed_but_not_trusted() {
    let (fixed, moving) = bracket_and_copy(true);
    let probe = moving.clone();
    let r = within_budget("pair_coarse", move || pair_coarse(&moving, &fixed, &PairOptions::default(), &Cancel::new()))
        .unwrap();
    eprintln!("verdict {:?}, orientation {:?}, overlap {:.3}", r.verdict, r.orientation_issue, r.overlap_moving);
    assert_ne!(r.verdict, PairVerdict::Unique);
    assert!(r.orientation_issue.is_some(), "the reason is given");
    // placed but not trusted: the proposal is the copy put back onto the part (measured 1e-10 mm)
    let miss = r.transform.max_displacement(&Transform::translation(Vec3::new(-300.0, 0.0, 0.0)), &probe.positions);
    eprintln!("inside-out copy: miss {miss:.2e} mm");
    assert!(miss < 0.5, "the proposal puts the copy back onto the part: {miss} mm");
}

/// The same pair the other way round, and without the inversion: the plain copy is found.
#[test]
fn a_noise_free_copy_is_aligned_either_way_round() {
    let (good, inverted) = bracket_and_copy(true);
    let r =
        within_budget("pair_coarse", move || pair_coarse(&good, &inverted, &PairOptions::default(), &Cancel::new()))
            .unwrap();
    assert_ne!(r.verdict, PairVerdict::Unique);
    assert!(r.orientation_issue.is_some());

    let (fixed, moving) = bracket_and_copy(false);
    let probe = moving.clone();
    let r = within_budget("pair_coarse", move || pair_coarse(&moving, &fixed, &PairOptions::default(), &Cancel::new()))
        .unwrap();
    let truth = Transform::translation(Vec3::new(-300.0, 0.0, 0.0));
    let miss = r.transform.max_displacement(&truth, &probe.positions);
    eprintln!("plain copy: verdict {:?}, miss {miss:.2e} mm", r.verdict);
    assert!(miss < 0.5, "the copy is put back onto the part: {miss} mm");
    assert!(r.orientation_issue.is_none());
}

/// A cancel during the run stops it (the descriptor stage looks at the flag every few thousand
/// trials, and every trial now ends).
#[test]
fn cancelling_the_inside_out_pair_mid_run_returns_promptly() {
    let (fixed, moving) = bracket_and_copy(true);
    let cancel = Cancel::new();
    let trigger = cancel.clone();
    let started = Instant::now();
    let canceller = thread::spawn(move || {
        thread::sleep(Duration::from_millis(20));
        trigger.cancel();
    });
    let r = within_budget("cancelled pair_coarse", move || {
        pair_coarse(&moving, &fixed, &PairOptions::default(), &cancel).map(|r| r.verdict)
    });
    let _ = canceller.join();
    eprintln!("cancelled after {:?}", started.elapsed());
    assert!(matches!(r, Err(AlignError::Cancelled)), "{r:?}");
}

/// `align.global` runs the same pair search on every pair: three scans, one inside out.
#[test]
fn global_alignment_with_a_noise_free_inside_out_scan_returns() {
    let good = synth::bracket();
    let scans = [
        good.clone(),
        inside_out(&good.transformed(&Transform::translation(Vec3::new(300.0, 0.0, 0.0)))),
        good.transformed(&Transform::rotation_axis_angle(&Vec3::z(), 1.0)),
    ];
    let r = within_budget("align_global", move || {
        let refs: Vec<&Mesh> = scans.iter().collect();
        align_global(&refs, &GlobalOptions::default(), &Cancel::new()).map(|r| r.verdict)
    });
    eprintln!("global: {r:?}");
    let verdict = r.unwrap();
    assert_ne!(verdict, GlobalVerdict::Aligned, "the inside-out scan is not taken as aligned");
}
