//! ICP, point-to-plane (Chen & Medioni 1991), on a BVH of the target surface.
//!
//! Each iteration pairs every source sample with its closest point on the target surface,
//! drops pairs farther than a trimming distance, and solves the linearised point-to-plane
//! least squares for a small motion (6 × 6 normal equations, Levenberg-damped when the target
//! slides, e.g. a plane). The motion is applied exactly (axis-angle). It stops when the largest
//! displacement of any sample between two iterations falls below `tolerance` (design doc §11.1:
//! 1e-4 mm per iteration).
use crate::AlignError;
use nalgebra::{Matrix6, Vector6};
use schemars::JsonSchema;
use serde::{Deserialize, Serialize};
use surfacecraft_geom::{Bvh, Cancel, Mesh, Point3, SurfaceHit, Transform, Vec3};

/// ICP settings.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
#[serde(default)]
pub struct IcpOptions {
    /// Maximum iterations.
    pub max_iterations: usize,
    /// Convergence: stop when no sample moved more than this between iterations (mm).
    pub tolerance: f64,
    /// Ignore pairs farther apart than this (mm); `None` = adaptive (3 × median, at least 10 × tolerance).
    pub max_distance: Option<f64>,
    /// Maximum number of source vertices used (evenly strided).
    pub max_samples: usize,
}

impl Default for IcpOptions {
    fn default() -> Self {
        Self { max_iterations: 100, tolerance: 1e-4, max_distance: None, max_samples: 20_000 }
    }
}

/// What an ICP run did.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize, JsonSchema)]
pub struct IcpReport {
    /// Final motion (source → target), including the initial guess.
    #[schemars(with = "[[f64; 4]; 4]")]
    pub transform: Transform,
    /// Iterations run.
    pub iterations: usize,
    /// Did the per-iteration change drop below the tolerance?
    pub converged: bool,
    /// RMS point-to-surface distance of the kept pairs at the end (mm).
    pub rms: f64,
    /// Largest sample displacement of the last iteration (mm).
    pub last_delta: f64,
    /// Per-iteration largest displacement (mm).
    pub deltas: Vec<f64>,
    /// Pairs kept in the last iteration.
    pub pairs: usize,
    /// Source samples the fit used (the vertices, evenly strided down to `max_samples`).
    pub samples: usize,
}

/// A pair counts only when the normals of the sample and of the surface it meets agree within
/// 60 degrees (cosine 0.5): a sample on one face of a thin wall is not pulled onto the face behind
/// it, which faces the other way.
const NORMAL_AGREEMENT: f64 = 0.5;

/// How many times the agreeing pairs the opposing ones must be to take the source as wound the
/// other way (see [`facing`]).
const OPPOSED_MAJORITY: usize = 2;

/// Every `stride`-th vertex, the stride that keeps at most `max` of them.
fn stride_of(source: &Mesh, max: usize) -> usize {
    source.vertex_count().div_ceil(max.max(1)).max(1)
}

fn samples(source: &Mesh, max: usize) -> Vec<Point3> {
    source.positions.iter().step_by(stride_of(source, max)).copied().collect()
}

/// The unit vertex normals of the samples (a zero vector where a vertex has none).
fn sample_normals(source: &Mesh, max: usize) -> Vec<Vec3> {
    source
        .vertex_normals()
        .iter()
        .step_by(stride_of(source, max))
        .map(|n| n.try_normalize(1e-300).unwrap_or_else(Vec3::zeros))
        .collect()
}

/// Which way the source faces the target: -1 only when the opposing pairs outnumber the agreeing
/// ones by [`OPPOSED_MAJORITY`] (a source wound the other way, whose pairs nearly all oppose), +1
/// otherwise, so the test of [`NORMAL_AGREEMENT`] reads either. A source wound the usual way that
/// starts half a wall off a thin part has about as many pairs across the wall (opposing) as on
/// it: a plain majority would be a coin toss there, and a wrong toss drops every right pair.
fn facing(dots: impl Iterator<Item = f64>) -> f64 {
    let (agree, oppose) = dots.fold((0usize, 0usize), |(a, o), d| if d >= 0.0 { (a + 1, o) } else { (a, o + 1) });
    if oppose > OPPOSED_MAJORITY * agree { -1.0 } else { 1.0 }
}

/// Exact rotation for the small rotation vector `w`.
fn rot(w: &Vec3) -> Transform {
    let a = w.norm();
    if a < 1e-300 { Transform::identity() } else { Transform::rotation_axis_angle(&(w / a), a) }
}

/// Aligns `source` onto the surface indexed by `target`, starting from `init`.
pub fn icp(source: &Mesh, target: &Bvh, init: &Transform, opts: &IcpOptions) -> Result<IcpReport, AlignError> {
    icp_cancellable(source, target, init, opts, &Cancel::new())
}

/// [`icp`] that gives up with [`AlignError::Cancelled`] when `cancel` is set (checked every
/// iteration).
pub fn icp_cancellable(
    source: &Mesh,
    target: &Bvh,
    init: &Transform,
    opts: &IcpOptions,
    cancel: &Cancel,
) -> Result<IcpReport, AlignError> {
    icp_impl(source, target, init, opts, cancel, &|h| target.triangle_normal(h.triangle), false, true)
}

/// [`icp_cancellable`] with the surface normal at each correspondence given by `normal` instead of
/// the normal of the triangle hit. On a fine noisy scan the normal of a single triangle tilts by
/// about the noise over the edge length, and where the target slides (a flat patch on a plane) the
/// tilts alone decide the motion; a smoothed normal does not. Also, a step that would move a sample
/// by more than the trimming distance is damped (a patch whose normals are all alike has an
/// almost singular system, and the solution would throw it off the target).
pub fn icp_with_normals(
    source: &Mesh,
    target: &Bvh,
    init: &Transform,
    opts: &IcpOptions,
    cancel: &Cancel,
    normal: &(dyn Fn(&SurfaceHit) -> Option<Vec3> + Sync),
) -> Result<IcpReport, AlignError> {
    icp_impl(source, target, init, opts, cancel, normal, true, false)
}

fn icp_impl(
    source: &Mesh,
    target: &Bvh,
    init: &Transform,
    opts: &IcpOptions,
    cancel: &Cancel,
    normal: &(dyn Fn(&SurfaceHit) -> Option<Vec3> + Sync),
    limit_step: bool,
    match_normals: bool,
) -> Result<IcpReport, AlignError> {
    let pts = samples(source, opts.max_samples);
    let normals = if match_normals { sample_normals(source, opts.max_samples) } else { Vec::new() };
    let mut side: Option<f64> = None;
    if pts.len() < 6 {
        return Err(AlignError::NotEnough(format!("{} source points; at least 6 are needed", pts.len())));
    }
    if target.is_empty() {
        return Err(AlignError::NotEnough("the target has no triangles".into()));
    }
    let tol = if opts.tolerance.is_finite() && opts.tolerance > 0.0 { opts.tolerance } else { 1e-4 };
    let mut t = *init;
    let mut deltas = Vec::new();
    let mut converged = false;
    let mut rms = f64::INFINITY;
    let mut pairs = 0;
    let mut lambda = 0.0f64;
    for _ in 0..opts.max_iterations.max(1) {
        if cancel.is_cancelled() {
            return Err(AlignError::Cancelled);
        }
        // correspondences
        let moved: Vec<Point3> = pts.iter().map(|p| t.apply(p)).collect();
        let hits: Vec<Option<(Point3, Vec3, f64)>> = surfacecraft_geom::par::map_slice(&moved, |p| {
            target.closest(p, f64::INFINITY).and_then(|h| normal(&h).map(|n| (h.point, n, h.distance)))
        });
        let mut dists: Vec<f64> = hits.iter().flatten().map(|h| h.2).collect();
        if dists.len() < 6 {
            return Err(AlignError::NotEnough("too few correspondences".into()));
        }
        dists.sort_by(f64::total_cmp);
        let median = dists.get(dists.len() / 2).copied().unwrap_or(0.0);
        let cut = opts.max_distance.filter(|d| d.is_finite() && *d > 0.0).unwrap_or((3.0 * median).max(10.0 * tol));
        // normal equations of r = n·(p − q) + (p × n)·w + n·t
        let mut ata = Matrix6::<f64>::zeros();
        let mut atb = Vector6::<f64>::zeros();
        let mut sq = 0.0;
        pairs = 0;
        // centre the rotation at the sample centroid for conditioning
        let c: Vec3 = moved.iter().map(|p| p.coords).sum::<Vec3>() / moved.len() as f64;
        // the dot of each sample's moved normal with the surface normal it meets (`None`: no test)
        let dot = |k: usize, n: &Vec3| normals.get(k).filter(|m| m.norm() > 0.5).map(|m| t.apply_vec(m).dot(n));
        let side = *side.get_or_insert_with(|| {
            facing(
                hits.iter()
                    .enumerate()
                    .filter_map(|(k, h)| h.as_ref().filter(|h| h.2 <= cut).and_then(|h| dot(k, &h.1))),
            )
        });
        for (k, (p, h)) in moved.iter().zip(&hits).enumerate() {
            let Some((q, n, d)) = h else { continue };
            if *d > cut || dot(k, n).is_some_and(|x| side * x < NORMAL_AGREEMENT) {
                continue;
            }
            let pc = p.coords - c;
            let cr = pc.cross(n);
            let row = Vector6::new(cr.x, cr.y, cr.z, n.x, n.y, n.z);
            let r = n.dot(&(p - q));
            ata += row * row.transpose();
            atb += row * r;
            sq += d * d;
            pairs += 1;
        }
        if pairs < 6 {
            return Err(AlignError::NotEnough("too few pairs within the trimming distance".into()));
        }
        rms = (sq / pairs as f64).sqrt();
        // Levenberg damping where the system is singular (sliding directions), and where it is so
        // nearly singular that the solution would move a sample by more than the trimming distance
        // (a patch that nothing holds, whose normals differ by noise only)
        let scale = ata.diagonal().max().max(1e-300);
        let reach = |x: &Vector6<f64>| {
            let (w, tr) = (Vec3::new(x[0], x[1], x[2]), Vec3::new(x[3], x[4], x[5]));
            moved.iter().map(|p| (w.cross(&(p.coords - c)) + tr).norm()).fold(0.0, f64::max)
        };
        // the damping of the plain entry point persists from iteration to iteration (as it always
        // did); with a limited step it starts from zero every iteration, so one damped step does
        // not slow all the later ones
        let mut lam = if limit_step { 0.0 } else { lambda };
        let mut last = None;
        let mut within = false;
        let sol = loop {
            let damped = ata + Matrix6::identity() * (lam * scale);
            if let Some(ch) = damped.cholesky() {
                let x = ch.solve(&(-atb));
                within = !limit_step || reach(&x) <= cut;
                last = Some(x);
                if within {
                    break last;
                }
            }
            lam = if lam == 0.0 { 1e-12 } else { lam * 10.0 };
            if lam > 1.0 {
                break last;
            }
        };
        if !limit_step {
            lambda = lam;
        }
        let Some(x) = sol else {
            return Err(AlignError::Degenerate("the point-to-plane system is singular".into()));
        };
        if !within {
            // even the heaviest damping leaves a step beyond the trimming distance: the pose is not
            // moved on a step that would throw it off the target, and it has not converged
            break;
        }
        let undamped = lam == 0.0;
        let w = Vec3::new(x[0], x[1], x[2]);
        let tr = Vec3::new(x[3], x[4], x[5]);
        // motion about the centroid c: p' = R(p − c) + c + tr
        let step = Transform::translation(c + tr).then_after(&rot(&w)).then_after(&Transform::translation(-c));
        let next = step.then_after(&t);
        let delta = next.max_displacement(&t, &pts);
        t = next;
        deltas.push(delta);
        if delta < tol && (undamped || !limit_step) {
            converged = true;
            break;
        }
    }
    Ok(IcpReport {
        transform: t,
        iterations: deltas.len(),
        converged,
        rms,
        last_delta: deltas.last().copied().unwrap_or(0.0),
        deltas,
        pairs,
        samples: pts.len(),
    })
}

/// RMS distance (mm) from `pts`, moved by `t`, to the surface indexed by `target`: how well a
/// motion fits a part of a scan. `None` when the target is empty or there are no points.
#[must_use]
pub fn rms_to_surface(target: &Bvh, pts: &[Point3], t: &Transform) -> Option<f64> {
    if target.is_empty() {
        return None;
    }
    let sq: Vec<Option<f64>> = surfacecraft_geom::par::map_slice(pts, |p| {
        target.closest(&t.apply(p), f64::INFINITY).map(|h| h.distance * h.distance)
    });
    let (sum, n) = sq.iter().flatten().fold((0.0_f64, 0_usize), |(s, n), d| (s + *d, n + 1));
    (n > 0).then(|| (sum / n as f64).sqrt())
}

#[cfg(test)]
mod tests {
    use super::*;
    use surfacecraft_geom::{Rng, synth};

    fn perturbation() -> Transform {
        Transform::rotation_axis_angle(&Vec3::new(0.2, 0.9, -0.4), 4.0_f64.to_radians())
            .then_after(&Transform::translation(Vec3::new(1.5, -2.0, 1.0)))
    }

    /// Gate M1 (design doc §11.1): a known motion is recovered on noise-free synthetic data to
    /// within 1e-6 mm, and ICP converges with Δ < 1e-4 mm per iteration.
    #[test]
    fn gate_m1_icp_recovers_known_motion_noise_free() {
        let target = synth::bracket();
        let truth = perturbation();
        // the scan is the part displaced by the inverse motion: ICP must find `truth`
        let source = target.transformed(&truth.inverse());
        let bvh = Bvh::build(&target);
        let rep = icp(&source, &bvh, &Transform::identity(), &IcpOptions::default()).unwrap();
        assert!(rep.converged, "{rep:?}");
        assert!(rep.last_delta < 1e-4);
        let err = rep.transform.max_displacement(&truth, &source.positions);
        eprintln!("gate_m1 icp: max error {err:e} mm, {} iterations, last delta {:e}", rep.iterations, rep.last_delta);
        assert!(err <= 1e-6, "max displacement from the true motion: {err} mm");
    }

    #[test]
    fn noisy_scan_converges_close_to_truth() {
        let target = synth::bracket();
        let truth = perturbation();
        let mut source = target.transformed(&truth.inverse());
        synth::add_noise(&mut source, 0.02, &mut Rng::new(3));
        let bvh = Bvh::build(&target);
        let rep = icp(&source, &bvh, &Transform::identity(), &IcpOptions::default()).unwrap();
        assert!(rep.converged);
        let err = rep.transform.max_displacement(&truth, &target.positions);
        assert!(err < 0.02, "max displacement {err}");
        assert!(rep.rms < 0.03, "rms {}", rep.rms);
    }

    #[test]
    fn plane_slides_without_failing() {
        // a plane on a plane: in-plane motion is undetermined, the solver must stay finite
        let target = synth::plane(Point3::origin(), Vec3::x(), Vec3::y(), 50.0, 50.0, 20, 20);
        let source = target.transformed(&Transform::translation(Vec3::new(0.0, 0.0, 0.5)));
        let rep = icp(&source, &Bvh::build(&target), &Transform::identity(), &IcpOptions::default()).unwrap();
        assert!(rep.transform.translation.z.abs() > 0.49 - 1e-6 && rep.rms < 1e-6);
    }

    /// A thin plate (1 mm) and a copy of it moved by a small motion that brings samples of one
    /// face closer to the other face: pairs across the plate pull the copy into the wall.
    fn thin_plate_case(across: f64) -> (Mesh, Transform) {
        let target = synth::cuboid(Point3::new(-30.0, -20.0, -0.5), Vec3::new(60.0, 40.0, 1.0), 24);
        let truth = Transform::rotation_axis_angle(&Vec3::new(1.0, 0.4, 0.2).normalize(), 2.0_f64.to_radians())
            .then_after(&Transform::translation(Vec3::new(0.4, -0.3, across)));
        (target, truth)
    }

    #[test]
    fn the_side_is_taken_as_wound_alike_unless_the_opposing_pairs_clearly_win() {
        assert_eq!(facing([1.0, -1.0].into_iter()), 1.0, "a tie");
        assert_eq!(facing([1.0, -1.0, -1.0].into_iter()), 1.0, "two to one");
        assert_eq!(facing([1.0, -1.0, -1.0, -1.0].into_iter()), -1.0, "three to one");
        assert_eq!(facing(std::iter::empty()), 1.0);
    }

    #[test]
    fn a_thin_plate_comes_back_when_its_faces_are_not_paired_across_the_wall() {
        // 0.7 and 0.9 mm across a 1 mm plate: one face of the copy is nearer the far face
        for across in [0.7, 0.9] {
            let (target, truth) = thin_plate_case(across);
            let source = target.transformed(&truth.inverse());
            let rep = icp(&source, &Bvh::build(&target), &Transform::identity(), &IcpOptions::default()).unwrap();
            let err = rep.transform.max_displacement(&truth, &source.positions);
            assert!(rep.converged, "{across}: {rep:?}");
            assert!(err <= 1e-6, "{across}: max displacement from the true motion: {err} mm");
        }
    }

    #[test]
    fn a_source_wound_the_other_way_still_aligns() {
        // a start within the wall: every pair of the reversed copy opposes
        let (target, truth) = thin_plate_case(0.3);
        let moved = target.transformed(&truth.inverse());
        let source = Mesh {
            positions: moved.positions.clone(),
            triangles: moved.triangles.iter().map(|t| [t[0], t[2], t[1]]).collect(),
        };
        let rep = icp(&source, &Bvh::build(&target), &Transform::identity(), &IcpOptions::default()).unwrap();
        let err = rep.transform.max_displacement(&truth, &source.positions);
        assert!(rep.converged, "{rep:?}");
        assert!(err <= 1e-6, "max displacement from the true motion: {err} mm");
    }

    #[test]
    fn empty_inputs_are_errors() {
        let bvh = Bvh::build(&synth::bracket());
        assert!(icp(&Mesh::default(), &bvh, &Transform::identity(), &IcpOptions::default()).is_err());
        assert!(icp(&synth::bracket(), &Bvh::default(), &Transform::identity(), &IcpOptions::default()).is_err());
    }
}
