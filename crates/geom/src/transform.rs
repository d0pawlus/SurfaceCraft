//! Rigid transforms (rotation + translation), the currency of alignment.
use crate::{Mat3, Mat4, Point3, Vec3};
use nalgebra::{Rotation3, UnitQuaternion};
use serde::{Deserialize, Deserializer, Serialize, Serializer};

/// A rigid motion `p ↦ R·p + t` with `R` a proper rotation.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Transform {
    /// Rotation part.
    pub rotation: Rotation3<f64>,
    /// Translation part.
    pub translation: Vec3,
}

impl Default for Transform {
    fn default() -> Self {
        Self::identity()
    }
}

/// Most steps of the polar iteration: from a near-rotation it converges in three or four (the
/// error squares at every step), from a matrix of condition number 1e12 in about 45.
const MAX_POLAR_STEPS: usize = 64;
/// The polar iteration has converged when a step moves the (scaled) matrix by less than this.
const POLAR_STEP_DONE: f64 = 1e-15;
/// A scaled matrix (largest entry 1) with a smaller determinant counts as singular.
const MIN_SCALED_DET: f64 = 1e-12;
/// The result is a rotation when `RᵀR` is the identity and `det R` is 1 to within this.
const ROTATION_TOL: f64 = 1e-9;

/// The rotation nearest to `m`, in bounded time for every input.
///
/// `nalgebra::Rotation3::from_matrix` iterates without a bound from the identity: on an exact
/// half-turn (a symmetric rotation matrix) its correction axis is zero there, and it either returns
/// the identity or never returns (noise-free scans fed it exact half-turns from RANSAC triples and
/// `align.pair_coarse` hung; a half-turn `matrix` in a command's JSON did the same). This is the
/// orthogonal polar factor by Newton's iteration `X ← (X + X⁻ᵀ) / 2` (Higham 1986), which needs no
/// starting guess, capped at [`MAX_POLAR_STEPS`]. A matrix that is not finite, singular, a
/// reflection or that does not converge falls back to the closed-form quaternion of its rotation
/// part (Shepperd), and to the identity when even that is not finite.
fn nearest_rotation(m: &Mat3) -> Rotation3<f64> {
    if !m.iter().all(|v| v.is_finite()) {
        return Rotation3::identity();
    }
    let largest = m.amax();
    if !(largest > 0.0) {
        return Rotation3::identity();
    }
    let scaled = m / largest;
    polar_factor(&scaled).unwrap_or_else(|| shepperd(&scaled))
}

/// The orthogonal polar factor of `x` (largest entry 1) when it is a proper rotation.
fn polar_factor(x: &Mat3) -> Option<Rotation3<f64>> {
    if !(x.determinant() > MIN_SCALED_DET) {
        return None;
    }
    let mut cur = *x;
    for _ in 0..MAX_POLAR_STEPS {
        let next = 0.5 * (cur + cur.try_inverse()?.transpose());
        let step = (next - cur).norm();
        cur = next;
        if step <= POLAR_STEP_DONE {
            break;
        }
    }
    is_rotation(&cur).then(|| Rotation3::from_matrix_unchecked(cur))
}

/// The rotation of the closed-form quaternion of `x` (normalised), the identity when not finite.
fn shepperd(x: &Mat3) -> Rotation3<f64> {
    let q = UnitQuaternion::from_rotation_matrix(&Rotation3::from_matrix_unchecked(*x));
    let r = q.to_rotation_matrix();
    if is_rotation(r.matrix()) { r } else { Rotation3::identity() }
}

fn is_rotation(r: &Mat3) -> bool {
    r.iter().all(|v| v.is_finite())
        && (r.transpose() * r - Mat3::identity()).norm() <= ROTATION_TOL
        && (r.determinant() - 1.0).abs() <= ROTATION_TOL
}

impl Transform {
    /// The identity.
    #[must_use]
    pub fn identity() -> Self {
        Self { rotation: Rotation3::identity(), translation: Vec3::zeros() }
    }

    /// A pure translation.
    #[must_use]
    pub fn translation(t: Vec3) -> Self {
        Self { rotation: Rotation3::identity(), translation: t }
    }

    /// A rotation of `angle` radians about the unit `axis` through the origin.
    #[must_use]
    pub fn rotation_axis_angle(axis: &Vec3, angle: f64) -> Self {
        let r = crate::normalize(*axis)
            .map(|a| Rotation3::from_axis_angle(&nalgebra::Unit::new_unchecked(a), angle))
            .unwrap_or_else(Rotation3::identity);
        Self { rotation: r, translation: Vec3::zeros() }
    }

    /// Builds from a rotation matrix (re-orthonormalised: the nearest rotation) and translation.
    /// Any matrix gives a proper rotation in bounded time; one that is not finite, singular or a
    /// reflection gives an approximation (see [`nearest_rotation`]).
    #[must_use]
    pub fn from_parts(r: &Mat3, t: Vec3) -> Self {
        Self { rotation: nearest_rotation(r), translation: t }
    }

    /// Applies to a point.
    #[must_use]
    pub fn apply(&self, p: &Point3) -> Point3 {
        self.rotation * p + self.translation
    }

    /// Applies the rotation only (for normals and directions).
    #[must_use]
    pub fn apply_vec(&self, v: &Vec3) -> Vec3 {
        self.rotation * v
    }

    /// `self ∘ other`: first `other`, then `self`.
    #[must_use]
    pub fn then_after(&self, other: &Transform) -> Transform {
        Transform {
            rotation: self.rotation * other.rotation,
            translation: self.rotation * other.translation + self.translation,
        }
    }

    /// The inverse motion.
    #[must_use]
    pub fn inverse(&self) -> Transform {
        let ri = self.rotation.inverse();
        Transform { rotation: ri, translation: -(ri * self.translation) }
    }

    /// The homogeneous 4×4 matrix.
    #[must_use]
    pub fn to_matrix(&self) -> Mat4 {
        let mut m = Mat4::identity();
        m.fixed_view_mut::<3, 3>(0, 0).copy_from(self.rotation.matrix());
        m.fixed_view_mut::<3, 1>(0, 3).copy_from(&self.translation);
        m
    }

    /// Row-major 4×4 array (the JSON and kernel form).
    #[must_use]
    pub fn to_rows(&self) -> [[f64; 4]; 4] {
        let m = self.to_matrix();
        let mut out = [[0.0; 4]; 4];
        for (i, row) in out.iter_mut().enumerate() {
            for (j, v) in row.iter_mut().enumerate() {
                *v = m[(i, j)];
            }
        }
        out
    }

    /// From a row-major 4×4 array; the 3×3 block is projected onto the nearest rotation.
    /// `None` when not finite or the block is not close to a rotation (|det − 1| > 1e-3).
    #[must_use]
    pub fn from_rows(rows: &[[f64; 4]; 4]) -> Option<Transform> {
        if rows.iter().flatten().any(|v| !v.is_finite()) {
            return None;
        }
        let r = Mat3::from_fn(|i, j| rows.get(i).and_then(|row| row.get(j)).copied().unwrap_or(0.0));
        if (r.determinant() - 1.0).abs() > 1e-3 {
            return None;
        }
        let t = Vec3::new(rows[0][3], rows[1][3], rows[2][3]);
        Some(Transform::from_parts(&r, t))
    }

    /// Rotation angle in radians (0..π).
    #[must_use]
    pub fn angle(&self) -> f64 {
        self.rotation.angle()
    }

    /// Unit quaternion of the rotation.
    #[must_use]
    pub fn quaternion(&self) -> UnitQuaternion<f64> {
        UnitQuaternion::from_rotation_matrix(&self.rotation)
    }

    /// Largest displacement of the given points between `self` and `other` (mm).
    #[must_use]
    pub fn max_displacement<'a>(&self, other: &Transform, pts: impl IntoIterator<Item = &'a Point3>) -> f64 {
        pts.into_iter().map(|p| (self.apply(p) - other.apply(p)).norm()).fold(0.0, f64::max)
    }
}

impl Serialize for Transform {
    fn serialize<S: Serializer>(&self, s: S) -> Result<S::Ok, S::Error> {
        self.to_rows().serialize(s)
    }
}

impl<'de> Deserialize<'de> for Transform {
    fn deserialize<D: Deserializer<'de>>(d: D) -> Result<Self, D::Error> {
        let rows = <[[f64; 4]; 4]>::deserialize(d)?;
        Transform::from_rows(&rows).ok_or_else(|| serde::de::Error::custom("not a rigid transform"))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn compose_inverse_roundtrip() {
        let a = Transform::rotation_axis_angle(&Vec3::new(1.0, 2.0, 3.0), 0.7)
            .then_after(&Transform::translation(Vec3::new(1.0, -2.0, 5.0)));
        let p = Point3::new(3.0, 4.0, 5.0);
        let q = a.inverse().apply(&a.apply(&p));
        assert!((p - q).norm() < 1e-12);
        let rows = a.to_rows();
        let b = Transform::from_rows(&rows).unwrap();
        assert!((b.apply(&p) - a.apply(&p)).norm() < 1e-12);
        let json = serde_json::to_string(&a).unwrap();
        let c: Transform = serde_json::from_str(&json).unwrap();
        assert!((c.apply(&p) - a.apply(&p)).norm() < 1e-12);
        assert!(Transform::from_rows(&[[2.0, 0.0, 0.0, 0.0], [0.0; 4], [0.0; 4], [0.0; 4]]).is_none());
    }

    /// Runs `f` on its own thread and fails when it has not returned within a generous budget:
    /// what is tested is that it returns at all.
    fn within_budget<T: Send + 'static>(f: impl FnOnce() -> T + Send + 'static) -> T {
        let (tx, rx) = std::sync::mpsc::channel();
        std::thread::spawn(move || {
            let _ = tx.send(f());
        });
        rx.recv_timeout(std::time::Duration::from_secs(60)).expect("did not return within 60 s")
    }

    /// Half-turns (symmetric rotation matrices): `nalgebra::Rotation3::from_matrix` starts from the
    /// identity, where the correction axis of a half-turn is zero, and never returns for these (a
    /// pair of noise-free scans fed it exact half-turns from RANSAC triples and hung).
    fn half_turns() -> Vec<Mat3> {
        let about = |a: Vec3| {
            let a = a.normalize();
            2.0 * a * a.transpose() - Mat3::identity()
        };
        vec![
            Mat3::from_diagonal(&Vec3::new(1.0, -1.0, -1.0)),
            Mat3::from_diagonal(&Vec3::new(-1.0, -1.0, 1.0)),
            about(Vec3::new(1.0, 1.0, 0.0)),
            about(Vec3::new(0.3, -1.0, 2.0)),
            // measured: a RANSAC triple of a noise-free bracket and its inside-out copy
            Mat3::new(
                0.15553325766719264,
                -0.9878306564181083,
                0.0,
                -0.9878306564181086,
                -0.1555332576671927,
                0.0,
                0.0,
                0.0,
                -1.0,
            ),
        ]
    }

    #[test]
    fn from_parts_returns_on_half_turns_and_keeps_them() {
        for r in half_turns() {
            let t = within_budget(move || Transform::from_parts(&r, Vec3::new(1.0, 2.0, 3.0)));
            let gap = (t.rotation.matrix() - r).norm();
            assert!(gap < 1e-9, "the half-turn is kept: {gap}");
            assert!((t.rotation.matrix().determinant() - 1.0).abs() < 1e-12);
        }
    }

    /// A command's `matrix` reaches `from_parts` through `from_rows`: the measured half-turn there.
    #[test]
    fn a_half_turn_matrix_from_json_is_read_promptly() {
        let r = half_turns().last().copied().unwrap_or_else(Mat3::identity);
        let rows: Vec<[f64; 4]> =
            (0..3).map(|i| [r[(i, 0)], r[(i, 1)], r[(i, 2)], 5.0]).chain([[0.0, 0.0, 0.0, 1.0]]).collect();
        let t = within_budget(move || serde_json::from_value::<Transform>(serde_json::json!(rows)).ok());
        let t = t.expect("a half-turn is a rigid transform");
        let p = Point3::new(1.0, 2.0, 3.0);
        let expected = r * p + Vec3::new(5.0, 5.0, 5.0);
        assert!((t.apply(&p) - expected).norm() < 1e-9, "{:?} instead of {expected:?}", t.apply(&p));
    }

    #[test]
    fn from_parts_projects_a_near_rotation_and_survives_any_matrix() {
        let truth = Transform::rotation_axis_angle(&Vec3::new(0.2, -1.0, 0.4), 2.9).rotation.into_inner();
        let skewed = truth + Mat3::new(1e-4, -2e-4, 0.0, 3e-4, 0.0, 1e-4, 0.0, -1e-4, 2e-4);
        let t = within_budget(move || Transform::from_parts(&skewed, Vec3::zeros()));
        let m = t.rotation.matrix();
        assert!((m.transpose() * m - Mat3::identity()).norm() < 1e-12, "orthonormal");
        assert!((m - truth).norm() < 1e-3, "near the rotation it was made from");
        let hostile = [
            Mat3::zeros(),
            Mat3::from_element(f64::NAN),
            Mat3::from_element(f64::INFINITY),
            Mat3::from_diagonal(&Vec3::new(1.0, 1.0, -1.0)),
            Mat3::new(1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0, 9.0),
            Mat3::from_element(1e300),
            Mat3::from_element(1e-300),
        ];
        for r in hostile {
            let t = within_budget(move || Transform::from_parts(&r, Vec3::zeros()));
            let m = t.rotation.matrix();
            assert!(m.iter().all(|v| v.is_finite()), "{r:?} gives a finite rotation");
            assert!((m.transpose() * m - Mat3::identity()).norm() < 1e-9, "{r:?} gives a rotation");
            assert!((m.determinant() - 1.0).abs() < 1e-9, "{r:?} gives a proper rotation");
        }
    }
}
