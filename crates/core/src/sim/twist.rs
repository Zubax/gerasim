//! Motions and forces of bodies. Both are pairs of vectors that depend on the origin, and one of the vectors is a length whereas
//! the other one is an angle, or a force and a moment. So they cannot be compared with each other, and nothing can be told
//! about how large they are, until it is known which body they are about. This is what `Measure` is for.

use super::Body;
use crate::geom::D3;
use glam::{DMat3, DQuat};
use serde::{Deserialize, Serialize};
use std::ops::{Add, Mul, Sub};

/// Position and rotation.
pub type Pose = (D3, DQuat);
/// Velocity at the origin and rotation vector, or the same for a small displacement. If this is a force, its moment about the
/// origin comes second.
pub(super) type Twist = [D3; 2];

pub(super) fn then(a: Pose, b: Pose) -> Pose {
    (a.1 * b.0 + a.0, (a.1 * b.1).normalize())
}

pub(super) fn inverse(a: Pose) -> Pose {
    let back = a.1.conjugate();
    (-(back * a.0), back)
}

/// Rotations by less than this, rad, are as good as infinitely small ones, whereas the exact formulas would be less accurate.
const TINY: f64 = 1.0e-4;

/// The displacement after a unit of time.
pub(super) fn exp([v, w]: Twist) -> Pose {
    let angle = w.length();
    let (b, c) = match angle {
        _ if angle < TINY => (1.0 / 2.0, 1.0 / 6.0),
        _ => ((1.0 - angle.cos()) / angle.powi(2), (angle - angle.sin()) / angle.powi(3)),
    };
    (v + w.cross(v) * b + w.cross(w.cross(v)) * c, DQuat::from_scaled_axis(w))
}

/// The opposite of `exp`.
pub(super) fn log((shift, turn): Pose) -> Twist {
    let turn = if turn.w < 0.0 { -turn } else { turn };
    // The library takes rotations by less than 2e-8 for none, which would make the search for the nearest place go in circles.
    let sine = turn.xyz().length();
    let w = turn.xyz() * if sine > 0.0 { 2.0 * sine.atan2(turn.w) / sine } else { 2.0 };
    let (angle, half) = (w.length(), 0.5 * w.length());
    let c = if angle < TINY { 1.0 / 12.0 } else { (1.0 - half / half.tan()) / angle.powi(2) };
    [shift - w.cross(shift) * 0.5 + w.cross(w.cross(shift)) * c, w]
}

/// The same twist after the displacement.
pub(super) fn moved(a: Pose, [v, w]: Twist) -> Twist {
    let w = a.1 * w;
    [a.1 * v + a.0.cross(w), w]
}

/// Displacements are measured at the center, and rotations as displacements at this distance from it.
#[derive(Copy, Clone, Debug, Serialize, Deserialize)]
pub(super) struct Measure {
    pub center: D3,
    pub size: f64,
}

impl Measure {
    /// The one for a body, whose pose in the world is transformed as given.
    pub(super) fn of(body: &Body, back: Pose) -> Self {
        Self { center: back.1 * body.com() + back.0, size: body.radius.max(1.0e-3) }
    }

    /// The one for the contacts between two bodies, which can only touch each other at the smaller one.
    pub(super) fn between([a, b]: [&Body; 2], back: Pose) -> Self {
        Self::of(if a.radius < b.radius { a } else { b }, back)
    }

    pub(super) fn motion(&self, [v, w]: Twist) -> Measured {
        Measured([v + w.cross(self.center), w * self.size])
    }

    /// The product of a motion and a force is the work, so it does not depend on the measure.
    pub(super) fn force(&self, [f, moment]: Twist) -> Measured {
        Measured([f, (moment - self.center.cross(f)) / self.size])
    }

    /// The opposite of `motion`.
    pub(super) fn twist(&self, Measured([v, w]): Measured) -> Twist {
        let w = w / self.size;
        [v - w.cross(self.center), w]
    }
}

/// A motion or a force as seen by a `Measure`.
#[derive(Copy, Clone, Debug)]
pub(super) struct Measured(pub [D3; 2]);

impl Measured {
    pub(super) const ZERO: Self = Self([D3::ZERO; 2]);

    /// One of the six directions; the rotations come last.
    pub(super) fn unit(k: usize) -> Self {
        let mut unit = Self::ZERO;
        unit.0[k / 3][k % 3] = 1.0;
        unit
    }

    pub(super) fn dot(self, other: Self) -> f64 {
        self.0[0].dot(other.0[0]) + self.0[1].dot(other.0[1])
    }

    pub(super) fn length(self) -> f64 {
        self.dot(self).sqrt()
    }

    pub(super) fn normalized(self) -> Self {
        self * (1.0 / self.length())
    }
}

impl Mul<f64> for Measured {
    type Output = Self;

    fn mul(self, k: f64) -> Self {
        Self(self.0.map(|x| x * k))
    }
}

impl Add for Measured {
    type Output = Self;

    fn add(self, other: Self) -> Self {
        Self([self.0[0] + other.0[0], self.0[1] + other.0[1]])
    }
}

impl Sub for Measured {
    type Output = Self;

    fn sub(self, other: Self) -> Self {
        self + other * -1.0
    }
}

/// Adds what is new to an orthonormal set, unless it is less than given.
pub(super) fn extend(basis: &mut Vec<Measured>, new: Measured, least: f64) -> bool {
    let rest = (0..2).fold(new, |rest, _| basis.iter().fold(rest, |r, &b| r - b * r.dot(b)));
    let is_new = rest.length() > least;
    if is_new {
        basis.push(rest.normalized());
    }
    is_new
}

/// What is orthogonal to all of the given ones: the motions at which these forces do no work, or the other way around. If the
/// direction of one of them is less than that different from the others, it does not count.
pub(super) fn complement(given: impl IntoIterator<Item = Measured>, least: f64) -> Vec<Measured> {
    let mut basis = vec![];
    for one in given.into_iter().filter(|x| x.length() > 1.0e-9) {
        extend(&mut basis, one.normalized(), least);
    }
    let count = basis.len();
    // Whatever is left has more than this along at least one of the directions.
    (0..6).for_each(|k| _ = extend(&mut basis, Measured::unit(k), 0.3));
    basis.split_off(count)
}

/// For every one of up to three directions, the vector whose product with a displacement tells how much of that direction is in
/// it, regardless of the others.
pub(super) fn duals(ways: &[Measured]) -> Vec<Measured> {
    let units: Vec<Measured> = ways.iter().map(|w| w.normalized()).collect();
    // Two axes of rotation may coincide, and it does not matter then which of them turns.
    let mut products = DMat3::from_diagonal(D3::splat(1.0 + 1.0e-9));
    for (i, a) in units.iter().enumerate() {
        for (k, b) in units.iter().enumerate().filter(|(k, _)| *k != i) {
            products.col_mut(k)[i] = a.dot(*b);
        }
    }
    let inverse = products.inverse();
    let dual =
        |i: usize| units.iter().enumerate().fold(Measured::ZERO, |d, (k, u)| d + *u * inverse.col(k)[i]);
    ways.iter().enumerate().map(|(i, w)| dual(i) * (1.0 / w.length())).collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn screws() {
        let axis = D3::new(0.3, -0.5, 0.2).normalize();
        for angle in [0.0, 1.0e-10, 0.99e-4, 1.01e-4, 1.0, 3.0] {
            let twist = [D3::new(1.0, 2.0, -3.0), axis * angle];
            let half = exp(twist.map(|x| x * 0.5));
            let (whole, twice) = (exp(twist), then(half, half));
            assert!(
                whole.0.distance(twice.0) < 1.0e-12 && whole.1.angle_between(twice.1) < 1.0e-7,
                "{angle}"
            );
            let [v, w] = log(whole);
            let off = v.distance(twist[0]) + w.distance(twist[1]);
            assert!(off < 1.0e-9, "{angle}: {v}, {w}");
        }
    }

    /// The smallest rotations are not lost.
    #[test]
    fn tiny_rotations() {
        let axis = D3::new(0.3, -0.5, 0.2).normalize();
        for angle in [1.0e-12, 1.0e-9, 1.9e-8, 2.1e-8, 1.0e-6] {
            let [_, w] = log(exp([D3::ZERO, axis * angle]));
            assert!(w.distance(axis * angle) < 1.0e-6 * angle, "{angle}: {w}");
        }
    }

    /// The axes of two of the rotations coincide.
    #[test]
    fn dependent_ways() {
        let (a, b) = (Measured([D3::ZERO, D3::X * 2.0]), Measured([D3::Y * 3.0, D3::ZERO]));
        let all = [a, b, a];
        let rest = Measured([D3::Y, D3::X]);
        let parts: Vec<f64> = duals(&all).iter().map(|d| d.dot(rest)).collect();
        let sum = all.iter().zip(&parts).fold(Measured::ZERO, |sum, (way, part)| sum + *way * *part);
        assert!((sum - rest).length() < 1.0e-6, "{parts:?}");
    }

    /// What a hinge holds and what it permits is the same wherever the origin is and whichever point of its axis is given.
    #[test]
    fn origin_does_not_matter() {
        let (axis, direction) = (D3::new(3.0, -2.0, 1.0), D3::new(1.0, 2.0, 2.0) / 3.0);
        let (y, z) = direction.any_orthonormal_pair();
        for origin in [D3::ZERO, D3::new(1.0e4, -3.0e3, 500.0)] {
            for along in [0.0, 100.0, -2000.0] {
                let measure = Measure { center: D3::new(5.0, 5.0, 0.0) - origin, size: 20.0 };
                let point = axis + direction * along - origin;
                let forces = [direction, y, z].map(|d| [d, point.cross(d)]);
                let held = forces.into_iter().chain([[D3::ZERO, y], [D3::ZERO, z]]).map(|f| measure.force(f));
                // Any hinge is a rotation whose velocity is zero at its axis.
                let permitted = complement(held, 1.0e-4);
                let [v, w] = measure.twist(permitted[0]);
                let off = (v + w.cross(point)).length() + w.cross(direction).length();
                assert!(permitted.len() == 1 && off < 1.0e-6, "{origin}, {along}: {permitted:?}");
            }
        }
    }
}
