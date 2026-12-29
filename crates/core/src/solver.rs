//! Implicit time stepping of a group of interacting bodies.
//!
//! The velocities at the end of the step minimize a convex function: the kinetic energy of the
//! deviation from the free motion plus a penalty for every constraint. It is solved by Newton's method
//! with a sparse Cholesky factorization. Compared to the relaxation solvers used in games, the cost per
//! iteration is higher but a handful of iterations gives the exact answer regardless of the mass ratios
//! and of the length of the kinematic chains.
//!
//! Stiff penalties would make this slow, because every contact that is about to occur is a wall that stops
//! the search. So the penalties are moderate, and the load that every contact is expected to carry is applied to it
//! from the outset; the penalties only have to correct it. This is known as the augmented Lagrangian
//! method. The loads are normally known from the previous step. If they turn out to be wrong, which happens during
//! impacts, they are updated and the solution is refined.
//!
//! The friction force is limited by the normal force found at the previous pass, which keeps the
//! problem convex without the gap that would otherwise appear between sliding surfaces.
//!
//! Units: millimeters, grams, seconds.

// Explicit indices are clearer in linear algebra.
#![allow(clippy::needless_range_loop)]

use glam::{DMat3, DVec3};

pub const FIXED: u32 = u32::MAX;

const MAX_ITERATIONS: usize = 40;
/// How many times the loads and the friction limits may be updated.
const MAX_PASSES: usize = 4;
/// Same if only the friction is wrong. The errors are taken into account at the next step.
const FRICTION_PASSES: usize = 2;
/// If the speeds have changed during a pass by less than this fraction of the acceptable error, it was the last one.
const STEADY: f64 = 1.0;
/// See `Solver::reserves`; relative to the body that has changed its speed the most.
const SPARE_REACH: f64 = 0.02;
/// The parts of the previous impulse of a contact that are expected again. The one along the normal lags behind the
/// displacement that causes it, so round parts would swing on their contacts forever if it was much larger. The bodies
/// would creep without the one of the friction, which lags too, but the rolling resistance is stronger than that, see
/// `RESISTANCE`. If either was one, the parts that are wedged between others because of the errors of the meshes would be
/// pressed harder and harder.
const NORMAL_MEMORY: f64 = 0.5;
const FRICTION_MEMORY: f64 = 0.95;
/// If the part of the error of a contact that remains after a pass is larger than this, its stiffness is increased.
const SLOW_PROGRESS: f64 = 0.1;
const STIFFENING: f64 = 30.0;
/// Errors of the largest friction of a contact that are not worth another pass: relative to it, and the effect on the speed
/// of the lighter of the bodies, mm/s.
const FRICTION_ERROR: f64 = 0.03;
const FRICTION_VIOLATION: f64 = 0.3;
/// Acceptable slope at the end of a step relative to the initial one.
const LINE_TOLERANCE: f64 = 0.05;
/// Acceptable error of the speeds, mm/s.
const TOLERANCE: f64 = 1.0e-3;
/// The same relative to the largest speed if there are more bodies than `MANY_BODIES`.
const RELATIVE_TOLERANCE: f64 = 1.0e-3;
const MANY_BODIES: usize = 100;

/// A free body in the world frame.
#[derive(Copy, Clone, Debug)]
pub struct Free {
    pub mass: f64,
    pub inertia: DMat3,
    /// Velocities that the body would have without the constraints; replaced with the solution.
    pub velocity: DVec3,
    pub spin: DVec3,
}

/// The contact acts on the second body along the normal and on the first one against it.
/// Bodies are given by their indices or `FIXED`.
#[derive(Copy, Clone, Debug)]
pub struct Contact {
    pub bodies: [u32; 2],
    /// Position relative to the centers of mass.
    pub arms: [DVec3; 2],
    pub normal: DVec3,
    /// Separation speed that the contact maintains by pushing.
    pub speed: f64,
    pub friction: f64,
    /// Impulse per unit of speed error, both along the normal and across it.
    pub stiffness: f64,
    /// The entire impulse acting on the second body, including friction. The input is what it is expected to be,
    /// and the output is the actual one.
    pub impulse: DVec3,
}

/// A scalar bilateral constraint: `linear . (v2 - v1) + angular2 . w2 - angular1 . w1 = speed`.
#[derive(Copy, Clone, Debug)]
pub struct Row {
    pub bodies: [u32; 2],
    pub linear: DVec3,
    pub angular: [DVec3; 2],
    pub speed: f64,
    /// Impulse per unit of speed error, and its limit.
    pub stiffness: f64,
    pub limit: f64,
}

#[derive(Copy, Clone, Debug, Default)]
pub struct Stats {
    pub iterations: u32,
    pub converged: bool,
}

type V6 = [DVec3; 2];
/// Column-major 6x6 block.
type M6 = [[f64; 6]; 6];
#[cfg(test)]
const ZERO6: V6 = [DVec3::ZERO; 2];

/// What a contact is expected to do.
#[derive(Copy, Clone, Debug, Default)]
struct Load {
    /// Impulses along the normal and across it.
    normal: f64,
    tangent: DVec3,
    /// Largest friction impulse.
    limit: f64,
    /// Speed error that has not been eliminated yet.
    error: f64,
    /// Zero if the curvature of the friction has to be overestimated such that the solution is not overshot; one if it is
    /// exact. The former is known as iteratively reweighted least squares.
    exact: f64,
}

/// Impulses that a contact would have if it was not limited by anything, at the current velocities and their derivatives
/// along the search direction.
#[derive(Copy, Clone, Debug)]
struct Probe {
    contact: u32,
    normal: f64,
    normal_rate: f64,
    tangent: DVec3,
    tangent_rate: DVec3,
    limit: f64,
    compliance: f64,
}

/// The part of the Hessian that is due to a contact.
#[derive(Copy, Clone, Debug, Default, PartialEq)]
struct Curvature {
    /// Along the normal, and across it except for the given direction, where it is multiplied by `1 - exact`.
    normal: f64,
    tangent: f64,
    direction: DVec3,
    exact: f64,
}

impl Curvature {
    fn matrix(&self, normal: DVec3) -> DMat3 {
        let nn = outer(normal, normal);
        let slip = outer(self.direction, self.direction) * self.exact;
        nn * self.normal + (DMat3::IDENTITY - nn - slip) * self.tangent
    }

    /// Whether it is worth updating the Hessian. The convergence is hardly affected by small errors.
    fn is_close(&self, other: &Self) -> bool {
        self.normal == other.normal
            && self.exact == other.exact
            && (self.tangent - other.tangent).abs() <= 0.03 * self.tangent
            && self.direction.distance_squared(other.direction) < 1.0e-3
    }
}

#[derive(Default)]
pub struct Solver {
    matrix: BlockMatrix,
    velocities: Vec<V6>,
    free: Vec<V6>,
    gradient: Vec<V6>,
    delta: Vec<V6>,
    loads: Vec<Load>,
    /// What the matrix contains for every contact, and for every row.
    curvatures: Vec<Curvature>,
    row_curvatures: Vec<f64>,
    /// The bodies of every contact, where the fixed ones have the index that follows the last one.
    ends: Vec<[u32; 2]>,
    /// Where the contact belongs in the matrix, see `BlockMatrix::find`.
    places: Vec<(u32, bool)>,
    /// How much the speed of any contact point of every body may have changed so far.
    changes: Vec<f64>,
    /// A contact cannot come into play until the changes of the speeds of both of its bodies amount to this.
    margins: Vec<f64>,
    /// The contacts whose margins are less than the reserves of their bodies; the others do not have to be looked at until
    /// the changes of any of the bodies reach its reserve.
    near: Vec<u32>,
    reserves: Vec<f64>,
    /// The contacts that may be active.
    probes: Vec<Probe>,
    /// The largest distance from the center of mass to the contacts.
    arms: Vec<f64>,
}

impl Solver {
    /// `violation` is the speed error of the contacts that is worth updating the loads. The contacts may become as stiff
    /// as given by `max_stiffness`.
    pub fn solve(
        &mut self,
        bodies: &mut [Free],
        contacts: &mut [Contact],
        rows: &[Row],
        violation: f64,
        max_stiffness: f64,
        guess: &[[DVec3; 2]],
    ) -> Stats {
        self.free.clear();
        self.free.extend(bodies.iter().map(|b| [b.velocity, b.spin]));
        self.velocities.clear();
        self.velocities.extend(guess);
        let links = contacts.iter().map(|c| c.bodies).chain(rows.iter().map(|r| r.bodies));
        self.matrix.analyze(bodies.len(), links.filter(|b| b[0] != FIXED && b[1] != FIXED));
        self.changes.clear();
        self.changes.resize(bodies.len() + 1, 0.0);
        self.arms.clear();
        self.arms.resize(bodies.len(), 0.0);
        self.loads.clear();
        self.ends.clear();
        self.places.clear();
        self.margins.clear();
        self.margins.resize(contacts.len(), 0.0);
        self.near.clear();
        self.near.extend(0..contacts.len() as u32);
        self.row_curvatures.clear();
        self.row_curvatures.resize(rows.len(), 0.0);
        let mut last = ([FIXED; 2], (0, false));
        for c in contacts.iter() {
            for (body, arm) in c.bodies.iter().zip(&c.arms).filter(|(b, _)| **b != FIXED) {
                let longest = &mut self.arms[*body as usize];
                *longest = longest.max(arm.length_squared());
            }
            let normal = c.impulse.dot(c.normal).max(0.0);
            let limit = c.friction * normal;
            let tangent = (c.impulse - c.normal * c.impulse.dot(c.normal)) * FRICTION_MEMORY;
            let (normal, tangent) = (normal * NORMAL_MEMORY, tangent.clamp_length_max(limit));
            let error = c.speed - relative(&self.velocities, c).dot(c.normal);
            self.loads.push(Load { normal, tangent, limit, error, exact: 1.0 });
            self.ends.push(c.bodies.map(|b| b.min(bodies.len() as u32)));
            if c.bodies != last.0 {
                last = (c.bodies, self.matrix.find(c.bodies));
            }
            self.places.push(last.1);
        }
        self.arms.iter_mut().for_each(|a| *a = a.sqrt());
        self.reset(bodies);

        let mut stats = Stats::default();
        for pass in 1..=MAX_PASSES {
            let before = if pass > 1 { self.velocities.clone() } else { vec![] };
            stats.converged = self.minimize(bodies, contacts, rows, &mut stats.iterations);
            contacts.iter_mut().for_each(|c| c.impulse = DVec3::ZERO);
            for &i in &self.near {
                let c = &mut contacts[i as usize];
                c.impulse = response(c, &self.loads[i as usize], relative(&self.velocities, c));
            }
            // How much the loads have been affecting the speeds of the contact points.
            let change = |(((v, old), arm), _): (((&V6, &V6), &f64), &Free)| {
                (v[0] - old[0]).length() + (v[1] - old[1]).length() * arm
            };
            let changes = self.velocities.iter().zip(&before).zip(&self.arms).zip(bodies.iter()).map(change);
            let is_steady = pass > 1 && changes.fold(0.0, f64::max) < STEADY * violation;
            if pass == MAX_PASSES || is_steady {
                break;
            }
            let (is_violated, is_slipping) = self.update(bodies, contacts, violation, max_stiffness);
            if !is_violated && !(is_slipping && pass < FRICTION_PASSES) {
                break;
            }
        }
        for (b, v) in bodies.iter_mut().zip(&self.velocities) {
            [b.velocity, b.spin] = *v;
        }
        stats
    }

    /// Updates the loads and the friction limits given the impulses. Tells whether the bodies penetrate each other because
    /// the loads were wrong, and whether the friction was.
    fn update(
        &mut self,
        bodies: &[Free],
        contacts: &mut [Contact],
        violation: f64,
        max_stiffness: f64,
    ) -> (bool, bool) {
        let (mut is_violated, mut is_slipping) = (false, false);
        for &i in &self.near {
            let (c, load) = (&mut contacts[i as usize], &mut self.loads[i as usize]);
            let normal = c.impulse.dot(c.normal).max(0.0);
            let error = (normal - load.normal) / c.stiffness;
            if error > violation {
                is_violated = true;
                load.normal = normal;
                // What it has to stop is much heavier than it seemed.
                if error > SLOW_PROGRESS * load.error {
                    c.stiffness = (c.stiffness * STIFFENING).min(max_stiffness.max(c.stiffness));
                }
                load.error = error;
            }
            let limit = c.friction * normal;
            let change = (limit - load.limit).abs();
            let mass = |b: u32| bodies.get(b as usize).map_or(f64::INFINITY, |b| b.mass);
            let mass = mass(c.bodies[0]).min(mass(c.bodies[1]));
            is_slipping |=
                change > FRICTION_ERROR * limit.max(load.limit) && change > FRICTION_VIOLATION * mass;
            load.limit = limit;
            load.tangent = (c.impulse - c.normal * c.impulse.dot(c.normal)).clamp_length_max(limit);
            self.margins[i as usize] = 0.0;
        }
        (is_violated, is_slipping)
    }

    fn minimize(
        &mut self,
        bodies: &[Free],
        contacts: &[Contact],
        rows: &[Row],
        iterations: &mut u32,
    ) -> bool {
        let fastest = speed(bodies, &self.velocities, |_, v| *v);
        let tolerance =
            if bodies.len() > MANY_BODIES { TOLERANCE + RELATIVE_TOLERANCE * fastest } else { TOLERANCE };
        // The list of the near contacts may be too long.
        self.reserves.clear();
        self.reserves.resize(bodies.len() + 1, 0.0);
        for _ in 0..MAX_ITERATIONS {
            self.assemble(bodies, contacts, rows);
            // This is an upper bound on the error because the constraints can only make it smaller.
            let error = speed(bodies, &self.gradient, |b, g| [g[0] / b.mass, g[1] * 3.0 / trace(&b.inertia)]);
            if error <= tolerance {
                return true;
            }
            *iterations += 1;
            self.delta.clear();
            self.delta.extend(self.gradient.iter().map(|g| [-g[0], -g[1]]));
            // Extreme stiffness and mass ratios may exhaust the precision. A slightly exaggerated diagonal
            // makes the step shorter but not wrong.
            let mut boost = 0.0;
            while !self.matrix.factorize(boost) {
                if boost == 0.0 {
                    // Get rid of the accumulated rounding errors.
                    self.reset(bodies);
                    self.assemble(bodies, contacts, rows);
                }
                boost = if boost == 0.0 { 1.0e-12 } else { boost * 100.0 };
                if boost > 1.0 {
                    return false;
                }
            }
            self.matrix.solve(&mut self.delta);
            let step = self.line_search(bodies, contacts, rows);
            for (i, (v, d)) in self.velocities.iter_mut().zip(&self.delta).enumerate() {
                v[0] += d[0] * step;
                v[1] += d[1] * step;
                self.changes[i] += (d[0].length() + d[1].length() * self.arms[i]) * step;
            }
            if speed(bodies, &self.delta, |_, d| *d) <= tolerance {
                return true;
            }
            if step == 0.0 {
                return false; // No further progress is possible at this precision.
            }
        }
        false
    }

    /// Makes the Hessian of the kinetic energy only.
    fn reset(&mut self, bodies: &[Free]) {
        self.matrix.clear();
        self.curvatures.clear();
        self.curvatures.resize(self.margins.len(), Curvature::default());
        self.row_curvatures.fill(0.0);
        for (i, b) in bodies.iter().enumerate() {
            let m = self.matrix.diagonal(i);
            for c in 0..3 {
                m[c][c] += b.mass;
                add_column(&mut m[c + 3], DVec3::ZERO, b.inertia.col(c));
            }
        }
    }

    /// Computes the gradient of the cost at the current velocities, and updates the Hessian.
    fn assemble(&mut self, bodies: &[Free], contacts: &[Contact], rows: &[Row]) {
        self.gradient.clear();
        for (i, b) in bodies.iter().enumerate() {
            let (v, free) = (self.velocities[i], self.free[i]);
            self.gradient.push([(v[0] - free[0]) * b.mass, b.inertia * (v[1] - free[1])]);
        }
        self.probes.clear();
        for &i in &self.near {
            let i = i as usize;
            let (ends, margin) = (&self.ends[i], &mut self.margins[i]);
            let changed = self.changes[ends[0] as usize] + self.changes[ends[1] as usize];
            if changed < *margin {
                continue;
            }
            let (c, load) = (&contacts[i], &self.loads[i]);
            let u = relative(&self.velocities, c);
            let un = u.dot(c.normal);
            let normal = load.normal + c.stiffness * (c.speed - un);
            let mut curvature = Curvature::default();
            if normal <= 0.0 && load.limit <= 0.0 {
                *margin = changed - normal / c.stiffness;
            } else {
                let mut force = DVec3::ZERO;
                if normal > 0.0 {
                    force += c.normal * normal;
                    curvature.normal = c.stiffness;
                }
                let tangent = load.tangent - (u - c.normal * un) * c.stiffness;
                if load.limit > 0.0 {
                    let length = tangent.length();
                    if length <= load.limit {
                        force += tangent;
                        curvature.tangent = c.stiffness;
                    } else {
                        curvature.direction = tangent / length;
                        curvature.tangent = c.stiffness * load.limit / length;
                        curvature.exact = load.exact;
                        force += curvature.direction * load.limit;
                    }
                }
                self.probes.push(Probe {
                    contact: i as u32,
                    normal,
                    normal_rate: 0.0,
                    tangent,
                    tangent_rate: DVec3::ZERO,
                    limit: load.limit,
                    compliance: 1.0 / c.stiffness,
                });
                for (k, sign) in [(0, 1.0), (1, -1.0)] {
                    if let Some(g) = self.gradient.get_mut(c.bodies[k] as usize) {
                        g[0] += force * sign;
                        g[1] += c.arms[k].cross(force) * sign;
                    }
                }
            }
            let old = &mut self.curvatures[i];
            if !curvature.is_close(old) {
                let g = curvature.matrix(c.normal) - old.matrix(c.normal);
                self.matrix.add(c, self.places[i], &g);
                *old = curvature;
            }
        }
        for (r, old) in rows.iter().zip(&mut self.row_curvatures) {
            let (force, g) = row_response(r, row_speed(&self.velocities, r));
            let jacobian = [[-r.linear, -r.angular[0]], [r.linear, r.angular[1]]];
            for (body, j) in r.bodies.iter().zip(&jacobian) {
                if *body != FIXED {
                    self.gradient[*body as usize][0] -= j[0] * force;
                    self.gradient[*body as usize][1] -= j[1] * force;
                    if g != *old {
                        add_outer(self.matrix.diagonal(*body as usize), j, j, g - *old);
                    }
                }
            }
            if r.bodies[0] != FIXED && r.bodies[1] != FIXED && g != *old {
                let (at, transposed) = self.matrix.find(r.bodies);
                let [a, b] = if transposed { [1, 0] } else { [0, 1] };
                add_outer(&mut self.matrix.blocks[at as usize], &jacobian[a], &jacobian[b], g - *old);
            }
            *old = g;
        }
    }

    /// Finds the minimum of the cost along the search direction.
    fn line_search(&mut self, bodies: &[Free], contacts: &[Contact], rows: &[Row]) -> f64 {
        // The first and the second derivatives of the kinetic term are linear and constant.
        let (mut m0, mut m1) = (0.0, 0.0);
        for (i, b) in bodies.iter().enumerate() {
            let (v, free, d) = (self.velocities[i], self.free[i], self.delta[i]);
            m0 += (v[0] - free[0]).dot(d[0]) * b.mass + (b.inertia * (v[1] - free[1])).dot(d[1]);
            m1 += d[0].length_squared() * b.mass + (b.inertia * d[1]).dot(d[1]);
        }
        for p in &mut self.probes {
            let c = &contacts[p.contact as usize];
            let du = relative(&self.delta, c);
            let dun = du.dot(c.normal);
            p.normal_rate = -c.stiffness * dun;
            p.tangent_rate = (du - c.normal * dun) * -c.stiffness;
            // If it slides now but is going to stop or to go backwards, the step is going to be too long.
            let next = p.tangent + p.tangent_rate;
            let square = p.tangent.length_squared();
            let reverses = square > p.limit * p.limit && next.dot(p.tangent) < p.limit * square.sqrt();
            let exact = &mut self.loads[p.contact as usize].exact;
            *exact = if reverses { 0.0 } else { (*exact + 0.5).min(1.0) };
        }
        // Some of the others may become active.
        let mut reach = self.changes.clone();
        for ((r, d), arm) in reach.iter_mut().zip(&self.delta).zip(&self.arms) {
            *r += d[0].length() + d[1].length() * arm;
        }
        if reach.iter().zip(&self.reserves).any(|(reach, reserve)| reach > reserve) {
            // Some spare room for all of them, so that this does not have to be done again soon.
            let spare = SPARE_REACH * reach.iter().copied().fold(0.0, f64::max);
            self.reserves.clear();
            self.reserves.extend(reach.iter().map(|r| 2.0 * r + spare));
            let reserves = &self.reserves;
            let is_near = |(ends, margin): (&[u32; 2], &f64)| {
                *margin < reserves[ends[0] as usize] + reserves[ends[1] as usize]
            };
            self.near.clear();
            self.near.extend(
                (0..).zip(self.ends.iter().zip(&self.margins)).filter(|(_, c)| is_near(*c)).map(|(i, _)| i),
            );
        }
        for &i in &self.near {
            let i = i as usize;
            let (ends, margin) = (&self.ends[i], &self.margins[i]);
            let change = |c: &[f64]| c[ends[0] as usize] + c[ends[1] as usize];
            if change(&reach) < *margin || change(&self.changes) >= *margin {
                continue;
            }
            let c = &contacts[i];
            let normal =
                self.loads[i].normal + c.stiffness * (c.speed - relative(&self.velocities, c).dot(c.normal));
            let normal_rate = -c.stiffness * relative(&self.delta, c).dot(c.normal);
            if normal + normal_rate > 0.0 {
                self.probes.push(Probe {
                    contact: i as u32,
                    normal,
                    normal_rate,
                    tangent: DVec3::ZERO,
                    tangent_rate: DVec3::ZERO,
                    limit: 0.0,
                    compliance: 1.0 / c.stiffness,
                });
            }
        }
        let rows: Vec<_> =
            rows.iter().map(|r| (r, row_speed(&self.velocities, r), row_speed(&self.delta, r))).collect();
        let derivatives = |t: f64| {
            let (mut first, mut second) = (m0 + m1 * t, m1);
            for p in &self.probes {
                let normal = p.normal + p.normal_rate * t;
                if normal > 0.0 {
                    first += normal * p.normal_rate * p.compliance;
                    second += p.normal_rate * p.normal_rate * p.compliance;
                }
                if p.limit > 0.0 {
                    let tangent = p.tangent + p.tangent_rate * t;
                    let square = tangent.length_squared();
                    let along = tangent.dot(p.tangent_rate) * p.compliance;
                    let rate = p.tangent_rate.length_squared() * p.compliance;
                    if square <= p.limit * p.limit {
                        first += along;
                        second += rate;
                    } else {
                        let scale = p.limit / square.sqrt();
                        first += along * scale;
                        second += (rate - along * along / (square * p.compliance)) * scale;
                    }
                }
            }
            for (r, u, du) in &rows {
                let (force, g) = row_response(r, u + du * t);
                first -= force * du;
                second += g * du * du;
            }
            (first, second)
        };
        minimize_along(derivatives)
    }
}

/// Largest speed of the bodies given a function that converts the values to velocities.
fn speed(bodies: &[Free], values: &[V6], velocity: impl Fn(&Free, &V6) -> V6) -> f64 {
    bodies
        .iter()
        .zip(values)
        .map(|(b, x)| {
            let v = velocity(b, x);
            let gyration = (trace(&b.inertia) / b.mass).sqrt();
            v[0].length() + v[1].length() * gyration
        })
        .fold(0.0, f64::max)
}

/// Minimizes the sum of squares of a function of six variables by the Levenberg-Marquardt method, starting
/// from zero. The variables are supposed to be of the order of one.
pub fn least_squares(f: impl Fn(&V6) -> Vec<DVec3>) -> V6 {
    const STEP: f64 = 1.0e-6;
    let cost = |r: &[DVec3]| r.iter().map(|x| x.length_squared()).sum::<f64>();
    let unit = |k: usize| {
        let mut x = [DVec3::ZERO; 2];
        x[k / 3][k % 3] = 1.0;
        x
    };
    let combine = |a: &V6, b: &V6, scale: f64| [a[0] + b[0] * scale, a[1] + b[1] * scale];
    let mut x = [DVec3::ZERO; 2];
    let mut residual = f(&x);
    let mut damping = 1.0e-3;
    let mut matrix = BlockMatrix::default();
    matrix.analyze(1, std::iter::empty());
    for _ in 0..200 {
        let columns: Vec<Vec<DVec3>> = (0..6)
            .map(|k| {
                let moved = f(&combine(&x, &unit(k), STEP));
                moved.iter().zip(&residual).map(|(a, b)| (a - b) / STEP).collect()
            })
            .collect();
        let dot = |a: &[DVec3], b: &[DVec3]| a.iter().zip(b).map(|(a, b)| a.dot(*b)).sum::<f64>();
        matrix.clear();
        for (c, column) in columns.iter().enumerate() {
            for (r, row) in columns.iter().enumerate() {
                matrix.diagonal(0)[c][r] = dot(column, row) + if r == c { damping } else { 0.0 };
            }
        }
        let gradient: Vec<f64> = columns.iter().map(|c| -dot(c, &residual)).collect();
        let mut step = [[DVec3::from_slice(&gradient[..3]), DVec3::from_slice(&gradient[3..])]];
        if !matrix.factorize(0.0) {
            return x;
        }
        matrix.solve(&mut step);
        let next = combine(&x, &step[0], 1.0);
        let next_residual = f(&next);
        if cost(&next_residual) < cost(&residual) {
            (x, residual) = (next, next_residual);
            damping = (damping * 0.1).max(1.0e-12);
        } else {
            damping *= 10.0;
        }
        if step[0][0].length() + step[0][1].length() < 1.0e-12 || damping > 1.0e12 {
            break;
        }
    }
    x
}

/// Finds the minimum of a convex function between 0 and 1 given its first and second derivatives.
fn minimize_along(derivatives: impl Fn(f64) -> (f64, f64)) -> f64 {
    let (start, _) = derivatives(0.0);
    if start >= 0.0 {
        return 0.0;
    }
    let (mut lo, mut hi, mut t) = (0.0, 1.0, 1.0);
    for _ in 0..30 {
        let (first, second) = derivatives(t);
        if first.abs() <= LINE_TOLERANCE * start.abs() || (t == 1.0 && first <= 0.0) {
            break;
        }
        if first > 0.0 {
            hi = t
        } else {
            lo = t
        }
        t -= first / second;
        if !(t > lo && t < hi) {
            t = (lo + hi) * 0.5;
        }
    }
    t
}

fn trace(m: &DMat3) -> f64 {
    (m.x_axis.x + m.y_axis.y + m.z_axis.z).max(f64::MIN_POSITIVE)
}

pub fn cross_matrix(r: DVec3) -> DMat3 {
    DMat3::from_cols(DVec3::new(0.0, r.z, -r.y), DVec3::new(-r.z, 0.0, r.x), DVec3::new(r.y, -r.x, 0.0))
}

fn outer(a: DVec3, b: DVec3) -> DMat3 {
    DMat3::from_cols(a * b.x, a * b.y, a * b.z)
}

fn relative(velocities: &[V6], c: &Contact) -> DVec3 {
    let at = |k: usize| match c.bodies[k] {
        FIXED => DVec3::ZERO,
        i => velocities[i as usize][0] + velocities[i as usize][1].cross(c.arms[k]),
    };
    at(1) - at(0)
}

fn row_speed(velocities: &[V6], r: &Row) -> f64 {
    let at = |k: usize| match r.bodies[k] {
        FIXED => 0.0,
        i => velocities[i as usize][0].dot(r.linear) + velocities[i as usize][1].dot(r.angular[k]),
    };
    at(1) - at(0)
}

/// Impulse acting on the second body.
fn response(c: &Contact, load: &Load, u: DVec3) -> DVec3 {
    let un = u.dot(c.normal);
    let normal = load.normal + c.stiffness * (c.speed - un);
    let tangent = load.tangent - (u - c.normal * un) * c.stiffness;
    c.normal * normal.max(0.0) + tangent.clamp_length_max(load.limit)
}

fn row_response(r: &Row, u: f64) -> (f64, f64) {
    let force = (r.speed - u) * r.stiffness;
    if force.abs() > r.limit { (r.limit.copysign(force), 0.0) } else { (force, r.stiffness) }
}

fn add_column(column: &mut [f64; 6], a: DVec3, b: DVec3) {
    let addend = [a.x, a.y, a.z, b.x, b.y, b.z];
    column.iter_mut().zip(addend).for_each(|(x, y)| *x += y);
}

fn add_outer(m: &mut M6, a: &V6, b: &V6, scale: f64) {
    let flat = |v: &V6| [v[0].x, v[0].y, v[0].z, v[1].x, v[1].y, v[1].z];
    let (a, b) = (flat(a), flat(b));
    for c in 0..6 {
        for r in 0..6 {
            m[c][r] += a[r] * b[c] * scale;
        }
    }
}

/// Symmetric positive definite matrix of 6x6 blocks with a sparse lower triangle.
#[derive(Default)]
struct BlockMatrix {
    /// What the present structure has been made for.
    links: Vec<[u32; 2]>,
    /// Position of each body in the elimination order.
    position: Vec<u32>,
    /// The nonzero blocks below the diagonal are listed by column: the beginning of every column, and the row of
    /// every block; these are ascending.
    starts: Vec<u32>,
    rows: Vec<u32>,
    diagonals: Vec<M6>,
    blocks: Vec<M6>,
    /// The factorized matrix.
    factor: (Vec<M6>, Vec<M6>),
}

impl BlockMatrix {
    /// Chooses the elimination order (minimum degree) and finds the fill-in.
    fn analyze(&mut self, n: usize, links: impl Iterator<Item = [u32; 2]>) {
        let mut links: Vec<[u32; 2]> = links.collect();
        links.dedup();
        if self.position.len() == n && self.links == links {
            return;
        }
        let mut neighbors: Vec<Vec<u32>> = vec![vec![]; n];
        let insert = |list: &mut Vec<u32>, x: u32| {
            if let Err(i) = list.binary_search(&x) {
                list.insert(i, x);
            }
        };
        for &[a, b] in &links {
            insert(&mut neighbors[a as usize], b);
            insert(&mut neighbors[b as usize], a);
        }
        self.links = links;
        self.position.clear();
        self.position.resize(n, u32::MAX);
        let mut queue: std::collections::BTreeSet<(usize, u32)> =
            neighbors.iter().zip(0..).map(|(l, i)| (l.len(), i)).collect();
        let mut structure = vec![];
        while let Some((_, k)) = queue.pop_first() {
            self.position[k as usize] = structure.len() as u32;
            let list = std::mem::take(&mut neighbors[k as usize]);
            for (i, &a) in list.iter().enumerate() {
                let others = &mut neighbors[a as usize];
                queue.remove(&(others.len(), a));
                if let Ok(at) = others.binary_search(&k) {
                    others.remove(at);
                }
                for &b in list[..i].iter().chain(&list[i + 1..]) {
                    insert(others, b);
                }
                queue.insert((others.len(), a));
            }
            structure.push(list);
        }
        self.starts.clear();
        self.starts.push(0);
        self.rows.clear();
        for list in structure {
            let start = self.rows.len();
            self.rows.extend(list.into_iter().map(|b| self.position[b as usize]));
            self.rows[start..].sort_unstable();
            self.starts.push(self.rows.len() as u32);
        }
    }

    fn clear(&mut self) {
        const ZERO: M6 = [[0.0; 6]; 6];
        self.diagonals.clear();
        self.diagonals.resize(self.position.len(), ZERO);
        self.blocks.clear();
        self.blocks.resize(self.rows.len(), ZERO);
    }

    fn column(&self, k: usize) -> std::ops::Range<usize> {
        self.starts[k] as usize..self.starts[k + 1] as usize
    }

    fn diagonal(&mut self, body: usize) -> &mut M6 {
        &mut self.diagonals[self.position[body] as usize]
    }

    /// Index of the block at the row of the first body and the column of the second one, or of its transpose if
    /// the flag is set because only the lower triangle is stored.
    fn find(&self, [a, b]: [u32; 2]) -> (u32, bool) {
        if a == FIXED || b == FIXED {
            return (0, false);
        }
        let (pa, pb) = (self.position[a as usize], self.position[b as usize]);
        let (row, col, transposed) = if pa > pb { (pa, pb, false) } else { (pb, pa, true) };
        let column = self.column(col as usize);
        let at = self.rows[column.clone()].binary_search(&row).expect("the link was not analyzed");
        ((column.start + at) as u32, transposed)
    }

    /// Adds a contact given the derivative of its impulse with respect to the velocity.
    fn add(&mut self, c: &Contact, (at, transposed): (u32, bool), g: &DMat3) {
        // The Jacobian of a body is [I, -S] with S being the cross product matrix of the arm, and G is symmetric.
        let cross =
            |r: DVec3, m: &DMat3| DMat3::from_cols(r.cross(m.x_axis), r.cross(m.y_axis), r.cross(m.z_axis));
        let sg = c.arms.map(|r| cross(r, g));
        for k in 0..2 {
            if c.bodies[k] != FIXED {
                let sgs = cross(c.arms[k], &sg[k].transpose());
                // Only the lower triangle is needed.
                let m = self.diagonal(c.bodies[k] as usize);
                for c in 0..3 {
                    add_column(&mut m[c], g.col(c), sg[k].col(c));
                    add_column(&mut m[c + 3], DVec3::ZERO, sgs.col(c));
                }
            }
        }
        if c.bodies[0] != FIXED && c.bodies[1] != FIXED {
            let m = &mut self.blocks[at as usize];
            // This is the product of S0, G, and the transpose of S1.
            let sgs = cross(c.arms[1], &sg[0].transpose());
            let (below, right, corner) = if transposed {
                (&sg[1], sg[0].transpose(), sgs)
            } else {
                (&sg[0], sg[1].transpose(), sgs.transpose())
            };
            for c in 0..3 {
                add_column(&mut m[c], -g.col(c), -below.col(c));
                add_column(&mut m[c + 3], -right.col(c), -corner.col(c));
            }
        }
    }

    /// The diagonal is increased by the given fraction. Returns false if the matrix is not positive
    /// definite within the available precision.
    fn factorize(&mut self, boost: f64) -> bool {
        let (diagonals, blocks) = &mut self.factor;
        diagonals.clone_from(&self.diagonals);
        blocks.clone_from(&self.blocks);
        for k in 0..diagonals.len() {
            for c in 0..6 {
                diagonals[k][c][c] *= 1.0 + boost;
            }
            if !cholesky(&mut diagonals[k]) {
                return false;
            }
            let own = self.starts[k] as usize..self.starts[k + 1] as usize;
            let (column, later) = blocks[own.start..].split_at_mut(own.len());
            for b in column.iter_mut() {
                divide(b, &diagonals[k]);
            }
            let rows = &self.rows[own.clone()];
            for (j, &row_j) in rows.iter().enumerate() {
                subtract_product(&mut diagonals[row_j as usize], &column[j], &column[j]);
                // The rows of this column are a subset of the rows of the later one.
                let mut at = self.starts[row_j as usize] as usize;
                for (i, &row_i) in rows.iter().enumerate().skip(j + 1) {
                    while self.rows[at] != row_i {
                        at += 1;
                    }
                    subtract_product(&mut later[at - own.end], &column[i], &column[j]);
                }
            }
        }
        true
    }

    fn solve(&self, x: &mut [V6]) {
        let (diagonals, blocks) = &self.factor;
        let n = diagonals.len();
        let mut y = vec![[0.0; 6]; n];
        for (b, &p) in x.iter().zip(&self.position) {
            y[p as usize] = [b[0].x, b[0].y, b[0].z, b[1].x, b[1].y, b[1].z];
        }
        for k in 0..n {
            let l = &diagonals[k];
            for c in 0..6 {
                y[k][c] /= l[c][c];
                for r in c + 1..6 {
                    y[k][r] -= l[c][r] * y[k][c];
                }
            }
            let own = self.column(k);
            let x = y[k];
            for (b, &row) in blocks[own.clone()].iter().zip(&self.rows[own]) {
                let y = &mut y[row as usize];
                for c in 0..6 {
                    for r in 0..6 {
                        y[r] -= b[c][r] * x[c];
                    }
                }
            }
        }
        for k in (0..n).rev() {
            let own = self.column(k);
            let mut x = y[k];
            for (b, &row) in blocks[own.clone()].iter().zip(&self.rows[own]) {
                let y = &y[row as usize];
                for c in 0..6 {
                    for r in 0..6 {
                        x[c] -= b[c][r] * y[r];
                    }
                }
            }
            let l = &diagonals[k];
            for c in (0..6).rev() {
                for r in c + 1..6 {
                    x[c] -= l[c][r] * x[r];
                }
                x[c] /= l[c][c];
            }
            y[k] = x;
        }
        for (b, &p) in x.iter_mut().zip(&self.position) {
            let y = &y[p as usize];
            *b = [DVec3::from_slice(&y[..3]), DVec3::from_slice(&y[3..])];
        }
    }
}

/// In-place Cholesky factorization of the lower triangle.
fn cholesky(m: &mut M6) -> bool {
    for c in 0..6 {
        for k in 0..c {
            for r in c..6 {
                m[c][r] -= m[k][r] * m[k][c];
            }
        }
        if m[c][c].is_nan() || m[c][c] <= 0.0 {
            return false;
        }
        let d = m[c][c].sqrt();
        for r in c..6 {
            m[c][r] /= d;
        }
    }
    true
}

/// `b = b * inverse(transpose(l))`
fn divide(b: &mut M6, l: &M6) {
    for c in 0..6 {
        for k in 0..c {
            for r in 0..6 {
                b[c][r] -= b[k][r] * l[k][c];
            }
        }
        for r in 0..6 {
            b[c][r] /= l[c][c];
        }
    }
}

/// `m -= a * transpose(b)`
#[inline]
fn subtract_product(m: &mut M6, a: &M6, b: &M6) {
    for c in 0..6 {
        for k in 0..6 {
            let s = b[k][c];
            for r in 0..6 {
                m[c][r] -= a[k][r] * s;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn body(mass: f64) -> Free {
        let inertia = DMat3::from_diagonal(DVec3::new(1.0, 2.0, 3.0) * mass);
        Free { mass, inertia, velocity: DVec3::ZERO, spin: DVec3::ZERO }
    }

    /// Solves a random sparse system and checks the residual against a dense product.
    #[test]
    fn factorization() {
        let n = 12;
        let mut seed = 1_u64;
        let mut random = || {
            seed = seed.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            (seed >> 33) as f64 / (1_u64 << 31) as f64 - 0.5
        };
        let links: Vec<[u32; 2]> = (1..n as u32).map(|i| [i / 3, i]).chain([[2, 11], [5, 7]]).collect();
        let mut m = BlockMatrix::default();
        m.analyze(n, links.iter().copied());
        m.clear();
        let mut dense = vec![vec![0.0; n * 6]; n * 6];
        for i in 0..n {
            for c in 0..6 {
                m.diagonal(i)[c][c] += 10.0;
                dense[i * 6 + c][i * 6 + c] += 10.0;
            }
        }
        for [a, b] in links {
            let v = || DVec3::ZERO;
            let mut j = [[v(); 2]; 2];
            j.iter_mut().flatten().for_each(|x| *x = DVec3::new(random(), random(), random()) * 3.0);
            let (a, b) = (a as usize, b as usize);
            add_outer(m.diagonal(a), &j[0], &j[0], 1.0);
            add_outer(m.diagonal(b), &j[1], &j[1], 1.0);
            let (at, transposed) = m.find([a as u32, b as u32]);
            let [j0, j1] = if transposed { [&j[1], &j[0]] } else { [&j[0], &j[1]] };
            add_outer(&mut m.blocks[at as usize], j0, j1, 1.0);
            let flat: Vec<(usize, f64)> = [a, b]
                .iter()
                .zip(&j)
                .flat_map(|(&i, j)| {
                    let xs = [j[0].to_array(), j[1].to_array()].concat();
                    xs.into_iter().enumerate().map(move |(k, x)| (i * 6 + k, x))
                })
                .collect();
            for &(r, x) in &flat {
                for &(c, y) in &flat {
                    dense[r][c] += x * y;
                }
            }
        }
        let rhs: Vec<V6> =
            (0..n).map(|_| [(); 2].map(|_| DVec3::new(random(), random(), random()))).collect();
        let mut x = rhs.clone();
        assert!(m.factorize(0.0));
        m.solve(&mut x);
        let flat = |v: &[V6]| v.iter().flatten().flat_map(|x| x.to_array()).collect::<Vec<_>>();
        let (x, rhs) = (flat(&x), flat(&rhs));
        for (row, b) in dense.iter().zip(rhs) {
            let product: f64 = row.iter().zip(&x).map(|(a, x)| a * x).sum();
            assert!((product - b).abs() < 1.0e-9);
        }
    }

    /// The derivatives used by Newton's method agree with finite differences.
    #[test]
    fn derivatives() {
        let c = Contact {
            bodies: [FIXED, 0],
            arms: [DVec3::ZERO; 2],
            normal: DVec3::new(0.6, 0.0, 0.8),
            speed: 1.0,
            friction: 0.3,
            stiffness: 100.0,
            impulse: DVec3::ZERO,
        };
        let load = Load { normal: 5.0, tangent: DVec3::new(0.0, 0.5, 0.0), limit: 1.5, ..Default::default() };
        for u in [DVec3::new(1.0, 2.0, -3.0), DVec3::new(0.004, 0.003, -0.002), DVec3::new(5.0, 1.0, 9.0)] {
            let mut solver = Solver::default();
            solver.solve(&mut [body(1.0)], &mut [c], &[], 1.0, 1.0, &[[u, DVec3::ZERO]]);
            (solver.velocities[0], solver.loads[0]) = ([u, DVec3::ZERO], Load { exact: 1.0, ..load });
            solver.margins[0] = 0.0;
            solver.assemble(&[body(1.0)], &[c], &[]);
            let g = solver.curvatures[0].matrix(c.normal);
            for axis in DVec3::AXES {
                let h = 1.0e-7;
                let f = |s: f64| response(&c, &load, u + axis * s);
                let numeric = (f(-h) - f(h)) / (2.0 * h);
                assert!((g * axis).distance(numeric) < 1.0e-3, "{u} {axis}");
            }
        }
    }

    /// A stack with an extreme mass ratio settles in a single step, although the stiffness is moderate.
    #[test]
    fn mass_ratio() {
        let g = DVec3::new(0.0, 0.0, -40.0);
        let mut bodies = [1.0, 1.0e6].map(body);
        bodies.iter_mut().for_each(|b| b.velocity = g);
        let contact = |bodies, x, y| Contact {
            bodies,
            arms: [DVec3::new(x, y, 1.0), DVec3::new(x, y, -1.0)],
            normal: DVec3::Z,
            speed: 0.0,
            friction: 0.3,
            stiffness: 1.0e5,
            impulse: DVec3::ZERO,
        };
        let corners = [(5.0, 5.0), (-5.0, 5.0), (5.0, -5.0), (-5.0, -5.0)];
        let mut contacts: Vec<_> =
            [[FIXED, 0], [0, 1]].iter().flat_map(|&b| corners.map(|(x, y)| contact(b, x, y))).collect();
        let stats = Solver::default().solve(&mut bodies, &mut contacts, &[], 0.01, 1.0e9, &[ZERO6; 2]);
        assert!(stats.converged && stats.iterations < 10, "{stats:?}");
        assert!(bodies.iter().all(|b| b.velocity.length() < 0.01), "{bodies:?}");
        let total: f64 = contacts[..4].iter().map(|c| c.impulse.z).sum();
        assert!((total / (40.0 * 1.000001e6) - 1.0).abs() < 1.0e-3);
    }
}
