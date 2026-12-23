//! Implicit time stepping of a group of interacting bodies.
//!
//! The velocities at the end of the step minimize a convex function: the kinetic energy of the
//! deviation from the free motion plus a penalty for every constraint. It is solved by Newton's method
//! with a sparse Cholesky factorization. Compared to the relaxation solvers used in games, the cost per
//! iteration is higher but a handful of iterations gives the exact answer regardless of the mass ratios
//! and of the length of the kinematic chains. This suits assemblies: a few parts with many contacts.
//!
//! If there are many bodies, each of them may limit the length of the common step. Whenever this happens, every body
//! is moved to its own minimum with the rest being fixed, which is cheap and makes the next step long.
//!
//! The friction force is limited by the normal force found at the previous pass, which keeps the
//! problem convex without the gap that would otherwise appear between sliding surfaces.
//!
//! Units: millimeters, grams, seconds.

// Explicit indices are clearer in linear algebra.
#![allow(clippy::needless_range_loop)]

use glam::{DMat3, DVec3};

pub const FIXED: u32 = u32::MAX;

/// Sliding slower than this is resisted in proportion to the speed, mm/s.
const STICTION_SPEED: f64 = 0.02;
const MAX_ITERATIONS: usize = 40;
const MAX_FRICTION_PASSES: usize = 4;
/// Acceptable error of the speeds, mm/s.
const TOLERANCE: f64 = 1.0e-3;
/// Acceptable violation of the constraints relative to the largest speed if there are many bodies.
const RELATIVE_TOLERANCE: f64 = 1.0e-3;
/// The methods that pay off for large piles only are used if there are more bodies than this.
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
    /// Separation speed below which the contact starts pushing.
    pub speed: f64,
    pub friction: f64,
    /// Normal impulse; the input is the initial guess for the friction limit.
    pub impulse: f64,
    /// The entire impulse acting on the second body, including friction. This is a result.
    pub total: DVec3,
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

#[derive(Default)]
pub struct Solver {
    matrix: BlockMatrix,
    velocities: Vec<V6>,
    free: Vec<V6>,
    gradient: Vec<V6>,
    delta: Vec<V6>,
    /// Contacts and rows of every body, the latter are numbered after the former.
    incident: Vec<Vec<u32>>,
    /// Hessian of a single body.
    local: BlockMatrix,
    /// The last minimization has been stopped before finding the exact solution.
    approximate: bool,
}

impl Solver {
    /// `stiffness` is the impulse per unit of speed error of the contacts, in grams.
    pub fn solve(
        &mut self,
        bodies: &mut [Free],
        contacts: &mut [Contact],
        rows: &[Row],
        stiffness: f64,
        guess: &[[DVec3; 2]],
    ) -> Stats {
        self.free.clear();
        self.free.extend(bodies.iter().map(|b| [b.velocity, b.spin]));
        self.velocities.clear();
        self.velocities.extend(guess);
        let links = contacts.iter().map(|c| c.bodies).chain(rows.iter().map(|r| r.bodies));
        self.matrix.analyze(bodies.len(), links.clone().filter(|b| b[0] != FIXED && b[1] != FIXED));
        self.incident.iter_mut().for_each(Vec::clear);
        self.incident.resize(bodies.len().max(self.incident.len()), vec![]);
        for (i, pair) in links.enumerate() {
            for body in pair.into_iter().filter(|b| *b != FIXED) {
                self.incident[body as usize].push(i as u32);
            }
        }

        let mut stats = Stats::default();
        let weight = bodies.iter().map(|b| b.mass).sum::<f64>();
        for _ in 0..MAX_FRICTION_PASSES {
            stats.converged = self.minimize(bodies, contacts, rows, stiffness, &mut stats.iterations);
            // Update the friction limits.
            let (mut change, mut total) = (0.0, 0.0);
            for c in contacts.iter_mut() {
                let new = stiffness * (c.speed - relative(&self.velocities, c).dot(c.normal)).max(0.0);
                change += (new - c.impulse).abs() * c.friction;
                total += new;
                c.impulse = new;
            }
            if change <= 0.01 * total + weight * 1.0e-6 {
                break;
            }
        }
        if self.approximate && bodies.len() > MANY_BODIES {
            // The light bodies may still be far from the solution.
            self.relax(bodies, contacts, rows, stiffness);
        }
        for c in contacts.iter_mut() {
            c.total = contact_response(c, relative(&self.velocities, c), stiffness, false).0;
        }
        for (b, v) in bodies.iter_mut().zip(&self.velocities) {
            [b.velocity, b.spin] = *v;
        }
        stats
    }

    fn minimize(
        &mut self,
        bodies: &[Free],
        contacts: &[Contact],
        rows: &[Row],
        stiffness: f64,
        iterations: &mut u32,
    ) -> bool {
        // Newton's method converges fast near the solution, but the friction may confuse it before that.
        let mut cautious = false;
        // A pile of parts of very different masses is not worth solving exactly while it is falling.
        let fastest = speed(bodies, &self.velocities, |_, v| *v);
        let negligible = if bodies.len() > MANY_BODIES {
            0.5 * stiffness * (TOLERANCE + RELATIVE_TOLERANCE * fastest).powi(2)
        } else {
            0.0
        };
        let mut idle = 0;
        self.approximate = false;
        for _ in 0..MAX_ITERATIONS {
            self.assemble(bodies, contacts, rows, stiffness, cautious);
            // This is an upper bound on the error because the constraints can only make it smaller.
            let error = speed(bodies, &self.gradient, |b, g| [g[0] / b.mass, g[1] * 3.0 / trace(&b.inertia)]);
            if error <= TOLERANCE {
                return true;
            }
            *iterations += 1;
            self.delta.clear();
            self.delta.extend(self.gradient.iter().map(|g| [-g[0], -g[1]]));
            // Extreme stiffness and mass ratios may exhaust the precision. A slightly exaggerated diagonal
            // makes the step shorter but not wrong.
            let mut boost = 0.0;
            while !self.matrix.factorize(boost) {
                boost = if boost == 0.0 { 1.0e-12 } else { boost * 100.0 };
                if boost > 1.0 {
                    return false;
                }
                self.assemble(bodies, contacts, rows, stiffness, cautious);
            }
            self.matrix.solve(&mut self.delta);
            let (step, slope) = self.line_search(bodies, contacts, rows, stiffness);
            idle = if step * slope < negligible { idle + 1 } else { 0 };
            for (v, d) in self.velocities.iter_mut().zip(&self.delta) {
                v[0] += d[0] * step;
                v[1] += d[1] * step;
            }
            if step < 0.5 && step > 0.0 && bodies.len() > MANY_BODIES {
                self.relax(bodies, contacts, rows, stiffness);
            }
            if step == 1.0 && speed(bodies, &self.delta, |_, d| *d) <= TOLERANCE {
                return true;
            }
            if step == 0.0 {
                return !cautious; // No further progress is possible at this precision.
            }
            if idle == 3 {
                self.approximate = true;
                return true;
            }
            cautious = step < 0.5;
        }
        self.approximate = true;
        false
    }

    /// Finds the minimum of the cost for every body on its own.
    fn relax(&mut self, bodies: &[Free], contacts: &[Contact], rows: &[Row], stiffness: f64) {
        /// The bodies that have more constraints are left alone, because everything else depends on them.
        const MAX_INCIDENT: usize = 300;
        const MAX_LOCAL_ITERATIONS: usize = 10;
        self.local.analyze(1, std::iter::empty());
        for (i, body) in bodies.iter().enumerate() {
            let incident = std::mem::take(&mut self.incident[i]);
            if incident.len() <= MAX_INCIDENT {
                let mut cautious = false;
                for _ in 0..MAX_LOCAL_ITERATIONS {
                    let step = self.relax_body(i, body, &incident, contacts, rows, stiffness, cautious);
                    match step {
                        Some(step) => cautious = step < 0.5,
                        None => break,
                    }
                }
            }
            self.incident[i] = incident;
        }
    }

    /// Makes a step of Newton's method for a single body. Returns its length unless it is the last one.
    #[allow(clippy::too_many_arguments)]
    fn relax_body(
        &mut self,
        i: usize,
        body: &Free,
        incident: &[u32],
        contacts: &[Contact],
        rows: &[Row],
        stiffness: f64,
        cautious: bool,
    ) -> Option<f64> {
        let (v, free) = (self.velocities[i], self.free[i]);
        let away = [v[0] - free[0], v[1] - free[1]];
        let mut gradient = [away[0] * body.mass, body.inertia * away[1]];
        self.local.clear();
        let linear = DMat3::from_diagonal(DVec3::splat(body.mass));
        add_block(self.local.diagonal(0), &linear, &DMat3::ZERO, &DMat3::ZERO, &body.inertia);
        let side = |bodies: &[u32; 2]| (bodies[0] != i as u32) as usize;
        for &k in incident {
            if let Some(c) = contacts.get(k as usize) {
                let (force, g) = contact_response(c, relative(&self.velocities, c), stiffness, cautious);
                let Some(g) = g else { continue };
                let k = side(&c.bodies);
                let sign = if k == 0 { 1.0 } else { -1.0 };
                gradient[0] += force * sign;
                gradient[1] += c.arms[k].cross(force) * sign;
                let s = cross_matrix(c.arms[k]);
                let sg = s * g;
                add_block(self.local.diagonal(0), &g, &-(g * s), &sg, &-(sg * s));
            } else {
                let r = &rows[k as usize - contacts.len()];
                let (force, g) = row_response(r, row_speed(&self.velocities, r));
                let k = side(&r.bodies);
                let sign = if k == 0 { -1.0 } else { 1.0 };
                let j = [r.linear * sign, r.angular[k] * sign];
                gradient[0] -= j[0] * force;
                gradient[1] -= j[1] * force;
                add_outer(self.local.diagonal(0), &j, &j, g);
            }
        }
        if !self.local.factorize(0.0) {
            return None;
        }
        let mut delta = [[-gradient[0], -gradient[1]]];
        self.local.solve(&mut delta);
        let [d] = delta;

        // Find the minimum along this direction.
        let m0 = (away[0] * body.mass).dot(d[0]) + (body.inertia * away[1]).dot(d[1]);
        let m1 = d[0].length_squared() * body.mass + (body.inertia * d[1]).dot(d[1]);
        let (step, _) = minimize_along(|t| {
            let (mut first, mut second) = (m0 + m1 * t, m1);
            for &k in incident {
                if let Some(c) = contacts.get(k as usize) {
                    let k = side(&c.bodies);
                    let du = (d[0] + d[1].cross(c.arms[k])) * if k == 0 { -1.0 } else { 1.0 };
                    let u = relative(&self.velocities, c) + du * t;
                    if let (force, Some(g)) = contact_response(c, u, stiffness, false) {
                        first -= force.dot(du);
                        second += (g * du).dot(du);
                    }
                } else {
                    let r = &rows[k as usize - contacts.len()];
                    let k = side(&r.bodies);
                    let du = (d[0].dot(r.linear) + d[1].dot(r.angular[k])) * if k == 0 { -1.0 } else { 1.0 };
                    let (force, g) = row_response(r, row_speed(&self.velocities, r) + du * t);
                    first -= force * du;
                    second += g * du * du;
                }
            }
            (first, second)
        });
        self.velocities[i][0] += d[0] * step;
        self.velocities[i][1] += d[1] * step;
        let change = (d[0].length() + d[1].length() * (trace(&body.inertia) / body.mass).sqrt()) * step;
        (change > TOLERANCE && step > 0.0).then_some(step)
    }

    /// Computes the gradient and the Hessian of the cost at the current velocities.
    /// The cautious mode overestimates the curvature of the friction such that the solution is not
    /// overshot. This is known as iteratively reweighted least squares.
    fn assemble(
        &mut self,
        bodies: &[Free],
        contacts: &[Contact],
        rows: &[Row],
        stiffness: f64,
        cautious: bool,
    ) {
        self.matrix.clear();
        self.gradient.clear();
        for (i, b) in bodies.iter().enumerate() {
            let (v, free) = (self.velocities[i], self.free[i]);
            self.gradient.push([(v[0] - free[0]) * b.mass, b.inertia * (v[1] - free[1])]);
            let linear = DMat3::from_diagonal(DVec3::splat(b.mass));
            add_block(self.matrix.diagonal(i), &linear, &DMat3::ZERO, &DMat3::ZERO, &b.inertia);
        }
        for c in contacts {
            let (force, g) = contact_response(c, relative(&self.velocities, c), stiffness, cautious);
            let Some(g) = g else { continue };
            // The Jacobian of a body is [I, -S] with S being the cross product matrix of the arm.
            let s = c.arms.map(cross_matrix);
            for (k, sign) in [(0, 1.0), (1, -1.0)] {
                if c.bodies[k] == FIXED {
                    continue;
                }
                let i = c.bodies[k] as usize;
                self.gradient[i][0] += force * sign;
                self.gradient[i][1] += c.arms[k].cross(force) * sign;
                let sg = s[k] * g;
                add_block(self.matrix.diagonal(i), &g, &-(g * s[k]), &sg, &-(sg * s[k]));
            }
            if c.bodies[0] != FIXED && c.bodies[1] != FIXED {
                let sg = s[0] * g;
                let (block, transposed) = self.matrix.block(c.bodies[0] as usize, c.bodies[1] as usize);
                if transposed {
                    let gs = g * s[1];
                    let sgs = sg * s[1];
                    add_block(block, &-g, &-sg.transpose(), &gs.transpose(), &sgs.transpose());
                } else {
                    add_block(block, &-g, &(g * s[1]), &-sg, &(sg * s[1]));
                }
            }
        }
        for r in rows {
            let (force, g) = row_response(r, row_speed(&self.velocities, r));
            let jacobian = [[-r.linear, -r.angular[0]], [r.linear, r.angular[1]]];
            for (body, j) in r.bodies.iter().zip(&jacobian) {
                if *body != FIXED {
                    self.gradient[*body as usize][0] -= j[0] * force;
                    self.gradient[*body as usize][1] -= j[1] * force;
                    add_outer(self.matrix.diagonal(*body as usize), j, j, g);
                }
            }
            if r.bodies[0] != FIXED && r.bodies[1] != FIXED {
                let (block, transposed) = self.matrix.block(r.bodies[0] as usize, r.bodies[1] as usize);
                let [a, b] = if transposed { [1, 0] } else { [0, 1] };
                add_outer(block, &jacobian[a], &jacobian[b], g);
            }
        }
    }

    /// Finds the minimum of the cost along the search direction, and the initial rate at which it decreases.
    fn line_search(&self, bodies: &[Free], contacts: &[Contact], rows: &[Row], stiffness: f64) -> (f64, f64) {
        // The first and the second derivatives of the kinetic term are linear and constant.
        let (mut m0, mut m1) = (0.0, 0.0);
        for (i, b) in bodies.iter().enumerate() {
            let (v, free, d) = (self.velocities[i], self.free[i], self.delta[i]);
            m0 += (v[0] - free[0]).dot(d[0]) * b.mass + (b.inertia * (v[1] - free[1])).dot(d[1]);
            m1 += d[0].length_squared() * b.mass + (b.inertia * d[1]).dot(d[1]);
        }
        let contacts: Vec<_> =
            contacts.iter().map(|c| (c, relative(&self.velocities, c), relative(&self.delta, c))).collect();
        let rows: Vec<_> =
            rows.iter().map(|r| (r, row_speed(&self.velocities, r), row_speed(&self.delta, r))).collect();
        let derivatives = |t: f64| {
            let (mut first, mut second) = (m0 + m1 * t, m1);
            for (c, u, du) in &contacts {
                let (force, g) = contact_response(c, *u + *du * t, stiffness, false);
                if let Some(g) = g {
                    first -= force.dot(*du);
                    second += (g * *du).dot(*du);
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

/// Finds the minimum of a convex function between 0 and 1 given its first and second derivatives. Returns it
/// along with the initial slope.
fn minimize_along(derivatives: impl Fn(f64) -> (f64, f64)) -> (f64, f64) {
    let (start, _) = derivatives(0.0);
    if start >= 0.0 {
        return (0.0, 0.0);
    }
    let (mut lo, mut hi, mut t) = (0.0, 1.0, 1.0);
    for _ in 0..30 {
        let (first, second) = derivatives(t);
        if first.abs() <= 1.0e-3 * start.abs() || (t == 1.0 && first <= 0.0) {
            return (t, -start);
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
    (t, -start)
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

/// Impulse acting on the second body, and its derivative with respect to the velocity with the
/// opposite sign. The latter is `None` if the contact is inactive.
fn contact_response(c: &Contact, u: DVec3, stiffness: f64, cautious: bool) -> (DVec3, Option<DMat3>) {
    let n = c.normal;
    let un = u.dot(n);
    let mut force = DVec3::ZERO;
    let mut g = DMat3::ZERO;
    let mut active = false;
    let push = c.speed - un;
    if push > 0.0 {
        force += n * (stiffness * push);
        g += outer(n, n) * stiffness;
        active = true;
    }
    let bound = c.friction * c.impulse;
    if bound > 0.0 {
        let slip = u - n * un;
        let speed = slip.length();
        let tangent = DMat3::IDENTITY - outer(n, n);
        if speed <= STICTION_SPEED {
            force -= slip * (bound / STICTION_SPEED);
            g += tangent * (bound / STICTION_SPEED);
        } else {
            let t = slip / speed;
            force -= t * bound;
            g += (if cautious { tangent } else { tangent - outer(t, t) }) * (bound / speed);
        }
        active = true;
    }
    (force, active.then_some(g))
}

fn row_response(r: &Row, u: f64) -> (f64, f64) {
    let force = (r.speed - u) * r.stiffness;
    if force.abs() > r.limit { (r.limit.copysign(force), 0.0) } else { (force, r.stiffness) }
}

/// Adds the block composed of [ll, la; al, aa].
fn add_block(m: &mut M6, ll: &DMat3, la: &DMat3, al: &DMat3, aa: &DMat3) {
    for c in 0..3 {
        for r in 0..3 {
            m[c][r] += ll.col(c)[r];
            m[c][r + 3] += al.col(c)[r];
            m[c + 3][r] += la.col(c)[r];
            m[c + 3][r + 3] += aa.col(c)[r];
        }
    }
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
    /// Position of each body in the elimination order.
    position: Vec<usize>,
    /// Indices of the nonzero blocks below the diagonal for each column, ascending.
    columns: Vec<Vec<usize>>,
    diagonals: Vec<M6>,
    blocks: Vec<Vec<M6>>,
}

impl BlockMatrix {
    /// Chooses the elimination order (minimum degree) and finds the fill-in.
    fn analyze(&mut self, n: usize, links: impl Iterator<Item = [u32; 2]>) {
        let mut neighbors: Vec<Vec<usize>> = vec![vec![]; n];
        let insert = |list: &mut Vec<usize>, x: usize| {
            if let Err(i) = list.binary_search(&x) {
                list.insert(i, x);
            }
        };
        for [a, b] in links {
            insert(&mut neighbors[a as usize], b as usize);
            insert(&mut neighbors[b as usize], a as usize);
        }
        self.position.clear();
        self.position.resize(n, usize::MAX);
        let mut queue: std::collections::BTreeSet<(usize, usize)> =
            neighbors.iter().enumerate().map(|(i, l)| (l.len(), i)).collect();
        let mut structure = vec![];
        while let Some((_, k)) = queue.pop_first() {
            self.position[k] = structure.len();
            let list = std::mem::take(&mut neighbors[k]);
            for (i, &a) in list.iter().enumerate() {
                queue.remove(&(neighbors[a].len(), a));
                if let Ok(at) = neighbors[a].binary_search(&k) {
                    neighbors[a].remove(at);
                }
                for &b in list[..i].iter().chain(&list[i + 1..]) {
                    insert(&mut neighbors[a], b);
                }
                queue.insert((neighbors[a].len(), a));
            }
            structure.push(list);
        }
        self.columns = structure
            .into_iter()
            .map(|list| {
                let mut column: Vec<usize> = list.into_iter().map(|b| self.position[b]).collect();
                column.sort_unstable();
                column
            })
            .collect();
        self.blocks = self.columns.iter().map(|c| vec![[[0.0; 6]; 6]; c.len()]).collect();
        self.diagonals = vec![[[0.0; 6]; 6]; n];
    }

    fn clear(&mut self) {
        self.diagonals.fill([[0.0; 6]; 6]);
        self.blocks.iter_mut().for_each(|c| c.fill([[0.0; 6]; 6]));
    }

    fn diagonal(&mut self, body: usize) -> &mut M6 {
        &mut self.diagonals[self.position[body]]
    }

    /// The block at the row of the first body and the column of the second one, or its transpose if
    /// the flag is set because only the lower triangle is stored.
    fn block(&mut self, a: usize, b: usize) -> (&mut M6, bool) {
        let (pa, pb) = (self.position[a], self.position[b]);
        let (row, col, transposed) = if pa > pb { (pa, pb, false) } else { (pb, pa, true) };
        let at = self.columns[col].binary_search(&row).expect("the link was not analyzed");
        (&mut self.blocks[col][at], transposed)
    }

    /// The diagonal is increased by the given fraction. Returns false if the matrix is not positive
    /// definite within the available precision, in which case it is destroyed.
    fn factorize(&mut self, boost: f64) -> bool {
        for k in 0..self.columns.len() {
            for c in 0..6 {
                self.diagonals[k][c][c] *= 1.0 + boost;
            }
            if !cholesky(&mut self.diagonals[k]) {
                return false;
            }
            let mut column = std::mem::take(&mut self.blocks[k]);
            for b in &mut column {
                divide(b, &self.diagonals[k]);
            }
            for (j, &row_j) in self.columns[k].iter().enumerate() {
                subtract_product(&mut self.diagonals[row_j], &column[j], &column[j]);
                // The rows of this column are a subset of the rows of the later one.
                let mut at = 0;
                for (i, &row_i) in self.columns[k].iter().enumerate().skip(j + 1) {
                    while self.columns[row_j][at] != row_i {
                        at += 1;
                    }
                    subtract_product(&mut self.blocks[row_j][at], &column[i], &column[j]);
                }
            }
            self.blocks[k] = column;
        }
        true
    }

    fn solve(&self, x: &mut [V6]) {
        let n = self.columns.len();
        let mut y = vec![[0.0; 6]; n];
        for (b, &p) in x.iter().zip(&self.position) {
            y[p] = [b[0].x, b[0].y, b[0].z, b[1].x, b[1].y, b[1].z];
        }
        for k in 0..n {
            let l = &self.diagonals[k];
            for c in 0..6 {
                y[k][c] /= l[c][c];
                for r in c + 1..6 {
                    y[k][r] -= l[c][r] * y[k][c];
                }
            }
            for (b, &row) in self.blocks[k].iter().zip(&self.columns[k]) {
                for c in 0..6 {
                    for r in 0..6 {
                        y[row][r] -= b[c][r] * y[k][c];
                    }
                }
            }
        }
        for k in (0..n).rev() {
            for (b, &row) in self.blocks[k].iter().zip(&self.columns[k]) {
                for c in 0..6 {
                    for r in 0..6 {
                        y[k][c] -= b[c][r] * y[row][r];
                    }
                }
            }
            let l = &self.diagonals[k];
            for c in (0..6).rev() {
                for r in c + 1..6 {
                    y[k][c] -= l[c][r] * y[k][r];
                }
                y[k][c] /= l[c][c];
            }
        }
        for (b, &p) in x.iter_mut().zip(&self.position) {
            *b = [DVec3::from_slice(&y[p][..3]), DVec3::from_slice(&y[p][3..])];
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
            let (block, transposed) = m.block(a, b);
            if transposed {
                add_outer(block, &j[1], &j[0], 1.0)
            } else {
                add_outer(block, &j[0], &j[1], 1.0)
            }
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
            impulse: 5.0,
            total: DVec3::ZERO,
        };
        for u in [DVec3::new(1.0, 2.0, -3.0), DVec3::new(0.004, 0.003, -0.002), DVec3::new(5.0, 1.0, 9.0)] {
            let (_, g) = contact_response(&c, u, 100.0, false);
            for axis in DVec3::AXES {
                let h = 1.0e-7;
                let f = |s: f64| contact_response(&c, u + axis * s, 100.0, false).0;
                let numeric = (f(-h) - f(h)) / (2.0 * h);
                assert!((g.unwrap() * axis).distance(numeric) < 1.0e-3, "{u} {axis}");
            }
        }
    }

    /// A stack with an extreme mass ratio settles in a single step.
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
            impulse: 0.0,
            total: DVec3::ZERO,
        };
        let corners = [(5.0, 5.0), (-5.0, 5.0), (5.0, -5.0), (-5.0, -5.0)];
        let mut contacts: Vec<_> =
            [[FIXED, 0], [0, 1]].iter().flat_map(|&b| corners.map(|(x, y)| contact(b, x, y))).collect();
        let stats = Solver::default().solve(&mut bodies, &mut contacts, &[], 1.0e9, &[ZERO6; 2]);
        assert!(stats.converged && stats.iterations < 10, "{stats:?}");
        assert!(bodies.iter().all(|b| b.velocity.length() < 0.05), "{bodies:?}");
        let total: f64 = contacts[..4].iter().map(|c| c.impulse).sum();
        assert!((total / (40.0 * 1.000001e6) - 1.0).abs() < 1.0e-3);
    }
}
