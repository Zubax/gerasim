//! The simulation as the user sees it: bodies made of parts, mates, and a hand that moves things.

use crate::contact::{self, MARGIN, Motion, Pair, Pose, Support};
use crate::geom::{CollisionMesh, D3, Moments, Part, SHEET, V3, find_root, join};
use crate::pool;
use crate::solver::{self, FIXED, Free, Row, Solver, Stats};
use glam::{DMat3, DQuat};
use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;

mod coupling;
mod mates;
mod path;
mod twist;
pub use mates::{Feature, Mate, MateKind};
pub use path::Path;

pub type BodyId = u32;
pub type MateId = u32;

/// Steps per second of simulated time.
pub const RATE: f64 = 240.0;
/// Bodies must not move farther than this relative to each other between the checks for contacts, mm,
/// otherwise thin features could jump over each other. Steps are divided as necessary. If there are more contacts than
/// `MANY_CONTACTS`, solving takes much more time than looking for them, so it is better to divide the steps less.
const MAX_TRAVEL: f32 = 0.25;
const MAX_TRAVEL_MANY: f32 = 0.5;
const MANY_CONTACTS: usize = 1000;
const MAX_SUBSTEPS: usize = 16;
const GRAVITY: f64 = 9806.65;
/// Speed limit, mm/s. It bounds the distance over which contacts have to be anticipated.
const MAX_SPEED: f64 = 5.0e3;
/// Limit on the rotation speed, rad/s. Small parts would otherwise spin faster than can be resolved.
const MAX_SPIN: f64 = 96.0;
const FRICTION: f64 = 0.3;

/// Stiffness of the contacts relative to the masses that they have to stop or to carry. This is the inverse of the
/// fraction of the relative motion that remains after a pass of the solver, which corrects the rest later.
const CONTACT_STIFFNESS: f64 = 300.0;
/// If the normal of a contact turns by more than this during a step, rad, then other features are going to be in contact by
/// the end of it, so this does not matter.
const MAX_NORMAL_TURN: f64 = 0.3;
/// Speed that a contact may give to the bodies if its load suddenly disappears, mm/s.
const MAX_REBOUND: f64 = 1.0;
/// Error of the contacts over a step that is worth updating their loads, mm.
const CONTACT_ERROR: f64 = 1.0e-3;
/// Displacement of the mates under the weight of everything that interacts, mm, divided by `RECOVERY`.
const SAG: f64 = 2.5e-4;
/// Number of steps over which the position errors are eliminated.
const RECOVERY: f64 = 4.0;
/// Fastest separation of overlapping bodies, mm/s.
const PUSH_SPEED: f64 = 100.0;

/// How much the hand can accelerate the thing it holds, mm/s^2, on top of carrying its weight.
/// A finite force lets the held part comply with the obstacles instead of being pushed through.
const HAND_ACCELERATION: f64 = 40.0e3;
/// Stiffness of the grip, rad/s.
const HAND_FREQUENCY: f64 = 60.0;
const HAND_SPEED: f64 = 900.0;
/// How far ahead of the held body its commanded orientation may get, rad.
const MAX_LEAD: f64 = 0.3;
/// How many times farther than expected the hand is supposed to pull a part when choosing the length of the steps.
const PULL_CAUTION: f64 = 4.0;
/// Rate at which the hand adapts to the load, 1/s.
const HAND_ADAPTATION: f64 = 5.0;
/// Largest deceleration due to the rolling resistance and the like as a fraction of the gravity, and the damping of slow
/// motions, 1/s. Otherwise round parts would keep rolling and swinging for too long.
const RESISTANCE: f64 = 0.004;
const RESISTANCE_DAMPING: f64 = 4.0;
/// Damping of the body that hangs in the hand, 1/s.
const SWING_DAMPING: f64 = 5.0;
/// Speed that the released body may retain, mm/s.
const THROW_SPEED: f64 = 500.0;

/// Bodies that have moved less than this, mm, over the given number of steps fall asleep.
const SLEEP_DRIFT: f64 = 0.04;
const SLEEP_STEPS: u32 = 120;
/// Same for the bodies that touch something that is moving.
const SLEEP_PATIENCE: u32 = 480;
/// A sleeping body wakes up if the force acting on it changes by this fraction of its weight.
const WAKE_FORCE: f64 = 0.02;
/// Same for the bodies that have mates.
const WAKE_FORCE_MECHANISM: f64 = 1.0e-3;

/// Limit on the number of times that the contacts may be revised during a step.
const MAX_PASSES: usize = 5;

/// Pseudo-identifier of the ground in contact pairs.
const GROUND: BodyId = BodyId::MAX;

pub struct Body {
    pub mesh: Arc<CollisionMesh>,
    /// Of every part at unit density.
    parts: Vec<Moments>,
    /// Of every part, g/mm^3.
    densities: Vec<f64>,
    /// Center of mass and the inertia about it in the frame of the body.
    com: D3,
    inertia: DMat3,
    /// Position of the model's origin in the frame of the body.
    pub origin: V3,
    /// g
    pub mass: f64,
    pub fixed: bool,
    /// What rays do not hit, for every part: `HIDDEN` or the cuts that apply to it, one bit for each, and
    /// perhaps `OPEN`. The missing ones are entirely visible.
    masks: Vec<u32>,
    pub asleep: bool,
    /// Placement of the frame of the body in the world.
    pub position: D3,
    pub rotation: DQuat,
    /// Velocity of the center of mass.
    pub velocity: D3,
    pub spin: D3,
    past: (D3, DQuat),
    /// Velocities without the interaction with other bodies, and at the previous step.
    free: (D3, D3),
    last: (D3, D3),
    /// Number of consecutive steps without motion, and the place where it has stopped.
    quiet: u32,
    rest: (D3, DQuat),
    /// Distance from the center of mass to the farthest point.
    radius: f64,
    /// What was in contact when several bodies were made one, in its frame, see `Pair::history`.
    inner: Vec<(V3, V3, f32)>,
    /// Bodies that fell asleep together have the same mark and wake up together.
    group: u64,
}

impl Body {
    pub fn dynamic(&self) -> bool {
        !self.fixed
    }

    fn awake(&self) -> bool {
        !self.fixed && !self.asleep
    }

    pub fn point(&self, p: V3) -> D3 {
        self.rotation * p.as_dvec3() + self.position
    }

    fn com(&self) -> D3 {
        self.rotation * self.com + self.position
    }

    fn pose(&self) -> (D3, DQuat) {
        (self.position, self.rotation)
    }

    /// Where the present motion takes it.
    fn ahead(&self, dt: f64) -> (D3, DQuat) {
        let (velocity, spin) = self.plausible();
        let com = self.com() + velocity * dt;
        let rotation = (DQuat::from_scaled_axis(spin * dt) * self.rotation).normalize();
        (com - rotation * self.com, rotation)
    }

    /// Has to be called when the densities have been changed.
    fn weigh(&mut self) {
        let solids = self.parts.iter().copied().zip(self.densities.iter().copied());
        let Moments { volume: mass, com, inertia } = Moments::weighted(solids);
        (self.mass, self.com, self.inertia) = (mass, com, inertia);
        let com = com.as_vec3();
        self.radius = self.mesh.verts.iter().map(|v| v.distance(com)).fold(0.0, f32::max) as f64;
    }

    fn inertia(&self) -> DMat3 {
        let r = DMat3::from_quat(self.rotation);
        r * self.inertia * r.transpose()
    }

    /// Upper bound on the speed of any point.
    fn speed(&self) -> f64 {
        self.velocity.length() + self.spin.length() * self.radius
    }

    /// Displacement of a point over the step that is not accounted for by its velocity because it moves
    /// along an arc. It has to be exact, otherwise the correction of the errors would spin up the mated bodies.
    fn arc(&self, p: D3, dt: f64) -> D3 {
        arc(self.spin * dt) * (p - self.com())
    }

    /// Center and half-extents of the bounding box in the world.
    fn bounds(&self) -> (D3, D3) {
        let (center, half) = self.mesh.bounds();
        let r = DMat3::from_quat(self.rotation);
        let abs = r.abs();
        (self.point(center), abs * half.as_dvec3())
    }

    fn wake(&mut self) {
        self.asleep = false;
        self.quiet = 0;
    }

    /// The present motion unless it is absurd, which is possible if the solver has not converged. The normal limits
    /// must not be applied here, as this would violate the contacts.
    fn plausible(&self) -> (D3, D3) {
        (self.velocity.clamp_length_max(2.0 * MAX_SPEED), self.spin.clamp_length_max(20.0 * MAX_SPIN))
    }

    fn limited(velocity: D3, spin: D3) -> (D3, D3) {
        (velocity.clamp_length_max(MAX_SPEED), spin.clamp_length_max(MAX_SPIN))
    }

    /// Finds the free motion and guesses the actual one by extrapolation. The last change may have been an impact in a small
    /// part of a step, so it is not scaled up if this step is longer; it is better to underestimate a steady one.
    fn begin(&mut self, gravity: f64, dt: f64) {
        let gyroscopic = gyroscopic(&self.inertia(), self.spin, dt);
        let damping = RESISTANCE_DAMPING.min(RESISTANCE * GRAVITY / self.speed().max(f64::MIN_POSITIVE));
        let rest = 1.0 / (1.0 + damping * dt);
        self.free =
            Self::limited(self.velocity * rest - D3::Z * (gravity * dt), (self.spin + gyroscopic) * rest);
        let now = (self.velocity, self.spin);
        let more = |now: D3, last: D3| now + (now - last) * (dt * RATE);
        (self.velocity, self.spin) =
            Self::limited(more(self.velocity, self.last.0), more(self.spin, self.last.1));
        self.last = now;
    }
}

/// The matrix that maps the arms of the points to what is defined by `Body::arc`, given the rotation vector.
fn arc(turn: D3) -> DMat3 {
    DMat3::from_quat(DQuat::from_scaled_axis(turn)) - DMat3::IDENTITY - solver::cross_matrix(turn)
}

/// What is needed to find the effect of an impulse applied to a body, and how its points deviate from straight lines.
struct Turning {
    inverse_mass: f64,
    inverse_inertia: DMat3,
    arc: DMat3,
}

impl Turning {
    fn new(body: &Body, dt: f64) -> Self {
        Self {
            inverse_mass: 1.0 / body.mass,
            inverse_inertia: body.inertia().inverse(),
            arc: arc(body.spin * dt),
        }
    }
}

#[derive(Copy, Clone, Debug)]
pub enum Mass {
    /// kg/m^3 (0.001 g/mm^3 = 1000 kg/m^3)
    Density(f64),
    /// g
    Total(f64),
}

/// What a new body is going to be made of, see `Sim::regroup`.
pub struct Group {
    /// The bodies that it replaces, perhaps along with others.
    pub sources: Vec<BodyId>,
    pub parts: Vec<Part>,
    /// Of every part, kg/m^3.
    pub densities: Vec<f64>,
    pub fixed: bool,
}

/// Everything about the motion of a body that has to be saved in order to continue it.
#[derive(Copy, Clone, Debug)]
pub struct State {
    /// Position and rotation.
    pub pose: (D3, DQuat),
    /// The same at the previous step.
    pub past: (D3, DQuat),
    pub velocity: D3,
    pub spin: D3,
    /// Velocity and spin at the previous step.
    pub last: (D3, D3),
}

#[derive(Clone)]
struct Grab {
    body: BodyId,
    /// The held point in the frame of the body.
    anchor: V3,
    target: D3,
    setpoint: D3,
    /// The body hangs freely on the held point unless this is set.
    orientation: Option<DQuat>,
    /// How much farther than the setpoint the hand has to pull because of the load.
    bias: D3,
}

pub struct Hit {
    pub body: BodyId,
    pub distance: f64,
    /// In the frame of the body.
    pub point: V3,
    /// The part and the triangle of that part.
    pub source: [u32; 2],
    /// It is not on the surface of the part but where the part is cut; the triangle is behind this point.
    pub on_cut: bool,
}

/// See `Body::masks`. There may be fewer cuts than there are other bits.
pub const HIDDEN: u32 = 1 << 31;
/// The part is hollow, so its inside is visible too.
pub const OPEN: u32 = 1 << 30;

#[derive(Default)]
pub struct Sim {
    /// See `set_cuts`.
    cuts: Vec<(D3, f64)>,
    /// Duration of the current step, s.
    dt: f64,
    /// See `MAX_TRAVEL`.
    max_travel: f32,
    bodies: Vec<Option<Body>>,
    mates: Vec<Option<Mate>>,
    /// They are ordered, because the simulation has to be repeatable.
    pairs: BTreeMap<[BodyId; 2], Pair>,
    grab: Option<Grab>,
    solver: Solver,
    num_groups: u64,
    /// Statistics of the last step: totals over all of its parts.
    pub stats: Stats,
    pub num_contacts: usize,
}

impl Sim {
    /// Height of the top of the bodies that are above or below the given rectangle.
    fn height(&self, center: [f64; 2], half: [f64; 2]) -> f64 {
        let mut top: f64 = 0.0;
        for other in self.bodies.iter().flatten() {
            let (c, h) = other.bounds();
            if (0..2).all(|k| (c[k] - center[k]).abs() <= h[k] + half[k]) {
                top = top.max(c.z + h.z);
            }
        }
        top
    }

    /// Where to put the origin of a model with the given bounding box, such that its center is above the
    /// given point, and it is higher than whatever is already there.
    pub fn landing(&self, lo: D3, hi: D3, at: [f64; 2], lift: f64) -> D3 {
        let (center, half) = ((lo + hi) / 2.0, (hi - lo) / 2.0);
        let height = self.height(at, [half.x, half.y]) + lift;
        D3::new(at[0] - center.x, at[1] - center.y, height - lo.z)
    }

    /// Creates a body and places it above the given point.
    pub fn drop_body(&mut self, parts: Vec<Part>, mass: Mass, at: [f64; 2], lift: f64) -> Option<BodyId> {
        let (lo, hi) = extent(&parts)?;
        let offset = self.landing(lo.as_dvec3(), hi.as_dvec3(), at, lift);
        self.add_body(parts, mass, offset)
    }

    /// Creates a body out of parts given in the coordinates of the model, whose origin is placed at the
    /// given point.
    pub fn add_body(&mut self, mut parts: Vec<Part>, mass: Mass, offset: D3) -> Option<BodyId> {
        parts.iter_mut().for_each(Part::solidify);
        let (lo, hi) = extent(&parts)?;
        let center = (lo + hi) * 0.5;
        parts.iter_mut().flat_map(|p| &mut p.verts).for_each(|v| *v -= center);
        let mesh = Arc::new(CollisionMesh::new(&parts));
        if mesh.is_empty() {
            return None;
        }
        let parts: Vec<Moments> = parts.iter().map(|p| Moments::of(std::slice::from_ref(p))).collect();
        let volume: f64 = parts.iter().map(|m| m.volume).sum();
        if volume <= 0.0 {
            return None;
        }
        let density = match mass {
            Mass::Density(d) => d * 1.0e-6,
            Mass::Total(m) => m / volume,
        };
        let position = center.as_dvec3() + offset;
        let mut body = Body {
            mesh,
            densities: vec![density; parts.len()],
            parts,
            com: D3::ZERO,
            inertia: DMat3::ZERO,
            mass: 0.0,
            origin: -center,
            fixed: false,
            masks: vec![],
            asleep: false,
            position,
            rotation: DQuat::IDENTITY,
            velocity: D3::ZERO,
            spin: D3::ZERO,
            past: (position, DQuat::IDENTITY),
            free: Default::default(),
            last: Default::default(),
            quiet: 0,
            rest: (position, DQuat::IDENTITY),
            radius: 0.0,
            inner: vec![],
            group: 0,
        };
        body.weigh();
        self.bodies.push(Some(body));
        Some(self.bodies.len() as BodyId - 1)
    }

    pub fn body(&self, id: BodyId) -> Option<&Body> {
        self.bodies.get(id as usize)?.as_ref()
    }

    fn body_mut(&mut self, id: BodyId) -> Option<&mut Body> {
        self.bodies.get_mut(id as usize)?.as_mut()
    }

    /// Bodies are identified by their index, which is never reused.
    pub fn num_slots(&self) -> usize {
        self.bodies.len()
    }

    fn wake_all(&mut self) {
        self.bodies.iter_mut().flatten().for_each(Body::wake);
    }

    /// Has to be called whenever some of the bodies are being changed from the outside. The mates that depend on them
    /// try again, even if they have given up.
    fn touch(&mut self, ids: &[BodyId]) {
        self.wake_all();
        for i in 0..self.mates.len() {
            let Some(mate) = self.mates[i].as_ref().filter(|m| m.settling) else { continue };
            let current = if mate.is_active() { self.connected(mate.bodies) } else { mate.bodies.to_vec() };
            if current.iter().chain(&mate.obstacles).any(|b| ids.contains(b)) {
                self.mates[i].iter_mut().for_each(|m| (m.elapsed, m.obstacles) = (0.0, vec![]));
            }
        }
    }

    /// The bodies that affect the given ones through contacts and mates.
    fn connected(&self, ids: [BodyId; 2]) -> Vec<BodyId> {
        let touching = self.pairs.iter().filter(|(k, p)| k[1] != GROUND && !p.contacts.is_empty());
        let mut links: Vec<[BodyId; 2]> = touching.map(|(k, _)| *k).collect();
        links.extend(self.outer_mates().map(|m| m.bodies));
        let mut found = ids.to_vec();
        let mut i = 0;
        while i < found.len() {
            let id = found[i];
            i += 1;
            // Nothing is transferred through a fixed body.
            if self.body(id).is_none_or(|b| b.fixed) {
                continue;
            }
            for [a, b] in links.iter().filter(|l| l.contains(&id)) {
                let other = if *a == id { *b } else { *a };
                if !found.contains(&other) {
                    found.push(other);
                }
            }
        }
        found
    }

    pub fn remove_body(&mut self, id: BodyId) {
        if self.grab.as_ref().is_some_and(|g| g.body == id) {
            self.grab = None;
        }
        self.touch(&[id]);
        for mate in &mut self.mates {
            if mate.as_ref().is_some_and(|m| m.bodies.contains(&id)) {
                *mate = None;
            }
        }
        if let Some(slot) = self.bodies.get_mut(id as usize) {
            *slot = None;
        }
        self.pairs.retain(|k, _| !k.contains(&id));
    }

    /// Volume of every part, mm^3.
    pub fn volumes(&self, id: BodyId) -> Vec<f64> {
        self.body(id).map_or(vec![], |b| b.parts.iter().map(|m| m.volume).collect())
    }

    /// Divides some parts of a body into groups of those that touch each other.
    pub fn clusters(&self, id: BodyId, parts: &[u32]) -> Vec<Vec<u32>> {
        self.body(id).map_or(vec![], |b| b.mesh.clusters(parts))
    }

    /// The parts of a body that are the closest to any of the given ones, and the distances, mm, see `closest_parts`.
    pub fn closest_parts(&self, id: BodyId, own: &[u32], excluded: &[u32]) -> Vec<(u32, f32)> {
        self.body(id).map_or(vec![], |b| b.mesh.closest_parts(own, excluded))
    }

    /// Density of every part, kg/m^3.
    pub fn densities(&self, id: BodyId) -> Vec<f64> {
        self.body(id).map_or(vec![], |b| b.densities.iter().map(|d| d * 1.0e6).collect())
    }

    /// Sets the density of every part, kg/m^3.
    pub fn set_densities(&mut self, id: BodyId, densities: &[f64]) {
        if let Some(body) = self.body_mut(id) {
            let before = body.com();
            body.densities = densities.iter().map(|d| d * 1.0e-6).collect();
            body.weigh();
            // The motion is that of the center of mass, which may be elsewhere now.
            let shift = body.com() - before;
            body.velocity += body.spin.cross(shift);
            body.last.0 += body.last.1.cross(shift);
            self.touch(&[id]);
        }
    }

    /// A fixed body is not affected by anything.
    pub fn set_fixed(&mut self, id: BodyId, fixed: bool) {
        if fixed && self.grab.as_ref().is_some_and(|g| g.body == id) {
            self.grab = None;
        }
        if let Some(body) = self.body_mut(id).filter(|b| b.fixed != fixed) {
            body.fixed = fixed;
            body.velocity = D3::ZERO;
            body.spin = D3::ZERO;
            body.past = (body.position, body.rotation);
            self.touch(&[id]);
        }
    }

    /// Makes the parts of a body transparent to rays, see `Body::masks`.
    pub fn set_masks(&mut self, id: BodyId, masks: Vec<u32>) {
        if let Some(body) = self.body_mut(id) {
            body.masks = masks;
        }
    }

    /// Placement of the frame of the second body relative to that of the first one.
    pub fn relation(&self, first: BodyId, second: BodyId) -> Option<(D3, DQuat)> {
        let (a, b) = (self.body(first)?, self.body(second)?);
        let turn = a.rotation.conjugate();
        Some((turn * (b.position - a.position), (turn * b.rotation).normalize()))
    }

    /// Replaces some bodies with others that are made of the same parts, which stay where they are and keep moving. Every
    /// new body is made either of a part of one of the present bodies, or of several of them as a whole. The parts are given
    /// in the frame of the first one, see `relation`. For every end of the mates of the present bodies, there is the index
    /// of the new one that it goes to; the mates that are not mentioned are removed. If both ends are in the same body, the
    /// mate has no effect until the body is divided.
    pub fn regroup(
        &mut self,
        groups: Vec<Group>,
        mates: &[(MateId, usize, usize)],
    ) -> Result<Vec<BodyId>, &'static str> {
        let sources: Vec<Vec<BodyId>> = groups.iter().map(|g| g.sources.clone()).collect();
        let fixed: Vec<bool> = groups.iter().map(|g| g.fixed).collect();
        if sources.iter().any(|s| s.is_empty() || s.iter().any(|&id| self.body(id).is_none())) {
            return Err("no such body");
        }
        let slots = self.bodies.len();
        for Group { parts, densities, .. } in groups {
            if self.add_body(parts, Mass::Density(1000.0), D3::ZERO).is_none() {
                self.bodies.truncate(slots);
                return Err("some of the parts have no volume");
            }
            self.set_densities(self.bodies.len() as BodyId - 1, &densities);
        }
        let ids: Vec<BodyId> = (slots..self.bodies.len()).map(|i| i as BodyId).collect();
        for ((&new, sources), fixed) in ids.iter().zip(&sources).zip(fixed) {
            self.set_state(new, self.joint_state(new, sources));
            self.set_fixed(new, fixed);
        }
        let mut replaced = sources.concat();
        replaced.sort_unstable();
        replaced.dedup();
        for (&new, sources) in ids.iter().zip(&sources) {
            self.inherit_contacts(new, sources, &replaced);
        }
        self.separate(&ids, &sources);
        for &(id, end, group) in mates {
            let slot = id as usize;
            let (Some(&new), true) = (ids.get(group), slot < self.mates.len()) else { continue };
            let Some(mut mate) = self.mates[slot].take() else { continue };
            let old = mate.bodies[end];
            if let Some(frame) = self.relation(new, old) {
                mate.transfer(end, new, frame, |part| self.counterpart(old, part, new, frame));
            }
            self.mates[slot] = Some(mate);
        }
        replaced.iter().for_each(|&id| self.remove_body(id));
        Ok(ids)
    }

    /// The part of the new body that is the same as the given one of the old body, whose relative placement is given.
    fn counterpart(&self, old: BodyId, part: u32, new: BodyId, frame: (D3, DQuat)) -> Option<u32> {
        let part = self.body(old)?.parts.get(part as usize)?;
        let com = frame.1 * part.com + frame.0;
        let is_same =
            |m: &Moments| (m.volume / part.volume - 1.0).abs() < 1.0e-3 && m.com.distance(com) < 0.01;
        self.body(new)?.parts.iter().position(is_same).map(|i| i as u32)
    }

    /// The motion of a body that has just been made of the given ones or of a part of the only one.
    fn joint_state(&self, new: BodyId, sources: &[BodyId]) -> State {
        let (body, first) = (self.body(new).unwrap(), self.body(sources[0]).unwrap());
        let shift = -body.origin.as_dvec3();
        let place = |(position, rotation): (D3, DQuat)| (position + rotation * shift, rotation);
        let state = self.state(sources[0]).unwrap();
        let pose = place(state.pose);
        if sources.len() == 1 {
            let arm = |rotation: DQuat| rotation * (shift + body.com - first.com);
            return State {
                pose,
                past: place(state.past),
                velocity: state.velocity + state.spin.cross(arm(state.pose.1)),
                spin: state.spin,
                last: (state.last.0 + state.last.1.cross(arm(state.past.1)), state.last.1),
            };
        }
        // It is like a perfectly inelastic collision.
        let com = pose.0 + pose.1 * body.com;
        let all = || sources.iter().filter_map(|&id| self.body(id));
        let velocity = all().map(|b| b.velocity * b.mass).sum::<D3>() / body.mass;
        let momentum: D3 =
            all().map(|b| b.inertia() * b.spin + (b.com() - com).cross(b.velocity * b.mass)).sum();
        let rotation = DMat3::from_quat(pose.1);
        let spin = (rotation * body.inertia * rotation.transpose()).inverse() * momentum;
        let back = DQuat::from_scaled_axis(-spin / RATE);
        let past = (com - velocity / RATE + back * (pose.0 - com), (back * pose.1).normalize());
        State { pose, past, velocity, spin, last: (velocity, spin) }
    }

    /// The parts must not sink into whatever they have been pressed against, neither now nor if the body is divided again.
    /// They only find what is near them.
    fn inherit_contacts(&mut self, new: BodyId, sources: &[BodyId], replaced: &[BodyId]) {
        let histories: Vec<_> = self.contact_history().collect();
        let mut inherited: BTreeMap<BodyId, Vec<(V3, V3, f32)>> = BTreeMap::new();
        for ([a, b], history) in histories {
            let own = [a, b].map(|id| sources.contains(&id));
            let other = match own {
                [true, true] => new,
                [true, false] => b,
                [false, true] => a,
                [false, false] => continue,
            };
            if other != new && replaced.contains(&other) {
                continue;
            }
            let (center, half) = self.body(new).unwrap().mesh.bounds();
            let to_new = self.relation(new, a).unwrap();
            // The history is in the frame of the first one, and the new bodies come after the others.
            let (to_first, flipped) = if own == [true, false] {
                (self.relation(b, a).unwrap(), true)
            } else {
                (if other == new { to_new } else { Default::default() }, false)
            };
            let transform = |(shift, turn): (D3, DQuat), p: V3| (turn * p.as_dvec3() + shift).as_vec3();
            let list = inherited.entry(other).or_default();
            for (p, n, dist) in history {
                let end = p + n * dist;
                if !(transform(to_new, end) - center).abs().cmple(half + 1.0).all() {
                    continue;
                }
                let turned = (to_first.1 * n.as_dvec3()).as_vec3();
                list.push(if flipped {
                    (transform(to_first, end), -turned, dist)
                } else {
                    (transform(to_first, p), turned, dist)
                });
            }
        }
        for (other, history) in inherited.into_iter().filter(|(_, h)| !h.is_empty()) {
            self.restore_contacts([other, new], history.into_iter());
        }
    }

    /// Restores the contacts between the bodies that have been made of the same one, see `Body::inner`.
    fn separate(&mut self, ids: &[BodyId], sources: &[Vec<BodyId>]) {
        for (i, &first) in ids.iter().enumerate() {
            for (&second, _) in ids[i + 1..].iter().zip(&sources[i + 1..]).filter(|(_, s)| **s == sources[i])
            {
                let (a, b) = (self.body(first).unwrap(), self.body(second).unwrap());
                let (shift, turn) = self.relation(second, first).unwrap();
                let is_near = |body: &Body, p: V3| {
                    let (center, half) = body.mesh.bounds();
                    (p - center).abs().cmple(half + 0.1).all()
                };
                let is_common = |p: V3| is_near(a, p) && is_near(b, (turn * p.as_dvec3() + shift).as_vec3());
                // It is not known which of the bodies used to be the first one.
                let both = a.inner.iter().flat_map(|&(p, n, dist)| [(p, n, dist), (p + n * dist, -n, dist)]);
                let history: Vec<_> = both.filter(|(p, ..)| is_common(*p)).collect();
                if !history.is_empty() {
                    self.restore_contacts([first, second], history.into_iter());
                }
            }
        }
    }

    /// Moves the body to the given place, at rest.
    pub fn set_pose(&mut self, id: BodyId, position: D3, rotation: DQuat) {
        self.touch(&[id]);
        if let Some(body) = self.body_mut(id) {
            let turn = body.rotation.angle_between(rotation);
            let displacement = position.distance(body.position) + turn * body.radius;
            (body.position, body.rotation) = (position, rotation.normalize());
            body.past = (body.position, body.rotation);
            body.velocity = D3::ZERO;
            body.spin = D3::ZERO;
            // Whatever it overlaps in the new place is not a contact, unless the place is practically the same.
            if displacement > 1.0e-3 {
                self.pairs.retain(|k, _| !k.contains(&id));
            }
        }
    }

    pub fn state(&self, id: BodyId) -> Option<State> {
        let b = self.body(id)?;
        Some(State {
            pose: (b.position, b.rotation),
            past: b.past,
            velocity: b.velocity,
            spin: b.spin,
            last: b.last,
        })
    }

    /// Linear and angular momentum, the latter about the origin of the world.
    pub fn momentum(&self, id: BodyId) -> Option<(D3, D3)> {
        let b = self.body(id)?;
        let linear = b.velocity * b.mass;
        Some((linear, b.inertia() * b.spin + b.com().cross(linear)))
    }

    /// Continues the motion from the state obtained from `state`.
    pub fn set_state(&mut self, id: BodyId, state: State) {
        self.set_pose(id, state.pose.0, state.pose.1);
        if let Some(body) = self.body_mut(id) {
            (body.past, body.velocity, body.spin) = (state.past, state.velocity, state.spin);
            body.last = state.last;
        }
    }

    /// The parts of the space that are cut away from the bodies, see `Body::masks`. Every cut keeps the points where
    /// `normal . point + offset` is positive.
    pub fn set_cuts(&mut self, cuts: Vec<(D3, f64)>) {
        self.cuts = cuts;
    }

    /// The range of distances along the ray that the given cuts leave. The surfaces are thicker than they are
    /// displayed, and nothing of them must be left if they are cut away, so their normal is needed too.
    fn visible_range(&self, mask: u32, origin: D3, direction: D3, surface: Option<D3>) -> (f64, f64) {
        let (mut from, mut to) = (0.0_f64, f64::INFINITY);
        for (i, (normal, offset)) in self.cuts.iter().enumerate() {
            if mask & 1 << i == 0 {
                continue;
            }
            let margin = surface.map_or(0.0, |n| SHEET as f64 * 0.51 * n.dot(*normal).abs());
            let (distance, speed) = (normal.dot(origin) + offset - margin, normal.dot(direction));
            match speed {
                _ if speed > 1.0e-12 => from = from.max(-distance / speed),
                _ if speed < -1.0e-12 => to = to.min(-distance / speed),
                _ if distance < 0.0 => to = f64::NEG_INFINITY,
                _ => {}
            }
        }
        (from, to)
    }

    /// The first visible point along the ray, whose direction is a unit vector. If the ray begins inside of a solid, the
    /// latter is not visible.
    pub fn raycast(&self, origin: D3, direction: D3) -> Option<Hit> {
        let mut best: Option<Hit> = None;
        for (id, body) in self.bodies.iter().enumerate() {
            let Some(body) = body.as_ref() else { continue };
            let inverse = body.rotation.conjugate();
            let o = (inverse * (origin - body.position)).as_vec3();
            let d = (inverse * direction).as_vec3();
            let limit = best.as_ref().map_or(f32::MAX, |b| b.distance as f32);
            let mut found = |distance: f32, tri: u32, on_cut: bool| {
                if best.as_ref().is_none_or(|b| (distance as f64) < b.distance) {
                    best = Some(Hit {
                        body: id as BodyId,
                        distance: distance as f64,
                        point: o + d * distance,
                        source: body.mesh.tris[tri as usize].source,
                        on_cut,
                    });
                }
            };
            let leaves = |tri: u32| body.mesh.tris[tri as usize].n.dot(d) > 0.0;
            if body.masks.iter().all(|&m| m == 0) {
                let mut limit = limit;
                body.mesh.cast(o, d, limit, |distance, tri| {
                    if !leaves(tri) {
                        found(distance, tri, false);
                        limit = distance;
                    }
                    limit
                });
                continue;
            }
            // The nearest intersection with every part after the ray has got to what is left of it.
            let mask = |part: u32| body.masks.get(part as usize).copied().unwrap_or(0);
            let range = |part: u32, tri: u32| {
                let n = (mask(part) & OPEN != 0)
                    .then(|| body.rotation * body.mesh.tris[tri as usize].n.as_dvec3());
                self.visible_range(mask(part), origin, direction, n)
            };
            let mut nearest: BTreeMap<u32, (f32, u32)> = BTreeMap::new();
            body.mesh.cast(o, d, f32::MAX, |distance, tri| {
                let part = body.mesh.tris[tri as usize].source[0];
                let (from, _) = range(part, tri);
                let is_inside = from <= 0.0 && leaves(tri) && mask(part) & OPEN == 0;
                if mask(part) & HIDDEN == 0 && distance as f64 >= from && !is_inside {
                    let best = nearest.entry(part).or_insert((distance, tri));
                    if distance < best.0 {
                        *best = (distance, tri);
                    }
                }
                f32::MAX
            });
            for (part, (distance, tri)) in nearest {
                let (from, to) = range(part, tri);
                // If the ray leaves the part without entering it, it has got in through the cut.
                let open = mask(part) & OPEN != 0;
                let on_cut = !open && from > 0.0 && leaves(tri);
                let distance = if on_cut { from } else { distance as f64 };
                if distance <= to {
                    found(distance as f32, tri, on_cut);
                }
            }
        }
        best
    }

    pub fn grab(&mut self, id: BodyId, anchor: V3) -> bool {
        let Some(body) = self.body(id).filter(|b| b.dynamic()) else { return false };
        let target = body.point(anchor);
        self.grab =
            Some(Grab { body: id, anchor, target, setpoint: target, orientation: None, bias: D3::ZERO });
        self.touch(&[id]);
        true
    }

    /// Moves the held point to the target.
    pub fn move_grab(&mut self, target: D3) {
        if let Some(grab) = &mut self.grab {
            grab.target = target;
        }
    }

    /// A firm grip maintains the orientation, otherwise the body swings about the held point.
    pub fn grip(&mut self, firm: bool) {
        let rotation = self.grab.as_ref().and_then(|g| self.body(g.body)).map(|b| b.rotation);
        if let Some(grab) = &mut self.grab {
            grab.orientation = rotation.filter(|_| firm);
        }
    }

    /// Turns the held body about the held point, which takes a firm grip.
    pub fn turn_grab(&mut self, rotation: D3) {
        if self.grab.as_ref().is_some_and(|g| g.orientation.is_none()) {
            self.grip(true);
        }
        let Some(current) = self.grab.as_ref().and_then(|g| self.body(g.body)).map(|b| b.rotation) else {
            return;
        };
        if let Some(orientation) = self.grab.as_mut().and_then(|g| g.orientation.as_mut()) {
            let next = (DQuat::from_scaled_axis(rotation) * *orientation).normalize();
            // If the body cannot turn, it must not do it later when it gets free. Large turns are deliberate.
            let lead = |q: DQuat| q.angle_between(current);
            if lead(next) < MAX_LEAD.max(lead(*orientation)) || rotation.length() > MAX_LEAD {
                *orientation = next;
            }
        }
    }

    pub fn release(&mut self) {
        let Some(grab) = self.grab.take() else { return };
        for id in self.assembly(grab.body) {
            if let Some(body) = self.body_mut(id) {
                body.velocity = body.velocity.clamp_length_max(THROW_SPEED);
                body.wake();
            }
        }
    }

    /// The free bodies that are connected to the given one by mates, including itself.
    fn assembly(&self, id: BodyId) -> Vec<BodyId> {
        let mut found = vec![id];
        let mut i = 0;
        while i < found.len() {
            let current = found[i];
            for mate in self.outer_mates().filter(|m| m.bodies.contains(&current)) {
                for b in mate.bodies {
                    if !found.contains(&b) && self.body(b).is_some_and(Body::dynamic) {
                        found.push(b);
                    }
                }
            }
            i += 1;
        }
        found
    }

    pub fn bodies(&self) -> impl Iterator<Item = BodyId> {
        self.bodies.iter().enumerate().filter(|(_, b)| b.is_some()).map(|(id, _)| id as BodyId)
    }

    /// The contacts of every pair of bodies, see `Pair::history`, and those within the bodies, see `Body::inner`; both of the
    /// identifiers are the same in the latter case.
    pub fn contact_history(&self) -> impl Iterator<Item = ([BodyId; 2], Vec<(V3, V3, f32)>)> {
        let pairs = self.pairs.iter().filter(|(key, _)| key[1] != GROUND);
        let inner = self.bodies().map(|id| ([id; 2], self.body(id).unwrap().inner.clone()));
        pairs.map(|(key, pair)| (*key, pair.history())).chain(inner).filter(|(_, h)| !h.is_empty())
    }

    /// Has to be used after everything else has been restored. The order of the bodies may have changed since then.
    pub fn restore_contacts(&mut self, key: [BodyId; 2], mut history: impl Iterator<Item = (V3, V3, f32)>) {
        let [first, second] = key;
        if first == second {
            // The same ones may come from several places if the body has been divided before.
            let mut known = BTreeSet::new();
            let mut is_new = |(p, n, dist): &(V3, V3, f32)| {
                let sign = if n.dot(V3::new(1.0, 0.1, 0.01)) < 0.0 { -1.0 } else { 1.0 };
                let round = |v: V3, unit: f32| (v / unit).round().as_ivec3().to_array();
                known.insert([round(*p + *n * (*dist * 0.5), 0.01), round(*n * sign, 0.05)])
            };
            let inner = history.by_ref().filter(|c| is_new(c)).collect();
            if let Some(body) = self.body_mut(first) {
                body.inner = inner;
            }
        } else if first < second {
            self.pairs.insert(key, Pair::from_history(history));
        } else if let [Some(a), Some(b)] = key.map(|id| self.body(id)) {
            let pose = Self::relative(b.past, a.past);
            let swapped = history.map(|(p, n, dist)| (pose.point(p + n * dist), -(pose.rotation * n), dist));
            let pair = Pair::from_history(swapped);
            self.pairs.insert([second, first], pair);
        }
    }

    pub fn is_idle(&self) -> bool {
        self.grab.is_none() && self.bodies.iter().flatten().all(|b| !b.awake())
    }

    /// Advances the simulation by `1 / RATE` seconds.
    pub fn step(&mut self) {
        self.stats = Stats { converged: true, ..Default::default() };
        self.dt = 1.0 / RATE;
        self.max_travel = if self.num_contacts > MANY_CONTACTS { MAX_TRAVEL_MANY } else { MAX_TRAVEL };
        let mut parts = (self.travel() / self.max_travel).ceil().clamp(1.0, MAX_SUBSTEPS as f32) as usize;
        let mut left = 1.0;
        while parts > 0 {
            self.dt = left / parts as f64 / RATE;
            let finest = (left * MAX_SUBSTEPS as f64).round() as usize;
            if let Some(ratio) = self.substep(parts < finest) {
                parts = (parts as f64 * ratio).ceil().min(finest as f64) as usize;
            } else {
                left -= left / parts as f64;
                parts -= 1;
            }
        }
        self.settle();
    }

    /// The largest displacement of the features that are close to each other over the step, mm.
    fn travel(&self) -> f32 {
        let mut travel = self.max_travel;
        let pulls = self.pulls();
        for key in self.broad_phase() {
            let [Some(a), Some(b)] = key.map(|id| self.body(id)) else { continue };
            if a.awake() || b.awake() {
                let local = a.rotation.conjugate();
                let motions = key.map(|id| {
                    let mut motion = self.body(id).map_or(Motion::default(), |b| self.motion(a, b));
                    for (_, shift, turn) in pulls.iter().filter(|(body, ..)| *body == id) {
                        motion.shift += (local * *shift).as_vec3();
                        motion.turn += (local * *turn).as_vec3();
                    }
                    motion
                });
                let pose = Self::relative((a.position, a.rotation), (b.position, b.rotation));
                travel = contact::travel(&a.mesh, &b.mesh, &pose, &motions[0], &motions[1], travel);
            }
        }
        travel
    }

    /// Displacements and rotations that the hand and the mates may add to the present motion of the bodies
    /// during the step. They can accelerate a body that is at rest so much that it would pass through something.
    fn pulls(&self) -> Vec<(BodyId, D3, D3)> {
        let reach = (HAND_ACCELERATION + GRAVITY) * self.dt * self.dt;
        let limited = |shift: D3, turn: D3, body: &Body| {
            (shift.clamp_length_max(reach), turn.clamp_length_max(2.0 * reach / body.radius.max(1.0e-3)))
        };
        let mut pulls = vec![];
        if let Some(grab) = &self.grab
            && let Some(held) = self.body(grab.body)
        {
            // The hand is a damped spring that is integrated implicitly, see `hand_rows`. Steps are divided more than
            // necessary when it begins to pull, because this is when parts are likely to hit something.
            let h = HAND_FREQUENCY * self.dt;
            let pull = |error: D3, speed: D3| {
                let next = (speed + error * (HAND_FREQUENCY * h)) / (1.0 + 2.0 * h + h * h);
                (next - speed) * self.dt
            };
            let point = held.point(grab.anchor);
            let speed = held.velocity + held.spin.cross(point - held.com());
            let setpoint =
                grab.setpoint + (grab.target - grab.setpoint).clamp_length_max(HAND_SPEED * self.dt);
            let mut shift = pull(setpoint + grab.bias - point, speed);
            // The weight of what rests on the held body is carried without moving it.
            shift.z -= shift.z.clamp(0.0, GRAVITY * self.dt * self.dt);
            shift *= PULL_CAUTION;
            let turn = |q| pull(rotation_between(held.rotation, q), held.spin);
            let (shift, turn) = limited(shift, grab.orientation.map_or(D3::ZERO, turn), held);
            pulls.extend(self.assembly(grab.body).into_iter().map(|id| (id, shift, turn)));
        }
        for mate in self.outer_mates().filter(|m| m.settling && m.is_active()) {
            let Some((shift, turn)) = self.mate_error(mate) else { continue };
            for (id, sign) in [(mate.bodies[0], -1.0), (mate.bodies[1], 1.0)] {
                if let Some(body) = self.body(id).filter(|b| b.awake()) {
                    let (shift, turn) = limited(shift * sign, turn * sign, body);
                    pulls.push((id, shift, turn));
                }
            }
        }
        pulls
    }

    /// Moves everything by `self.dt`. Impacts are not known in advance, so it may turn out that something would move
    /// too far. If `divisible` is set, nothing is done in this case, and the result is how many times shorter
    /// the step should be.
    fn substep(&mut self, divisible: bool) -> Option<f64> {
        let grab = self.grab.clone();
        let before: Vec<_> =
            self.bodies.iter().map(|b| b.as_ref().map(|b| (b.velocity, b.spin, b.last))).collect();
        // A firm grip carries the weight of the body.
        let held = self.grab.as_ref().filter(|g| g.orientation.is_some()).map(|g| g.body);
        for (id, body) in self.bodies.iter_mut().enumerate() {
            if let Some(body) = body.as_mut().filter(|b| b.awake()) {
                let gravity = if held == Some(id as BodyId) { 0.0 } else { GRAVITY };
                body.begin(gravity, self.dt);
            }
        }
        if let Some(grab) = &mut self.grab {
            grab.setpoint += (grab.target - grab.setpoint).clamp_length_max(HAND_SPEED * self.dt);
            if let Some(body) = self.bodies[grab.body as usize].as_ref() {
                let error = grab.setpoint - body.point(grab.anchor);
                let limit = 2.0 * GRAVITY / (HAND_FREQUENCY * HAND_FREQUENCY);
                grab.bias = (grab.bias + error * (HAND_ADAPTATION * self.dt)).clamp_length_max(limit);
            }
        }

        // Only the contacts that are about to occur are detected, which depends on the velocities that
        // are being sought. If the guess turns out to be wrong, new contacts may have to be added.
        self.detect(None);
        for _ in 0..MAX_PASSES {
            let expected: Vec<_> =
                self.bodies.iter().map(|b| b.as_ref().map(|b| (b.velocity, b.spin, b.asleep))).collect();
            self.solve();
            let woken = self.disturb();
            let mut farthest = 0.0_f64;
            let mut changed = vec![false; self.bodies.len()];
            for ((b, e), changed) in self.bodies.iter().zip(&expected).zip(&mut changed) {
                if let Some((b, (velocity, spin, asleep))) = b.as_ref().zip(*e) {
                    let error = (b.velocity - velocity).length() + (b.spin - spin).length() * b.radius;
                    farthest = farthest.max(error * self.dt);
                    *changed = error * self.dt > MARGIN as f64 || b.asleep != asleep;
                }
            }
            if divisible && farthest > 2.0 * self.max_travel as f64 {
                for (body, before) in self.bodies.iter_mut().zip(before) {
                    if let Some((body, before)) = body.as_mut().zip(before) {
                        (body.velocity, body.spin, body.last) = before;
                    }
                }
                self.grab = grab;
                return Some(farthest / self.max_travel as f64);
            }
            if woken || changed.contains(&true) {
                self.detect(Some(&changed));
            } else if !self.revise() {
                break;
            }
        }

        for body in self.bodies.iter_mut().flatten() {
            body.past = (body.position, body.rotation);
            if body.awake() {
                (body.position, body.rotation) = body.ahead(self.dt);
            }
        }
        None
    }

    /// Puts the bodies that have been at rest for a while to sleep. The rest of the world perceives them
    /// as fixed until something disturbs them, see `support` and `disturb`.
    fn settle(&mut self) {
        for i in 0..self.mates.len() {
            let Some(mate) = self.mates[i].as_mut().filter(|m| m.settling && m.is_active()) else { continue };
            mate.elapsed += 1.0 / RATE;
            if !mate.is_active() {
                let bodies = mate.bodies;
                let obstacles = self.connected(bodies);
                self.mates[i].iter_mut().for_each(|m| m.obstacles.clone_from(&obstacles));
            }
        }
        let grabbed = self.grab.as_ref().map(|g| g.body);
        for (id, body) in self.bodies.iter_mut().enumerate() {
            let Some(body) = body.as_mut().filter(|b| b.awake()) else { continue };
            let (center, half) = body.mesh.bounds();
            let drift = |k: u32| {
                let corner =
                    center + half * (V3::from([k & 1, k >> 1 & 1, k >> 2].map(|b| b as f32)) * 2.0 - 1.0);
                body.point(corner).distance(body.rest.0 + body.rest.1 * corner.as_dvec3())
            };
            let drift = (0..8).map(drift).fold(0.0, f64::max);
            if drift < SLEEP_DRIFT && grabbed != Some(id as BodyId) {
                body.quiet += 1;
            } else {
                body.quiet = 0;
                body.rest = (body.position, body.rotation);
            }
        }
        // What is being pulled is not at rest yet, even if it cannot move.
        for mate in self.mates.iter().flatten().filter(|m| m.settling && m.is_active()) {
            for id in mate.bodies {
                if let Some(body) = self.bodies[id as usize].as_mut() {
                    body.quiet = 0;
                }
            }
        }
        // Mated bodies sleep together, and nothing sleeps on top of what does not.
        let mut ready: Vec<bool> = self
            .bodies
            .iter()
            .map(|b| b.as_ref().is_some_and(|b| !b.awake() || b.quiet >= SLEEP_STEPS))
            .collect();
        if !(0..ready.len()).any(|i| ready[i] && self.bodies[i].as_ref().is_some_and(Body::awake)) {
            return;
        }
        let mut links: Vec<[BodyId; 2]> = vec![];
        for [a, b] in self.outer_mates().map(|m| m.bodies) {
            // What is attached to the same fixed body is independent.
            if [a, b].iter().all(|&id| self.body(id).is_some_and(|b| !b.fixed)) {
                links.extend([[a, b], [b, a]]);
            }
        }
        links.extend(self.pairs.iter().filter_map(|(key, pair)| self.support(*key, pair)));
        // The bodies that touch each other should fall asleep together, because the forces are going to be
        // different otherwise, which wakes them up. But do not wait forever for those that are moving.
        for ([a, b], _) in
            self.pairs.iter().filter(|(key, pair)| key[1] != GROUND && !pair.contacts.is_empty())
        {
            let patient = |id: BodyId| self.body(id).is_some_and(|b| b.awake() && b.quiet < SLEEP_PATIENCE);
            links.extend([[*a, *b], [*b, *a]].into_iter().filter(|[_, dependent]| patient(*dependent)));
        }
        loop {
            let broken = |l: &&[BodyId; 2]| !ready[l[0] as usize] && ready[l[1] as usize];
            let Some(&[_, dependent]) = links.iter().find(broken) else { break };
            ready[dependent as usize] = false;
        }

        for id in 0..self.bodies.len() as BodyId {
            if !ready[id as usize] || !self.body(id).is_some_and(Body::awake) {
                continue;
            }
            self.num_groups += 1;
            let group = self.num_groups;
            let members = self.assembly(id);
            // The forces of the others must not be forgotten, otherwise they could grow slowly without being noticed.
            for (_, pair) in
                self.pairs.iter_mut().filter(|(key, _)| key.iter().any(|id| members.contains(id)))
            {
                (pair.rest_force, pair.rest_torque) = (pair.force, pair.torque);
            }
            for member in members {
                let Some(body) = self.body_mut(member) else { continue };
                (body.asleep, body.group) = (true, group);
                (body.velocity, body.spin) = Default::default();
                body.last = Default::default();
            }
        }
    }

    /// If one of the bodies rests on the other one, returns the lower one followed by the upper one.
    fn support(&self, key: [BodyId; 2], pair: &Pair) -> Option<[BodyId; 2]> {
        let (a, b) = (self.body(key[0])?, self.body(key[1])?);
        if a.fixed || b.fixed {
            return None;
        }
        let up = |c: &contact::Contact| if c.dist < 0.01 { (a.rotation * c.n.as_dvec3()).z } else { 0.0 };
        let steepest =
            pair.contacts.iter().map(up).fold(0.0, |m: f64, z| if z.abs() > m.abs() { z } else { m });
        match steepest {
            z if z > 0.3 => Some(key),
            z if z < -0.3 => Some([key[1], key[0]]),
            _ => None,
        }
    }

    /// Wakes up the sleeping bodies that are being pushed. Returns true if there are any.
    fn disturb(&mut self) -> bool {
        let mut groups = vec![];
        // Friction does not hold the parts that are movable about each other.
        let mechanism: Vec<BodyId> = self.outer_mates().flat_map(|m| m.bodies).collect();
        for (key, pair) in &self.pairs {
            let [Some(a), Some(b)] = key.map(|id| self.body(id)) else { continue };
            let force = pair.force - pair.rest_force;
            let torque = pair.torque - pair.rest_torque;
            // The torque acting on the first body is taken about its own center.
            let torques = [torque + (b.com() - a.com()).cross(force), torque];
            for (id, sleeper, other, torque) in [(key[0], a, b, torques[0]), (key[1], b, a, torques[1])] {
                let limit = if mechanism.contains(&id) { WAKE_FORCE_MECHANISM } else { WAKE_FORCE };
                let limit = limit * sleeper.mass * GRAVITY;
                if sleeper.asleep
                    && !sleeper.fixed
                    && other.awake()
                    && (force.length() > limit || torque.length() > limit * sleeper.radius)
                {
                    groups.push(sleeper.group);
                }
            }
        }
        self.wake_groups(&groups);
        !groups.is_empty()
    }

    fn wake_groups(&mut self, groups: &[u64]) {
        for body in self.bodies.iter_mut().flatten() {
            if body.asleep && !body.fixed && groups.contains(&body.group) {
                body.asleep = false;
                body.quiet = 0;
                body.begin(GRAVITY, self.dt);
            }
        }
    }

    /// Pairs of bodies whose bounding boxes may meet during the step.
    fn broad_phase(&self) -> Vec<[BodyId; 2]> {
        struct Entry {
            id: BodyId,
            lo: D3,
            hi: D3,
        }
        let mut entries: Vec<Entry> = vec![];
        for (id, body) in self.bodies.iter().enumerate() {
            let Some(body) = body else { continue };
            let (center, half) = body.bounds();
            let speed = if body.awake() { body.speed() } else { 0.0 };
            let half = half + D3::splat(0.5 + speed * self.dt);
            entries.push(Entry { id: id as BodyId, lo: center - half, hi: center + half });
        }
        entries.sort_by(|a, b| a.lo.x.total_cmp(&b.lo.x));
        let mut keys: Vec<[BodyId; 2]> = vec![];
        for (i, a) in entries.iter().enumerate() {
            if a.lo.z < 0.0 {
                keys.push([a.id, GROUND]);
            }
            for b in entries[i + 1..].iter().take_while(|b| b.lo.x <= a.hi.x) {
                if a.lo.y <= b.hi.y && b.lo.y <= a.hi.y && a.lo.z <= b.hi.z && b.lo.z <= a.hi.z {
                    keys.push([a.id.min(b.id), a.id.max(b.id)]);
                }
            }
        }
        keys
    }

    /// Finds the contacts and wakes up the bodies that are disturbed by them. When this is repeated at the same
    /// step, only the given bodies are considered, whose motion has turned out to be different.
    fn detect(&mut self, changed: Option<&[bool]>) {
        let mut old = std::mem::take(&mut self.pairs);
        let mut waiting = self.broad_phase();
        while !waiting.is_empty() {
            let mut later = vec![];
            let mut disturbed: Vec<u64> = vec![];
            let mut searches: Vec<([BodyId; 2], Pair)> = vec![];
            for key in waiting {
                let same = |id: &BodyId| changed.is_some_and(|c| c.get(*id as usize) != Some(&true));
                if key.iter().all(same)
                    && let Some(pair) = old.remove(&key)
                {
                    self.pairs.insert(key, pair);
                } else if key.iter().any(|id| self.body(*id).is_some_and(Body::awake)) {
                    searches.push((key, old.remove(&key).unwrap_or_default()));
                } else {
                    // It may turn out later that they have to be woken up.
                    later.push(key);
                }
            }
            searches.sort_by_key(|(_, pair)| std::cmp::Reverse(pair.complexity()));
            let this = &*self;
            pool::for_each_mut(&mut searches, |(key, pair)| this.collide(*key, pair, changed.is_some()));
            for (key, pair) in searches {
                let awake = key.map(|id| self.body(id).is_some_and(Body::awake));
                // What rests on a body that is awake must be awake too.
                if awake != [true; 2]
                    && let Some([_, upper]) = self.support(key, &pair)
                    && let Some(b) = self.body(upper).filter(|b| b.asleep)
                {
                    disturbed.push(b.group);
                }
                self.pairs.insert(key, pair);
            }
            if disturbed.is_empty() {
                // The rest is at rest; keep the state for the time when it wakes up.
                for key in later {
                    if let Some(pair) = old.remove(&key) {
                        self.pairs.insert(key, pair);
                    }
                }
                break;
            }
            self.wake_groups(&disturbed);
            waiting = later;
        }
    }

    /// Finds the contacts without moving anything, for display.
    pub fn refresh(&mut self) {
        self.dt = 1.0 / RATE;
        let motion: Vec<_> = self.bodies.iter().flatten().map(|b| (b.velocity, b.spin, b.last)).collect();
        self.bodies.iter_mut().flatten().filter(|b| b.awake()).for_each(|b| b.begin(GRAVITY, 1.0 / RATE));
        self.detect(None);
        self.solve();
        for (body, motion) in self.bodies.iter_mut().flatten().zip(motion) {
            (body.velocity, body.spin, body.last) = motion;
        }
    }

    /// Expected motion of a body as seen from another one, which preserves the precision.
    fn motion(&self, a: &Body, b: &Body) -> Motion {
        if !b.awake() {
            return Motion::default();
        }
        let local = a.rotation.conjugate();
        let (velocity, spin) = b.plausible();
        Motion {
            shift: (local * (velocity * self.dt)).as_vec3(),
            turn: (local * (spin * self.dt)).as_vec3(),
            com: (local * (b.com() - a.position)).as_vec3(),
        }
    }

    /// Pose of the second frame relative to the first one.
    fn relative(a: (D3, DQuat), b: (D3, DQuat)) -> Pose {
        let inverse = a.1.conjugate();
        Pose { rotation: (inverse * b.1).as_quat(), translation: (inverse * (b.0 - a.0)).as_vec3() }
    }

    fn collide(&self, key: [BodyId; 2], pair: &mut Pair, again: bool) {
        let Some(a) = self.body(key[0]) else { return };
        let here = (a.position, a.rotation);
        if key[1] == GROUND {
            // Only the height and the inclination matter.
            let ground = (D3::new(a.position.x, a.position.y, 0.0), DQuat::IDENTITY);
            pair.collide_ground(&a.mesh, &Self::relative(here, ground), &self.motion(a, a), again);
        } else if let Some(b) = self.body(key[1]) {
            let now = Self::relative(here, (b.position, b.rotation));
            let past = Self::relative(a.past, b.past);
            let motions = [a, b].map(|b| self.motion(a, b));
            let exceptions = self.exceptions(key);
            pair.collide(&a.mesh, &b.mesh, &now, &past, &motions[0], &motions[1], &exceptions, again);
        }
    }

    /// Checks the solution against the contacts that have been left out to save time.
    /// Returns true if some of them turned out to be important, so the solution has to be updated.
    fn revise(&mut self) -> bool {
        let mut pairs = std::mem::take(&mut self.pairs);
        let mut changed = false;
        for (key, pair) in &mut pairs {
            let Some(a) = self.body(key[0]) else { continue };
            let b = self.body(key[1]);
            if a.awake() || b.is_some_and(Body::awake) {
                let motion = b.map_or(Motion::default(), |b| self.motion(a, b));
                changed |= pair.revise(&self.motion(a, a), &motion);
            }
        }
        self.pairs = pairs;
        changed
    }

    /// Finds the new velocities.
    fn solve(&mut self) {
        // Group the interacting bodies.
        let n = self.bodies.len();
        let mut parent: Vec<u32> = (0..n as u32).collect();
        let awake = |id: BodyId| self.body(id).is_some_and(Body::awake);
        let touching = self.pairs.iter().filter(|(_, p)| !p.contacts.is_empty()).map(|(k, _)| *k);
        for [a, b] in touching.chain(self.outer_mates().map(|m| m.bodies)) {
            if awake(a) && awake(b) {
                join(&mut parent, a, b);
            }
        }
        #[derive(Default)]
        struct Island {
            bodies: Vec<BodyId>,
            pairs: Vec<[BodyId; 2]>,
            mates: Vec<usize>,
        }
        let mut islands: Vec<Island> = vec![];
        let mut island_of = vec![usize::MAX; n];
        let mut slot = vec![FIXED; n];
        for i in 0..n {
            if awake(i as BodyId) {
                let root = find_root(&mut parent, i as u32) as usize;
                if island_of[root] == usize::MAX {
                    island_of[root] = islands.len();
                    islands.push(Island::default());
                }
                island_of[i] = island_of[root];
                let island = &mut islands[island_of[i]];
                slot[i] = island.bodies.len() as u32;
                island.bodies.push(i as BodyId);
            }
        }
        let owner = |ids: [BodyId; 2]| {
            ids.iter().filter(|&&i| i != GROUND).map(|&i| island_of[i as usize]).find(|&i| i != usize::MAX)
        };
        for (key, pair) in &self.pairs {
            if !pair.contacts.is_empty()
                && let Some(i) = owner(*key)
            {
                islands[i].pairs.push(*key);
            }
        }
        for (k, mate) in self.mates.iter().enumerate() {
            if let Some(i) = mate.as_ref().and_then(|m| owner(m.bodies)) {
                islands[i].mates.push(k);
            }
        }

        self.num_contacts = 0;
        for island in &mut islands {
            self.solve_island(&island.bodies, &island.pairs, &island.mates, &slot);
        }
    }

    fn solve_island(&mut self, ids: &[BodyId], keys: &[[BodyId; 2]], mates: &[usize], slot: &[u32]) {
        let mut free: Vec<Free> = ids
            .iter()
            .filter_map(|&id| self.body(id))
            .map(|b| Free { mass: b.mass, inertia: b.inertia(), velocity: b.free.0, spin: b.free.1 })
            .collect();
        let motions: Vec<Turning> =
            ids.iter().filter_map(|&id| self.body(id)).map(|b| Turning::new(b, self.dt)).collect();
        let slot_of = |id: BodyId| if id == GROUND { FIXED } else { slot[id as usize] };
        let mass: f64 = free.iter().map(|b| b.mass).sum();
        let dt = self.dt;
        // It must not depend on the division of the step, otherwise the mates would be too soft at the very
        // moment of an impact.
        let stiffness = mass * GRAVITY / SAG / (RATE * RATE);

        let mut contacts: Vec<solver::Contact> = vec![];
        for key in keys {
            let Some(a) = self.body(key[0]) else { continue };
            let coms = key.map(|id| self.body(id).map_or(D3::ZERO, Body::com));
            let bodies = key.map(slot_of);
            // What does not move has none.
            let turning = bodies.map(|b| motions.get(b as usize));
            for c in &self.pairs[key].contacts {
                let normal = a.rotation * c.n.as_dvec3();
                let point = a.point(c.p1) + normal * (c.dist as f64 * 0.5);
                let arms = coms.map(|c| point - c);
                let arc = |k: usize| turning[k].map_or(D3::ZERO, |b| b.arc * arms[k]);
                // The normal turns too.
                let speed_of =
                    |k: usize| self.body(key[k]).map_or(D3::ZERO, |b| b.velocity + b.spin.cross(arms[k]));
                let spin = |k: usize| self.body(key[k]).map_or(D3::ZERO, |b| b.spin);
                let shapes = self.body(key[1]).map(|b| [&*a.mesh, &*b.mesh]);
                let turn = match c.support(shapes) {
                    None => D3::ZERO,
                    Some(Support::First) => spin(0).cross(normal),
                    Some(Support::Second) => spin(1).cross(normal),
                    Some(Support::Edges(u, v)) => {
                        let u = a.rotation * u.as_dvec3();
                        let v = self.body(key[1]).map_or(D3::ZERO, |b| b.rotation * v.as_dvec3());
                        let cross = u.cross(v);
                        let turn = spin(0).cross(u).cross(v) + u.cross(spin(1).cross(v));
                        let turn = turn * cross.dot(normal).signum() / cross.length().max(f64::MIN_POSITIVE);
                        turn - normal * turn.dot(normal)
                    }
                };
                let turn = turn * (1.0 - turn.length() * dt / MAX_NORMAL_TURN).max(0.0);
                let arc = (arc(1) - arc(0)).dot(normal) / dt + turn.dot(speed_of(1) - speed_of(0)) * dt;
                let dist = c.dist as f64;
                let speed = if dist > 0.0 { -dist / dt } else { (-dist / (dt * RECOVERY)).min(PUSH_SPEED) };
                let mobility = |k: usize| {
                    turning[k].map_or(0.0, |b| {
                        let turn = arms[k].cross(normal);
                        b.inverse_mass + turn.dot(b.inverse_inertia * turn)
                    })
                };
                let force = a.rotation * c.force;
                let carried = force.dot(normal) / GRAVITY;
                let inertial = 1.0 / (mobility(0) + mobility(1));
                let stiffness = CONTACT_STIFFNESS * carried.clamp(inertial.min(mass), mass);
                contacts.push(solver::Contact {
                    bodies,
                    arms,
                    normal,
                    speed: speed - arc,
                    friction: FRICTION,
                    stiffness,
                    impulse: (force * dt).clamp_length_max(stiffness * MAX_REBOUND),
                });
            }
        }

        let mut rows: Vec<Row> = vec![];
        for &k in mates {
            // Some of them remember where they are.
            let Some(mate) = self.mates[k].as_mut().filter(|m| m.is_active()) else { continue };
            let [Some(a), Some(b)] = mate.bodies.map(|id| self.bodies[id as usize].as_ref()) else {
                continue;
            };
            let limit = if mate.settling { mass * HAND_ACCELERATION * dt } else { f64::INFINITY };
            let settled = mate.rows([a, b], mate.bodies.map(slot_of), stiffness, limit, dt, &mut rows);
            mate.settling &= !settled;
        }
        if let Some(grab) = self.grab.as_ref().filter(|g| ids.contains(&g.body)) {
            self.hand_rows(grab, slot_of(grab.body), &mut rows);
        }

        let guess: Vec<[D3; 2]> =
            ids.iter().filter_map(|&id| self.body(id)).map(|b| [b.velocity, b.spin]).collect();
        let stats = self.solver.solve(
            &mut free,
            &mut contacts,
            &rows,
            CONTACT_ERROR / dt,
            CONTACT_STIFFNESS * mass,
            &guess,
        );
        self.stats.iterations += stats.iterations;
        self.stats.converged &= stats.converged;
        self.num_contacts += contacts.len();

        let mut solved = contacts.iter();
        for key in keys {
            let to_local = self.body(key[0]).map_or(DQuat::IDENTITY, |a| a.rotation.conjugate());
            let pair = self.pairs.get_mut(key).unwrap();
            (pair.force, pair.torque) = Default::default();
            for (c, s) in pair.contacts.iter_mut().zip(&mut solved) {
                let force = s.impulse / dt;
                c.force = to_local * force;
                pair.force += force;
                pair.torque += s.arms[1].cross(force);
            }
        }
        for (&id, f) in ids.iter().zip(&free) {
            if let Some(body) = self.body_mut(id) {
                // Limiting them here would violate the contacts; it is done at the next step.
                (body.velocity, body.spin) = (f.velocity, f.spin);
            }
        }
    }

    /// The body and everything that is attached to it or rests on it.
    fn carried(&self, id: BodyId) -> Vec<BodyId> {
        let resting: Vec<[BodyId; 2]> =
            self.pairs.iter().filter_map(|(key, pair)| self.support(*key, pair)).collect();
        let mut found = vec![id];
        let mut i = 0;
        while i < found.len() {
            let mated = self.assembly(found[i]);
            let resting = resting.iter().filter(|[lower, _]| *lower == found[i]).map(|[_, upper]| *upper);
            for id in mated.into_iter().chain(resting).collect::<Vec<_>>() {
                if !found.contains(&id) {
                    found.push(id);
                }
            }
            i += 1;
        }
        found
    }

    /// The hand is a damped spring of limited force. It either maintains the position of the held point
    /// and lets the body swing, or maintains the orientation as well. In the latter case, gravity does not
    /// act on the held body.
    fn hand_rows(&self, grab: &Grab, slot: u32, rows: &mut Vec<Row>) {
        let Some(body) = self.body(grab.body) else { return };
        let load: f64 = self.carried(grab.body).iter().filter_map(|&id| self.body(id)).map(|b| b.mass).sum();
        // The spring and the damper are integrated implicitly.
        let (spring, damper) = (HAND_FREQUENCY * HAND_FREQUENCY, 2.0 * HAND_FREQUENCY);
        let gain = self.dt * (spring * self.dt + damper);
        let speed = spring / (spring * self.dt + damper);
        let limit = load * (HAND_ACCELERATION + GRAVITY) * self.dt;
        let mut row = |linear, angular, speed, stiffness, limit| {
            rows.push(Row {
                bodies: [FIXED, slot],
                linear,
                angular: [D3::ZERO, angular],
                speed,
                stiffness,
                limit,
                one_sided: false,
            });
        };

        let Some(orientation) = grab.orientation else {
            let point = body.point(grab.anchor);
            let shift = (grab.setpoint + grab.bias - point) * speed;
            for (k, axis) in D3::AXES.into_iter().enumerate() {
                row(axis, (point - body.com()).cross(axis), shift[k], load * gain, limit);
                // It would swing for too long without damping.
                let i = body.inertia();
                let inertia = i.x_axis.x + i.y_axis.y + i.z_axis.z;
                row(D3::ZERO, axis, 0.0, inertia * SWING_DAMPING * self.dt, f64::INFINITY);
            }
            return;
        };

        let com = body.com();
        let i = body.inertia();
        let inertia = (i.x_axis.x + i.y_axis.y + i.z_axis.z) / 2.0;
        let square = inertia / body.mass;
        // The force is applied to the center of mass in order to not disturb the orientation. Its target
        // is such that the held point ends up in the right place when the orientation is right.
        let local = body.rotation.conjugate() * (com - body.position);
        let target = grab.setpoint + grab.bias + orientation * (local - grab.anchor.as_dvec3());
        let shift = (target - com) * speed;
        let turn = rotation_between(body.rotation, orientation) * speed;
        for (k, axis) in D3::AXES.into_iter().enumerate() {
            row(axis, D3::ZERO, shift[k], load * gain, limit);
            row(D3::ZERO, axis, turn[k], load * square * gain, limit * square.sqrt());
        }
    }

    /// Positions of the contacts that carry load, for display.
    pub fn contacts(&self) -> Vec<f32> {
        let mut out = vec![];
        // What does not move is not simulated, so its contacts are not up to date.
        let movable = |key: &[BodyId; 2]| key.iter().any(|&id| self.body(id).is_some_and(Body::dynamic));
        for (key, pair) in self.pairs.iter().filter(|(key, _)| movable(key)) {
            let Some(body) = self.body(key[0]) else { continue };
            for c in pair.contacts.iter().filter(|c| c.is_loaded()) {
                out.extend(body.point(c.p1).as_vec3().to_array());
            }
        }
        out
    }
}

fn extent(parts: &[Part]) -> Option<(V3, V3)> {
    let (mut lo, mut hi) = (V3::INFINITY, V3::NEG_INFINITY);
    for v in parts.iter().flat_map(|p| &p.verts) {
        lo = lo.min(*v);
        hi = hi.max(*v);
    }
    (lo.is_finite() && hi.is_finite()).then_some((lo, hi))
}

/// The shortest rotation from one orientation to another one.
fn rotation_between(from: DQuat, to: DQuat) -> D3 {
    let q = (to * from.conjugate()).normalize();
    (if q.w < 0.0 { -q } else { q }).to_scaled_axis()
}

/// Change of the angular velocity over a step due to the gyroscopic torque, integrated implicitly.
fn gyroscopic(inertia: &DMat3, spin: D3, dt: f64) -> D3 {
    let momentum = *inertia * spin;
    let jacobian = *inertia + (solver::cross_matrix(spin) * *inertia - solver::cross_matrix(momentum)) * dt;
    let change = jacobian.inverse() * (spin.cross(momentum) * -dt);
    if change.is_finite() { change } else { D3::ZERO }
}
