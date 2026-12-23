//! The simulation as the user sees it: bodies made of parts, mates, and a hand that moves things.

use crate::contact::{self, Joint, MARGIN, Motion, Pair, Pose};
use crate::geom::{CollisionMesh, D3, Moments, Part, V3, find_root, join};
use crate::solver::{self, FIXED, Free, Row, Solver, Stats};
use glam::{DMat3, DQuat};
use std::collections::HashMap;
use std::sync::Arc;

pub type BodyId = u32;
pub type MateId = u32;

/// Steps per second of simulated time.
pub const RATE: f64 = 240.0;
/// Bodies must not move farther than this relative to each other between the checks for contacts, mm,
/// otherwise thin features could jump over each other. Steps are divided as necessary.
const MAX_TRAVEL: f32 = 0.25;
const MAX_SUBSTEPS: usize = 16;
const GRAVITY: f64 = 9806.65;
/// Speed limit, mm/s. It bounds the distance over which contacts have to be anticipated.
const MAX_SPEED: f64 = 5.0e3;
/// Limit on the rotation speed, rad/s. Small parts would otherwise spin faster than can be resolved.
const MAX_SPIN: f64 = 96.0;
const FRICTION: f64 = 0.3;

/// Penetration caused by the weight of everything that interacts, mm, divided by `RECOVERY`.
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
/// Rate at which the hand adapts to the load, 1/s.
const HAND_ADAPTATION: f64 = 5.0;
/// Damping of the body that hangs in the hand, 1/s.
const SWING_DAMPING: f64 = 5.0;
/// Damping of the rotation about the axis of a mate, 1/s.
const HINGE_DAMPING: f64 = 1.0;
/// Speed that the released body may retain, mm/s.
const THROW_SPEED: f64 = 500.0;
/// Speed at which a new mate pulls the bodies together, mm/s and rad/s.
const MATE_SPEED: [f64; 2] = [200.0, 4.0];
/// Shortest distance that a new mate moves the bodies at once, mm.
const MIN_LEAP: f64 = 1.0;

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
    /// At unit density.
    moments: Moments,
    /// Position of the model's origin in the frame of the body.
    pub origin: V3,
    /// g
    pub mass: f64,
    pub fixed: bool,
    /// Whether rays can hit it.
    pub pickable: bool,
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
        self.rotation * self.moments.com + self.position
    }

    fn inertia(&self) -> DMat3 {
        let r = DMat3::from_quat(self.rotation);
        r * (self.moments.inertia * (self.mass / self.moments.volume)) * r.transpose()
    }

    /// Upper bound on the speed of any point.
    fn speed(&self) -> f64 {
        self.velocity.length() + self.spin.length() * self.radius
    }

    /// Displacement of a point over the step that is not accounted for by its velocity because it moves
    /// along an arc. It has to be exact, otherwise the correction of the errors would spin up the mated bodies.
    fn arc(&self, p: D3, dt: f64) -> D3 {
        let arm = p - self.com();
        DQuat::from_scaled_axis(self.spin * dt) * arm - arm - self.spin.cross(arm) * dt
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

    fn limited(velocity: D3, spin: D3) -> (D3, D3) {
        (velocity.clamp_length_max(MAX_SPEED), spin.clamp_length_max(MAX_SPIN))
    }

    /// Finds the free motion and guesses the actual one by extrapolation.
    fn begin(&mut self, gravity: f64, dt: f64) {
        let gyroscopic = gyroscopic(&self.inertia(), self.spin, dt);
        self.free = Self::limited(self.velocity - D3::Z * (gravity * dt), self.spin + gyroscopic);
        let now = (self.velocity, self.spin);
        let guess = (self.velocity * 2.0 - self.last.0, self.spin * 2.0 - self.last.1);
        (self.velocity, self.spin) = Self::limited(guess.0, guess.1);
        self.last = now;
    }
}

#[derive(Copy, Clone, Debug)]
pub enum Mass {
    /// kg/m^3 (0.001 g/mm^3 = 1000 kg/m^3)
    Density(f64),
    /// g
    Total(f64),
}

impl Mass {
    fn total(self, unit: &Moments) -> f64 {
        match self {
            Mass::Density(d) => d * 1.0e-6 * unit.volume,
            Mass::Total(m) => m,
        }
    }
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum MateKind {
    /// The faces are parallel at the given distance.
    Coplanar,
    /// The axes are aligned.
    Coaxial,
    /// The directions are aligned.
    Parallel,
    /// The current relative position is maintained.
    Lock,
}

/// A face or an axis of a body in its own frame. The direction of a face points outward.
#[derive(Copy, Clone, Debug)]
pub struct Feature {
    pub body: BodyId,
    pub point: V3,
    pub direction: V3,
    /// Whether this is a face, so the sign of the direction matters.
    pub facing: bool,
}

#[derive(Clone, Debug)]
pub struct Mate {
    pub kind: MateKind,
    pub bodies: [BodyId; 2],
    pub points: [V3; 2],
    /// The direction is such that the mate holds when both are aligned.
    pub axes: [V3; 2],
    /// Distance between the faces along the first axis, mm.
    pub distance: f64,
    /// Outward normals of the mated features that are faces.
    pub normals: [Option<V3>; 2],
    /// Orientation of the second body relative to the first one for `Lock`.
    pub lock: DQuat,
    /// The mate is still pulling the bodies together.
    pub settling: bool,
}

/// Displacement of some bodies as a whole in order to satisfy a mate.
#[derive(Clone, Debug)]
struct Placement {
    /// Index of the mated body that is moved.
    moved: usize,
    /// All of the bodies that are moved.
    members: Vec<BodyId>,
    turn: DQuat,
    shift: D3,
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
}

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
}

#[derive(Default)]
pub struct Sim {
    /// Duration of the current step, s.
    dt: f64,
    bodies: Vec<Option<Body>>,
    mates: Vec<Option<Mate>>,
    pairs: HashMap<[BodyId; 2], Pair>,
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
        let moments = Moments::of(&parts);
        if moments.volume <= 0.0 {
            return None;
        }
        let position = center.as_dvec3() + offset;
        let com = moments.com.as_vec3();
        let radius = mesh.verts.iter().map(|v| v.distance(com)).fold(0.0, f32::max) as f64;
        self.bodies.push(Some(Body {
            mesh,
            mass: mass.total(&moments),
            moments,
            origin: -center,
            fixed: false,
            pickable: true,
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
            radius,
            group: 0,
        }));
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

    pub fn remove_body(&mut self, id: BodyId) {
        if self.grab.as_ref().is_some_and(|g| g.body == id) {
            self.grab = None;
        }
        for mate in &mut self.mates {
            if mate.as_ref().is_some_and(|m| m.bodies.contains(&id)) {
                *mate = None;
            }
        }
        if let Some(slot) = self.bodies.get_mut(id as usize) {
            *slot = None;
        }
        self.pairs.retain(|k, _| !k.contains(&id));
        self.wake_all();
    }

    pub fn set_mass(&mut self, id: BodyId, mass: Mass) {
        if let Some(body) = self.body_mut(id) {
            body.mass = mass.total(&body.moments);
            self.wake_all();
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
            self.wake_all();
        }
    }

    pub fn set_pickable(&mut self, id: BodyId, pickable: bool) {
        if let Some(body) = self.body_mut(id) {
            body.pickable = pickable;
        }
    }

    /// Moves the body to the given place, at rest.
    pub fn set_pose(&mut self, id: BodyId, position: D3, rotation: DQuat) {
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
            self.wake_all();
        }
    }

    pub fn state(&self, id: BodyId) -> Option<State> {
        let b = self.body(id)?;
        Some(State { pose: (b.position, b.rotation), past: b.past, velocity: b.velocity, spin: b.spin })
    }

    /// Continues the motion from the state obtained from `state`.
    pub fn set_state(&mut self, id: BodyId, state: State) {
        self.set_pose(id, state.pose.0, state.pose.1);
        if let Some(body) = self.body_mut(id) {
            (body.past, body.velocity, body.spin) = (state.past, state.velocity, state.spin);
        }
    }

    /// Sets the velocity of a body.
    pub fn push(&mut self, id: BodyId, velocity: D3) {
        if let Some(body) = self.body_mut(id) {
            body.velocity = velocity;
            body.wake();
        }
    }

    pub fn raycast(&self, origin: D3, direction: D3) -> Option<Hit> {
        let mut best: Option<Hit> = None;
        for (id, body) in self.bodies.iter().enumerate() {
            let Some(body) = body.as_ref().filter(|b| b.pickable) else { continue };
            let inverse = body.rotation.conjugate();
            let o = (inverse * (origin - body.position)).as_vec3();
            let d = (inverse * direction).as_vec3();
            let limit = best.as_ref().map_or(f32::MAX, |b| b.distance as f32);
            if let Some((distance, tri)) = body.mesh.raycast(o, d, limit) {
                let t = &body.mesh.tris[tri as usize];
                best = Some(Hit {
                    body: id as BodyId,
                    distance: distance as f64,
                    point: o + d * distance,
                    source: t.source,
                });
            }
        }
        best
    }

    pub fn grab(&mut self, id: BodyId, anchor: V3) -> bool {
        let Some(body) = self.body(id).filter(|b| b.dynamic()) else { return false };
        let target = body.point(anchor);
        self.grab =
            Some(Grab { body: id, anchor, target, setpoint: target, orientation: None, bias: D3::ZERO });
        self.wake_all();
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
        for id in self.assembly(grab.body, false) {
            if let Some(body) = self.body_mut(id) {
                body.velocity = body.velocity.clamp_length_max(THROW_SPEED);
                body.wake();
            }
        }
    }

    /// The free bodies that are connected to the given one by mates, including itself.
    /// If `rigid` is set, only the mates that do not permit any motion are considered.
    fn assembly(&self, id: BodyId, rigid: bool) -> Vec<BodyId> {
        let mut found = vec![id];
        let mut i = 0;
        while i < found.len() {
            let current = found[i];
            let relevant = |m: &&Mate| m.bodies.contains(&current) && (!rigid || m.kind == MateKind::Lock);
            for mate in self.mates.iter().flatten().filter(relevant) {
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

    /// Adds a mate. The second body is the one that moves if possible.
    pub fn add_mate(&mut self, kind: MateKind, a: Feature, b: Feature) -> Result<MateId, &'static str> {
        if a.body == b.body {
            return Err("both features belong to the same body");
        }
        let (Some(ba), Some(bb)) = (self.body(a.body), self.body(b.body)) else {
            return Err("no such body");
        };
        if ba.fixed && bb.fixed {
            return Err("both bodies are fixed");
        }
        let mut axes = [a, b].map(|f| f.direction.normalize_or(V3::Z));
        let aligned = (ba.rotation * axes[0].as_dvec3()).dot(bb.rotation * axes[1].as_dvec3()) >= 0.0;
        // Faces look at each other. If either is an axis, it is turned the shortest way.
        let facing = a.facing && b.facing && matches!(kind, MateKind::Coplanar | MateKind::Coaxial);
        if facing || !aligned {
            axes[1] = -axes[1];
        }
        let mut mate = Mate {
            kind,
            bodies: [a.body, b.body],
            points: match kind {
                // The origin of the second body is held at its current place.
                MateKind::Lock => {
                    [(ba.rotation.conjugate() * (bb.position - ba.position)).as_vec3(), V3::ZERO]
                }
                _ => [a.point, b.point],
            },
            axes,
            distance: 0.0,
            normals: [a, b].map(|f| f.facing.then_some(f.direction)),
            lock: ba.rotation.conjugate() * bb.rotation,
            settling: true,
        };
        self.attach(&mut mate, true);
        self.mates.push(Some(mate));
        self.reconsider([a.body, b.body]);
        Ok(self.mates.len() as MateId - 1)
    }

    /// Turns one of the mated bodies over.
    pub fn flip_mate(&mut self, id: MateId) {
        self.change_mate(id, |m| m.axes[1] = -m.axes[1]);
    }

    /// Sets the distance between the faces of a coplanar mate, mm.
    pub fn set_mate_distance(&mut self, id: MateId, distance: f64) {
        self.change_mate(id, |m| m.distance = distance);
    }

    fn change_mate(&mut self, id: MateId, change: impl FnOnce(&mut Mate)) {
        // It must not get in the way while the bodies are being moved.
        if let Some(mut mate) = self.mates.get_mut(id as usize).and_then(Option::take) {
            change(&mut mate);
            self.attach(&mut mate, false);
            self.reconsider(mate.bodies);
            self.mates[id as usize] = Some(mate);
        }
    }

    /// Brings the bodies together at once unless this breaks other mates, there is something in the way, or they
    /// are almost in place. In these cases they are going to be pulled gradually, subject to the contacts.
    /// `new` permits turning the moved body over or taking it out if there is no room for it otherwise.
    fn attach(&mut self, mate: &mut Mate, new: bool) {
        mate.settling = true;
        let distance = |p: &Placement| {
            let moved = p.members.iter().filter_map(|&id| Some((self.body(id)?, self.placed(id, p)?)));
            let distance = moved.map(|(b, (position, rotation))| {
                position.distance(b.position) + rotation.angle_between(b.rotation) * b.radius
            });
            distance.fold(0.0, f64::max)
        };
        let placement = match mate.kind {
            MateKind::Lock => None,
            MateKind::Coaxial => self.place_coaxial(mate, new),
            MateKind::Coplanar | MateKind::Parallel => self.place_face(mate, new),
        };
        if let Some((chosen, placement)) = placement.filter(|(_, p)| distance(p) > MIN_LEAP) {
            *mate = chosen;
            for id in placement.members.clone() {
                if let Some((position, rotation)) = self.placed(id, &placement) {
                    self.set_pose(id, position, rotation);
                }
            }
        }
    }

    /// Finds how to move the bodies such that the faces meet.
    fn place_face(&self, mate: &Mate, new: bool) -> Option<(Mate, Placement)> {
        let mut nearest = self.bring(mate)?;
        // Raise it above the ground along whatever direction is available.
        let depth = -self.lowest(&nearest);
        if depth > 0.01 {
            let normal = self.placed(mate.bodies[0], &nearest)?.1 * mate.axes[0].as_dvec3();
            let up =
                if mate.kind == MateKind::Parallel { D3::Z } else { D3::Z.reject_from_normalized(normal) };
            nearest.shift += up * (depth / up.z.max(0.1));
            if up.z < 0.1 || !self.permits(&nearest) {
                return None;
            }
        }
        if self.obstacles(&nearest).is_empty() {
            return Some((Mate { settling: false, ..mate.clone() }, nearest));
        }
        // Approach from the outside, such that whatever is in the way is found.
        let outside = self.pull_out(mate, nearest, false).filter(|_| new && mate.kind == MateKind::Coplanar);
        outside.filter(|p| self.lowest(p) > -0.01 && self.permits(p)).map(|p| (mate.clone(), p))
    }

    /// Finds how to move the bodies such that the axes are aligned. The mate may have to be turned over.
    fn place_coaxial(&self, mate: &Mate, new: bool) -> Option<(Mate, Placement)> {
        let mate = Mate { settling: false, ..mate.clone() };
        let nearest = self.bring(&mate)?;
        // A pin that has been moved sideways to its hole is probably inside of the other part now.
        let blocked = !self.obstacles(&nearest).is_empty();
        let depth = |p: &Placement| (-self.lowest(p)).max(0.0);
        if !blocked && depth(&nearest) < 0.01 {
            return Some((mate, nearest));
        }
        // Place it at the entrance, such that it can be inserted properly. If there is no room there,
        // approach from the other side.
        let mut candidates = vec![];
        if !blocked {
            candidates.push((nearest.clone(), mate.clone()));
        }
        candidates.extend(self.pull_out(&mate, nearest.clone(), false).map(|p| (p, mate.clone())));
        if new && mate.normals[nearest.moved].is_some() {
            let turned = Mate { axes: [mate.axes[0], -mate.axes[1]], ..mate.clone() };
            let placement = self.bring(&turned).and_then(|p| self.pull_out(&turned, p, false));
            candidates.extend(placement.map(|p| (p, turned)));
        }
        candidates.extend(self.pull_out(&mate, nearest.clone(), true).map(|p| (p, mate.clone())));
        // Other mates may prevent the parts from sliding.
        let candidates = candidates.into_iter().filter(|(p, m)| self.holds(m, p) && self.permits(p));
        // Moving along the axis is of no use if it is horizontal, so the difference must be significant.
        let best = candidates.map(|(p, m)| (depth(&p), p, m)).reduce(|best, next| {
            if best.0 > 0.01 && next.0 < (best.0 - 1.0).max(0.01) { next } else { best }
        });
        // If there is no suitable place, let the contacts show what is in the way.
        best.map(|(_, p, m)| (m, p)).or((!blocked).then_some((mate, nearest)))
    }

    /// Whether the mate holds after the displacement.
    fn holds(&self, mate: &Mate, placement: &Placement) -> bool {
        let [a, b] = mate.bodies.map(|id| self.placed(id, placement));
        a.zip(b).is_none_or(|(a, b)| mate.holds([a, b]))
    }

    /// Whether the existing mates of the displaced bodies hold.
    fn permits(&self, placement: &Placement) -> bool {
        let affected = |m: &&Mate| m.bodies.iter().any(|b| placement.members.contains(b));
        self.mates.iter().flatten().filter(affected).all(|m| self.holds(m, placement))
    }

    /// The nearest place where the mate holds.
    fn bring(&self, mate: &Mate) -> Option<Placement> {
        let place = self.place(mate)?;
        let (moved, target, members) = [1, 0].into_iter().find_map(|moved| {
            let (id, other) = (mate.bodies[moved], mate.bodies[1 - moved]);
            let target = mate.satisfy(place, moved);
            if let Some(members) = self.movable(id, other, target) {
                return Some((moved, target, members));
            }
            Some((moved, self.reconcile(mate, id)?, vec![id]))
        })?;
        let turn = target.1 * place[moved].1.conjugate();
        Some(Placement { moved, members, turn, shift: target.0 - turn * place[moved].0 })
    }

    /// Pose of the body after the displacement.
    fn placed(&self, id: BodyId, placement: &Placement) -> Option<(D3, DQuat)> {
        let b = self.body(id)?;
        let Placement { turn, shift, .. } = *placement;
        let moves = placement.members.contains(&id);
        Some(if moves { (turn * b.position + shift, turn * b.rotation) } else { (b.position, b.rotation) })
    }

    /// Finds the pose of a body near the current one at which the new mate holds along with all of the
    /// existing ones, while the other bodies stay in place.
    fn reconcile(&self, mate: &Mate, id: BodyId) -> Option<(D3, DQuat)> {
        let body = self.body(id).filter(|b| b.dynamic())?;
        let relevant = |m: &&Mate| m.bodies.contains(&id);
        let mates: Vec<_> =
            self.mates.iter().flatten().filter(relevant).chain([mate]).map(|m| (m, self.place(m))).collect();
        // The lengths are normalized to the size of the body.
        let scale = body.radius.max(1.0e-3);
        let com = body.com();
        let pose = |x: &[D3; 2]| {
            let turn = DQuat::from_scaled_axis(x[1]);
            (com + x[0] * scale + turn * (body.position - com), (turn * body.rotation).normalize())
        };
        let placed = |m: &Mate, place: [(D3, DQuat); 2], x: &[D3; 2]| {
            [0, 1].map(|k| if m.bodies[k] == id { pose(x) } else { place[k] })
        };
        let x = solver::least_squares(|x| {
            let errors = mates.iter().filter_map(|(m, place)| Some(m.error(placed(m, (*place)?, x))));
            errors.flat_map(|(shift, turn)| [shift / scale, turn]).collect()
        });
        // Planes that are parallel up to an error meet very far away.
        let [a, b] = mate.bodies.map(|id| self.body(id));
        let (a, b) = a.zip(b)?;
        let near = x[0].length() * scale < 4.0 * (a.com().distance(b.com()) + a.radius + b.radius);
        let good = mates.iter().all(|(m, place)| place.is_some_and(|place| m.holds(placed(m, place, &x))));
        (near && good).then(|| pose(&x))
    }

    /// Poses of the mated bodies.
    fn place(&self, mate: &Mate) -> Option<[(D3, DQuat); 2]> {
        let [a, b] = mate.bodies.map(|id| self.body(id).map(|b| (b.position, b.rotation)));
        Some([a?, b?])
    }

    /// Slides the placed bodies along the axis of the mate until they are clear of the other mated body
    /// and of whatever else is there.
    fn pull_out(&self, mate: &Mate, mut placement: Placement, reverse: bool) -> Option<Placement> {
        let moved = placement.moved;
        let [a, b] = [moved, 1 - moved].map(|i| self.body(mate.bodies[i]));
        let (a, b) = a.zip(b)?;
        let (_, rotation) = self.placed(mate.bodies[moved], &placement)?;
        let com = placement.turn * a.com() + placement.shift;
        // A face is at the front of its body, which has to be on the side that the face looks away from.
        let normal = |rotation: DQuat, n: Option<V3>| n.map(|n| rotation * n.as_dvec3());
        let axis = b.rotation * mate.axes[1 - moved].as_dvec3();
        let nearest = axis * axis.dot(com - b.com()).signum();
        let direction = normal(rotation, mate.normals[moved]).map(|n| -n);
        let direction = direction.or(normal(b.rotation, mate.normals[1 - moved])).unwrap_or(nearest);
        let direction = if reverse { -direction } else { direction };
        let start = placement.shift;
        let mut cleared = vec![mate.bodies[1 - moved]];
        // Everything that is in the way there has to be passed too.
        for _ in 0..self.bodies.len() {
            let bodies = cleared.iter().filter_map(|&id| self.body(id));
            let front = bodies.flat_map(|b| b.mesh.verts.iter().map(|&v| b.point(v).dot(direction)));
            let front = front.fold(f64::NEG_INFINITY, f64::max);
            placement.shift = start;
            placement.shift += direction * (1.0 + front + self.extent(&placement, -direction));
            let more = self.obstacles(&placement);
            if more.iter().all(|id| cleared.contains(id)) {
                break;
            }
            cleared.extend(more);
        }
        Some(placement)
    }

    /// How far the placed bodies extend along the given direction.
    fn extent(&self, placement: &Placement, direction: D3) -> f64 {
        let poses =
            placement.members.iter().filter_map(|&id| Some((self.body(id)?, self.placed(id, placement)?)));
        let along = poses.flat_map(|(b, (position, rotation))| {
            b.mesh.verts.iter().map(move |v| (position + rotation * v.as_dvec3()).dot(direction))
        });
        along.fold(f64::NEG_INFINITY, f64::max)
    }

    /// Height of the lowest point of the placed bodies.
    fn lowest(&self, placement: &Placement) -> f64 {
        -self.extent(placement, -D3::Z)
    }

    /// The other bodies that the displaced ones would overlap, except for those that they overlap already.
    fn obstacles(&self, placement: &Placement) -> Vec<BodyId> {
        let others = (0..self.bodies.len() as BodyId).filter(|id| !placement.members.contains(id));
        let blocks = |&id: &BodyId| {
            let Some(other) = self.body(id) else { return false };
            let pose = (other.position, other.rotation);
            placement.members.iter().any(|&member| {
                let (Some(b), Some(placed)) = (self.body(member), self.placed(member, placement)) else {
                    return false;
                };
                let overlap = |p| contact::intersect(&b.mesh, &other.mesh, &Self::relative(p, pose));
                overlap(placed) && !overlap((b.position, b.rotation))
            })
        };
        others.filter(blocks).collect()
    }

    /// Has to be used when a mate between the bodies changes, because it may bear some of the contacts.
    fn reconsider(&mut self, [a, b]: [BodyId; 2]) {
        if let Some(pair) = self.pairs.get_mut(&[a.min(b), a.max(b)]) {
            pair.invalidate();
        }
        self.wake_all();
    }

    /// The bodies that have to be moved in order to place the given one as specified without violating the
    /// existing mates and without moving the other one, if this is possible.
    fn movable(&self, id: BodyId, other: BodyId, (position, rotation): (D3, DQuat)) -> Option<Vec<BodyId>> {
        if self.can_move(id, position, rotation) {
            return Some(vec![id]);
        }
        // Move everything that is attached to it as well.
        let members = self.assembly(id, false);
        let free = |b: BodyId| self.body(b).is_some_and(Body::dynamic);
        let anchored =
            |m: &Mate| m.bodies.iter().any(|b| members.contains(b)) && !m.bodies.iter().all(|&b| free(b));
        let possible = free(id) && !members.contains(&other) && !self.mates.iter().flatten().any(anchored);
        possible.then_some(members)
    }

    /// Whether the body can be placed there without violating the existing mates.
    fn can_move(&self, id: BodyId, position: D3, rotation: DQuat) -> bool {
        let place = |b: BodyId| {
            if b == id { Some((position, rotation)) } else { self.body(b).map(|b| (b.position, b.rotation)) }
        };
        self.body(id).is_some_and(Body::dynamic)
            && self.mates.iter().flatten().filter(|m| m.bodies.contains(&id)).all(|m| {
                match m.bodies.map(place) {
                    [Some(a), Some(b)] => m.holds([a, b]),
                    _ => false,
                }
            })
    }

    pub fn bodies(&self) -> impl Iterator<Item = BodyId> {
        self.bodies.iter().enumerate().filter(|(_, b)| b.is_some()).map(|(id, _)| id as BodyId)
    }

    pub fn mates(&self) -> impl Iterator<Item = MateId> {
        self.mates.iter().enumerate().filter(|(_, m)| m.is_some()).map(|(id, _)| id as MateId)
    }

    pub fn mate(&self, id: MateId) -> Option<&Mate> {
        self.mates.get(id as usize)?.as_ref()
    }

    /// Adds a mate obtained from `mate` earlier. The bodies are not moved.
    pub fn restore_mate(&mut self, mate: Mate) -> Result<MateId, &'static str> {
        self.place(&mate).ok_or("no such body")?;
        self.reconsider(mate.bodies);
        self.mates.push(Some(mate));
        Ok(self.mates.len() as MateId - 1)
    }

    /// The contacts of every pair of bodies, see `Pair::history`.
    pub fn contact_history(&self) -> impl Iterator<Item = ([BodyId; 2], Vec<(V3, V3, f32)>)> {
        let pairs = self.pairs.iter().filter(|(key, _)| key[1] != GROUND);
        pairs.map(|(key, pair)| (*key, pair.history())).filter(|(_, history)| !history.is_empty())
    }

    /// Has to be used after everything else has been restored. The first identifier is less than the second.
    pub fn restore_contacts(&mut self, key: [BodyId; 2], history: impl Iterator<Item = (V3, V3, f32)>) {
        self.pairs.insert(key, Pair::from_history(history));
    }

    pub fn remove_mate(&mut self, id: MateId) {
        if let Some(mate) = self.mates.get_mut(id as usize).and_then(Option::take) {
            self.reconsider(mate.bodies);
        }
    }

    /// The mates that contradict something, so the bodies are not where they should be.
    pub fn unsatisfied_mates(&self) -> Vec<MateId> {
        let holds = |m: &Mate| {
            self.place(m).is_none_or(|place| {
                let (shift, turn) = m.error(place);
                shift.length() < 0.05 && turn.length() < 0.005
            })
        };
        let mates = self.mates.iter().enumerate();
        mates.filter(|(_, m)| m.as_ref().is_some_and(|m| !holds(m))).map(|(id, _)| id as MateId).collect()
    }

    pub fn is_idle(&self) -> bool {
        self.grab.is_none() && self.bodies.iter().flatten().all(|b| !b.awake())
    }

    /// Advances the simulation by `1 / RATE` seconds.
    pub fn step(&mut self) {
        self.stats = Stats { converged: true, ..Default::default() };
        self.dt = 1.0 / RATE;
        let substeps = (self.travel() / MAX_TRAVEL).ceil().clamp(1.0, MAX_SUBSTEPS as f32);
        self.dt /= substeps as f64;
        for _ in 0..substeps as usize {
            self.substep();
        }
        self.settle();
    }

    /// The largest displacement of the features that are close to each other over the step, mm.
    fn travel(&self) -> f32 {
        let mut travel = MAX_TRAVEL;
        for key in self.broad_phase() {
            let [Some(a), Some(b)] = key.map(|id| self.body(id)) else { continue };
            if a.awake() || b.awake() {
                let motions = [a, b].map(|b| self.motion(a, b));
                let pose = Self::relative((a.position, a.rotation), (b.position, b.rotation));
                travel = contact::travel(&a.mesh, &b.mesh, &pose, &motions[0], &motions[1], travel);
            }
        }
        travel
    }

    fn substep(&mut self) {
        // A firm grip carries the weight of the held body and of whatever is rigidly attached to it.
        let firm = self.grab.as_ref().filter(|g| g.orientation.is_some());
        let held = firm.map_or(vec![], |g| self.assembly(g.body, true));
        for (id, body) in self.bodies.iter_mut().enumerate() {
            if let Some(body) = body.as_mut().filter(|b| b.awake()) {
                body.begin(if held.contains(&(id as BodyId)) { 0.0 } else { GRAVITY }, self.dt);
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
        let mut detect = true;
        for pass in 0..MAX_PASSES {
            if detect {
                self.detect(pass > 0);
            }
            let expected: Vec<_> =
                self.bodies.iter().map(|b| b.as_ref().map(|b| (b.velocity, b.spin))).collect();
            self.solve(&held);
            detect = self.bodies.iter().flatten().zip(expected.iter().flatten()).any(|(b, e)| {
                let error = (b.velocity - e.0).length() + (b.spin - e.1).length() * b.radius;
                error * self.dt > MARGIN as f64
            });
            detect |= self.disturb();
            if !detect && !self.revise() {
                break;
            }
        }

        for body in self.bodies.iter_mut().flatten() {
            body.past = (body.position, body.rotation);
            if body.awake() {
                let com = body.com() + body.velocity * self.dt;
                body.rotation = (DQuat::from_scaled_axis(body.spin * self.dt) * body.rotation).normalize();
                body.position = com - body.rotation * body.moments.com;
            }
        }
    }

    /// Puts the bodies that have been at rest for a while to sleep. The rest of the world perceives them
    /// as fixed until something disturbs them, see `support` and `disturb`.
    fn settle(&mut self) {
        let grabbed = self.grab.as_ref().map(|g| g.body);
        for (id, body) in self.bodies.iter_mut().enumerate() {
            let Some(body) = body.as_mut().filter(|b| b.awake()) else { continue };
            let turn = (body.rotation * body.rest.1.conjugate()).xyz().length() * 2.0;
            let drift = body.position.distance(body.rest.0) + turn * body.radius;
            if drift < SLEEP_DRIFT && grabbed != Some(id as BodyId) {
                body.quiet += 1;
            } else {
                body.quiet = 0;
                body.rest = (body.position, body.rotation);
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
        for mate in self.mates.iter().flatten() {
            let [a, b] = mate.bodies;
            links.extend([[a, b], [b, a]]);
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
            for member in self.assembly(id, false) {
                let Some(body) = self.body_mut(member) else { continue };
                (body.asleep, body.group) = (true, group);
                (body.velocity, body.spin) = Default::default();
                body.last = Default::default();
            }
        }
        for pair in self.pairs.values_mut() {
            pair.rest_force = pair.force;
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
        let mechanism: Vec<BodyId> =
            self.mates.iter().flatten().filter(|m| m.kind != MateKind::Lock).flat_map(|m| m.bodies).collect();
        for (key, pair) in &self.pairs {
            let [Some(a), Some(b)] = key.map(|id| self.body(id)) else { continue };
            for (id, sleeper, other) in [(key[0], a, b), (key[1], b, a)] {
                let limit = if mechanism.contains(&id) { WAKE_FORCE_MECHANISM } else { WAKE_FORCE };
                let limit = limit * sleeper.mass * GRAVITY;
                if sleeper.asleep
                    && !sleeper.fixed
                    && other.awake()
                    && pair.force.distance(pair.rest_force) > limit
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

    /// Pairs of bodies that are locked together, so they do not collide.
    fn locked(&self) -> Vec<[BodyId; 2]> {
        let locks = self.mates.iter().flatten().filter(|m| m.kind == MateKind::Lock);
        locks.map(|m| [m.bodies[0].min(m.bodies[1]), m.bodies[0].max(m.bodies[1])]).collect()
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
        let locked = self.locked();
        let mut keys: Vec<[BodyId; 2]> = vec![];
        for (i, a) in entries.iter().enumerate() {
            if a.lo.z < 0.0 {
                keys.push([a.id, GROUND]);
            }
            for b in entries[i + 1..].iter().take_while(|b| b.lo.x <= a.hi.x) {
                if a.lo.y <= b.hi.y && b.lo.y <= a.hi.y && a.lo.z <= b.hi.z && b.lo.z <= a.hi.z {
                    let key = [a.id.min(b.id), a.id.max(b.id)];
                    if !locked.contains(&key) {
                        keys.push(key);
                    }
                }
            }
        }
        keys
    }

    /// Finds the contacts and wakes up the bodies that are disturbed by them.
    fn detect(&mut self, again: bool) {
        let mut old = std::mem::take(&mut self.pairs);
        let mut waiting = self.broad_phase();
        while !waiting.is_empty() {
            let mut later = vec![];
            let mut disturbed: Vec<u64> = vec![];
            for key in waiting {
                let mut pair = old.remove(&key).unwrap_or_default();
                let awake = key.map(|id| self.body(id).is_some_and(Body::awake));
                if awake == [false; 2] {
                    // It may turn out later that they have to be woken up.
                    later.push(key);
                    old.insert(key, pair);
                    continue;
                }
                self.collide(key, &mut pair, again);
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
        for key in self.locked() {
            if let Some(mut pair) = old.remove(&key) {
                pair.suspend();
                self.pairs.insert(key, pair);
            }
        }
    }

    /// Expected motion of a body as seen from another one, which preserves the precision.
    fn motion(&self, a: &Body, b: &Body) -> Motion {
        if !b.awake() {
            return Motion::default();
        }
        let local = a.rotation.conjugate();
        Motion {
            shift: (local * (b.velocity * self.dt)).as_vec3(),
            turn: (local * (b.spin * self.dt)).as_vec3(),
            com: (local * (b.com() - a.position)).as_vec3(),
        }
    }

    /// The axes that the bodies share, in the frame of the first one.
    fn joints(&self, key: [BodyId; 2]) -> Vec<Joint> {
        let coaxial = self.mates.iter().flatten().filter(|m| m.kind == MateKind::Coaxial && !m.settling);
        let index =
            |m: &Mate| m.bodies.iter().position(|&b| b == key[0]).filter(|_| m.bodies.contains(&key[1]));
        coaxial.filter_map(|m| index(m).map(|i| Joint { point: m.points[i], axis: m.axes[i] })).collect()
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
            let joints = self.joints(key);
            pair.collide(&a.mesh, &b.mesh, &now, &past, &motions[0], &motions[1], &joints, again);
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
    fn solve(&mut self, held: &[BodyId]) {
        // Group the interacting bodies.
        let n = self.bodies.len();
        let mut parent: Vec<u32> = (0..n as u32).collect();
        let awake = |id: BodyId| self.body(id).is_some_and(Body::awake);
        let touching = self.pairs.iter().filter(|(_, p)| !p.contacts.is_empty()).map(|(k, _)| *k);
        for [a, b] in touching.chain(self.mates.iter().flatten().map(|m| m.bodies)) {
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
            // The iteration order of a hash map is arbitrary; the simulation has to be repeatable.
            island.pairs.sort_unstable();
            self.solve_island(&island.bodies, &island.pairs, &island.mates, &slot, held);
        }
    }

    fn solve_island(
        &mut self,
        ids: &[BodyId],
        keys: &[[BodyId; 2]],
        mates: &[usize],
        slot: &[u32],
        held: &[BodyId],
    ) {
        let mut free: Vec<Free> = ids
            .iter()
            .filter_map(|&id| self.body(id))
            .map(|b| Free { mass: b.mass, inertia: b.inertia(), velocity: b.free.0, spin: b.free.1 })
            .collect();
        let slot_of = |id: BodyId| if id == GROUND { FIXED } else { slot[id as usize] };
        let mass: f64 = free.iter().map(|b| b.mass).sum();
        let dt = self.dt;
        // It must not depend on the division of the step, otherwise the contacts would be too soft at the very
        // moment of an impact.
        let stiffness = mass * GRAVITY / SAG / (RATE * RATE);

        let mut contacts: Vec<solver::Contact> = vec![];
        for key in keys {
            let Some(a) = self.body(key[0]) else { continue };
            let coms = key.map(|id| self.body(id).map_or(D3::ZERO, Body::com));
            for c in &self.pairs[key].contacts {
                let normal = a.rotation * c.n.as_dvec3();
                let point = a.point(c.p1) + normal * (c.dist as f64 * 0.5);
                let arc = |k: usize| self.body(key[k]).map_or(D3::ZERO, |b| b.arc(point, dt));
                let arc = (arc(1) - arc(0)).dot(normal) / dt;
                let dist = c.dist as f64;
                let speed = if dist > 0.0 { -dist / dt } else { (-dist / (dt * RECOVERY)).min(PUSH_SPEED) };
                contacts.push(solver::Contact {
                    bodies: key.map(slot_of),
                    arms: coms.map(|c| point - c),
                    normal,
                    speed: speed - arc,
                    friction: FRICTION,
                    impulse: c.impulse,
                    total: D3::ZERO,
                });
            }
        }

        let mut rows: Vec<Row> = vec![];
        for &k in mates {
            let Some(mate) = &self.mates[k] else { continue };
            let [Some(a), Some(b)] = mate.bodies.map(|id| self.body(id)) else { continue };
            let limit = if mate.settling { mass * HAND_ACCELERATION * dt } else { f64::INFINITY };
            let settled = mate.rows([a, b], mate.bodies.map(slot_of), stiffness, limit, dt, &mut rows);
            if settled && let Some(mate) = &mut self.mates[k] {
                mate.settling = false;
            }
        }
        if let Some(grab) = self.grab.as_ref().filter(|g| ids.contains(&g.body)) {
            self.hand_rows(grab, held, slot_of(grab.body), &mut rows);
        }

        let guess: Vec<[D3; 2]> =
            ids.iter().filter_map(|&id| self.body(id)).map(|b| [b.velocity, b.spin]).collect();
        let stats = self.solver.solve(&mut free, &mut contacts, &rows, stiffness, &guess);
        self.stats.iterations += stats.iterations;
        self.stats.converged &= stats.converged;
        self.num_contacts += contacts.len();

        let mut solved = contacts.iter();
        for key in keys {
            let pair = self.pairs.get_mut(key).unwrap();
            pair.force = D3::ZERO;
            for (c, s) in pair.contacts.iter_mut().zip(&mut solved) {
                c.impulse = s.impulse;
                pair.force += s.total / dt;
            }
        }
        for (&id, f) in ids.iter().zip(&free) {
            if let Some(body) = self.body_mut(id) {
                // Limiting them here would violate the contacts; it is done at the next step.
                (body.velocity, body.spin) = (f.velocity, f.spin);
            }
        }
    }

    /// Mass of the body and of everything that is attached to it or rests on it.
    fn load(&self, id: BodyId) -> f64 {
        let mut found = vec![id];
        let mut i = 0;
        while i < found.len() {
            let mated = self.assembly(found[i], false);
            let resting = self.pairs.iter().filter_map(|(key, pair)| self.support(*key, pair));
            let resting = resting.filter(|[lower, _]| *lower == found[i]).map(|[_, upper]| upper);
            for id in mated.into_iter().chain(resting).collect::<Vec<_>>() {
                if !found.contains(&id) {
                    found.push(id);
                }
            }
            i += 1;
        }
        found.iter().filter_map(|&id| self.body(id)).map(|b| b.mass).sum()
    }

    /// The hand is a damped spring of limited force. It either maintains the position of the held point
    /// and lets the body swing, or maintains the orientation as well. In the latter case, gravity does not
    /// act on the held body and on what is rigidly attached to it.
    fn hand_rows(&self, grab: &Grab, held: &[BodyId], slot: u32, rows: &mut Vec<Row>) {
        let Some(body) = self.body(grab.body) else { return };
        let load = self.load(grab.body);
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

        let members: Vec<&Body> = held.iter().filter_map(|&id| self.body(id)).collect();
        let mass: f64 = members.iter().map(|b| b.mass).sum();
        let com = members.iter().map(|b| b.com() * b.mass).sum::<D3>() / mass;
        let inertia: f64 = members
            .iter()
            .map(|b| {
                let i = b.inertia();
                (i.x_axis.x + i.y_axis.y + i.z_axis.z) / 2.0 + b.mass * b.com().distance_squared(com)
            })
            .sum();
        let square = inertia / mass;
        // The force is applied to the center of mass in order to not disturb the orientation. Its target
        // is such that the held point ends up in the right place when the orientation is right.
        let local = body.rotation.conjugate() * (com - body.position);
        let target = grab.setpoint + grab.bias + orientation * (local - grab.anchor.as_dvec3());
        let shift = (target - com) * speed;
        let error = (orientation * body.rotation.conjugate()).normalize();
        let turn = (if error.w < 0.0 { -error } else { error }).to_scaled_axis() * speed;
        for (k, axis) in D3::AXES.into_iter().enumerate() {
            row(axis, (com - body.com()).cross(axis), shift[k], load * gain, limit);
            row(D3::ZERO, axis, turn[k], load * square * gain, limit * square.sqrt());
        }
    }

    /// Positions of the contacts that carry load, for display.
    pub fn contacts(&self) -> Vec<f32> {
        let mut out = vec![];
        for (key, pair) in &self.pairs {
            let Some(body) = self.body(key[0]) else { continue };
            for c in pair.contacts.iter().filter(|c| c.impulse > 0.0) {
                out.extend(body.point(c.p1).as_vec3().to_array());
            }
        }
        out
    }
}

impl Mate {
    /// Linear and angular displacements of the second body that would make the mate hold,
    /// given the positions and the rotations of both bodies.
    fn error(&self, place: [(D3, DQuat); 2]) -> (D3, D3) {
        let [a, b] = place;
        let (xa, xb) = (a.1 * self.axes[0].as_dvec3(), b.1 * self.axes[1].as_dvec3());
        let first = a.1 * self.points[0].as_dvec3() + a.0 + xa * self.distance;
        let gap = first - (b.1 * self.points[1].as_dvec3() + b.0);
        let along = xa * gap.dot(xa);
        let shift = match self.kind {
            MateKind::Coplanar => along,
            MateKind::Coaxial => gap - along,
            MateKind::Parallel => D3::ZERO,
            MateKind::Lock => gap,
        };
        let turn = if self.kind != MateKind::Lock {
            let axis = xb.cross(xa);
            let angle = axis.length().atan2(xb.dot(xa));
            axis.try_normalize().unwrap_or(xa.any_orthonormal_vector()) * angle
        } else {
            let q = (a.1 * self.lock * b.1.conjugate()).normalize();
            (if q.w < 0.0 { -q } else { q }).to_scaled_axis()
        };
        (shift, turn)
    }

    fn holds(&self, place: [(D3, DQuat); 2]) -> bool {
        let (shift, turn) = self.error(place);
        shift.length() < 0.005 && turn.length() < 1.0e-4
    }

    /// The pose of one of the bodies nearest to the current one at which the mate holds.
    fn satisfy(&self, mut place: [(D3, DQuat); 2], moved: usize) -> (D3, DQuat) {
        let sign = if moved == 1 { 1.0 } else { -1.0 };
        let (_, turn) = self.error(place);
        // Turn about the mated point first, then shift.
        let pivot = place[moved].1 * self.points[moved].as_dvec3() + place[moved].0;
        place[moved].1 = (DQuat::from_scaled_axis(turn * sign) * place[moved].1).normalize();
        place[moved].0 = pivot - place[moved].1 * self.points[moved].as_dvec3();
        let (shift, _) = self.error(place);
        place[moved].0 += shift * sign;
        place[moved]
    }

    /// Generates the constraints; returns true if the mate holds already.
    fn rows(
        &self,
        bodies: [&Body; 2],
        slots: [u32; 2],
        stiffness: f64,
        limit: f64,
        dt: f64,
        out: &mut Vec<Row>,
    ) -> bool {
        let place = bodies.map(|b| (b.position, b.rotation));
        let (mut shift, turn) = self.error(place);
        let rate = 1.0 / (dt * RECOVERY);
        let [max_shift, max_turn] = if self.settling { MATE_SPEED } else { [f64::INFINITY; 2] };
        let x = bodies[0].rotation * self.axes[0].as_dvec3();
        let mut point = bodies[1].point(self.points[1]);
        // The mated point may be far away, which would create a long lever, so apply it next to the lighter body.
        // If the bodies are not aligned yet, that point would run away along with the body.
        if turn.length() < 0.1 {
            let weight = |b: &Body| if b.dynamic() { b.mass } else { f64::INFINITY };
            let com = if weight(bodies[0]) < weight(bodies[1]) { bodies[0].com() } else { bodies[1].com() };
            let axis = bodies[1].rotation * self.axes[1].as_dvec3();
            let along = axis * (com - point).dot(axis);
            let arm = match self.kind {
                MateKind::Coaxial => along,
                MateKind::Coplanar => com - point - along,
                MateKind::Lock | MateKind::Parallel => com - point,
            };
            point += arm;
            // The displacement is different there because of the rotation.
            let change = DQuat::from_scaled_axis(turn) * arm - arm;
            shift += match self.kind {
                MateKind::Coaxial => change.reject_from_normalized(x),
                MateKind::Coplanar => change.project_onto_normalized(x),
                MateKind::Lock => change,
                MateKind::Parallel => D3::ZERO,
            };
        }
        let arc = (bodies[1].arc(point, dt) - bodies[0].arc(point, dt)) / dt;
        let shift_speed = (shift * rate).clamp_length_max(max_shift) - arc;
        let turn_speed = (turn * rate).clamp_length_max(max_turn);
        let radius = bodies.iter().filter(|b| b.dynamic()).map(|b| b.radius).fold(1.0e-3, f64::max);

        let (y, z) = x.any_orthonormal_pair();
        let (linear, angular): (&[D3], &[D3]) = match self.kind {
            MateKind::Coplanar => (&[x], &[y, z]),
            MateKind::Coaxial => (&[y, z], &[y, z]),
            MateKind::Parallel => (&[], &[y, z]),
            MateKind::Lock => (&[x, y, z], &[x, y, z]),
        };
        for &d in linear {
            out.push(Row {
                bodies: slots,
                linear: d,
                angular: bodies.map(|b| (point - b.com()).cross(d)),
                speed: shift_speed.dot(d),
                stiffness,
                limit,
            });
        }
        for &d in angular {
            out.push(Row {
                bodies: slots,
                linear: D3::ZERO,
                angular: [d, d],
                speed: turn_speed.dot(d),
                stiffness: stiffness * radius * radius,
                limit: limit * radius,
            });
        }
        if self.kind == MateKind::Coaxial {
            // A hinge would swing forever without friction.
            let inertia =
                |b: &&Body| x.dot(b.inertia() * x) + b.mass * (b.com() - point).cross(x).length_squared();
            let inertia = bodies.iter().filter(|b| b.dynamic()).map(inertia).fold(f64::INFINITY, f64::min);
            out.push(Row {
                bodies: slots,
                linear: D3::ZERO,
                angular: [x, x],
                speed: 0.0,
                stiffness: inertia * HINGE_DAMPING * dt,
                limit: f64::INFINITY,
            });
        }
        self.holds(place)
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

/// Change of the angular velocity over a step due to the gyroscopic torque, integrated implicitly.
fn gyroscopic(inertia: &DMat3, spin: D3, dt: f64) -> D3 {
    let momentum = *inertia * spin;
    let jacobian = *inertia + (solver::cross_matrix(spin) * *inertia - solver::cross_matrix(momentum)) * dt;
    let change = jacobian.inverse() * (spin.cross(momentum) * -dt);
    if change.is_finite() { change } else { D3::ZERO }
}
