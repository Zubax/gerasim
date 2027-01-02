//! Mates: how the bodies are placed when a mate is added, and the constraints that maintain it afterward.

use super::coupling::{Axes, Coupling};
use super::path::{Guide, Path};
use super::twist::{Measure, Measured, Pose, complement, inverse, then};
use super::{Body, BodyId, GRAVITY, GROUND, MateId, RECOVERY, Sim};
use crate::contact::{self, Exceptions, Freedom, Joint, Overlap};
use crate::geom::{D3, V3};
use crate::solver::{self, Row};
use glam::DQuat;
use serde::{Deserialize, Serialize};

/// Speed at which a new mate pulls the bodies together, mm/s and rad/s.
const MATE_SPEED: [f64; 2] = [200.0, 4.0];
/// Damping of the motion while a new mate pulls the bodies together, 1/s.
const PULL_DAMPING: f64 = 300.0;
/// How deep the shapes may get into each other while the mates in place hold the bodies, mm, and the same relative to the size of
/// the smaller body, if this is less. Real parts that graze each other in the drawing get past with their play, whereas the
/// mates have none.
const PLAY: [f64; 2] = [0.1, 0.01];
/// How much deeper than that they may be while something presses them against each other, mm.
const RESTING_DEPTH: f32 = 0.02;
/// Two mates of the same axis differ a little. What they hold is the same if it differs by less than this fraction of a radian,
/// or of the size of the smaller body.
const SAME: f64 = 0.01;
/// The same for the motions, which are more exact.
const SAME_MOTION: f64 = 0.001;
/// For how long a mate pulls the bodies together before it gives up, s.
const PATIENCE: f64 = 5.0;
/// Shortest distance that a new mate moves the bodies at once, mm.
const MIN_LEAP: f64 = 1.0;
/// Damping of the rotation that a mate permits, 1/s.
pub(super) const SPIN_DAMPING: f64 = 1.0;
/// Friction coefficient of the mates; the normal force is presumed to be the weight.
const MATE_FRICTION: f64 = 0.05;
/// Arm of the friction force that resists the rotation relative to the size of the body.
pub(super) const SPIN_ARM: f64 = 0.02;

#[derive(Copy, Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum MateKind {
    /// The faces are parallel at the given distance.
    Coplanar,
    /// The axes are aligned.
    Coaxial,
    /// The directions are aligned.
    Parallel,
    /// The points coincide.
    Ball,
    /// Two wheels turn together.
    Gear,
    /// The same, but the wheels do not touch each other.
    Belt,
    /// A wheel moves the second body along its axis.
    Rack,
    /// The relative pose keeps to the given paths.
    Path,
}

impl MateKind {
    fn is_coupling(self) -> bool {
        matches!(self, Self::Gear | Self::Belt | Self::Rack)
    }

    /// Which displacements and rotations it holds, out of those along and about the axis and two directions across it.
    fn held(self) -> [std::ops::Range<usize>; 2] {
        match self {
            Self::Coplanar => [0..1, 1..3],
            Self::Coaxial => [1..3, 1..3],
            Self::Parallel => [0..0, 1..3],
            Self::Ball => [0..3, 0..0],
            _ => [0..0, 0..0],
        }
    }

    /// The user may choose any point of an axis or a plane, and they may be far away. This is how far the point has to be moved to
    /// be the nearest to another one without changing anything. The direction, and the way to the other point, are given.
    fn arm(self, direction: D3, way: D3) -> D3 {
        let along = direction * way.dot(direction);
        match self {
            Self::Coplanar => way - along,
            Self::Parallel => way,
            Self::Ball | Self::Path => D3::ZERO,
            _ => along,
        }
    }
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

#[derive(Clone, Debug, Serialize, Deserialize)]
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
    /// The mate is still pulling the bodies together.
    pub settling: bool,
    /// For how long it has been pulling them, s.
    pub elapsed: f64,
    /// The bodies that were connected to these ones when it gave up.
    pub obstacles: Vec<BodyId>,
    /// It has been added where the bodies were. All the contacts that it bears are left out, see `Sim::exceptions`.
    #[serde(default)]
    pub in_place: bool,
    /// Where the shapes overlapped at that time.
    #[serde(default)]
    overlaps: Vec<Overlap>,
    /// Of gears, belts, and racks.
    #[serde(default)]
    coupling: Option<Coupling>,
    /// Of `MateKind::Path`.
    #[serde(default)]
    guide: Option<Guide>,
    /// The axes are being aligned either way, whichever is nearer. This is only used while looking for a placement.
    #[serde(skip)]
    either: bool,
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

impl Sim {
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
        if kind.is_coupling() || matches!(kind, MateKind::Ball | MateKind::Path) {
            return Err("it can only be added in place");
        }
        let mut axes = [a, b].map(|f| f.direction.normalize_or(V3::Z));
        let aligned = (ba.rotation * axes[0].as_dvec3()).dot(bb.rotation * axes[1].as_dvec3()) >= 0.0;
        // Faces look at each other. If either is an axis, it is turned the shortest way.
        let facing = a.facing && b.facing && matches!(kind, MateKind::Coplanar | MateKind::Coaxial);
        if facing || !aligned {
            axes[1] = -axes[1];
        }
        let mut mate = Mate::new(kind, [a, b], axes);
        self.attach(&mut mate, true);
        self.mates.push(Some(mate));
        self.reconsider([a.body, b.body]);
        Ok(self.mates.len() as MateId - 1)
    }

    /// Adds a mate that holds already, so nothing is moved even if the shapes overlap. The ratio is that of a coupling.
    pub fn add_mate_in_place(
        &mut self,
        kind: MateKind,
        a: Feature,
        b: Feature,
        ratio: f64,
    ) -> Result<MateId, &'static str> {
        let (Some(ba), Some(bb)) = (self.body(a.body), self.body(b.body)) else {
            return Err("no such body");
        };
        let mut axes = [a, b].map(|f| f.direction.normalize_or(V3::Z));
        let is_opposite = (ba.rotation * axes[0].as_dvec3()).dot(bb.rotation * axes[1].as_dvec3()) < 0.0;
        // The directions of the axes matter for the ratio.
        if is_opposite && !kind.is_coupling() {
            axes[1] = -axes[1];
        }
        let mut mate = Mate::new(kind, [a, b], axes);
        let place = [ba.pose(), bb.pose()];
        let near = lighter([ba, bb]).com();
        let features = mate.axes(place);
        for k in [0, 1] {
            let arm = kind.arm(features.directions[k], near - features.centers[k]);
            mate.points[k] += (place[k].1.conjugate() * arm).as_vec3();
        }
        if kind.is_coupling() {
            if !ratio.is_normal() {
                return Err("the ratio has to be a number other than zero");
            }
            let axes = mate.axes(place);
            let radius = |body: &Body, k: usize| {
                let arms = body
                    .mesh
                    .verts
                    .iter()
                    .map(|v| (*v - mate.points[k]).reject_from_normalized(mate.axes[k]));
                arms.map(V3::length).fold(0.0, f32::max) as f64
            };
            let radius = radius(ba, 0).min(radius(bb, 1));
            let surface = |k: usize, point: D3, direction: D3| {
                let back = place[k].1.conjugate();
                let [point, direction] = [back * (point - place[k].0), back * direction].map(|x| x.as_vec3());
                let mut nearest = f32::INFINITY;
                [ba, bb][k].mesh.cast(point, direction, f32::INFINITY, |distance, _| {
                    nearest = nearest.min(if distance > 0.0 { distance } else { f32::INFINITY });
                    nearest
                });
                nearest.is_finite().then_some(nearest as f64)
            };
            let coupling = Coupling::new(ratio, kind == MateKind::Rack, &axes, radius, surface);
            let mut coupling = coupling.ok_or("the bodies cannot roll on each other")?;
            for (mark, pose) in coupling.marks.iter_mut().zip(place) {
                *mark = pose.1.conjugate().as_quat() * *mark;
            }
            if kind == MateKind::Rack {
                // The point where it is level with the wheel.
                let ahead = (axes.centers[1] - axes.centers[0]).dot(axes.directions[1]);
                mate.points[1] -= mate.axes[1] * ahead as f32;
            }
            mate.coupling = Some(coupling);
        }
        self.insert(mate)
    }

    /// Adds a mate that permits what the paths tell, beginning with the present poses. The coordinates of the paths are
    /// given in the frame of the first body.
    pub fn add_path(
        &mut self,
        bodies: [BodyId; 2],
        frame: Pose,
        paths: Vec<Path>,
    ) -> Result<MateId, &'static str> {
        let [Some(a), Some(b)] = bodies.map(|id| self.body(id)) else { return Err("no such body") };
        let guide = Guide::new(paths, frame, [a, b]).ok_or("the path is not valid")?;
        let origins = bodies.map(|body| Feature { body, point: V3::ZERO, direction: V3::Z, facing: false });
        self.insert(Mate { guide: Some(guide), ..Mate::new(MateKind::Path, origins, [V3::Z; 2]) })
    }

    fn insert(&mut self, mut mate: Mate) -> Result<MateId, &'static str> {
        let bodies = mate.bodies;
        if bodies[0] == bodies[1] {
            return Err("both features belong to the same body");
        }
        (mate.settling, mate.in_place) = (false, true);
        if !self.place(&mate).is_some_and(|place| mate.holds(place)) {
            return Err("the bodies are not in place");
        }
        if let [Some(a), Some(b)] = bodies.map(|id| self.body(id)) {
            // Otherwise it would be a contact that the bodies rest on.
            let depth = play([a, b]) + RESTING_DEPTH;
            mate.overlaps = contact::overlaps(&a.mesh, &b.mesh, &Self::relative(a.pose(), b.pose()), depth);
        }
        self.mates.push(Some(mate));
        self.reconsider(bodies);
        Ok(self.mates.len() as MateId - 1)
    }

    /// The contacts between two bodies that their mates make redundant.
    pub(super) fn exceptions(&self, key: [BodyId; 2]) -> Exceptions<'_> {
        let mut exceptions = Exceptions::default();
        let between = |mate: &&Mate| !mate.settling && key.iter().all(|id| mate.bodies.contains(id));
        let mates: Vec<&Mate> = self.outer_mates().filter(between).collect();
        let [Some(a), Some(b)] = key.map(|id| self.body(id).filter(|_| !mates.is_empty())) else {
            return exceptions;
        };
        // Everything is in the frame of the first body.
        let back = inverse(a.pose());
        let measure = Measure::between([a, b], back);
        if mates.iter().any(|m| m.in_place) {
            exceptions.allowance = play([a, b]);
        }
        let mut held = vec![];
        for mate in mates {
            let k = usize::from(mate.bodies[1] == key[0]);
            exceptions.overlaps.extend(mate.overlaps.iter().map(|o| (o, k == 1)));
            let (point, axis) = (mate.points[k], mate.axes[k]);
            match mate.kind {
                MateKind::Path => exceptions.joints.extend(self.guided(mate, back, &measure)),
                MateKind::Gear | MateKind::Rack => {
                    exceptions.joints.extend(self.geared(mate, back, &measure))
                }
                MateKind::Belt => {}
                _ if mate.in_place => held.extend(self.held_by(mate, back, &measure).into_iter().flatten()),
                // Every one by itself: only the forces that pass through the axis across it are borne.
                MateKind::Coaxial => exceptions.joints.push(Joint::from(vec![
                    Freedom { velocity: axis, spin: V3::ZERO },
                    Freedom { velocity: point.cross(axis), spin: axis },
                ])),
                _ => {}
            }
        }
        if !held.is_empty() {
            exceptions.joints.push(permitted(&held, &measure).into());
        }
        exceptions
    }

    /// What the paths permit. The poses in the world are transformed as given.
    fn guided(&self, mate: &Mate, back: Pose, measure: &Measure) -> Option<Joint> {
        let motions = mate.guide.as_ref()?.motions(then(back, self.place(mate)?[0]), measure);
        Some(motions.into_iter().map(|m| freedom(m, measure)).collect::<Vec<_>>().into())
    }

    /// What the wheels can do. The contacts that only affect something else do not matter.
    fn geared(&self, mate: &Mate, back: Pose, measure: &Measure) -> Option<Joint> {
        let axes = mate.axes(self.place(mate)?.map(|pose| then(back, pose)));
        let coupling = mate.coupling.as_ref()?;
        let mut held = self.held_between(mate.bodies, back, measure);
        held.push(measure.force(coupling.mesh(&axes)?.along));
        Some(Joint { freedoms: permitted(&held, measure), teeth: coupling.teeth(&axes) })
    }

    /// What holds two bodies relative to each other, see `Mate::held`: the mates between them, and the shortest chain of mates
    /// through other bodies, except for the couplings. The poses in the world are transformed as given.
    fn held_between(&self, ends: [BodyId; 2], back: Pose, measure: &Measure) -> Vec<Measured> {
        // The fixed bodies are like a single one.
        let node = |id: BodyId| if self.body(id).is_some_and(|b| b.fixed) { GROUND } else { id };
        let links: Vec<([BodyId; 2], &Mate)> = (self.outer_mates())
            .filter(|m| !m.settling && !m.kind.is_coupling())
            .map(|m| (m.bodies.map(node), m))
            .collect();
        let held = |[a, b]: [BodyId; 2]| -> Vec<Measured> {
            let between = links.iter().filter(|(l, _)| *l == [a, b] || *l == [b, a]);
            between.filter_map(|(_, m)| self.held_by(m, back, measure)).flatten().collect()
        };
        let [first, last] = ends.map(node);
        let mut all = held([first, last]);
        // Where every body has been reached from; the last one is the end of the chain if there is any.
        let mut reached = vec![(first, first)];
        let mut i = 0;
        while i < reached.len() && reached[reached.len() - 1].0 != last {
            let (from, _) = reached[i];
            i += 1;
            // The mates that only hold directions do not connect anything.
            for ([a, b], _) in links.iter().filter(|(l, m)| l.contains(&from) && m.kind != MateKind::Parallel)
            {
                let to = if *a == from { *b } else { *a };
                if (from, to) != (first, last) && !reached.iter().any(|r| r.0 == to) {
                    reached.push((to, from));
                    if to == last {
                        break;
                    }
                }
            }
        }
        let mut link = reached[reached.len() - 1];
        if link.0 == last {
            let mut motions = vec![];
            while link.0 != first {
                motions.extend(complement(held([link.0, link.1]), SAME));
                link = reached.iter().copied().find(|r| r.0 == link.1).unwrap_or((first, first));
            }
            all.extend(complement(motions, SAME_MOTION));
        }
        all
    }

    /// The same for a single mate.
    fn held_by(&self, mate: &Mate, back: Pose, measure: &Measure) -> Option<Vec<Measured>> {
        let place = self.place(mate)?.map(|pose| then(back, pose));
        let Some(guide) = &mate.guide else { return Some(mate.held(place, measure)) };
        Some(complement(guide.motions(place[0], measure), SAME_MOTION))
    }

    /// The ones between different bodies.
    pub(super) fn outer_mates(&self) -> impl Iterator<Item = &Mate> {
        self.mates.iter().flatten().filter(|m| !m.is_inner())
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
            // The bodies are going to be elsewhere.
            (mate.in_place, mate.overlaps) = (false, vec![]);
            if mate.is_inner() {
                (mate.settling, mate.elapsed) = (true, 0.0);
            } else {
                self.attach(&mut mate, false);
                self.reconsider(mate.bodies);
            }
            self.mates[id as usize] = Some(mate);
        }
    }

    /// Brings the bodies together at once unless this breaks other mates, there is something in the way, or they
    /// are almost in place. In these cases they are going to be pulled gradually, subject to the contacts.
    /// `new` permits turning the bodies over or taking them out if there is no room otherwise.
    fn attach(&mut self, mate: &mut Mate, new: bool) {
        (mate.settling, mate.elapsed) = (true, 0.0);
        let settled = |(m, _): &(Mate, Placement)| !m.settling;
        let mut placement = self.find_placement(mate, new, true);
        let mut raised = None;
        if !placement.as_ref().is_some_and(settled) {
            // The directions of the axes have been chosen arbitrarily, so the other ones may be more suitable.
            // If the ground is in the way, it may be possible to raise everything.
            for (either, raise) in [(true, false), (false, true), (true, true)] {
                if either && !new {
                    continue;
                }
                self.mates
                    .iter_mut()
                    .flatten()
                    .filter(|m| !m.is_inner())
                    .chain([&mut *mate])
                    .for_each(|m| m.permit_either(either));
                let Some(other) = self.find_placement(mate, new, !raise).filter(settled) else { continue };
                if raise {
                    raised = self.raise(mate, &other.1);
                    if raised.is_none() {
                        continue;
                    }
                }
                placement = Some(other);
                break;
            }
        }
        if let Some((chosen, mut placement)) = placement.filter(|(_, p)| self.displacement(p) > MIN_LEAP) {
            *mate = chosen;
            if let Some((others, height)) = raised {
                placement.shift += D3::Z * height;
                for id in others {
                    let pose = self.body(id).map(|b| (b.position + D3::Z * height, b.rotation));
                    pose.into_iter().for_each(|(position, rotation)| self.set_pose(id, position, rotation));
                }
            }
            for id in placement.members.clone() {
                if let Some((position, rotation)) = self.placed(id, &placement) {
                    self.set_pose(id, position, rotation);
                }
            }
        }
        for i in 0..self.mates.len() {
            let place = self.mates[i].as_ref().and_then(|m| self.place(m));
            self.mates[i].iter_mut().zip(place).for_each(|(m, place)| m.choose_direction(place));
        }
        self.place(mate).into_iter().for_each(|place| mate.choose_direction(place));
    }

    /// If the bodies are loose and one of them would be under the ground, tells how much everything has to be raised,
    /// and what else goes along with the displaced bodies.
    fn raise(&self, mate: &Mate, placement: &Placement) -> Option<(Vec<BodyId>, f64)> {
        let height = -self.lowest(placement) + 0.02;
        let mut all = self.carried(mate.bodies[0]);
        all.extend(self.carried(mate.bodies[1]).into_iter().chain(placement.members.iter().copied()));
        all.sort_unstable();
        all.dedup();
        let is_loose = |id: BodyId| self.body(id).is_some_and(Body::dynamic);
        let anchored =
            |m: &Mate| m.bodies.iter().any(|b| all.contains(b)) && !m.bodies.iter().all(|&b| is_loose(b));
        if !all.iter().all(|&id| is_loose(id)) || self.outer_mates().any(anchored) {
            return None;
        }
        let shift = D3::Z * height;
        let placed = Placement { shift: placement.shift + shift, ..placement.clone() };
        let (_, members) = all.iter().partition::<Vec<BodyId>, _>(|id| placement.members.contains(id));
        let others = Placement { moved: 0, members, turn: DQuat::IDENTITY, shift };
        // They have been checked against each other already.
        let is_free = |p: &Placement| self.obstacles(p).iter().all(|id| all.contains(id));
        (is_free(&placed) && is_free(&others)).then_some((others.members, height))
    }

    /// Finds out how to satisfy the mate. The ground may be ignored if the bodies are going to be raised.
    fn find_placement(&self, mate: &Mate, new: bool, grounded: bool) -> Option<(Mate, Placement)> {
        match mate.kind {
            MateKind::Coaxial => self.place_coaxial(mate, new, grounded),
            MateKind::Coplanar | MateKind::Parallel => self.place_face(mate, new, grounded),
            // They are only added in place.
            _ => None,
        }
    }

    /// Bound on the displacement of any point of the bodies, mm.
    fn displacement(&self, placement: &Placement) -> f64 {
        let moved =
            placement.members.iter().filter_map(|&id| Some((self.body(id)?, self.placed(id, placement)?)));
        let distance = moved.map(|(b, (position, rotation))| {
            position.distance(b.position) + rotation.angle_between(b.rotation) * b.radius
        });
        distance.fold(0.0, f64::max)
    }

    /// Finds how to move the bodies such that the faces meet.
    fn place_face(&self, mate: &Mate, new: bool, grounded: bool) -> Option<(Mate, Placement)> {
        let mut nearest = self.bring(mate)?;
        // Raise it above the ground along whatever direction is available.
        let depth = if grounded { -self.lowest(&nearest) } else { 0.0 };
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
        if !new || mate.kind != MateKind::Coplanar {
            return None;
        }
        self.pull_out(mate, nearest, false)
            .filter(|p| self.lowest(p) > -0.01 && self.permits(p))
            .map(|p| (mate.clone(), p))
    }

    /// Finds how to move the bodies such that the axes are aligned. The mate may have to be turned over.
    fn place_coaxial(&self, mate: &Mate, new: bool, grounded: bool) -> Option<(Mate, Placement)> {
        let mate = Mate { settling: false, ..mate.clone() };
        let nearest = self.bring(&mate)?;
        // A pin that has been moved sideways to its hole is probably inside of the other part now.
        let blocked = !self.obstacles(&nearest).is_empty();
        let depth = |p: &Placement| if grounded { (-self.lowest(p)).max(0.0) } else { 0.0 };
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
        // If there is no suitable place, let the contacts show what is in the way.
        candidates.map(|(p, m)| (m, p)).find(|(_, p)| depth(p) < 0.01)
    }

    /// Whether the mate holds after the displacement.
    fn holds(&self, mate: &Mate, placement: &Placement) -> bool {
        let [a, b] = mate.bodies.map(|id| self.placed(id, placement));
        a.zip(b).is_none_or(|(a, b)| mate.holds([a, b]))
    }

    /// Whether the existing mates of the displaced bodies hold.
    fn permits(&self, placement: &Placement) -> bool {
        let affected = |m: &&Mate| m.bodies.iter().any(|b| placement.members.contains(b));
        self.outer_mates().filter(affected).all(|m| self.holds(m, placement))
    }

    /// The nearest place where the mate holds.
    fn bring(&self, mate: &Mate) -> Option<Placement> {
        let place = self.place(mate)?;
        [1, 0].into_iter().find_map(|moved| {
            let (id, other) = (mate.bodies[moved], mate.bodies[1 - moved]);
            self.body(id).filter(|b| b.dynamic())?;
            let to = |target: (D3, DQuat)| {
                let turn = target.1 * place[moved].1.conjugate();
                Placement { moved, members: vec![id], turn, shift: target.0 - turn * place[moved].0 }
            };
            let target = mate.satisfy(place, moved);
            let alone = to(target);
            if self.permits(&alone) {
                return Some(alone);
            }
            if let Some(members) = self.movable_with(id, other) {
                return Some(Placement { members, ..alone });
            }
            // It may be necessary to turn it over.
            self.reconcile(mate, id, place[moved]).or_else(|| self.reconcile(mate, id, target)).map(to)
        })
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
    /// The search begins at the given pose.
    fn reconcile(&self, mate: &Mate, id: BodyId, start: (D3, DQuat)) -> Option<(D3, DQuat)> {
        let body = self.body(id).filter(|b| b.dynamic())?;
        let relevant = |m: &&Mate| m.bodies.contains(&id);
        let mates: Vec<_> =
            self.outer_mates().filter(relevant).chain([mate]).map(|m| (m, self.place(m))).collect();
        // The lengths are normalized to the size of the body.
        let scale = body.radius.max(1.0e-3);
        let com = start.0 + start.1 * body.com;
        let pose = |x: &[D3; 2]| {
            let turn = DQuat::from_scaled_axis(x[1]);
            (com + x[0] * scale + turn * (start.0 - com), (turn * start.1).normalize())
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
        let near = (com + x[0] * scale).distance(body.com())
            < 4.0 * (a.com().distance(b.com()) + a.radius + b.radius);
        let good = mates.iter().all(|(m, place)| place.is_some_and(|place| m.holds(placed(m, place, &x))));
        (near && good).then(|| pose(&x))
    }

    /// Displacements of the second body that would make the mate hold.
    pub(super) fn mate_error(&self, mate: &Mate) -> Option<(D3, D3)> {
        self.place(mate).map(|place| mate.error(place))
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

    /// The other bodies that the displaced ones would overlap.
    fn obstacles(&self, placement: &Placement) -> Vec<BodyId> {
        let others = (0..self.bodies.len() as BodyId).filter(|id| !placement.members.contains(id));
        let blocks = |&id: &BodyId| {
            let Some(other) = self.body(id) else { return false };
            let pose = (other.position, other.rotation);
            placement.members.iter().any(|&member| {
                let (Some(b), Some(placed)) = (self.body(member), self.placed(member, placement)) else {
                    return false;
                };
                contact::intersect(&b.mesh, &other.mesh, &Self::relative(placed, pose))
            })
        };
        others.filter(blocks).collect()
    }

    /// Has to be used when a mate between the bodies changes, because it may bear some of the contacts.
    fn reconsider(&mut self, [a, b]: [BodyId; 2]) {
        if let Some(pair) = self.pairs.get_mut(&[a.min(b), a.max(b)]) {
            pair.invalidate();
        }
        self.touch(&[a, b]);
    }

    /// Everything that is attached to the body if it can be moved as a whole without moving the other one.
    fn movable_with(&self, id: BodyId, other: BodyId) -> Option<Vec<BodyId>> {
        let members = self.assembly(id);
        let free = |b: BodyId| self.body(b).is_some_and(Body::dynamic);
        let anchored =
            |m: &Mate| m.bodies.iter().any(|b| members.contains(b)) && !m.bodies.iter().all(|&b| free(b));
        let possible = free(id) && !members.contains(&other) && !self.outer_mates().any(anchored);
        possible.then_some(members)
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
        // The other restored mates may have given up already.
        self.wake_all();
        self.mates.push(Some(mate));
        Ok(self.mates.len() as MateId - 1)
    }

    pub fn remove_mate(&mut self, id: MateId) {
        if let Some(mate) = self.mates.get_mut(id as usize).and_then(Option::take) {
            self.reconsider(mate.bodies);
        }
    }

    /// The mates that contradict something, so the bodies are not where they should be.
    pub fn unsatisfied_mates(&self) -> Vec<MateId> {
        // It is only possible to give up on what does not hold, even if it is not visible.
        let holds = |m: &Mate| {
            m.is_inner()
                || m.is_active()
                    && self.place(m).is_none_or(|place| {
                        let (shift, turn) = m.error(place);
                        shift.length() < 0.05 && turn.length() < 0.005
                    })
        };
        let mates = self.mates.iter().enumerate();
        mates.filter(|(_, m)| m.as_ref().is_some_and(|m| !holds(m))).map(|(id, _)| id as MateId).collect()
    }
}

/// The speed that a row needs to eliminate an error within this many steps, given the present one and the one that the present
/// motion leads to. They differ by more than the row tells because of rotations and curves.
pub(super) fn corrected([now, next]: [f64; 2], steps: f64, bodies: [&Body; 2], row: &Row, dt: f64) -> f64 {
    let speed = |k: usize| {
        let (velocity, spin) = bodies[k].plausible();
        velocity.dot(row.linear) + spin.dot(row.angular[k])
    };
    let bend = (next - now) / dt - (speed(1) - speed(0));
    -now / (dt * steps) - bend
}

/// See `PLAY`.
fn play(bodies: [&Body; 2]) -> f32 {
    PLAY[0].min(PLAY[1] * bodies.map(|b| b.radius).into_iter().fold(f64::INFINITY, f64::min)) as f32
}

/// The one of two bodies that is moved more easily.
pub(super) fn lighter(bodies: [&Body; 2]) -> &Body {
    let weight = |b: &Body| if b.dynamic() { b.mass } else { f64::INFINITY };
    if weight(bodies[0]) < weight(bodies[1]) { bodies[0] } else { bodies[1] }
}

fn freedom(motion: Measured, measure: &Measure) -> Freedom {
    let [velocity, spin] = measure.twist(motion).map(|x| x.as_vec3());
    Freedom { velocity, spin }
}

/// The motions that are left by what is held. The translations come first, because the forces have no arms then. Their rotations
/// are exactly zero.
fn permitted(held: &[Measured], measure: &Measure) -> Vec<Freedom> {
    let slides = complement((3..6).map(Measured::unit).chain(held.iter().copied()), SAME_MOTION);
    let turns = complement(slides.iter().chain(held).copied(), SAME);
    slides.into_iter().chain(turns).map(|motion| freedom(motion, measure)).collect()
}

impl Mate {
    fn new(kind: MateKind, features: [Feature; 2], axes: [V3; 2]) -> Self {
        Self {
            kind,
            bodies: features.map(|f| f.body),
            points: features.map(|f| f.point),
            axes,
            distance: 0.0,
            normals: features.map(|f| f.facing.then_some(f.direction)),
            settling: true,
            elapsed: 0.0,
            obstacles: vec![],
            in_place: false,
            overlaps: vec![],
            coupling: None,
            guide: None,
            either: false,
        }
    }

    /// Replaces one of the bodies with another one that includes the same feature. The placement of the frame of the former
    /// relative to that of the latter is given, and how to find the part of the latter that is the same as that of the former.
    pub(super) fn transfer(
        &mut self,
        k: usize,
        body: BodyId,
        frame: Pose,
        counterpart: impl Fn(u32) -> Option<u32>,
    ) {
        let (shift, turn) = (frame.0.as_vec3(), frame.1.as_quat());
        self.bodies[k] = body;
        self.points[k] = turn * self.points[k] + shift;
        self.axes[k] = (turn * self.axes[k]).normalize();
        self.normals[k] = self.normals[k].map(|n| (turn * n).normalize());
        if let Some(coupling) = &mut self.coupling {
            coupling.marks[k] = (turn * coupling.marks[k]).normalize();
        }
        if let Some(guide) = &mut self.guide {
            guide.frames[k] = then(frame, guide.frames[k]);
        }
        self.overlaps.retain_mut(|o| {
            o.points[k].iter_mut().for_each(|p| *p = turn * *p + shift);
            counterpart(o.parts[k]).map(|part| o.parts[k] = part).is_some()
        });
    }

    fn axes(&self, place: [Pose; 2]) -> Axes {
        let marks = self.coupling.as_ref().map_or([V3::ZERO; 2], |c| c.marks);
        let turned = |v: [V3; 2]| [0, 1].map(|k| place[k].1 * v[k].as_dvec3());
        let points = turned(self.points);
        Axes {
            centers: [0, 1].map(|k| points[k] + place[k].0),
            directions: turned(self.axes),
            marks: turned(marks),
        }
    }

    /// Linear and angular displacements of the second body that would make the mate hold,
    /// given the positions and the rotations of both bodies.
    fn error(&self, place: [(D3, DQuat); 2]) -> (D3, D3) {
        if let Some(guide) = &self.guide {
            return guide.error(place);
        }
        if let Some(coupling) = &self.coupling {
            let axes = self.axes(place);
            let back = axes.directions[1] * -coupling.error(&axes);
            return if self.kind == MateKind::Rack { (back, D3::ZERO) } else { (D3::ZERO, back) };
        }
        let [a, b] = place;
        let (xa, mut xb) = (a.1 * self.axes[0].as_dvec3(), b.1 * self.axes[1].as_dvec3());
        if self.either && xa.dot(xb) < 0.0 {
            xb = -xb;
        }
        let first = a.1 * self.points[0].as_dvec3() + a.0 + xa * self.distance;
        let gap = first - (b.1 * self.points[1].as_dvec3() + b.0);
        let along = xa * gap.dot(xa);
        let shift = match self.kind {
            MateKind::Coplanar => along,
            MateKind::Coaxial => gap - along,
            MateKind::Parallel => D3::ZERO,
            MateKind::Ball => return (gap, D3::ZERO),
            _ => return (D3::ZERO, D3::ZERO),
        };
        let axis = xb.cross(xa);
        let angle = axis.length().atan2(xb.dot(xa));
        (shift, axis.try_normalize().unwrap_or(xa.any_orthonormal_vector()) * angle)
    }

    /// The features may have no particular directions, unlike faces.
    fn permit_either(&mut self, either: bool) {
        let undirected =
            matches!(self.kind, MateKind::Coaxial | MateKind::Parallel) && self.normals == [None; 2];
        self.either = either && undirected;
    }

    /// Makes the direction definite according to how the bodies have been placed.
    fn choose_direction(&mut self, place: [(D3, DQuat); 2]) {
        let [a, b] = [0, 1].map(|k| place[k].1 * self.axes[k].as_dvec3());
        if self.either && self.holds(place) && a.dot(b) < 0.0 {
            self.axes[1] = -self.axes[1];
        }
        self.either = false;
    }

    /// Whether it affects the bodies. If they could not be brought together, it lets them rest.
    pub(super) fn is_active(&self) -> bool {
        !self.is_inner() && (!self.settling || self.elapsed < PATIENCE)
    }

    /// Both ends are in the same body, which may be divided later.
    pub(super) fn is_inner(&self) -> bool {
        self.bodies[0] == self.bodies[1]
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

    /// What the mate holds, as forces that prevent displacements along its directions and rotations about them.
    fn held(&self, place: [Pose; 2], measure: &Measure) -> Vec<Measured> {
        let Axes { centers: [center, _], directions: [axis, _], .. } = self.axes(place);
        let point = center + self.kind.arm(axis, measure.center - center);
        let (y, z) = axis.any_orthonormal_pair();
        let [linear, angular] = self.kind.held();
        let directions = [axis, y, z];
        let forces = directions[linear].iter().map(|&d| [d, point.cross(d)]);
        let moments = directions[angular].iter().map(|&d| [D3::ZERO, d]);
        forces.chain(moments).map(|f| measure.force(f)).collect()
    }

    /// The constraint of a coupling.
    fn coupling_row(&mut self, bodies: [&Body; 2], slots: [u32; 2], stiffness: f64, dt: f64) -> Option<Row> {
        let mesh = |place| self.coupling.as_ref()?.mesh(&self.axes(place));
        let now = mesh(bodies.map(Body::pose))?;
        let next = mesh(bodies.map(|b| b.ahead(dt)))?;
        let [linear, moment] = now.along;
        let angular = bodies.map(|b| moment - b.com().cross(linear));
        let (speed, limit) = (0.0, f64::INFINITY);
        let row = Row { bodies: slots, linear, angular, speed, stiffness, limit, one_sided: false };
        self.coupling.as_mut()?.ways = now.ways;
        Some(Row { speed: corrected([now.error, next.error], RECOVERY, bodies, &row, dt), ..row })
    }

    /// Generates the constraints; returns true if the mate holds already.
    pub(super) fn rows(
        &mut self,
        bodies: [&Body; 2],
        slots: [u32; 2],
        stiffness: f64,
        limit: f64,
        dt: f64,
        out: &mut Vec<Row>,
    ) -> bool {
        let place = bodies.map(Body::pose);
        let mass = bodies.iter().filter(|b| b.dynamic()).map(|b| b.mass).fold(f64::INFINITY, f64::min);
        let friction = MATE_FRICTION * mass * GRAVITY * dt;
        let rate = 1.0 / (dt * RECOVERY);
        if let Some(guide) = &mut self.guide {
            guide.rows(bodies, slots, stiffness, friction, dt, out);
            return true;
        }
        if self.coupling.is_some() {
            out.extend(self.coupling_row(bodies, slots, stiffness, dt));
            return true;
        }
        let (mut shift, turn) = self.error(place);
        let [max_shift, max_turn] = if self.settling { MATE_SPEED } else { [f64::INFINITY; 2] };
        let x = bodies[0].rotation * self.axes[0].as_dvec3();
        let mut point = bodies[1].point(self.points[1]);
        // The mated point may be far away, which would create a long lever, so apply it next to the lighter body.
        // If the bodies are not aligned yet, that point would run away along with the body.
        if turn.length() < 0.1 {
            let axis = bodies[1].rotation * self.axes[1].as_dvec3();
            let arm = self.kind.arm(axis, lighter(bodies).com() - point);
            point += arm;
            // The displacement is different there because of the rotation.
            let change = DQuat::from_scaled_axis(turn) * arm - arm;
            shift += match self.kind {
                MateKind::Coaxial => change.reject_from_normalized(x),
                MateKind::Coplanar => change.project_onto_normalized(x),
                _ => D3::ZERO,
            };
        }
        let arc = (bodies[1].arc(point, dt) - bodies[0].arc(point, dt)) / dt;
        let shift_speed = (shift * rate).clamp_length_max(max_shift) - arc;
        let turn_speed = (turn * rate).clamp_length_max(max_turn);
        let radius = bodies.iter().filter(|b| b.dynamic()).map(|b| b.radius).fold(1.0e-3, f64::max);

        let (y, z) = x.any_orthonormal_pair();
        let mut push = |linear: D3, angular: [D3; 2], speed, stiffness, limit| {
            out.push(Row { bodies: slots, linear, angular, speed, stiffness, limit, one_sided: false });
        };
        let arms = |d: D3| bodies.map(|b| (point - b.com()).cross(d));
        let [linear, angular] = self.kind.held();
        for &d in &[x, y, z][linear] {
            push(d, arms(d), shift_speed.dot(d), stiffness, limit);
        }
        for &d in &[x, y, z][angular] {
            push(D3::ZERO, [d, d], turn_speed.dot(d), stiffness * radius * radius, limit * radius);
        }
        if self.settling {
            // Two planes that are almost parallel would squeeze the part out like a wedge.
            for d in [x, y, z] {
                push(d, arms(d), 0.0, mass * PULL_DAMPING * dt, f64::INFINITY);
            }
        }
        // Whatever is free would move forever without friction.
        let (sliding, spinning): (&[D3], &[D3]) = match self.kind {
            MateKind::Coplanar => (&[y, z], &[x]),
            MateKind::Coaxial => (&[x], &[x]),
            MateKind::Ball => (&[], &[x, y, z]),
            _ => (&[], &[]),
        };
        for &d in sliding {
            push(d, arms(d), 0.0, stiffness, friction);
        }
        for &d in spinning {
            let inertia =
                |b: &&Body| d.dot(b.inertia() * d) + b.mass * (b.com() - point).cross(d).length_squared();
            let inertia = bodies.iter().filter(|b| b.dynamic()).map(inertia).fold(f64::INFINITY, f64::min);
            push(D3::ZERO, [d, d], 0.0, inertia * SPIN_DAMPING * dt, f64::INFINITY);
            push(D3::ZERO, [d, d], 0.0, stiffness * radius * radius, friction * SPIN_ARM * radius);
        }
        self.holds(place)
    }
}
