//! Contact generation between arbitrary (non-convex) polyhedral solids.
//!
//! Two polyhedra always touch through vertex-face or edge-edge feature pairs. The mesh-mesh query
//! walks both bounding-volume hierarchies, enumerates such pairs within the prediction distance, and
//! keeps only those where each feature locally supports the contact direction (the Gauss-map test
//! known from the separating axis method). No convex decomposition or voxelization is involved, so the
//! accuracy is that of the tessellation.
//!
//! A penetrating pair is ambiguous when seen locally, so it is accepted only if the features were not
//! penetrating at the previous step, or if a similar contact already existed, or if the shapes really overlap
//! there although they were separate initially. This doubles as continuous collision detection, and it lets
//! the parts that are modeled overlapping pass through each other instead of exploding.

use crate::geom::{CORNER, CollisionMesh, Edge, NONE, Node, Tri, V3};
use glam::{Mat3, Quat};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

/// Sine of the angle by which a feature may fail to support a contact direction. It keeps nearly
/// parallel faces in contact over their entire area rather than along a flickering edge. The rotation
/// expected during the step is added to it.
const CONE_TOLERANCE: f32 = 0.05;
/// Contacts whose normals differ by less than this angle share a manifold (cosine).
const SAME_NORMAL: f32 = 0.9998;

/// Contacts farther than this by the end of the step are not generated, mm.
pub const MARGIN: f32 = 0.05;
/// Deepest penetration at which a new contact may appear without having been crossed, mm.
/// This has to be much less than the thickness of the thinnest foil.
const BIRTH_DEPTH: f32 = 0.002;
/// Penetration of a neglected contact that is worth solving the step again, mm.
const VIOLATION: f32 = 0.002;
/// The contacts are reused while the relative displacement stays below this, mm.
const REUSE_DRIFT: f32 = 0.002;
/// Same for the displacement expected during the next step, mm.
const REUSE_MOTION: f32 = 0.01;
/// If there are more candidates than this, the limits above are relaxed.
const MANY_CANDIDATES: usize = 3000;
/// Features are extended by this distance to avoid gaps between them, mm. It is less if the meshes are so accurate
/// that the clearance of the holes is comparable to it, otherwise the rims would catch the pins.
const REACH: f32 = 1.0e-3;
const MIN_REACH: f32 = 2.0e-5;
/// How far a contact may move between steps, in addition to the motion of the bodies, mm.
const HISTORY_RADIUS: f32 = 1.0;
/// Tolerance on the depth of a contact between steps, mm.
const HISTORY_DEPTH: f32 = 0.02;
/// Deepest penetration that the bodies are pushed out of, mm. Normally it is a few micrometers.
const MAX_DEPTH: f32 = 2.0;
/// Deepest penetration at which a contact that has not been noticed in time may appear, mm.
const MAX_LOST_DEPTH: f32 = 0.5;
/// How far around an overlap the contacts are left out, mm, unless a part is small, and how many cells this distance is divided
/// into when the places are remembered.
const OVERLAP_RADIUS: f32 = 3.0;
const OVERLAP_CELLS: f32 = 2.0;
/// Contacts are a little deep too, so overlaps that are not deeper than this, mm, do not count. The accuracy of the meshes does
/// not matter, because the chords of a pin are inside of it, and those of a hole are outside.
const NEGLIGIBLE: f32 = 0.0015;
/// The nearby features are looked for within the distance that the shapes may cover relative to each other over this many
/// steps, but not less and not more than given, mm. If they move faster than that, only the current step matters.
const FORESIGHT: f32 = 3.0;
const MIN_FORESIGHT: f32 = 0.1;
const MAX_FORESIGHT: f32 = 0.25;
/// How much the shapes may turn relative to each other before the features are looked for again, rad.
const MAX_TURN: f32 = 0.03;
/// How often to check if the shapes that used to overlap have been separated, steps.
const RECHECK_PERIOD: u32 = 60;
/// The shapes do not really move by much more than this during a step, mm, unless they are spinning. If the solver asks for it,
/// because they have been placed inside of each other for instance, nearly all of their features may be on the way, which takes
/// more time and memory than there is. So there are limits to the number of pairs of features that are found there, and to the
/// pairs of triangles that are looked at for them.
const MODEST_MOTION: f32 = 3.0;
const FEW_NEIGHBORS: usize = 1_000_000;
const LITTLE_WORK: usize = 100_000_000;
/// How many pairs of features may be found on the rest of the way, which needs half a gigabyte.
const MAX_NEIGHBORS: usize = 30_000_000;
/// If there are more of them, they are not kept for the next step unless they are likely to be still valid.
const MANY_NEIGHBORS: usize = 100_000;

/// Transform from the frame of the second shape to that of the first one.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct Pose {
    pub rotation: Quat,
    pub translation: V3,
}

impl Pose {
    pub fn point(&self, p: V3) -> V3 {
        self.rotation * p + self.translation
    }

    pub fn inverse(&self) -> Self {
        let rotation = self.rotation.conjugate();
        Self { rotation, translation: -(rotation * self.translation) }
    }

    pub fn then(&self, next: &Self) -> Self {
        let rotation = (next.rotation * self.rotation).normalize();
        Self { rotation, translation: next.point(self.translation) }
    }
}

/// Expected motion of a body during the next step.
#[derive(Copy, Clone, Debug, Default)]
pub struct Motion {
    /// Displacement of the center of mass and the rotation vector.
    pub shift: V3,
    pub turn: V3,
    pub com: V3,
}

/// How much the directions of the contacts may differ from those that the mates bear, rad.
const TILT: f32 = 0.001;

/// A motion of the second shape relative to the first one that the mates permit, in the frame of the first one.
#[derive(Copy, Clone, Debug)]
pub struct Freedom {
    /// Velocity at the origin, and the rotation vector.
    pub velocity: V3,
    pub spin: V3,
}

impl Freedom {
    /// A force that does no work is borne by the mates. Its arm about an axis may be an artifact of round surfaces being made of
    /// flat facets of the given half-width. The tolerances must not depend on where the origin is. Along an axis there is none,
    /// because a large nut with a fine thread hardly moves that way.
    fn is_unaffected(&self, p: V3, n: V3, half_width: f32) -> bool {
        let speed = self.velocity + self.spin.cross(p);
        let arm = 1.1 * half_width + CORNER;
        let tilt = if self.spin == V3::ZERO { TILT } else { 0.0 };
        n.dot(speed).abs() < arm * n.cross(self.spin).length() + tilt * speed.length()
    }
}

/// What a mate, or several of them together, permit.
#[derive(Clone, Debug, Default)]
pub struct Joint {
    pub freedoms: Vec<Freedom>,
    /// If the bodies are wheels that are geared to each other.
    pub teeth: Option<Teeth>,
}

impl From<Vec<Freedom>> for Joint {
    fn from(freedoms: Vec<Freedom>) -> Self {
        Self { freedoms, teeth: None }
    }
}

/// The height of the teeth above the surfaces that roll on each other, and their depth below them, as a fraction of the radius
/// of the smaller wheel. This is a little more than what a wheel with eight teeth has if they are shifted outward by half of the
/// module, as those of small pinions often are.
const TOOTH: f32 = 0.38;

/// Where the teeth of two bodies are, in the frame of the first shape.
#[derive(Clone, Debug)]
pub struct Teeth {
    /// A point of the axis of their relative motion and its direction. This is where they roll on each other.
    pub line: [V3; 2],
    /// The axes of the wheels, also a point and a direction.
    pub wheels: Vec<[V3; 2]>,
    /// A worm also slides on its wheel, so they roll on each other nowhere. These are the radii of both up to the tips.
    pub tips: Option<[f32; 2]>,
    /// The normal of the surface of a rack, which rolls on the only wheel.
    pub rack: Option<V3>,
}

impl Teeth {
    /// Whether the point is between the teeth. All the other contacts are farther from the axis of one of the wheels, even if they
    /// are next to the teeth, e.g., those of a flange.
    fn contains(&self, p: V3) -> bool {
        let radii = |p: V3| {
            let radius = move |[center, axis]: &[V3; 2]| (p - *center).reject_from_normalized(*axis).length();
            self.wheels.iter().map(radius)
        };
        if let Some(tips) = self.tips {
            let margin = 0.05 * tips[0].min(tips[1]);
            return radii(p).zip(tips).all(|(r, tip)| r < tip + margin);
        }
        let [point, direction] = self.line;
        let at = point + direction * (p - point).dot(direction);
        let height = TOOTH * radii(at).fold(f32::INFINITY, f32::min);
        radii(p).zip(radii(at)).all(|(r, surface)| (r - surface).abs() < height)
            && self.rack.is_none_or(|n| (p - at).dot(n).abs() < height)
    }
}

/// A place where two parts overlapped when their bodies were mated.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Overlap {
    pub parts: [u32; 2],
    /// In the frames of both bodies.
    pub points: [Vec<V3>; 2],
    pub radius: f32,
}

/// The contacts that are left out because of the mates.
#[derive(Clone, Debug, Default)]
pub struct Exceptions<'a> {
    /// The contacts that are borne by any of these are redundant. They could only interfere if the shapes do not fit each other
    /// perfectly.
    pub joints: Vec<Joint>,
    /// What rubs at the same place keeps rubbing there, but a stop is hit at a new place of both shapes. The flag tells
    /// whether the order of the shapes is the opposite one.
    pub overlaps: Vec<(&'a Overlap, bool)>,
    /// How deep the shapes may get into each other anywhere before this is a contact, mm.
    pub allowance: f32,
}

#[derive(Copy, Clone, Debug)]
pub struct Contact {
    /// Point on the surface of the first shape, in its frame.
    pub p1: V3,
    /// Direction from the first shape to the second, in the frame of the first shape.
    pub n: V3,
    /// How much closer the shapes may get before they push each other, which is negative if they are too close already.
    pub dist: f32,
    /// Identifiers of the features in contact, stable between the steps.
    pub fid: [u32; 2],
    /// Force acting on the second shape, in the frame of the first one. It is expected to be the same at the next step.
    pub force: glam::DVec3,
}

/// What the normal of a contact turns together with.
pub enum Support {
    First,
    Second,
    /// The directions of the edges in the frames of their shapes.
    Edges(V3, V3),
}

impl Contact {
    /// The shapes are missing if this is a contact with the ground.
    pub fn support(&self, shapes: Option<[&CollisionMesh; 2]>) -> Option<Support> {
        let [m1, m2] = shapes?;
        let index = |fid: u32| (fid & !FID_FACE) as usize;
        Some(match self.fid.map(|fid| fid & FID_FACE) {
            [FID_FACE, _] => Support::First,
            [_, FID_FACE] => Support::Second,
            _ => {
                let direction = |m: &CollisionMesh, fid: u32| m.edges.get(index(fid)).map(|e| e.b - e.a);
                Support::Edges(direction(m1, self.fid[0])?, direction(m2, self.fid[1])?)
            }
        })
    }

    pub fn is_loaded(&self) -> bool {
        self.force != glam::DVec3::ZERO
    }
}

/// Everything is in the frame of the first shape; the normal points from the first to the second.
#[derive(Copy, Clone, Debug)]
struct Candidate {
    p1: V3,
    n: V3,
    dist: f32,
    /// Distance between the same features along the same normal at the previous step.
    past_dist: f32,
    /// Feature identifiers: vertices, edges, and planar patches.
    fid: [u32; 2],
    /// The features are only in contact if they are extended more than usually, see `reach`.
    extended: bool,
    /// See `Tri::half_width`.
    half_width: f32,
}

#[derive(Copy, Clone, Debug)]
struct Past {
    p1: V3,
    n: V3,
    dist: f32,
}

/// Pairs of features that may touch each other. They are looked for seldom, because the parts of an assembly mostly move
/// together. A corner is given by four times the index of its triangle plus its index in the triangle.
#[derive(Clone, Debug, Default)]
struct Neighbors {
    /// Relative pose for which they were found.
    anchor: Option<Pose>,
    /// Where the second shape may get relative to that pose before they have to be found again.
    reach: Reach,
    /// Same for the relative rotation, including the tolerance on the angles.
    turn: f32,
    /// Corners of the first shape and triangles of the second one.
    corners1: Vec<(u32, u32)>,
    /// Corners of the second shape and triangles of the first one.
    corners2: Vec<(u32, u32)>,
    /// Edges of the second shape and of the first one.
    edges: Vec<(u32, u32)>,
}

/// A set of displacements: a box extended by the given distance in every direction.
#[derive(Copy, Clone, Debug, Default)]
struct Reach {
    lo: V3,
    hi: V3,
    slack: f32,
}

impl Reach {
    /// The largest displacement along the given vector or against it, times the length of the vector.
    fn along(&self, n: V3) -> f32 {
        let farthest = (self.lo * n).max(self.hi * n).element_sum();
        let nearest = (self.lo * n).min(self.hi * n).element_sum();
        farthest.max(-nearest) + self.slack * n.length()
    }

    fn contains(&self, other: &Self) -> bool {
        let excess = (self.lo - other.lo).max(other.hi - self.hi).max(V3::ZERO);
        excess.length() + other.slack <= self.slack
    }
}

impl Neighbors {
    fn len(&self) -> usize {
        self.corners1.len() + self.corners2.len() + self.edges.len()
    }

    /// Returns false if there are too many of them, in which case some are missing.
    fn find(
        &mut self,
        m1: &CollisionMesh,
        m2: &CollisionMesh,
        pose: &Pose,
        (reach, turn): (Reach, f32),
        (most, most_work): (usize, usize),
        stack: &mut Vec<(u32, u32)>,
    ) -> bool {
        (self.anchor, self.reach, self.turn) = (Some(*pose), reach, turn);
        self.corners1.clear();
        self.corners2.clear();
        self.edges.clear();
        let rot = Mat3::from_quat(pose.rotation);
        let abs = rot.abs();
        let inv = rot.transpose();
        let abs_inv = abs.transpose();
        // The planes of the triangles turn a little too.
        let far = |n: V3| 1.5 * reach.along(n);
        let farthest = 1.5 * (reach.lo.abs().max(reach.hi.abs()).length() + reach.slack);
        let (ahead, behind) = (reach.hi + V3::splat(reach.slack), V3::splat(reach.slack) - reach.lo);
        let (shift, slack) = ((ahead - behind) * 0.5, (ahead + behind) * 0.5);
        let has_features = |t: &Tri| t.own_v != [NONE; 3] || t.own_e != [NONE; 3];
        let supports = |cone: &[V3], n: V3| cone.iter().all(|d| d.dot(n) >= -turn);
        let mut work = 0;
        let mut is_complete = true;
        descend(m1, m2, stack, |a, b| {
            is_complete &= work <= most_work && self.len() <= most;
            if !is_complete {
                return false;
            }
            let d = rot * b.center + pose.translation + shift - a.center;
            if (d.abs() - (a.half + abs * b.half + slack)).max_element() > 0.0
                || ((inv * d).abs() - (b.half + abs_inv * (a.half + slack))).max_element() > 0.0
            {
                return false;
            }
            if a.count == 0 || b.count == 0 {
                return true;
            }
            work += (a.count * b.count) as usize;
            let (lo, hi) = (a.center - a.half - ahead, a.center + a.half + behind);
            for (i2, t2) in (b.first..).zip(m2.leaf(b)) {
                let v2 = t2.v.map(|v| rot * v + pose.translation);
                let (lo2, hi2) = (v2[0].min(v2[1]).min(v2[2]), v2[0].max(v2[1]).max(v2[2]));
                if lo2.cmpgt(hi).any() || hi2.cmplt(lo).any() {
                    continue;
                }
                let (lo2, hi2, n2) = (lo2 - behind, hi2 + ahead, rot * t2.n);
                let (far2, featured) = (far(n2), has_features(t2));
                for (i1, t1) in (a.first..).zip(m1.leaf(a)) {
                    if t1.lo.cmpgt(hi2).any() || t1.hi.cmplt(lo2).any() || !(featured || has_features(t1)) {
                        continue;
                    }
                    let d1 = t1.v.map(|v| (v - v2[0]).dot(n2));
                    let d2 = v2.map(|v| (v - t1.v[0]).dot(t1.n));
                    let far1 = far(t1.n);
                    let apart =
                        |d: &[f32; 3], far: f32| d.iter().all(|d| *d > far) || d.iter().all(|d| *d < -far);
                    if apart(&d1, far2) || apart(&d2, far1) {
                        continue;
                    }
                    for k in 0..3 {
                        if t1.own_v[k] != NONE
                            && d1[k].abs() <= far2
                            && is_above(t1.v[k], &v2, n2, far)
                            && supports(m1.cone(t1.own_v[k]), n2)
                        {
                            self.corners1.push((i1 * 4 + k as u32, i2));
                        }
                        if t2.own_v[k] != NONE
                            && d2[k].abs() <= far1
                            && is_above(v2[k], &t1.v, t1.n, far)
                            && supports(m2.cone(t2.own_v[k]), inv * t1.n)
                        {
                            self.corners2.push((i2 * 4 + k as u32, i1));
                        }
                    }
                    for e2 in t2.own_e.into_iter().filter(|e| *e != NONE) {
                        let g = m2.edges[e2 as usize].moved(&rot, pose.translation);
                        let (lo2, hi2) = (g.a.min(g.b) - behind, g.a.max(g.b) + ahead);
                        for e1 in t1.own_e.into_iter().filter(|e| *e != NONE) {
                            let f = &m1.edges[e1 as usize];
                            if f.a.min(f.b).cmpgt(hi2).any() || f.a.max(f.b).cmplt(lo2).any() {
                                continue;
                            }
                            if may_cross(f, &g, farthest, turn) {
                                self.edges.push((e2, e1));
                            }
                        }
                    }
                }
            }
            true
        });
        self.corners1.sort_unstable();
        self.corners2.sort_unstable();
        self.edges.sort_unstable();
        is_complete
    }
}

/// Contact state of a pair of shapes that persists between the steps.
#[derive(Clone, Debug, Default)]
pub struct Pair {
    pub contacts: Vec<Contact>,
    /// Force acting on the second body, in the world frame.
    pub force: glam::DVec3,
    /// Its torque about the center of mass of that body.
    pub torque: glam::DVec3,
    /// The same at the time when one of the bodies fell asleep.
    pub rest_force: glam::DVec3,
    pub rest_torque: glam::DVec3,
    candidates: Vec<Candidate>,
    neighbors: Neighbors,
    past: Vec<Past>,
    /// Penetration at the previous step.
    past_depth: f32,
    /// See `Exceptions::allowance`. All the other distances in here are the actual ones.
    allowance: f32,
    /// The shapes have been seen not overlapping, so any overlap is a contact. Unknown at first.
    separate: Option<bool>,
    /// Number of steps until the overlap is checked for again.
    recheck: u32,
    /// Relative pose for which the candidates were found.
    anchor: Option<Pose>,
    stack: Vec<(u32, u32)>,
    clusters: Vec<(V3, Vec<u32>)>,
}

const FID_VERTEX: u32 = 1 << 30;
const FID_EDGE: u32 = 2 << 30;
const FID_FACE: u32 = 3 << 30;
const FID_PLANE: u32 = 0;

/// A field of small displacements of the second shape relative to the first one, in its frame.
#[derive(Copy, Clone, Debug, Default)]
struct Field {
    linear: Mat3,
    constant: V3,
}

impl Field {
    fn at(&self, p: V3) -> V3 {
        self.linear * p + self.constant
    }

    /// The displacement of a point of the first shape as seen from the second one.
    fn reverse(&self, p: V3) -> V3 {
        let shift = self.at(p);
        -(shift + self.linear.transpose() * shift)
    }

    /// Bound on the change of the displacement between the center and any point of a box.
    fn spread(&self, half: V3) -> V3 {
        let m = self.linear;
        m.abs() * half
    }

    /// Bound on the displacement of any point of a box given by its center and half-extents.
    fn bound(&self, (center, half): (V3, V3)) -> f32 {
        (self.at(center).abs() + self.spread(half)).length()
    }

    /// The smallest and the largest displacements within the box along every axis.
    fn range(&self, (center, half): (V3, V3)) -> (V3, V3) {
        let (middle, spread) = (self.at(center), self.spread(half));
        (middle - spread, middle + spread)
    }

    /// The displacement during the next step.
    fn next(m1: &Motion, m2: &Motion) -> Self {
        let pose = |m: &Motion| {
            let rotation = Quat::from_scaled_axis(m.turn);
            Pose { rotation, translation: m.com + m.shift - rotation * m.com }
        };
        Self::between(&pose(m2).then(&pose(m1).inverse()))
    }

    /// The displacement from the current to the previous position.
    fn past(past: &Pose, current: &Pose) -> Self {
        Self::between(&current.inverse().then(past))
    }

    /// The displacement from the origin to the given pose.
    fn between(to: &Pose) -> Self {
        Self { linear: Mat3::from_quat(to.rotation) - Mat3::IDENTITY, constant: to.translation }
    }
}

struct Query<'a> {
    /// Expected displacement of the second shape relative to the first one during the step.
    next: Field,
    past: Field,
    /// See `CONE_TOLERANCE`.
    tolerance: f32,
    /// See `REACH`.
    reach: f32,
    exceptions: &'a Exceptions<'a>,
    /// The shapes along with the pose of the first one relative to the second one.
    shapes: Option<(&'a CollisionMesh, &'a CollisionMesh, Pose)>,
    /// Any overlap between the shapes is a contact.
    separate: bool,
    ws: &'a mut Pair,
}

impl Query<'_> {
    /// The places are where the features meet on the surfaces of the shapes, all in the frame of the first one. The result
    /// tells whether to try another place, because this one is hidden inside of a shape or too far from the feature.
    fn push(&mut self, c: Candidate, places: [V3; 2]) -> bool {
        // The normal turns together with the face.
        let is_reverse = c.fid[0] == FID_PLANE || c.fid[1] & FID_FACE == FID_FACE;
        let shift = if is_reverse { self.next.reverse(c.p1) } else { -self.next.at(c.p1) };
        let approach = shift.dot(c.n);
        if c.dist - approach.max(0.0) > MARGIN {
            return false;
        }
        let allowance = self.ws.allowance;
        let r = HISTORY_RADIUS + self.past.at(c.p1).length();
        let pressed = |p: &Past| p.dist < -BIRTH_DEPTH && p.p1.distance_squared(c.p1) < r * r;
        // While a stop is pressed in by the allowance, the arm of its force may get shorter by about as much.
        let is_stop = allowance > 0.0 && self.ws.past.iter().any(|p| pressed(p) && p.n.dot(c.n) > 0.98);
        let half_width = if is_stop { (c.half_width - allowance).max(0.0) } else { c.half_width };
        if self.is_borne(&c, half_width) {
            return false;
        }
        let deep = c.dist < -BIRTH_DEPTH && c.past_dist < -BIRTH_DEPTH;
        if deep || c.extended {
            if deep && c.dist < -MAX_DEPTH {
                return false;
            }
            // The depth at the previous step must agree too, otherwise something that has been overlapping
            // from the outset would be mistaken for a contact because of a legitimate one nearby.
            let same_depth =
                |p: &Past| (p.dist - c.past_dist).abs().min((p.dist - c.dist).abs()) < HISTORY_DEPTH;
            // A contact may jump from one feature to another, but it stays in the same plane.
            let near = |p: &Past| {
                let d = c.p1 - p.p1;
                d.length_squared() < r * r || d.dot(c.n).abs() < HISTORY_DEPTH
            };
            let past_n = self.past_normal(&c);
            let same_normal = |p: &Past| p.n.dot(c.n).max(p.n.dot(past_n)) > 0.98;
            // What has been pressed in by the allowance gets to a neighboring feature at once, whatever the normal of that is.
            let is_shallow = allowance > 0.0 && c.dist.max(c.past_dist) > -BIRTH_DEPTH - allowance;
            let known = |p: &Past| same_normal(p) && near(p) && same_depth(p) || is_shallow && pressed(p);
            if !self.ws.past.iter().any(known) && !self.is_overlap(&c) {
                return c.extended;
            }
        }
        if self.is_forgiven(&c) {
            return false;
        }
        if let Some((m1, m2, pos21)) = &self.shapes {
            let edge = |m: &CollisionMesh, fid: u32| {
                let edge = (fid & FID_FACE == FID_EDGE).then(|| m.edges[(fid & !FID_FACE) as usize]);
                edge.map(|e| (e.b - e.a).normalize_or_zero())
            };
            let is_exposed = |m: &CollisionMesh, k: usize, p: V3, n: V3| {
                m.is_exposed(p, n, edge(m, c.fid[k]), self.ws.allowance)
            };
            if !is_exposed(m1, 0, places[0], c.n)
                || !is_exposed(m2, 1, pos21.point(places[1]), pos21.rotation * -c.n)
            {
                return true;
            }
        }
        self.ws.candidates.push(c);
        false
    }

    /// See `Exceptions::joints`.
    fn is_borne(&self, c: &Candidate, half_width: f32) -> bool {
        self.exceptions.joints.iter().any(|joint| {
            // The teeth may be drawn in any position, so the directions of their forces do not matter as long as they only turn.
            let is_tooth = joint.teeth.as_ref().is_some_and(|t| t.contains(c.p1));
            joint
                .freedoms
                .iter()
                .all(|f| is_tooth && f.spin != V3::ZERO || f.is_unaffected(c.p1, c.n, half_width))
        })
    }

    /// See `Exceptions::overlaps`.
    fn is_forgiven(&self, c: &Candidate) -> bool {
        let Some((m1, m2, pos21)) = self.shapes.filter(|_| !self.exceptions.overlaps.is_empty()) else {
            return false;
        };
        let part_of = |m: &CollisionMesh, fid: u32| m.part_of((fid >> 30) as usize - 1, fid & !FID_FACE);
        let parts = [part_of(m1, c.fid[0]), part_of(m2, c.fid[1])];
        let places = [c.p1, pos21.point(c.p1 + c.n * c.dist)];
        self.exceptions.overlaps.iter().any(|&(o, flipped)| {
            let k = usize::from(flipped);
            let near =
                |i: usize, p: V3| o.points[i].iter().any(|q| q.distance_squared(p) < o.radius * o.radius);
            parts == [o.parts[k], o.parts[1 - k]] && (near(k, places[0]) || near(1 - k, places[1]))
        })
    }

    /// The normal between the same features at the previous step.
    fn past_normal(&self, c: &Candidate) -> V3 {
        let turned = |v: V3| v + self.past.linear * v;
        match (c.fid.map(|fid| fid & FID_FACE), &self.shapes) {
            ([_, FID_FACE], _) => turned(c.n),
            ([FID_EDGE, FID_EDGE], Some((m1, m2, pos21))) => {
                let edge = |m: &CollisionMesh, k: usize| m.edges[(c.fid[k] & !FID_FACE) as usize];
                let (e, f) = (edge(m1, 0), edge(m2, 1));
                let (u, v) = (e.b - e.a, pos21.rotation.conjugate() * (f.b - f.a));
                u.cross(turned(v)).normalize_or_zero() * u.cross(v).dot(c.n).signum()
            }
            _ => c.n,
        }
    }

    /// Whether there is an actual overlap between the features that could not have been there initially.
    fn is_overlap(&self, c: &Candidate) -> bool {
        let Some((m1, m2, pos21)) = self.shapes.filter(|_| self.separate && c.dist > -MAX_LOST_DEPTH) else {
            return false;
        };
        // The entire segment between the features has to be inside of both, otherwise these are the outer sides
        // of thin shapes that touch each other.
        let at = |k: f32| c.p1 + c.n * (c.dist * k);
        // Parts that push each other sideways overlap by micrometers too, or by the allowance and a little more.
        let allowance = self.ws.allowance;
        let (share, most) = if allowance > 0.0 { (0.45, 1.25 * allowance) } else { (0.25, 0.005) };
        let grazing = (-share * c.dist).min(most);
        [0.1, 0.9].iter().all(|&k| m1.contains(at(k)) && m2.contains(pos21.point(at(k))))
            && !m1.is_near(at(0.5), grazing)
            && !m2.is_near(pos21.point(at(0.5)), grazing)
    }

    /// The region is the box where the contacts are.
    fn mesh_mesh(&mut self, pos12: &Pose, m1: &CollisionMesh, m2: &CollisionMesh, region: (V3, V3)) {
        let pad = MARGIN.max(BIRTH_DEPTH) + self.ws.past_depth.min(MAX_DEPTH);
        let motion = self.past.bound(region).max(self.next.bound(region));
        // Everything that the second shape goes through from its previous position to the next one.
        let (past, next) = (self.past.range(region), self.next.range(region));
        let (lo, hi) = (past.0.min(next.0).min(V3::ZERO), past.1.max(next.1).max(V3::ZERO));
        let mut neighbors = std::mem::take(&mut self.ws.neighbors);
        let is_valid = neighbors.anchor.is_some_and(|anchor| {
            let back = Field::past(&anchor, pos12).range(region);
            let turned = anchor.rotation.angle_between(pos12.rotation);
            let reach = Reach { lo: lo - back.1, hi: hi - back.0, slack: pad };
            neighbors.reach.contains(&reach) && turned + self.tolerance <= neighbors.turn
        });
        if !is_valid {
            let foresight = (FORESIGHT * motion).clamp(MIN_FORESIGHT, MAX_FORESIGHT);
            let foresight = if motion > MAX_FORESIGHT { 0.0 } else { foresight };
            let turn = self.tolerance + MAX_TURN;
            // Where the shapes are and where they have been is always considered, because they would sink into each other
            // otherwise. Where they may get is only a guess, and whatever is missed is found at the next step.
            let limits = [
                (f32::INFINITY, FEW_NEIGHBORS, LITTLE_WORK),
                (MODEST_MOTION, MAX_NEIGHBORS, usize::MAX),
                (0.0, usize::MAX, usize::MAX),
            ];
            for &(most, most_found, most_work) in &limits[usize::from(motion <= MODEST_MOTION)..] {
                // A slow approach is not neglected because of a fast motion across it.
                let (ahead, behind) = (next.0.max(V3::splat(-most)), next.1.min(V3::splat(most)));
                let (lo, hi) = (past.0.min(ahead), past.1.max(behind));
                let reach = Reach { lo: lo.min(V3::ZERO), hi: hi.max(V3::ZERO), slack: pad + foresight };
                if neighbors.find(m1, m2, pos12, (reach, turn), (most_found, most_work), &mut self.ws.stack) {
                    break;
                }
            }
        }

        let rot = Mat3::from_quat(pos12.rotation);
        let inv = rot.transpose();
        let tolerance = self.tolerance;
        let supports = |cone: &[V3], n: V3| cone.iter().all(|d| d.dot(n) >= -tolerance);
        // Distances beyond these cannot change into a contact.
        let limits = |past: V3, next: V3| {
            let slack = 2.0 * pad;
            -slack - 1.1 * past.length()..slack + 1.1 * next.length()
        };
        let mut last = NONE;
        let (mut p, mut q, mut range) = (V3::ZERO, V3::ZERO, 0.0..0.0);
        // The displacements of the corner relative to the other shape: to the previous position and to the next one.
        // The features may only meet where their paths cross each other.
        let mut moves = [V3::ZERO; 2];
        let (reach, allowance) = (self.reach, self.ws.allowance);
        for &(corner, i2) in &neighbors.corners1 {
            let (t1, k) = (&m1.tris[corner as usize / 4], corner as usize % 4);
            if corner != last {
                last = corner;
                p = t1.v[k];
                q = inv * (p - pos12.translation);
                moves = [&self.past, &self.next].map(|f| inv * f.reverse(p));
                range = limits(self.past.at(p), self.next.at(p));
            }
            let t2 = &m2.tris[i2 as usize];
            let dist = (q - t2.v[0]).dot(t2.n);
            let v = t1.own_v[k];
            if !range.contains(&dist) {
                continue;
            }
            let is_inside = |q: V3| Some((inside(q, &t2.v, t2.n, &t2.is_corner, dist, reach, allowance)?, q));
            let here = is_inside(q - t2.n * dist);
            let shift = crossing(dist, moves.map(|m| (m, m.dot(t2.n))));
            let meeting = || is_inside(q + shift?);
            // They pass by each other. What is already in contact may still need the support though.
            if dist > BIRTH_DEPTH && shift.is_some() && meeting().is_none() {
                continue;
            }
            if let Some(found) = here.or_else(meeting)
                && let n2 = rot * t2.n
                && supports(m1.cone(v), n2)
            {
                let fid = [FID_VERTEX | v, FID_FACE | t2.patch];
                // The face used to be elsewhere and at a different angle.
                let base = rot * t2.v[0] + pos12.translation;
                let base = base + self.past.at(base);
                let past_dist = (p - base).dot(n2 + self.past.linear * n2);
                let half_width = t2.half_width;
                let mut push = |(extended, there)| {
                    let places = [p, rot * there + pos12.translation];
                    self.push(Candidate { p1: p, n: -n2, dist, past_dist, fid, extended, half_width }, places)
                };
                if push(found) && here.is_some() {
                    meeting().map(push);
                }
            }
        }
        last = NONE;
        for &(corner, i1) in &neighbors.corners2 {
            let (t2, k) = (&m2.tris[corner as usize / 4], corner as usize % 4);
            if corner != last {
                last = corner;
                p = rot * t2.v[k] + pos12.translation;
                moves = [&self.past, &self.next].map(|f| f.at(p));
                range = limits(self.past.at(p), self.next.at(p));
            }
            let t1 = &m1.tris[i1 as usize];
            let dist = (p - t1.v[0]).dot(t1.n);
            let v = t2.own_v[k];
            if !range.contains(&dist) {
                continue;
            }
            let is_inside = |p: V3| Some((inside(p, &t1.v, t1.n, &t1.is_corner, dist, reach, allowance)?, p));
            let here = is_inside(p - t1.n * dist);
            let shift = crossing(dist, moves.map(|m| (m, m.dot(t1.n))));
            let meeting = || is_inside(p + shift?);
            if dist > BIRTH_DEPTH && shift.is_some() && meeting().is_none() {
                continue;
            }
            if let Some(found) = here.or_else(meeting)
                && supports(m2.cone(v), inv * t1.n)
            {
                let fid = [FID_FACE | t1.patch, FID_VERTEX | v];
                let p1 = p - t1.n * dist;
                let past_dist = dist + self.past.at(p).dot(t1.n);
                let half_width = t1.half_width;
                let mut push = |(extended, there)| {
                    self.push(
                        Candidate { p1, n: t1.n, dist, past_dist, fid, extended, half_width },
                        [there, p],
                    )
                };
                if push(found) && here.is_some() {
                    meeting().map(push);
                }
            }
        }
        last = NONE;
        let mut g = Edge::default();
        for &(e2, e1) in &neighbors.edges {
            if e2 != last {
                last = e2;
                g = m2.edges[e2 as usize].moved(&rot, pos12.translation);
                let (center, half) = ((g.a + g.b) * 0.5, (g.b - g.a).abs() * 0.5);
                let displacement = |f: &Field| f.at(center).abs() + f.spread(half);
                range = limits(displacement(&self.past), displacement(&self.next));
            }
            let f = &m1.edges[e1 as usize];
            let Some((p1, n, dist, beyond)) = edge_edge(f, &g, tolerance) else { continue };
            if !range.contains(&dist) {
                continue;
            }
            // Unlike a face, an edge that has been pressed in by the allowance does not catch what passes beside it.
            let far = extended_reach(reach, dist, HISTORY_DEPTH.max(allowance));
            let here = (beyond <= far).then_some((p1, p1 + n * dist, beyond));
            let shift = crossing(dist, [&self.past, &self.next].map(|f| f.at(p1)).map(|m| (m, m.dot(n))));
            let meeting = || {
                let shift = shift?;
                let moved = Edge { a: g.a + shift, b: g.b + shift, ..g };
                let (p1, n, dist, beyond) = edge_edge(f, &moved, tolerance)?;
                (beyond <= far).then_some((p1, p1 + n * dist - shift, beyond))
            };
            if dist > BIRTH_DEPTH && shift.is_some() && meeting().is_none() {
                continue;
            }
            if let Some(found) = here.or_else(meeting) {
                let fid = [FID_EDGE | e1, FID_EDGE | e2];
                let half_width = f.half_width.max(g.half_width);
                let mut push = |(p1, p2, beyond): (V3, V3, f32)| {
                    let (extended, past_dist) = (beyond > reach, dist + self.past.at(p1).dot(n));
                    self.push(Candidate { p1, n, dist, past_dist, fid, extended, half_width }, [p1, p2])
                };
                if push(found) && here.is_some() {
                    meeting().map(push);
                }
            }
        }
        if motion <= MAX_FORESIGHT || neighbors.len() <= MANY_NEIGHBORS {
            self.ws.neighbors = neighbors;
        }
        self.resolve_ambiguity(pos12, m1, m2);
    }

    /// A vertex that is slightly below several faces of a convex corner is only pushed out through the nearest
    /// one. If the solid is still there after that, the other faces are legitimate as well.
    fn resolve_ambiguity(&mut self, pos12: &Pose, m1: &CollisionMesh, m2: &CollisionMesh) {
        let is_vertex = |f: u32| f & FID_FACE == FID_VERTEX;
        let key = |c: &Candidate| if is_vertex(c.fid[0]) { (0, c.fid[0]) } else { (1, c.fid[1]) };
        let ambiguous = |c: &Candidate| c.dist < 0.0 && (is_vertex(c.fid[0]) || is_vertex(c.fid[1]));
        let mut nearest: Vec<Candidate> =
            self.ws.candidates.iter().filter(|c| ambiguous(c)).copied().collect();
        if nearest.len() < 2 {
            return;
        }
        nearest.sort_unstable_by(|a, b| key(a).cmp(&key(b)).then(b.dist.total_cmp(&a.dist)));
        nearest.dedup_by_key(|c| key(c));
        let pos21 = pos12.inverse();
        // Whether the solid is right behind the face after the vertex leaves through the nearest one.
        let blocks = |face: &Candidate, exit: &Candidate| {
            const STEP: f32 = 1.0e-3;
            const DEPTH: f32 = 5.0e-3;
            if key(face).0 == 0 {
                m2.contains(pos21.point(face.p1 + exit.n * (exit.dist - STEP) + face.n * DEPTH))
            } else {
                m1.contains(face.p1 + face.n * (face.dist - DEPTH) - exit.n * (exit.dist - STEP))
            }
        };
        self.ws.candidates.retain(|c| {
            let exit = || nearest.binary_search_by_key(&key(c), key).ok().map(|i| &nearest[i]);
            !ambiguous(c) || exit().is_none_or(|exit| exit.n.dot(c.n) > SAME_NORMAL || blocks(c, exit))
        });
    }

    /// The normal and the offset define the solid side of the plane in the frame of the mesh.
    fn plane_mesh(&mut self, mesh: &CollisionMesh, n: V3, offset: f32) {
        if mesh.is_empty() {
            return;
        }
        let abs = n.abs();
        let next = self.next;
        let limit = |p: V3, half: V3| offset + MARGIN + (next.at(p).abs() + next.spread(half)).dot(abs);
        let mut stack = std::mem::take(&mut self.ws.stack);
        stack.clear();
        stack.push((0, 0));
        while let Some((i, _)) = stack.pop() {
            let node = &mesh.nodes[i as usize];
            if node.center.dot(n) - abs.dot(node.half) > limit(node.center, node.half) {
                continue;
            }
            if node.count == 0 {
                stack.extend([(node.first, 0), (node.first + 1, 0)]);
                continue;
            }
            for t in mesh.leaf(node) {
                for k in 0..3 {
                    let dist = t.v[k].dot(n) - offset;
                    if t.own_v[k] != NONE {
                        // The half-space is infinitely deep, so there is no ambiguity.
                        let fid = [FID_PLANE, FID_VERTEX | t.own_v[k]];
                        let p1 = t.v[k];
                        // The half-space is reported as the second shape, below the first one.
                        let past_dist = 0.0;
                        self.push(
                            Candidate { p1, n: -n, dist, past_dist, fid, extended: false, half_width: 0.0 },
                            [p1; 2],
                        );
                    }
                }
            }
        }
        self.ws.stack = stack;
    }

    /// Groups the candidates by normal and keeps the extreme points of every group, as well as the
    /// contacts that carried load at the previous step or have been reported earlier at this one.
    fn reduce(&mut self, again: bool) {
        let ws = &mut *self.ws;
        // The order in which they have been found does not matter.
        let point = |c: &Candidate| (c.dist + c.p1.x, c.p1.y, c.p1.z);
        ws.candidates.sort_unstable_by(|a, b| {
            let position = |a: &Candidate, b: &Candidate| {
                let (a, b) = (point(a), point(b));
                a.0.total_cmp(&b.0).then(a.1.total_cmp(&b.1)).then(a.2.total_cmp(&b.2))
            };
            a.fid.cmp(&b.fid).then(a.extended.cmp(&b.extended)).then_with(|| position(a, b))
        });
        ws.candidates.dedup_by_key(|c| c.fid);
        let mut old = std::mem::take(&mut ws.contacts);
        old.sort_unstable_by_key(|c| c.fid);
        let previous = |fid| old.binary_search_by_key(&fid, |c| c.fid).ok().map(|i| old[i].is_loaded());
        if again {
            ws.contacts.extend(&old);
        }

        for c in &mut ws.clusters {
            c.1.clear();
        }
        let mut num = 0;
        let mut last = 0;
        for (i, c) in ws.candidates.iter().enumerate() {
            let same = |k: usize| k < num && ws.clusters[k].0.dot(c.n) > SAME_NORMAL;
            if !same(last) {
                last = (0..num).find(|&k| same(k)).unwrap_or(num);
                if last == num {
                    if num == ws.clusters.len() {
                        ws.clusters.push((c.n, vec![]));
                    }
                    ws.clusters[num].0 = c.n;
                    num += 1;
                }
            }
            ws.clusters[last].1.push(i as u32);
        }

        for (normal, members) in &ws.clusters[..num] {
            for i in extremes(&ws.candidates, members, *normal, |c| previous(c.fid).is_some()) {
                let Candidate { p1, n, dist, fid, .. } = ws.candidates[i as usize];
                let loaded = previous(fid);
                if !(again && loaded.is_some()) && loaded != Some(true) {
                    let dist = dist + ws.allowance;
                    ws.contacts.push(Contact { p1, n, dist, fid, force: glam::DVec3::ZERO });
                }
            }
        }
        if !again {
            for c in old.iter().filter(|c| c.is_loaded()) {
                if let Ok(i) = ws.candidates.binary_search_by_key(&c.fid, |c| c.fid) {
                    let Candidate { p1, n, dist, fid, .. } = ws.candidates[i];
                    let dist = dist + ws.allowance;
                    ws.contacts.push(Contact { p1, n, dist, fid, force: c.force });
                }
            }
        }

        // All contacts are remembered, not only the ones reported: a neglected contact may turn out to
        // matter, and it has to be recognized at the next step when it is already deep.
        ws.past.clear();
        ws.past.extend(ws.candidates.iter().map(|c| Past { p1: c.p1, n: c.n, dist: c.dist }));
        ws.past_depth = ws.candidates.iter().map(|c| -c.dist).fold(0.0, f32::max);
    }
}

/// Picks the points that limit the motion the most. Since the bodies are rigid, only the lower convex
/// hull matters if the distance is taken for the height. It is sampled in several directions.
fn extremes(all: &[Candidate], members: &[u32], normal: V3, is_old: impl Fn(&Candidate) -> bool) -> Vec<u32> {
    /// Preference for the previously chosen points, mm. It prevents flickering.
    const HYSTERESIS: f32 = 1.0e-4;
    const SLOPES: [f32; 4] = [0.001, 0.01, 0.1, 1.0];
    const DIAGONAL: f32 = std::f32::consts::FRAC_1_SQRT_2;
    const DIRECTIONS: [[f32; 2]; 8] = [
        [1.0, 0.0],
        [-1.0, 0.0],
        [0.0, 1.0],
        [0.0, -1.0],
        [DIAGONAL, DIAGONAL],
        [-DIAGONAL, -DIAGONAL],
        [DIAGONAL, -DIAGONAL],
        [-DIAGONAL, DIAGONAL],
    ];
    if members.len() <= 4 {
        return members.to_vec();
    }
    let (u, v) = normal.any_orthonormal_pair();
    let mut best = [(f32::NEG_INFINITY, NONE); 1 + SLOPES.len() * DIRECTIONS.len()];
    for &i in members {
        let c = &all[i as usize];
        let height = c.dist - if is_old(c) { HYSTERESIS } else { 0.0 };
        let (x, y) = (c.p1.dot(u), c.p1.dot(v));
        let along = DIRECTIONS.map(|[a, b]| a * x + b * y);
        let scores = SLOPES.iter().flat_map(|slope| along.iter().map(move |d| d * slope - height));
        for (b, score) in best.iter_mut().zip(std::iter::once(-height).chain(scores)) {
            if score > b.0 {
                *b = (score, i);
            }
        }
    }
    let mut picked: Vec<u32> = vec![];
    for (_, i) in best {
        let p = all[i as usize].p1;
        let duplicate = |&j: &u32| all[j as usize].p1.distance_squared(p) < 1.0e-6;
        if !picked.iter().any(duplicate) {
            picked.push(i);
        }
    }
    picked
}

/// How far beyond their boundaries the features at the given distance from each other may be in contact, mm.
/// The places where the adjacent features take over are farther apart if they penetrate each other. This only
/// applies to the existing contacts up to the given depth, otherwise a pin could not enter a tight hole.
fn extended_reach(reach: f32, dist: f32, depth: f32) -> f32 {
    reach + (-dist).clamp(0.0, depth)
}

/// Tests if the projection of a point on the plane of a triangle falls inside of it. It is also accepted slightly
/// behind a concave edge, because a vertex in a corner is supported by all of its faces even though it sinks
/// a little into them. The result tells whether the triangle had to be extended, see `Candidate::extended`.
#[inline]
fn inside(
    p: V3,
    tri: &[V3; 3],
    n: V3,
    is_corner: &[bool; 3],
    dist: f32,
    reach: f32,
    allowance: f32,
) -> Option<bool> {
    let limit = extended_reach(reach, dist, HISTORY_DEPTH);
    // Distance to the nearest of the edges that the point is beyond.
    let mut nearest = f32::INFINITY;
    for i in 0..3 {
        let e = tri[(i + 1) % 3] - tri[i];
        let out = e.cross(n);
        let r = p - tri[i];
        let d = r.dot(out);
        if d <= 0.0 {
            continue;
        }
        let d = d / out.length();
        if is_corner[i] && d < CORNER + allowance {
            continue;
        }
        if d > limit {
            return None;
        }
        // Next to a sharp corner, the point may be far from the edge while being close to its line.
        let length = e.length();
        let along = r.dot(e) / length;
        nearest = nearest.min(d.hypot((along - length).max(-along).max(0.0)));
    }
    if nearest == f32::INFINITY {
        return Some(false);
    }
    (nearest <= limit).then_some(nearest > reach)
}

/// How far it is to where two features that are at the given distance from each other cross each other during the step, or
/// have crossed during the previous one. The displacements to the previous position and to the next one are given along
/// with their components that change the distance.
fn crossing(dist: f32, [past, next]: [(V3, f32); 2]) -> Option<V3> {
    let (shift, change) = if dist > 0.0 { next } else { past };
    let part = -dist / change;
    (change * dist < 0.0 && part <= 1.0).then(|| shift * part)
}

/// Whether the projection of the point on the plane of the triangle is inside of it or not farther than given from it. The
/// distance depends on the direction, and it is multiplied by the length of the vector.
fn is_above(p: V3, tri: &[V3; 3], n: V3, far: impl Fn(V3) -> f32) -> bool {
    (0..3).all(|i| {
        let out = (tri[(i + 1) % 3] - tri[i]).cross(n);
        let distance = (p - tri[i]).dot(out);
        distance <= 0.0 || distance <= far(out)
    })
}

/// Whether the edges may form a contact after they move by the given distance and turn by the given angle.
fn may_cross(e1: &Edge, e2: &Edge, far: f32, turn: f32) -> bool {
    let (u, v, w) = (e1.b - e1.a, e2.b - e2.a, e1.a - e2.a);
    // Long edges may be far from each other everywhere but where they cross, no matter how small the angle is.
    let (du, dv, dw) = (u.as_dvec3(), v.as_dvec3(), w.as_dvec3());
    let (uu, vv, uv, uw, vw) = (du.dot(du), dv.dot(dv), du.dot(dv), du.dot(dw), dv.dot(dw));
    let square = uu * vv - uv * uv;
    let s = if square > 1.0e-13 * uu * vv { ((uv * vw - uw * vv) / square).clamp(0.0, 1.0) } else { 0.5 };
    let t = ((uv * s + vw) / vv).clamp(0.0, 1.0);
    let s = ((uv * t - uw) / uu).clamp(0.0, 1.0);
    let nearest = (dw + du * s - dv * t).length() as f32;
    let sine = (square / (uu * vv)).max(0.0).sqrt() as f32;
    if sine < 4.0 * turn {
        // The direction of the contact may be any. The nearest points are not reliable if they are parallel.
        return nearest <= 2.0 * far;
    }
    if nearest > far {
        return false;
    }
    // The normal turns faster than the edges do if the angle between them is small.
    let turn = turn * (1.0 + 1.0 / sine);
    let n = u.cross(v).normalize();
    let within = |n: V3, e: &Edge| {
        let along = (e.b - e.a).normalize();
        e.n0.cross(n).dot(along) >= -turn && n.cross(e.n1).dot(along) >= -turn
    };
    [n, -n].iter().any(|&n| {
        n.dot(e1.n0 + e1.n1) >= -2.0 * turn
            && n.dot(e2.n0 + e2.n1) <= 2.0 * turn
            && within(n, e1)
            && within(-n, e2)
    })
}

/// Contact between two convex edges.
/// Returns the point on the first edge, the normal from the first to the second, the distance, and how far beyond the
/// ends of the edges this is.
#[inline]
fn edge_edge(e1: &Edge, e2: &Edge, tolerance: f32) -> Option<(V3, V3, f32, f32)> {
    let Edge { a, b, n0, n1, .. } = *e1;
    let Edge { a: c, b: d, n0: m0, n1: m1, .. } = *e2;
    let (u, v, w) = (b - a, d - c, c - a);
    let cross = u.cross(v);
    let sq = cross.length_squared();
    // Parallel edges are covered by the vertex-face contacts of their ends.
    if sq < 1.0e-8 * u.length_squared() * v.length_squared() {
        return None;
    }
    let s = w.cross(v).dot(cross) / sq;
    let t = w.cross(u).dot(cross) / sq;
    let mut n = cross / sq.sqrt();
    if n.dot(n0 + n1) < 0.0 {
        n = -n;
    }
    if n.dot(m0 + m1) > 0.0 {
        return None;
    }
    // The normal is perpendicular to both edges; check that it lies between the face normals.
    let within = |n: V3, n0: V3, n1: V3, e: V3| {
        let tol = -tolerance * e.length();
        n0.cross(n).dot(e) >= tol && n.cross(n1).dot(e) >= tol
    };
    if !within(n, n0, n1, u) || !within(-n, m0, m1, v) {
        return None;
    }
    let dist = w.dot(n);
    // The contact must not be lost when it passes from one edge to the next one, so consider the distance from
    // the end of one edge to the line of the other one. It is much shorter than along the edge if they are
    // almost parallel, as the rims of a pin and its hole are.
    let beyond = |x: f32| (x - 1.0).max(-x);
    let beyond = (beyond(s) * u.length()).max(beyond(t) * v.length()) * sq.sqrt() / (u.length() * v.length());
    Some((a + u * s.clamp(0.0, 1.0), n, dist, beyond))
}

impl Pair {
    /// How much work it takes to find the contacts, the number of the features that have to be looked at.
    pub fn complexity(&self) -> usize {
        // Nothing is known about it yet.
        if self.neighbors.anchor.is_none() { 1000 } else { self.neighbors.len() }
    }

    /// Points, normals, and distances of the contacts at the beginning of the last step, which are needed to
    /// tell them from the overlaps after the world has been restored.
    pub fn history(&self) -> Vec<(V3, V3, f32)> {
        self.past.iter().filter(|p| p.dist < HISTORY_DEPTH).map(|p| (p.p1, p.n, p.dist)).collect()
    }

    pub fn from_history(history: impl Iterator<Item = (V3, V3, f32)>) -> Self {
        let past: Vec<_> = history.map(|(p1, n, dist)| Past { p1, n, dist }).collect();
        let past_depth = past.iter().map(|p| -p.dist).fold(0.0, f32::max);
        Self { past, past_depth, ..Default::default() }
    }

    /// Makes it look for the contacts again, but does not forget what has been in contact.
    pub fn invalidate(&mut self) {
        self.anchor = None;
    }

    /// Finds the contacts between two meshes. The motions are in the frame of the first one.
    /// The previous relative pose is used to tell the features that have crossed each other during the
    /// last step from those that have overlapped from the outset. If the expected motion has been
    /// revised, the contacts are added to those found before at the same step.
    #[allow(clippy::too_many_arguments)]
    pub fn collide(
        &mut self,
        m1: &CollisionMesh,
        m2: &CollisionMesh,
        pos12: &Pose,
        past12: &Pose,
        motion1: &Motion,
        motion2: &Motion,
        exceptions: &Exceptions,
        again: bool,
    ) {
        self.allowance = exceptions.allowance;
        // Only the part of the shapes that may be in contact matters.
        let (c1, h1) = m1.bounds();
        let (c2, h2) = m2.bounds();
        let region = if h1.length() < h2.length() {
            (c1, h1)
        } else {
            let r = Mat3::from_quat(pos12.rotation);
            (pos12.point(c2), r.abs() * h2)
        };
        if !again && self.reuse(pos12, &Field::next(motion1, motion2), region) {
            return;
        }
        self.prepare(pos12, again);
        if self.separate != Some(true) {
            if self.recheck == 0 {
                self.separate = Some(!intersect(m1, m2, pos12));
                self.recheck = RECHECK_PERIOD;
            }
            self.recheck -= 1;
        }
        let past = Field::past(past12, pos12);
        let tolerance = CONE_TOLERANCE + motion1.turn.length() + motion2.turn.length();
        let separate = self.separate == Some(true);
        let shapes = Some((m1, m2, pos12.inverse()));
        let next = Field::next(motion1, motion2);
        let clearances = [m1.deviation, m2.deviation].into_iter().filter(|d| *d > 0.0);
        let reach = clearances.fold(REACH, |r, d| r.min(d * 0.5)).max(MIN_REACH);
        let mut query = Query { next, past, tolerance, reach, exceptions, shapes, separate, ws: self };
        query.mesh_mesh(pos12, m1, m2, region);
        query.reduce(again);
    }

    /// Starts a new search for the contacts, or continues it.
    fn prepare(&mut self, pose: &Pose, again: bool) {
        self.anchor = Some(*pose);
        if !again {
            self.candidates.clear();
        }
    }

    /// Bodies that are at rest relative to each other keep their contacts, only the distances have to be
    /// updated. The region is the center and the half-extents of the box where the contacts are.
    fn reuse(&mut self, pose: &Pose, next: &Field, region: (V3, V3)) -> bool {
        let Some(anchor) = &self.anchor else { return false };
        // From the original position to the current one.
        let moved = Field::past(pose, anchor);
        // It is not worth being as precise with the shapes that touch each other at thousands of places.
        let tolerance = if self.candidates.len() > MANY_CANDIDATES { 4.0 } else { 1.0 };
        if moved.bound(region) > REUSE_DRIFT * tolerance || next.bound(region) > REUSE_MOTION * tolerance {
            return false;
        }
        // The original distances are still there.
        for (c, past) in self.candidates.iter_mut().zip(&self.past) {
            c.dist = past.dist + moved.at(c.p1).dot(c.n);
        }
        for c in &mut self.contacts {
            if let Ok(i) = self.candidates.binary_search_by_key(&c.fid, |c| c.fid) {
                c.dist = self.candidates[i].dist + self.allowance;
            }
        }
        true
    }

    /// Adds the contacts that have been neglected but would be violated by the given motion.
    /// Returns true if there are any.
    pub fn revise(&mut self, motion1: &Motion, motion2: &Motion) -> bool {
        let next = Field::next(motion1, motion2);
        let mut added = false;
        for (_, members) in &self.clusters {
            let depth = |i: u32| {
                let c = &self.candidates[i as usize];
                // Overlapping features that are being pushed apart are fine.
                let change = next.at(c.p1).dot(c.n);
                if change < 0.0 { -(c.dist + self.allowance + change) } else { f32::NEG_INFINITY }
            };
            let worst = members.iter().map(|&i| (depth(i), i)).max_by(|a, b| a.0.total_cmp(&b.0));
            let Some((depth, i)) = worst else { continue };
            let Candidate { p1, n, dist, fid, .. } = self.candidates[i as usize];
            if depth > VIOLATION && !self.contacts.iter().any(|c| c.fid == fid) {
                let dist = dist + self.allowance;
                self.contacts.push(Contact { p1, n, dist, fid, force: glam::DVec3::ZERO });
                added = true;
            }
        }
        added
    }

    /// Finds the contacts of a mesh with the ground, which plays the role of the second shape. The ground
    /// is everything below zero along the Z axis of the frame that is given relative to the mesh.
    pub fn collide_ground(&mut self, mesh: &CollisionMesh, ground: &Pose, motion: &Motion, again: bool) {
        let next = Field::next(motion, &Motion::default());
        if !again && self.reuse(ground, &next, mesh.bounds()) {
            return;
        }
        self.prepare(ground, again);
        let n = ground.rotation * V3::Z;
        let past = Field::default();
        let mut query = Query {
            next,
            past,
            tolerance: 0.0,
            reach: REACH,
            exceptions: &Exceptions::default(),
            shapes: None,
            separate: false,
            ws: self,
        };
        query.plane_mesh(mesh, n, ground.translation.dot(n));
        query.reduce(again);
    }
}

/// Where the edges of one triangle pass through another one and get into the solid behind it within the given distance.
/// `is_deep` tells whether a point is inside of that solid and not just at its surface.
fn piercings<'a>(
    a: [V3; 3],
    b: [V3; 3],
    n: V3,
    reach: f32,
    is_deep: &'a dyn Fn(V3) -> bool,
) -> impl Iterator<Item = V3> + 'a {
    let d = a.map(|p| (p - b[0]).dot(n));
    (0..3).filter_map(move |i| {
        let j = (i + 1) % 3;
        // It may also begin in the plane, as a boss of one shape does when its base touches the other one.
        if d[i].min(d[j]) > -NEGLIGIBLE || d[i].max(d[j]) < -NEGLIGIBLE {
            return None;
        }
        let p = a[i].lerp(a[j], (d[i] / (d[i] - d[j])).clamp(0.0, 1.0));
        // It may be right at the edge of the triangle, especially if this is just a diagonal of a flat face.
        let within = (0..3).all(|k| {
            let e = b[(k + 1) % 3] - b[k];
            e.cross(p - b[k]).dot(n) > -NEGLIGIBLE * e.length()
        });
        // The shapes may be barely touching each other, but it is not known where the edge comes out.
        let end = if d[i] < d[j] { a[i] } else { a[j] };
        let distance = p.distance(end);
        let steps = (distance.min(reach) / NEGLIGIBLE).log2().ceil().max(0.0) as i32;
        let part = (reach / distance).min(1.0);
        (within && (0..=steps).any(|k| is_deep(p.lerp(end, part * 0.5_f32.powi(k))))).then_some(p)
    })
}

/// Whether the solids overlap by more than a negligible amount.
pub fn intersect(m1: &CollisionMesh, m2: &CollisionMesh, pos12: &Pose) -> bool {
    let rot = Mat3::from_quat(pos12.rotation);
    let abs = rot.abs();
    let pos21 = pos12.inverse();
    let deep1 = |p: V3| m1.contains(p) && !m1.is_near(p, NEGLIGIBLE);
    let deep2 = |p: V3| {
        let p = pos21.point(p);
        m2.contains(p) && !m2.is_near(p, NEGLIGIBLE)
    };
    let mut found = false;
    descend(m1, m2, &mut vec![], |a, b| {
        let d = rot * b.center + pos12.translation - a.center;
        if found || (d.abs() - (a.half + abs * b.half)).max_element() > 0.0 {
            return false;
        }
        if a.count > 0 && b.count > 0 {
            for t2 in m2.leaf(b) {
                let (v2, n2) = (t2.v.map(|v| rot * v + pos12.translation), rot * t2.n);
                let mut tris = m1.leaf(a).iter();
                found |= tris.any(|t1| {
                    piercings(t1.v, v2, n2, f32::INFINITY, &deep2).next().is_some()
                        || piercings(v2, t1.v, t1.n, f32::INFINITY, &deep1).next().is_some()
                });
            }
        }
        true
    });
    if found {
        return true;
    }
    // Some of the solids may be entirely inside of the other shape.
    let inside = |outer: &CollisionMesh, inner: &CollisionMesh, pose: &Pose| {
        let (center, half) = outer.bounds();
        inner.samples.iter().any(|&sample| {
            let p = pose.point(sample);
            (p - center).abs().cmple(half).all()
                && outer.contains(p)
                && !outer.is_near(p, NEGLIGIBLE)
                && inner.contains(sample)
        })
    };
    inside(m1, m2, pos12) || inside(m2, m1, &pos21)
}

/// Finds where the parts of two shapes are deeper in each other than given, see `intersect`. Those that merely touch each other
/// are not.
pub fn overlaps(m1: &CollisionMesh, m2: &CollisionMesh, pos12: &Pose, depth: f32) -> Vec<Overlap> {
    let rot = Mat3::from_quat(pos12.rotation);
    let (abs, pos21) = (rot.abs(), pos12.inverse());
    // There may be thousands of them next to each other, so only the cells of a grid that contain them are remembered.
    let mut found: BTreeMap<[u32; 2], (f32, BTreeSet<[i32; 3]>)> = BTreeMap::new();
    descend(m1, m2, &mut vec![], |a, b| {
        let d = rot * b.center + pos12.translation - a.center;
        if (d.abs() - (a.half + abs * b.half)).max_element() > 0.0 {
            return false;
        }
        for t2 in m2.leaf(b).iter().filter(|_| a.count > 0 && b.count > 0) {
            let (v2, n2) = (t2.v.map(|v| rot * v + pos12.translation), rot * t2.n);
            for t1 in m1.leaf(a) {
                let parts = [t1.source[0], t2.source[0]];
                let deep1 = |p: V3| m1.is_inside_part(p, parts[0], depth);
                let deep2 = |p: V3| m2.is_inside_part(pos21.point(p), parts[1], depth);
                // What is farther away belongs to another place.
                let reach = 0.5 * OVERLAP_RADIUS;
                let mut ends =
                    piercings(t1.v, v2, n2, reach, &deep2).chain(piercings(v2, t1.v, t1.n, reach, &deep1));
                let Some(first) = ends.next() else { continue };
                let last = ends.last().unwrap_or(first);
                let new = || {
                    let size = m1.part_size(parts[0]).min(m2.part_size(parts[1]));
                    ((0.25 * size).clamp(0.5 * OVERLAP_RADIUS, OVERLAP_RADIUS), BTreeSet::new())
                };
                let (radius, cells) = found.entry(parts).or_insert_with(new);
                let size = *radius / OVERLAP_CELLS;
                let steps = (first.distance(last) / size).ceil().max(1.0);
                let points = (0..=steps as u32).map(|i| first.lerp(last, i as f32 / steps));
                cells.extend(points.map(|p| (p / size).round().as_ivec3().to_array()));
            }
        }
        true
    });
    let overlap = |(parts, (radius, cells)): ([u32; 2], (f32, BTreeSet<[i32; 3]>))| {
        let point = |cell: [i32; 3]| glam::IVec3::from(cell).as_vec3() * (radius / OVERLAP_CELLS);
        let points: Vec<V3> = cells.into_iter().map(point).collect();
        let others = points.iter().map(|p| pos21.point(*p)).collect();
        Overlap { parts, points: [points, others], radius }
    };
    found.into_iter().map(overlap).collect()
}

/// The largest displacement during the next step among the parts of the meshes that may meet, but at
/// least the given one.
pub fn travel(
    m1: &CollisionMesh,
    m2: &CollisionMesh,
    pos12: &Pose,
    motion1: &Motion,
    motion2: &Motion,
    mut most: f32,
) -> f32 {
    let next = Field::next(motion1, motion2);
    let rot = Mat3::from_quat(pos12.rotation);
    let abs = rot.abs();
    let is_slow = next.spread(V3::ONE).max_element() < 0.5;
    descend(m1, m2, &mut vec![], |a, b| {
        let center = rot * b.center + pos12.translation;
        let half = abs * b.half;
        let (shift, spread) = (next.at(center), next.spread(half));
        let reach = shift.abs() * 0.5 + spread + V3::splat(MARGIN);
        let d = center + shift * 0.5 - a.center;
        if (d.abs() - (a.half + half + reach)).max_element() > 0.0 {
            return false;
        }
        // The far ends of large triangles may move a lot, but they do not matter. A point that gets to the first box
        // cannot move by more than twice the largest displacement within that box unless the rotation is fast.
        let (mut lo, mut hi) = (center - half, center + half);
        if is_slow {
            let target = a.half + V3::splat(MARGIN);
            let largest = (next.at(a.center).abs() + next.spread(target)).max_element();
            let around = target + V3::splat(2.0 * largest);
            (lo, hi) = (lo.max(a.center - around), hi.min(a.center + around));
        }
        let bound = next.bound(((lo + hi) * 0.5, (hi - lo) * 0.5));
        if bound <= most || lo.cmpgt(hi).any() {
            return false;
        }
        if a.count > 0 && b.count > 0 {
            most = bound;
        }
        true
    });
    most
}

/// Visits the pairs of nodes of two hierarchies from the top down. `visit` tells whether the descendants of
/// the pair are of interest; it has to process the leaves on its own.
fn descend(
    m1: &CollisionMesh,
    m2: &CollisionMesh,
    stack: &mut Vec<(u32, u32)>,
    mut visit: impl FnMut(&Node, &Node) -> bool,
) {
    stack.clear();
    if !m1.is_empty() && !m2.is_empty() {
        stack.push((0, 0));
    }
    while let Some((i1, i2)) = stack.pop() {
        let (a, b) = (&m1.nodes[i1 as usize], &m2.nodes[i2 as usize]);
        if !visit(a, b) || (a.count > 0 && b.count > 0) {
            continue;
        }
        if b.count > 0 || (a.count == 0 && a.half.length_squared() > b.half.length_squared()) {
            stack.extend([(a.first, i2), (a.first + 1, i2)]);
        } else {
            stack.extend([(i1, b.first), (i1, b.first + 1)]);
        }
    }
}
