//! Recognition of flat, cylindrical, and conical faces in a mesh of triangles, which is what has been left of them after a
//! model was exported to a format that knows nothing but triangles.
//!
//! The vertices of such meshes are on the original surfaces, unlike the rest of the triangles. First, the triangles are
//! joined into flat facets. Then, the adjacent facets whose vertices are on a common cylinder or cone are found, and what
//! remains is either flat or some other smooth surface.

use crate::geom::{D3, find_root, join};
use crate::mesh::cross;
use glam::DMat3;
use std::collections::{BTreeMap, HashMap, HashSet};

/// Facets that make a larger angle than this with each other belong to different faces, rad. Regular polygons with up to
/// ten sides are not round. The contacts and the edges are treated in the same way, see `SMOOTH_ANGLE` and `CORNER_ANGLE`.
const MAX_STEP: f64 = 0.6;
/// Facets that make a smaller angle than this are parts of the same plane if their vertices agree, rad.
const FLAT_ANGLE: f64 = 0.02;
/// Fewest facets of a round face. They have to be parallel and of the same width unless there are many of them.
const MIN_FACETS: usize = 3;
const MANY_FACETS: usize = 12;
/// Number of adjacent facets that a cone is recognized from.
const PATCH: usize = 16;
/// Number of places where there is no cone, after which the rest of the surface is not checked.
const MAX_FAILURES: usize = 32;
/// Triangles of a ragged surface have an area less than this fraction of the total and make angles up to this, rad.
const RAGGED: f64 = 1.0e-3;
const RAGGED_BEND: f64 = 1.1;
/// Fewest facets of a face that is neither flat nor round. Otherwise, each of them is a flat face.
const MIN_PIECES: usize = 6;
/// Something whose facets are this many times larger than the adjacent ones is a separate face even if it is tangent to
/// them.
const DOMINANT: f64 = 6.0;
/// How many times longer the facets of a round face may be than the adjacent ones to be parts of the same surface that is
/// curved in two directions.
const MAX_RATIO: f64 = 3.0;
/// Same for the width of a flat face.
const DOMINANT_WIDTH: f64 = 3.0;

#[derive(Copy, Clone, Debug)]
pub enum Surface {
    /// The outward normal.
    Plane(D3),
    Round(Round),
    Other,
}

/// A cylinder, or a cone if its radius changes along the axis.
#[derive(Copy, Clone, Debug)]
pub struct Round {
    pub point: D3,
    pub axis: D3,
    /// At the point.
    pub radius: f64,
    /// How much the radius changes per unit of length.
    pub slope: f64,
    /// The normals point toward the axis.
    pub hole: bool,
}

#[derive(Clone, Debug)]
pub struct Face {
    pub surface: Surface,
    pub tris: Vec<u32>,
    /// Largest distance between the triangles and the curved surface that they approximate, mm.
    pub deviation: f64,
}

impl Surface {
    /// Outward normal at a point of the surface; nothing if it is not known.
    pub fn normal(&self, p: D3) -> Option<D3> {
        match self {
            Self::Plane(normal) => Some(*normal),
            // There is none at the apex of a cone.
            Self::Round(round) => (round.radius_at(p).abs() > 1.0e-4).then(|| round.normal(p)),
            Self::Other => None,
        }
    }
}

/// Triangles in the same plane.
struct Facet {
    normal: D3,
    offset: f64,
    area: f64,
    perimeter: f64,
    /// Mean of the vertices, and the distance to the farthest one.
    center: D3,
    size: f64,
    tris: Vec<u32>,
    verts: Vec<u32>,
    color: u32,
    /// Adjacent facets: the other one, the angle, which is negative if the edge is concave, and the ends of the edge.
    links: Vec<(u32, f64, [u32; 2])>,
}

/// Divides the triangles, whose vertices are shared, into faces. Triangles of different colors are never in the same face.
/// `noise` is the rounding error of the coordinates.
pub fn recognize(verts: &[D3], tris: &[[u32; 3]], colors: &[u32], noise: f64) -> Vec<Face> {
    let facets = find_facets(verts, tris, colors, 1.0e-4 + 4.0 * noise);
    let mut finder = Finder::new(verts, &facets, noise);
    for roughness in [1.0, 5.0] {
        finder.roughness = roughness;
        finder.find_cylinders();
        finder.find_others();
    }
    finder.add_doubtful();
    let Finder { faces, owner, .. } = finder;
    let faces = faces
        .into_iter()
        .filter(|(_, members)| !members.is_empty())
        .map(|(round, members)| (Surface::Round(round), members));
    let collect = |members: Vec<u32>| members.iter().flat_map(|&m| facets[m as usize].tris.clone()).collect();
    let all = faces.chain(other_faces(&facets, &owner));
    all.map(|(surface, members)| {
        let deviation = deviation(verts, &facets, &surface, &members);
        Face { surface, tris: collect(members), deviation }
    })
    .collect()
}

/// The facets are chords, and the angle between two of them is that of an arc of about the same length.
fn deviation(verts: &[D3], facets: &[Facet], surface: &Surface, members: &[u32]) -> f64 {
    let limit = match surface {
        Surface::Plane(_) => return 0.0,
        Surface::Round(round) => {
            members.iter().map(|&m| round.depth(facets[m as usize].center)).fold(0.0, f64::max)
        }
        // Maybe it is supposed to be angular.
        Surface::Other => 0.1,
    };
    let own: HashSet<u32> = members.iter().copied().collect();
    let mut largest = 0.0;
    for f in members.iter().map(|&m| &facets[m as usize]) {
        for &(_, angle, ends) in f.links.iter().filter(|l| own.contains(&l.0)) {
            let [p, q] = ends.map(|v| verts[v as usize]);
            let direction = (q - p).normalize_or_zero();
            let width = |v: &u32| (verts[*v as usize] - p).reject_from_normalized(direction).length();
            largest = f64::max(largest, f.verts.iter().map(width).fold(0.0, f64::max) * angle.abs() / 8.0);
        }
    }
    largest.min(limit)
}

fn is_smooth(angle: f64) -> bool {
    angle.abs() < MAX_STEP
}

/// Groups of the given facets that are connected with each other smoothly, from the nearest ones to the farthest.
fn smooth_regions(facets: &[Facet], is_included: impl Fn(u32) -> bool) -> Vec<Vec<u32>> {
    let mut is_known: Vec<bool> = (0..facets.len() as u32).map(|i| !is_included(i)).collect();
    let mut regions = vec![];
    for seed in 0..facets.len() as u32 {
        if std::mem::replace(&mut is_known[seed as usize], true) {
            continue;
        }
        let (mut region, mut k) = (vec![seed], 0);
        while k < region.len() {
            for &(next, ..) in facets[region[k] as usize].links.iter().filter(|l| is_smooth(l.1)) {
                if !std::mem::replace(&mut is_known[next as usize], true) {
                    region.push(next);
                }
            }
            k += 1;
        }
        regions.push(region);
    }
    regions
}

/// The pairs of triangles along every edge that belongs to two of them.
fn edges(tris: &[[u32; 3]]) -> BTreeMap<[u32; 2], [u32; 2]> {
    let mut all: HashMap<[u32; 2], Vec<u32>> = HashMap::with_capacity(tris.len() * 2);
    for (i, t) in tris.iter().enumerate() {
        for k in 0..3 {
            let (a, b) = (t[k], t[(k + 1) % 3]);
            all.entry([a.min(b), a.max(b)]).or_default().push(i as u32);
        }
    }
    all.into_iter().filter_map(|(e, t)| Some((e, <[u32; 2]>::try_from(t).ok()?))).collect()
}

fn find_facets(verts: &[D3], tris: &[[u32; 3]], colors: &[u32], tolerance: f64) -> Vec<Facet> {
    let edges = edges(tris);
    let mut neighbors: Vec<Vec<u32>> = vec![vec![]; tris.len()];
    for [a, b] in edges.values() {
        neighbors[*a as usize].push(*b);
        neighbors[*b as usize].push(*a);
    }
    let crosses: Vec<D3> = tris.iter().map(|t| cross(verts, *t)).collect();
    let mut order: Vec<u32> = (0..tris.len() as u32).collect();
    order.sort_by(|a, b| {
        crosses[*b as usize].length_squared().total_cmp(&crosses[*a as usize].length_squared())
    });
    // Height of the triangle over its longest side. The directions of the thin ones are not known.
    let height = |i: u32| {
        let p = tris[i as usize].map(|v| verts[v as usize]);
        let longest = (0..3).map(|k| p[k].distance(p[(k + 1) % 3])).fold(0.0, f64::max);
        crosses[i as usize].length() / longest.max(f64::MIN_POSITIVE)
    };
    let mut owner = vec![u32::MAX; tris.len()];
    let mut facets: Vec<Facet> = vec![];
    // The last facet that the triangle or the vertex has been considered for.
    let (mut seen, mut used) = (vec![u32::MAX; tris.len()], vec![u32::MAX; verts.len()]);
    let mut stamp = 0;
    for seed in order {
        if owner[seed as usize] != u32::MAX {
            continue;
        }
        let first = tris[seed as usize].map(|v| verts[v as usize]);
        let mut normal = crosses[seed as usize].normalize_or(D3::Z);
        let mut center = (first[0] + first[1] + first[2]) / 3.0;
        let (mut members, mut own) = (vec![seed], tris[seed as usize].to_vec());
        // The plane of one triangle is not known well enough to tell what is far from it.
        for _ in 0..8 {
            let count = members.len();
            (members, own) = (vec![seed], vec![]);
            let mut k = 0;
            while let Some(&t) = members.get(k) {
                for &v in &tris[t as usize] {
                    if std::mem::replace(&mut used[v as usize], stamp) != stamp {
                        own.push(v);
                    }
                }
                for &next in &neighbors[t as usize] {
                    let i = next as usize;
                    if owner[i] != u32::MAX || colors[i] != colors[seed as usize] {
                        continue;
                    }
                    if std::mem::replace(&mut seen[i], stamp) == stamp || next == seed {
                        continue;
                    }
                    let is_parallel = crosses[i].normalize_or_zero().dot(normal) > FLAT_ANGLE.cos();
                    let is_near =
                        tris[i].iter().all(|&v| normal.dot(verts[v as usize] - center).abs() < tolerance);
                    if is_near && (is_parallel || height(next) < 4.0 * tolerance) {
                        members.push(next);
                    }
                }
                k += 1;
            }
            stamp += 1;
            if members.len() == count {
                break;
            }
            let sum: D3 = members.iter().map(|&t| crosses[t as usize]).sum();
            normal = sum.normalize_or(normal);
            center = own.iter().map(|&v| verts[v as usize]).sum::<D3>() / own.len() as f64;
        }
        let id = facets.len() as u32;
        members.iter().for_each(|&t| owner[t as usize] = id);
        own.sort_unstable();
        let size = own.iter().map(|&v| verts[v as usize].distance(center)).fold(0.0, f64::max);
        facets.push(Facet {
            normal,
            offset: normal.dot(center),
            area: members.iter().map(|&t| crosses[t as usize]).sum::<D3>().length() / 2.0,
            perimeter: 0.0,
            center,
            size,
            tris: members,
            verts: own,
            color: colors[seed as usize],
            links: vec![],
        });
    }
    for (ends, [a, b]) in &edges {
        let [i, j] = [a, b].map(|t| owner[*t as usize]);
        if i == j {
            continue;
        }
        let [p, q] = ends.map(|v| verts[v as usize]);
        [i, j].iter().for_each(|k| facets[*k as usize].perimeter += p.distance(q));
        if facets[i as usize].color != facets[j as usize].color {
            continue;
        }
        let [f, g] = [i, j].map(|k| &facets[k as usize]);
        let angle = f.normal.cross(g.normal).length().atan2(f.normal.dot(g.normal));
        // Whether the other facet is above this one.
        let angle = if f.normal.dot(g.center) > f.offset { -angle } else { angle };
        for (from, to) in [(i, j), (j, i)] {
            facets[from as usize].links.push((to, angle, *ends));
        }
    }
    facets
}

impl Round {
    fn radius_at(&self, p: D3) -> f64 {
        self.radius + self.slope * (p - self.point).dot(self.axis)
    }

    /// Distance from the surface, which is positive outside.
    fn height(&self, p: D3) -> f64 {
        let across = (p - self.point).reject_from_normalized(self.axis).length();
        (across - self.radius_at(p)) / self.slope.hypot(1.0)
    }

    fn normal(&self, p: D3) -> D3 {
        let radial = (p - self.point).reject_from_normalized(self.axis).normalize_or_zero();
        let sign = if self.hole { -1.0 } else { 1.0 };
        (radial - self.axis * self.slope) * sign / self.slope.hypot(1.0)
    }

    /// Direction of the straight line on the surface that passes near the given point.
    fn generator(&self, p: D3) -> D3 {
        let across = (p - self.point).reject_from_normalized(self.axis);
        (self.axis * self.radius_at(p) + across * self.slope).normalize_or_zero()
    }

    /// How far the middle of the widest acceptable facet is from the surface.
    fn depth(&self, p: D3) -> f64 {
        self.radius_at(p).abs() * (1.0 - (MAX_STEP / 2.0).cos()) / self.slope.hypot(1.0)
    }

    /// Otherwise, it is almost flat.
    fn is_curved(&self) -> bool {
        // Even the largest coordinates are limited by this.
        self.radius < 1.0e5 && self.slope.abs() < 50.0
    }
}

struct Finder<'a> {
    verts: &'a [D3],
    facets: &'a [Facet],
    noise: f64,
    /// Some models are less accurate than the others. This is one for the best of them.
    roughness: f64,
    /// Round faces that have been found, and their indices for each of the facets.
    faces: Vec<(Round, Vec<u32>)>,
    owner: Vec<Option<usize>>,
    /// The ones that may be parts of something curved in two directions.
    doubtful: Vec<(Round, Vec<u32>)>,
    /// Facets that seemed to be on a round face, but they were not.
    tried: Vec<bool>,
}

/// What is beyond the ends of a round face.
struct Ends {
    /// Both of them are smooth.
    is_blended: bool,
    /// The adjacent facets of about the same size with smooth edges in between, and the lengths of these edges.
    similar: Vec<(u32, f64)>,
    /// Length of all of the edges at the ends.
    length: f64,
}

impl Ends {
    /// Whether it may continue there.
    fn is_similar(&self) -> bool {
        self.similar.iter().map(|(_, length)| length).sum::<f64>() > 0.3 * self.length
    }
}

/// A round face, or the facets that are not worth trying again if there is no surface.
type Found = Option<(Option<Round>, Vec<u32>)>;

impl<'a> Finder<'a> {
    fn new(verts: &'a [D3], facets: &'a [Facet], noise: f64) -> Self {
        let (owner, tried) = (vec![None; facets.len()], vec![false; facets.len()]);
        Self { verts, facets, noise, roughness: 1.0, faces: vec![], owner, doubtful: vec![], tried }
    }

    fn add(&mut self, found: Found) -> bool {
        let Some((shape, members)) = found else { return false };
        // The adjacent faces may not be known yet, so come back to it later if they matter.
        let is_sure = |shape: &Round| !self.ends(&members, shape).is_similar();
        let Some(shape) = shape.filter(is_sure) else {
            members.iter().for_each(|&m| self.tried[m as usize] = true);
            self.doubtful.extend(shape.map(|shape| (shape, members)));
            return false;
        };
        self.push(shape, members);
        true
    }

    fn push(&mut self, shape: Round, members: Vec<u32>) {
        members.iter().for_each(|&m| self.owner[m as usize] = Some(self.faces.len()));
        self.faces.push((shape, members));
    }

    fn is_free(&self, facet: u32) -> bool {
        self.owner[facet as usize].is_none()
    }

    /// Most of the cylinders are made of parallel strips, so two of them are enough to know where the others are.
    fn find_cylinders(&mut self) {
        let mut seeds: Vec<(u32, u32)> = vec![];
        for (i, f) in self.facets.iter().enumerate() {
            // A flat face with many round ones around it would be tried too many times.
            let is_similar = |l: &&(u32, f64, [u32; 2])| {
                let area = self.facets[l.0 as usize].area;
                area < DOMINANT * f.area && f.area < DOMINANT * area
            };
            let links = f.links.iter().filter(|l| i < l.0 as usize && is_smooth(l.1));
            seeds.extend(links.filter(is_similar).map(|l| (i as u32, l.0)));
        }
        self.tried.fill(false);
        // The larger facets are more accurate.
        let size = |(a, b): &(u32, u32)| self.facets[*a as usize].area.min(self.facets[*b as usize].area);
        seeds.sort_by(|a, b| size(b).total_cmp(&size(a)));
        for (a, b) in seeds {
            let is_tried = self.tried[a as usize] && self.tried[b as usize];
            if self.is_free(a) && self.is_free(b) && !is_tried {
                self.add(self.cylinder(a, b));
            }
        }
    }

    /// Looks for the other round faces at several places of every smooth surface.
    fn find_others(&mut self) {
        self.tried.fill(false);
        for region in smooth_regions(self.facets, |i| self.is_free(i)) {
            let mut order: Vec<u32> = (0..region.len() as u32).collect();
            order.sort_by_key(|k| k.reverse_bits());
            let mut failures = 0;
            for seed in order.into_iter().map(|k| region[k as usize]) {
                if self.is_free(seed) && !self.tried[seed as usize] && !self.add(self.cone(seed)) {
                    failures += 1;
                    if failures == MAX_FAILURES {
                        break;
                    }
                }
            }
        }
    }

    /// Facets that can be reached from the given ones, up to the given number of them.
    fn grow(&self, seeds: &[u32], limit: usize, accepts: impl Fn(u32) -> bool) -> Vec<u32> {
        let mut members = seeds.to_vec();
        let mut seen: HashSet<u32> = seeds.iter().copied().collect();
        let mut k = 0;
        while k < members.len() && members.len() < limit {
            for &(next, ..) in &self.facets[members[k] as usize].links {
                if self.is_free(next) && !seen.contains(&next) && accepts(next) {
                    seen.insert(next);
                    members.push(next);
                }
            }
            k += 1;
        }
        members
    }

    fn points(&self, facet: u32) -> impl Iterator<Item = D3> + Clone + '_ {
        self.facets[facet as usize].verts.iter().map(|&v| self.verts[v as usize])
    }

    fn tolerance(&self, radius: f64) -> f64 {
        (2.0e-4 + 2.0e-6 * radius) * self.roughness + 8.0 * self.noise
    }

    /// Whether a facet approximates the surface. `slack` tells how much less accurate the surface may be than after all
    /// of the facets have been found.
    fn is_on(&self, facet: u32, shape: &Round, slack: f64) -> bool {
        let f = &self.facets[facet as usize];
        let Facet { center, size, .. } = *f;
        let tolerance = self.tolerance(shape.radius_at(center).abs()) * slack;
        let depth = shape.depth(center) + tolerance;
        let heights = || self.points(facet).map(|p| shape.height(p));
        // The facets are chords, so nothing is outside.
        if shape.height(center) < -depth || heights().any(|h| h > tolerance || h < -depth) {
            return false;
        }
        let facing = shape.normal(center).dot(f.normal);
        let count = heights().filter(|h| *h > -tolerance).count();
        if count == f.verts.len() {
            // The narrow ones may be tilted a lot.
            let width = f.area / size.max(f64::MIN_POSITIVE);
            return facing > (MAX_STEP / 2.0 + 0.1).cos()
                || facing > 0.0 && width < 3.0 * tolerance.max(-shape.height(center));
        }
        // If the ends of the chord have been cut off by something, then it must at least go along the surface.
        let tilt = (0.003 + 4.0 * self.noise / size.max(f64::MIN_POSITIVE)).min(0.05) * slack;
        count > 0 && facing > 0.9 && f.normal.dot(shape.generator(center)).abs() < tilt
    }

    /// Improves the parameters such that the vertices are on the surface.
    fn fit(&self, members: &[u32], start: Round, is_cone: bool) -> Option<Round> {
        let mut verts: Vec<u32> =
            self.largest(members).iter().flat_map(|&m| &self.facets[m as usize].verts).copied().collect();
        verts.sort_unstable();
        verts.dedup();
        let stride = verts.len().div_ceil(500);
        let mut points: Vec<D3> = verts.into_iter().step_by(stride).map(|v| self.verts[v as usize]).collect();
        let mut shape = start;
        for _ in 0..4 {
            shape = fit_round(&points, shape, is_cone)?;
            // Some of the vertices may be in the middle of a chord.
            let tolerance = self.tolerance(shape.radius);
            let count = points.len();
            points.retain(|p| shape.height(*p) > -tolerance);
            if points.len() < 5 {
                return None;
            }
            if points.len() == count {
                break;
            }
        }
        Some(shape)
    }

    /// Finds the rest of a round face.
    fn extend(&self, seeds: &[u32], start: Round, is_cone: bool) -> Found {
        let f = &self.facets[seeds[0] as usize];
        let is_inward = start.normal(f.center).dot(f.normal) < 0.0;
        let start = Round { hole: start.hole != is_inward, ..start };
        let grow = |shape: &Round, slack: f64, limit: usize| {
            let is_valid = seeds.iter().all(|&m| self.is_on(m, shape, slack));
            is_valid.then(|| self.grow(seeds, limit, |f| self.is_on(f, shape, slack)))
        };
        let (mut shape, mut count) = (start, seeds.len());
        for _ in 0..24 {
            // The more is known, the more accurate this is.
            let members = grow(&shape, (128.0 / count as f64).clamp(1.0, 4.0), 2 * count + 8)?;
            shape = self.fit(&members, shape, is_cone)?;
            if !self.is_exact(&members, &shape) {
                return Some((None, members));
            }
            if std::mem::replace(&mut count, members.len()) == members.len() {
                break;
            }
        }
        let members = grow(&shape, 1.0, usize::MAX)?;
        let is_found = self.is_exact(&members, &shape)
            && self.is_round(&members, &shape)
            && !self.is_continued(&members, &shape)
            && shape.is_curved();
        Some((is_found.then_some(shape), members))
    }

    /// The facets without the tiny pieces of the adjacent faces that may be near the surface too.
    fn largest(&self, members: &[u32]) -> Vec<u32> {
        let area = |m: u32| self.facets[m as usize].area;
        let limit = 0.05 * members.iter().map(|&m| area(m)).fold(0.0, f64::max);
        members.iter().copied().filter(|&m| area(m) >= limit).collect()
    }

    /// If only a part of another surface is near this one, then its vertices are as far from it as they may be.
    fn is_exact(&self, members: &[u32], shape: &Round) -> bool {
        let tolerance = self.tolerance(shape.radius);
        let heights = self.largest(members).into_iter().flat_map(|m| self.points(m));
        let heights = heights.map(|p| shape.height(p).abs());
        let mut heights: Vec<f64> = heights.collect();
        let count = heights.len();
        // The others are in the middle of the chords.
        heights.retain(|h| *h < tolerance);
        let middle = heights.len() / 2;
        heights.len() > count / 2
            && *heights.select_nth_unstable_by(middle, f64::total_cmp).1 < 0.15 * tolerance + 1.5 * self.noise
    }

    /// Whether the facets beyond the straight sides gradually depart from the surface, so it is only an approximation of
    /// another one, such as an elliptical cylinder.
    fn is_continued(&self, members: &[u32], shape: &Round) -> bool {
        const SLACK: f64 = 8.0;
        let tolerance = SLACK * self.tolerance(shape.radius);
        let is_near =
            |f: u32| self.points(f).all(|p| shape.height(p).abs() < tolerance) && self.is_on(f, shape, SLACK);
        let mut seen: HashSet<u32> = members.iter().copied().collect();
        let mut all = members.to_vec();
        let mut k = 0;
        while let Some(&m) = all.get(k) {
            for &(next, _, ends) in &self.facets[m as usize].links {
                if self.is_side(ends, shape) && !seen.contains(&next) && is_near(next) {
                    seen.insert(next);
                    all.push(next);
                }
            }
            k += 1;
        }
        let area = |facets: &[u32]| facets.iter().map(|&f| self.facets[f as usize].area).sum::<f64>();
        area(&all) > area(members) * (1.125 + 4.0 / members.len() as f64)
    }

    /// Whether an edge goes along the surface rather than around it.
    fn is_side(&self, ends: [u32; 2], shape: &Round) -> bool {
        let [p, q] = ends.map(|v| self.verts[v as usize]);
        (q - p).angle_between(shape.generator((p + q) / 2.0)).sin().abs() < 0.5
    }

    /// Several flat faces may touch the same circle too, such as those of a symmetric ridge.
    fn is_round(&self, members: &[u32], shape: &Round) -> bool {
        let area = |m: u32| self.facets[m as usize].area;
        let members = self.largest(members);
        // The facets of a cone meet at its apex, and just a few of them are almost on a cylinder.
        let mut shared = self.facets[members[0] as usize].verts.clone();
        shared.retain(|v| members.iter().all(|&m| self.facets[m as usize].verts.contains(v)));
        if shape.slope == 0.0 && !shared.is_empty() {
            return false;
        }
        let own: HashSet<u32> = members.iter().copied().collect();
        let width = |m: u32| {
            let across = |p: D3| (p - shape.point).reject_from_normalized(shape.axis);
            // There is no direction at the apex.
            let points = || self.points(m).map(across).filter(|p| p.length() > 1.0e-3 * shape.radius);
            points().flat_map(|p| points().map(move |q| p.angle_between(q))).fold(0.0, f64::max)
        };
        // A flat face may be divided into many pieces by something else, but this does not make it round.
        let mut strips: Vec<u32> = vec![];
        for &m in &members {
            let normal = self.facets[m as usize].normal;
            if strips.len() < MANY_FACETS
                && strips.iter().all(|&s| self.facets[s as usize].normal.cross(normal).length() > 1.0e-3)
            {
                strips.push(m);
            }
        }
        let is_large = strips.len() >= MANY_FACETS;
        let mut widths: Vec<f64> =
            if is_large { &members } else { &strips }.iter().map(|&m| width(m)).collect();
        widths.sort_by(f64::total_cmp);
        let step = widths[widths.len() / 2];
        // None of them is an adjacent flat face.
        let is_uniform = widths[widths.len() - 1] < 3.0 * step;
        if is_large {
            return is_uniform && self.turn(&members, shape) > 0.1;
        }
        // The ones at the ends may have been cut off by something, and some may include tiny pieces of the adjacent faces.
        let error = 0.05 * step + 4.0 * self.noise / shape.radius;
        let equal = widths.iter().filter(|w| (**w - step).abs() < error).count();
        let is_uniform = is_uniform && strips.len() - equal <= (strips.len() / 3).max(2);
        // The most curved parts of an ellipse are like that too, but then the surface goes on in the same way.
        let sides = members.iter().flat_map(|&m| &self.facets[m as usize].links);
        let sides = sides.filter(|l| !own.contains(&l.0) && self.is_side(l.2, shape));
        let is_similar = |l: &&(u32, f64, [u32; 2])| {
            is_smooth(l.1) && l.1.abs() > 0.7 * step && area(l.0) < 3.0 * area(members[0])
        };
        let fewest = if sides.filter(is_similar).count() > 1 { 2 * MIN_FACETS } else { MIN_FACETS };
        is_uniform && equal >= fewest
    }

    /// Finds a cylinder given two of its facets.
    fn cylinder(&self, a: u32, b: u32) -> Found {
        let (f, g) = (&self.facets[a as usize], &self.facets[b as usize]);
        let &(.., ends) = f.links.iter().find(|l| l.0 == b)?;
        // They meet along a line that is parallel to the axis.
        let axis = (self.verts[ends[1] as usize] - self.verts[ends[0] as usize]).try_normalize()?;
        let across = f.normal.cross(g.normal).try_normalize()?;
        // At least one of them has another strip on the other side.
        let is_strip = |l: &&(u32, f64, [u32; 2])| {
            let [p, q] = l.2.map(|v| self.verts[v as usize]);
            l.0 != a
                && l.0 != b
                && is_smooth(l.1)
                && (q - p).cross(axis).length() < 0.02 * p.distance(q) + 4.0 * self.noise
        };
        if across.dot(axis).abs() < 0.999 || !f.links.iter().chain(&g.links).any(|l| is_strip(&l)) {
            return None;
        }
        self.extend(&[a, b], self.circle(&[a, b], axis)?, false)
    }

    /// Finds a cone or a cylinder that the given facet is on.
    fn cone(&self, seed: u32) -> Found {
        // The more compact the patch is, the better it defines the surface.
        let limit = DOMINANT * self.facets[seed as usize].area;
        let is_near = |l: &&(u32, f64, [u32; 2])| {
            is_smooth(l.1) && self.is_free(l.0) && self.facets[l.0 as usize].area < limit
        };
        let mut compact = vec![seed];
        let mut k = 0;
        while k < compact.len() && compact.len() < PATCH {
            for &(next, ..) in self.facets[compact[k] as usize].links.iter().filter(is_near) {
                if !compact.contains(&next) {
                    compact.push(next);
                }
            }
            k += 1;
        }
        let found = self.patch(&compact);
        if matches!(found, Some((Some(_), _))) {
            return found;
        }
        // However, it may include a part of another face. The smoothest edges are the least likely ones to be between them.
        let mut smooth = vec![seed];
        while smooth.len() < PATCH {
            let links = smooth.iter().flat_map(|&m| &self.facets[m as usize].links);
            let links = links.filter(is_near).filter(|l| !smooth.contains(&l.0));
            let Some(next) = links.min_by(|a, b| a.1.abs().total_cmp(&b.1.abs())) else { break };
            smooth.push(next.0);
        }
        self.patch(&smooth).or(found)
    }

    /// Finds a cone or a cylinder that a few adjacent facets are on.
    fn patch(&self, members: &[u32]) -> Found {
        let members = &self.largest(members)[..];
        if members.len() < MIN_FACETS {
            return None;
        }
        let facets = || members.iter().map(|&m| &self.facets[m as usize]);
        let product = |a: D3| DMat3::from_cols(a * a.x, a * a.y, a * a.z);
        let area: f64 = facets().map(|f| f.area).sum();
        let mean = facets().map(|f| f.normal * f.area).sum::<D3>() / area;
        let spread = facets().map(|f| product(f.normal - mean) * f.area).fold(DMat3::ZERO, |a, b| a + b);
        let axis = smallest_eigenvector(spread);
        // The apex of a cylinder is nowhere, and its facets may be tilted if the vertices at its ends are not aligned.
        if let Some(start) = self.circle(members, axis).and_then(|c| self.fit(members, c, false)) {
            let found = self.extend(members, start, false);
            if matches!(found, Some((Some(_), _))) {
                return found;
            }
        }
        // The planes of the facets pass near the apex, and their normals make about the same angle with the axis.
        let origin = self.points(members[0]).next()?;
        let matrix = facets().map(|f| product(f.normal) * f.area).fold(DMat3::ZERO, |a, b| a + b);
        let right = facets().map(|f| f.normal * f.area * (f.offset - f.normal.dot(origin))).sum::<D3>();
        let apex = origin + matrix.inverse() * right;
        let center = facets().map(|f| f.center).sum::<D3>() / members.len() as f64;
        let along = (center - apex).dot(axis);
        let radius = (center - apex).reject_from_normalized(axis).length();
        let start = Round { point: apex + axis * along, axis, radius, slope: radius / along, hole: false };
        if !apex.is_finite() || !start.slope.is_finite() {
            return None;
        }
        self.extend(members, self.fit(members, start, true)?, true)
    }

    /// Adds the round faces that continue smoothly beyond their ends with facets of about the same size unless they are
    /// parts of something that is curved in two directions. For example, the bands of a sphere or a torus are cones.
    fn add_doubtful(&mut self) {
        let mut doubtful = std::mem::take(&mut self.doubtful);
        doubtful.sort_by_key(|(_, members)| std::cmp::Reverse(members.len()));
        for (shape, members) in doubtful {
            if members.iter().all(|&m| self.is_free(m)) {
                self.push(shape, members);
            }
        }
        let ends: Vec<Ends> = self.faces.iter().map(|(shape, members)| self.ends(members, shape)).collect();
        let mut is_removed: Vec<bool> = ends.iter().map(|e| e.is_blended).collect();
        // If only one of the ends is like that, it depends on what is there.
        loop {
            let is_lost = |i: usize| {
                let is_face = |f: &u32| self.owner[*f as usize].is_some_and(|o| !is_removed[o]);
                let known: f64 = ends[i].similar.iter().filter(|(f, _)| is_face(f)).map(|(_, l)| l).sum();
                let all: f64 = ends[i].similar.iter().map(|(_, l)| l).sum();
                ends[i].is_similar() && known < 0.5 * all
            };
            let lost: Vec<usize> = (0..ends.len()).filter(|&i| !is_removed[i] && is_lost(i)).collect();
            if lost.is_empty() {
                break;
            }
            lost.into_iter().for_each(|i| is_removed[i] = true);
        }
        for owner in &mut self.owner {
            *owner = owner.filter(|o| !is_removed[*o]);
        }
        for ((_, members), is_removed) in self.faces.iter_mut().zip(is_removed) {
            if is_removed {
                members.clear();
            }
        }
    }

    fn ends(&self, members: &[u32], shape: &Round) -> Ends {
        let own: HashSet<u32> = members.iter().copied().collect();
        let center =
            members.iter().map(|&m| self.facets[m as usize].center).sum::<D3>() / members.len() as f64;
        let mut similar = vec![];
        // Everything, only what is smooth, and the difference between the convex and the concave edges for each of the ends.
        let (mut total, mut smooth, mut bend) = ([0.0; 2], [0.0; 2], [0.0; 2]);
        for m in self.largest(members) {
            for &(next, angle, ends) in self.facets[m as usize].links.iter().filter(|l| !own.contains(&l.0)) {
                let [p, q] = ends.map(|v| self.verts[v as usize]);
                let middle = (p + q) / 2.0;
                // It is tangent to whatever is adjacent to its straight sides.
                if self.is_side(ends, shape) {
                    continue;
                }
                let length = p.distance(q);
                let end = ((middle - center).dot(shape.axis) > 0.0) as usize;
                total[end] += length;
                if angle.abs() > MAX_STEP {
                    continue;
                }
                smooth[end] += length;
                bend[end] += length * angle.signum();
                let direction = (q - p).normalize_or_zero();
                let reach = |f: u32| {
                    self.points(f)
                        .map(|v| (v - p).reject_from_normalized(direction).length())
                        .fold(0.0, f64::max)
                };
                let area = |f: u32| self.facets[f as usize].area;
                if area(next) < DOMINANT * area(m) && reach(next) * MAX_RATIO > reach(m) {
                    similar.push((next, length));
                }
            }
        }
        let length = total[0] + total[1];
        let is_smooth = (0..2).all(|k| total[k] > 0.2 * length && smooth[k] > 0.6 * total[k]);
        // A cone between two cylinders is bent in different directions at its ends.
        let is_step = bend[0] * bend[1] < 0.0 && (0..2).all(|k| bend[k].abs() > 0.6 * smooth[k]);
        let ends = Ends { is_blended: false, similar, length };
        Ends { is_blended: is_smooth && !is_step && ends.is_similar(), ..ends }
    }

    /// The angle about the axis between the outermost vertices.
    fn turn(&self, members: &[u32], shape: &Round) -> f64 {
        let x = shape.axis.any_orthonormal_vector();
        let y = shape.axis.cross(x);
        let points = members.iter().flat_map(|&m| self.points(m)).map(|p| p - shape.point);
        let mut angles: Vec<f64> = points.map(|p| p.dot(y).atan2(p.dot(x))).collect();
        angles.sort_by(f64::total_cmp);
        let around = angles[0] + std::f64::consts::TAU - angles[angles.len() - 1];
        std::f64::consts::TAU - angles.windows(2).map(|w| w[1] - w[0]).fold(around, f64::max)
    }

    /// A cylinder with the given axis near the vertices of the facets.
    fn circle(&self, members: &[u32], axis: D3) -> Option<Round> {
        let origin = self.points(members[0]).next()?;
        let x = axis.any_orthonormal_vector();
        let y = axis.cross(x);
        let points = members.iter().flat_map(|&m| self.points(m)).map(|p| p - origin);
        let points: Vec<[f64; 2]> = points.map(|p| [p.dot(x), p.dot(y)]).collect();
        let (center, radius) = fit_circle(&points)?;
        Some(Round { point: origin + x * center[0] + y * center[1], axis, radius, slope: 0.0, hole: false })
    }
}

/// Moves and turns the surface closer to the points by the method of Gauss and Newton.
fn fit_round(points: &[D3], start: Round, is_cone: bool) -> Option<Round> {
    let center = points.iter().sum::<D3>() / points.len() as f64;
    let size =
        points.iter().map(|p| p.distance_squared(center)).sum::<f64>().sqrt() / (points.len() as f64).sqrt();
    let cost = |s: &Round| points.iter().map(|p| s.height(*p).powi(2)).sum::<f64>();
    // The parameters are less dependent on each other if the point is in the middle.
    let recenter = |s: Round| {
        let point = s.point + s.axis * (center - s.point).dot(s.axis);
        Round { point, radius: s.radius_at(point), ..s }
    };
    const MIN_DAMPING: f64 = 1.0e-13;
    let mut shape = recenter(start);
    let mut best = cost(&shape);
    let mut damping = 1.0e-10;
    for _ in 0..25 {
        let x = shape.axis.any_orthonormal_vector();
        let y = shape.axis.cross(x);
        // Everything is in the units of length: two shifts, two turns, the radius, and the slope.
        let mut system = [[0.0; 7]; 6];
        for p in points {
            let d = *p - shape.point;
            let along = d.dot(shape.axis);
            let across = d - shape.axis * along;
            let u = across.normalize_or_zero();
            let turn = |v: D3| -(along * u.dot(v) + shape.slope * across.dot(v)) / size;
            let slope = if is_cone { -along / size } else { 0.0 };
            let row = [-u.dot(x), -u.dot(y), turn(x), turn(y), -1.0, slope];
            let error = across.length() - shape.radius - shape.slope * along;
            for i in 0..6 {
                for j in 0..6 {
                    system[i][j] += row[i] * row[j];
                }
                system[i][6] -= row[i] * error;
            }
        }
        for (i, row) in system.iter_mut().enumerate() {
            row[i] += damping * points.len() as f64;
        }
        let change = solve(system)?;
        let next = recenter(Round {
            point: shape.point + x * change[0] + y * change[1],
            axis: (shape.axis + (x * change[2] + y * change[3]) / size).normalize_or(shape.axis),
            radius: shape.radius + change[4],
            slope: shape.slope + change[5] / size,
            hole: shape.hole,
        });
        let found = cost(&next);
        if found < best {
            let is_done = best - found < 1.0e-3 * best;
            (shape, best) = (next, found);
            damping = (damping * 0.1).max(MIN_DAMPING);
            // This is much less than any rounding errors.
            if is_done || best < 1.0e-16 * points.len() as f64 {
                break;
            }
        } else {
            damping *= 100.0;
            if damping > 1.0e3 {
                break;
            }
        }
    }
    (shape.radius > 0.0 && shape.point.is_finite()).then_some(shape)
}

/// Solves a system of linear equations; the last column is the right side.
fn solve<const N: usize, const M: usize>(mut a: [[f64; M]; N]) -> Option<[f64; N]> {
    for i in 0..N {
        let pivot = (i..N).max_by(|&p, &q| a[p][i].abs().total_cmp(&a[q][i].abs()))?;
        a.swap(i, pivot);
        if a[i][i].abs() < f64::MIN_POSITIVE {
            return None;
        }
        for k in 0..N {
            if k != i {
                let ratio = a[k][i] / a[i][i];
                for j in i..M {
                    a[k][j] -= ratio * a[i][j];
                }
            }
        }
    }
    Some(std::array::from_fn(|i| a[i][N] / a[i][i]))
}

/// Least squares of the difference of the squares, which is linear: the center and the radius.
fn fit_circle(points: &[[f64; 2]]) -> Option<([f64; 2], f64)> {
    let n = points.len() as f64;
    let mean = [0, 1].map(|k| points.iter().map(|p| p[k]).sum::<f64>() / n);
    let (mut xx, mut xy, mut yy, mut xz, mut yz, mut zz) = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
    for p in points {
        let (x, y) = (p[0] - mean[0], p[1] - mean[1]);
        let z = x * x + y * y;
        (xx, xy, yy, xz, yz, zz) = (xx + x * x, xy + x * y, yy + y * y, xz + x * z, yz + y * z, zz + z);
    }
    let determinant = xx * yy - xy * xy;
    if determinant <= 1.0e-12 * (xx + yy) * (xx + yy) {
        return None;
    }
    let x = (xz * yy - yz * xy) / determinant / 2.0;
    let y = (yz * xx - xz * xy) / determinant / 2.0;
    Some(([mean[0] + x, mean[1] + y], (zz / n + x * x + y * y).sqrt()))
}

/// Of a symmetric matrix, by the method of Jacobi.
fn smallest_eigenvector(m: DMat3) -> D3 {
    let mut a = m.to_cols_array_2d();
    let mut v = DMat3::IDENTITY.to_cols_array_2d();
    for _ in 0..16 {
        for (p, q) in [(0, 1), (0, 2), (1, 2)] {
            if a[p][q].abs() < 1.0e-300 {
                continue;
            }
            let theta = (a[q][q] - a[p][p]) / (2.0 * a[p][q]);
            let t = theta.signum() / (theta.abs() + (theta * theta + 1.0).sqrt());
            let c = 1.0 / (t * t + 1.0).sqrt();
            let s = t * c;
            for row in &mut a {
                (row[p], row[q]) = (c * row[p] - s * row[q], s * row[p] + c * row[q]);
            }
            for k in 0..3 {
                (a[p][k], a[q][k]) = (c * a[p][k] - s * a[q][k], s * a[p][k] + c * a[q][k]);
            }
            for row in &mut v {
                (row[p], row[q]) = (c * row[p] - s * row[q], s * row[p] + c * row[q]);
            }
        }
    }
    let k = (0..3).min_by(|&i, &j| a[i][i].total_cmp(&a[j][j])).unwrap();
    D3::new(v[0][k], v[1][k], v[2][k]).normalize_or(D3::Z)
}

/// Joins the facets that are neither on a cylinder nor on a cone if they make a smooth surface.
fn other_faces(facets: &[Facet], owner: &[Option<usize>]) -> Vec<(Surface, Vec<u32>)> {
    let bends = |i: usize| {
        let is_free = move |l: &&(u32, f64, [u32; 2])| owner[l.0 as usize].is_none() && l.1.abs() < MAX_STEP;
        facets[i].links.iter().filter(is_free).map(|l| l.0)
    };
    // Even a very long strip is narrow.
    let width = |i: usize| facets[i].area / facets[i].perimeter.max(f64::MIN_POSITIVE);
    // There may be a sliver next to any facet, so compare it with the whole of the surface too.
    let mut typical = vec![0.0; facets.len()];
    for region in smooth_regions(facets, |i| owner[i as usize].is_none()) {
        let mut widths: Vec<f64> = region.iter().map(|&i| width(i as usize)).collect();
        let middle = widths.len() / 2;
        let median = *widths.select_nth_unstable_by(middle, f64::total_cmp).1;
        region.iter().for_each(|&i| typical[i as usize] = median);
    }
    let is_flat = |i: usize| {
        let widths: Vec<f64> = bends(i).map(|j| width(j as usize)).collect();
        let limit = widths.iter().sum::<f64>() / widths.len().max(1) as f64;
        width(i) > DOMINANT_WIDTH * f64::max(limit, typical[i])
    };
    let flat: Vec<bool> = (0..facets.len()).map(is_flat).collect();
    let mut parent: Vec<u32> = (0..facets.len() as u32).collect();
    // The meshes of narrow fillets are ragged: some of their tiny triangles stick out.
    let total: f64 = facets.iter().map(|f| f.area).sum();
    let is_ragged = |i: usize| facets[i].tris.len() == 1 && facets[i].area < RAGGED * total;
    for i in (0..facets.len()).filter(|&i| owner[i].is_none()) {
        for &(j, angle, _) in facets[i].links.iter().filter(|l| owner[l.0 as usize].is_none()) {
            let pair = [i, j as usize];
            let is_smooth = is_smooth(angle) && !pair.iter().any(|&k| flat[k]);
            if is_smooth || angle.abs() < RAGGED_BEND && pair.iter().all(|&k| is_ragged(k)) {
                join(&mut parent, i as u32, j);
            }
        }
    }
    let mut groups: BTreeMap<u32, Vec<u32>> = BTreeMap::new();
    for i in (0..facets.len() as u32).filter(|&i| owner[i as usize].is_none()) {
        groups.entry(find_root(&mut parent, i)).or_default().push(i);
    }
    let plane = |i: u32| (Surface::Plane(facets[i as usize].normal), vec![i]);
    let faces = groups.into_values().flat_map(|group| {
        // The same plane may be divided into many pieces.
        let mut normals: Vec<D3> = vec![];
        for f in group.iter().map(|&i| &facets[i as usize]) {
            if normals.len() < MIN_PIECES && normals.iter().all(|n| n.cross(f.normal).length() > 1.0e-3) {
                normals.push(f.normal);
            }
        }
        if normals.len() >= MIN_PIECES {
            vec![(Surface::Other, group)]
        } else {
            group.into_iter().map(plane).collect()
        }
    });
    faces.collect()
}
