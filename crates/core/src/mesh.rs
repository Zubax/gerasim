//! Models that consist of nothing but triangles. They are divided into solids, whose faces are recognized, so that the
//! rest of the application does not see much difference between them and the ones made by the CAD kernel.

use crate::geom::{D3, WELD, find_root, join, weld};
use crate::step::{Color, Node};
use crate::surfaces::{Face, Surface, recognize};
use glam::{DMat4, DVec2};
use std::collections::{BTreeMap, HashMap, HashSet};

/// The holes are closed if their total area is less than this fraction of what is there. Otherwise, this is a surface
/// rather than a solid.
const MAX_OPENING: f64 = 0.1;
/// Volume of a solid relative to the area to the power of 1.5, below which there is nothing inside.
const MIN_VOLUME: f64 = 1.0e-7;
/// Anything smaller than this is debris left by the program that has made the model unless there is nothing larger, mm.
const DEBRIS: f64 = 0.05;
/// So are the surfaces whose area is less than this fraction of the total if there are any solids.
const STRAY: f64 = 1.0e-3;
/// Triangles whose height is less than this have no area, mm.
const FLAT: f64 = 1.0e-5;

/// Triangles as they are in the file, mm.
#[derive(Clone, Debug, Default)]
pub struct Triangles {
    pub verts: Vec<D3>,
    pub tris: Vec<[u32; 3]>,
    /// Color of every triangle as an index into those of the model, starting from one; zero if there is none.
    pub colors: Vec<u32>,
    /// Rounding error of the coordinates.
    pub noise: f64,
}

impl Triangles {
    pub(crate) fn add(&mut self, corners: [D3; 3]) {
        let first = self.verts.len() as u32;
        self.verts.extend(corners);
        self.tris.push([first, first + 1, first + 2]);
    }

    /// The largest coordinate.
    pub(crate) fn largest(&self) -> f64 {
        self.verts.iter().map(|v| v.abs().max_element()).fold(0.0, f64::max)
    }

    /// Finds out which vertices are the same. Returns them, and the triangles that are left with their colors; the first
    /// vertex of each has the smallest index.
    fn weld(&self) -> (Vec<D3>, Vec<([u32; 3], u32)>) {
        // The numbers may be rounded much more, but then the same ones are rounded in the same way.
        let tolerance = WELD.max(3.0 * stored_error(self.largest()));
        let (verts, remap) = weld(self.verts.iter().copied(), tolerance);
        let mut tris = vec![];
        for (i, t) in self.tris.iter().enumerate() {
            let mut t = t.map(|v| remap[v as usize]);
            if t[0] != t[1] && t[1] != t[2] && t[2] != t[0] {
                let first = (0..3).min_by_key(|&k| t[k]).unwrap();
                t.rotate_left(first);
                tris.push((t, self.colors.get(i).copied().unwrap_or(0)));
            }
        }
        (verts, tris)
    }

    /// Number of edges where something is missing.
    pub(crate) fn count_open(&self) -> usize {
        count_open(&self.weld().1)
    }

    pub(crate) fn area(&self) -> f64 {
        self.tris.iter().map(|t| cross(&self.verts, *t).length() / 2.0).sum()
    }

    /// Takes some of the triangles, which are given along with their colors, and the vertices that they need.
    pub(crate) fn select(verts: &[D3], noise: f64, tris: impl IntoIterator<Item = ([u32; 3], u32)>) -> Self {
        let mut out = Self { noise, ..Default::default() };
        let mut indices: HashMap<u32, u32> = HashMap::new();
        for (t, color) in tris {
            out.colors.push(color);
            out.tris.push(t.map(|v| {
                *indices.entry(v).or_insert_with(|| {
                    out.verts.push(verts[v as usize]);
                    out.verts.len() as u32 - 1
                })
            }));
        }
        out
    }
}

/// How exact the numbers in a text are.
#[derive(Copy, Clone, Debug)]
pub(crate) struct Precision {
    /// Most digits after the leading zeros.
    digits: usize,
    /// The largest weight of the last digit among the numbers that have this many digits. The other ones may be exact.
    unit: f64,
    /// Digits after the point if they are the same everywhere.
    fraction: Option<usize>,
    count: usize,
}

impl Precision {
    pub fn new() -> Self {
        Self { digits: 0, unit: 0.0, fraction: None, count: 0 }
    }

    pub fn parse(&mut self, text: &str) -> Option<f64> {
        let (mantissa, exponent) = text.split_once(['e', 'E']).unwrap_or((text, "0"));
        let fraction = mantissa.split_once('.').map_or(0, |(_, f)| f.len());
        let digits = mantissa.bytes().filter(u8::is_ascii_digit).skip_while(|c| *c == b'0').count();
        // The whole numbers are exact.
        if digits >= self.digits && fraction > 0 {
            let unit = 10.0_f64.powi(exponent.parse::<i32>().unwrap_or(0) - fraction as i32);
            self.unit = if digits > self.digits { unit } else { self.unit.max(unit) };
            self.digits = digits;
        }
        self.fraction = Some(fraction).filter(|f| self.count == 0 || self.fraction == Some(*f));
        self.count += 1;
        text.parse().ok()
    }

    /// Rounding error of the numbers up to the given one.
    pub fn error(&self, largest: f64) -> f64 {
        // If there are few digits, the numbers are probably exact, unless there are extra zeros in the other ones.
        let least = if self.unit < 2.0e-3 { 5 } else { 6 };
        let is_rounded = self.digits >= least || self.fraction.is_some_and(|f| f >= 2);
        let shown = if is_rounded { self.unit / 2.0 } else { 0.0 };
        shown.max(stored_error(largest))
    }
}

/// Rounding error of the numbers up to the given one if they have been stored with a single precision.
pub(crate) fn stored_error(largest: f64) -> f64 {
    largest * f32::EPSILON as f64 / 2.0
}

/// The vertices are not shared between the faces.
#[derive(Clone, Debug, Default)]
pub struct Mesh {
    pub positions: Vec<f32>,
    pub normals: Vec<f32>,
    pub indices: Vec<u32>,
    /// Index of the first triangle of each face, followed by the total number of triangles.
    pub face_starts: Vec<u32>,
}

/// A solid, or a surface that does not enclose any volume.
#[derive(Clone, Debug)]
pub struct Item {
    pub closed: bool,
    /// They are here until the faces are recognized.
    pub triangles: Triangles,
    /// The rest is not known until then.
    pub mesh: Mesh,
    /// Faces that are neither flat nor round.
    pub irregular: Vec<u32>,
    pub face_colors: Vec<(u32, Color)>,
    /// Largest distance between the triangles and the curved surfaces that they approximate, mm.
    pub deviation: f64,
}

#[derive(Clone, Debug)]
pub struct Model {
    pub nodes: Vec<Node>,
    pub items: Vec<Item>,
    /// Bounding box, mm.
    pub lo: D3,
    pub hi: D3,
    pub palette: Vec<Color>,
    /// Number of shapes that are supposed to be subtracted from the others, which are not there.
    pub num_negative: u32,
}

impl Model {
    pub fn new(palette: Vec<Color>) -> Self {
        let (lo, hi) = (D3::INFINITY, D3::NEG_INFINITY);
        Self { nodes: vec![], items: vec![], lo, hi, palette, num_negative: 0 }
    }

    pub fn add_node(&mut self, name: String, parent: Option<u32>, placement: DMat4, items: Vec<u32>) -> u32 {
        for v in items.iter().flat_map(|&i| &self.items[i as usize].triangles.verts) {
            let p = placement.transform_point3(*v);
            (self.lo, self.hi) = (self.lo.min(p), self.hi.max(p));
        }
        let (colors, face_colors, copy, occurrence) = (vec![], vec![], false, None);
        self.nodes.push(Node { name, parent, placement, items, colors, face_colors, copy, occurrence });
        self.nodes.len() as u32 - 1
    }

    /// Divides the triangles into solids; returns their indices.
    pub fn add_items(&mut self, triangles: &Triangles) -> Vec<u32> {
        let first = self.items.len() as u32;
        self.items.extend(divide(triangles).into_iter().map(|(t, closed)| Item::new(t, closed)));
        (first..self.items.len() as u32).collect()
    }

    /// Finds the faces. This takes much longer than everything else.
    pub fn recognize(&mut self) {
        self.items.iter_mut().for_each(|i| i.recognize(&self.palette));
    }
}

impl Item {
    fn new(triangles: Triangles, closed: bool) -> Self {
        Self {
            closed,
            triangles,
            mesh: Mesh::default(),
            irregular: vec![],
            face_colors: vec![],
            deviation: 0.0,
        }
    }

    fn recognize(&mut self, palette: &[Color]) {
        let Triangles { verts, tris, colors, noise } = std::mem::take(&mut self.triangles);
        let faces = recognize(&verts, &tris, &colors, noise);
        let color = |face: &Face| palette.get((colors[face.tris[0] as usize] as usize).wrapping_sub(1));
        self.face_colors = (0..).zip(&faces).filter_map(|(i, f)| Some((i, *color(f)?))).collect();
        let is_irregular = |(_, f): &(u32, &Face)| matches!(f.surface, Surface::Other);
        self.irregular = (0..).zip(&faces).filter(is_irregular).map(|(i, _)| i).collect();
        self.deviation = faces.iter().map(|f| f.deviation).fold(0.0, f64::max);
        self.mesh = Mesh::new(&verts, &tris, &faces);
    }
}

/// The normal has the length of twice the area.
pub(crate) fn cross(verts: &[D3], t: [u32; 3]) -> D3 {
    let [a, b, c] = t.map(|i| verts[i as usize]);
    (b - a).cross(c - a)
}

impl Mesh {
    fn new(verts: &[D3], tris: &[[u32; 3]], faces: &[Face]) -> Self {
        let mut mesh = Self { face_starts: vec![0], ..Default::default() };
        for face in faces {
            let mut sums: BTreeMap<u32, D3> = BTreeMap::new();
            for &t in &face.tris {
                let t = tris[t as usize];
                t.iter().for_each(|&v| *sums.entry(v).or_default() += cross(verts, t));
            }
            let first = mesh.positions.len() as u32 / 3;
            let mut indices: HashMap<u32, u32> = HashMap::with_capacity(sums.len());
            for (i, (&v, sum)) in (first..).zip(&sums) {
                let p = verts[v as usize];
                let normal = face.surface.normal(p).unwrap_or_else(|| sum.normalize_or(D3::Z));
                mesh.positions.extend(p.as_vec3().to_array());
                mesh.normals.extend(normal.as_vec3().to_array());
                indices.insert(v, i);
            }
            mesh.indices.extend(face.tris.iter().flat_map(|&t| tris[t as usize]).map(|v| indices[&v]));
            mesh.face_starts.push(mesh.indices.len() as u32 / 3);
        }
        mesh
    }
}

/// One of the sides of a triangle: its ends in the ascending order, the triangle, and whether it goes from the first
/// end to the second one.
type Side = ([u32; 2], u32, bool);

/// Finds which of the triangles that meet at an edge continue each other. If there are more than two, these are several
/// solids that touch each other, and every pair has the inside of one of them in between.
fn pair(verts: &[D3], tris: &[[u32; 3]], sides: &[Side]) -> Vec<[Side; 2]> {
    if let &[a, b] = sides {
        return vec![[a, b]];
    }
    let ([a, b], ..) = sides[0];
    let (origin, axis) = (verts[a as usize], (verts[b as usize] - verts[a as usize]).normalize_or(D3::Z));
    let direction = |t: u32| {
        let far = tris[t as usize].into_iter().find(|&v| v != a && v != b).unwrap_or(a);
        (verts[far as usize] - origin).reject_from_normalized(axis).normalize_or_zero()
    };
    const SAME: f64 = 1.0e-3;
    let x = direction(sides[0].1);
    let y = axis.cross(x);
    let angle = |t: u32| {
        let d = direction(t);
        (d.dot(y).atan2(d.dot(x)) + 10.0 * SAME).rem_euclid(std::f64::consts::TAU)
    };
    let mut around: Vec<(f64, Side)> = sides.iter().map(|&s| (angle(s.1), s)).collect();
    around.sort_by(|p, q| p.0.total_cmp(&q.0));
    // The inside is before the triangles that go forward and after the others. If they coincide, one solid ends there, and
    // then another one starts.
    for group in around.chunk_by_mut(|p, q| q.0 - p.0 < SAME) {
        group.sort_by_key(|(_, (_, _, forward))| !forward);
    }
    let mut pairs = vec![];
    let mut used = vec![false; around.len()];
    let mut starts: Vec<usize> = vec![];
    for i in (0..around.len()).chain(0..around.len()) {
        let side = around[i].1;
        if used[i] {
            continue;
        }
        if !side.2 {
            if !starts.contains(&i) {
                starts.push(i);
            }
        } else if let Some(start) = starts.pop() {
            (used[i], used[start]) = (true, true);
            pairs.push([around[start].1, side]);
        }
    }
    pairs
}

/// A connected surface.
struct Shell {
    tris: Vec<[u32; 3]>,
    colors: Vec<u32>,
    closed: bool,
    volume: f64,
    lo: D3,
    hi: D3,
}

/// Divides the triangles into solids; the second value tells whether it is closed.
pub(crate) fn divide(all: &Triangles) -> Vec<(Triangles, bool)> {
    let (verts, mut tris) = all.weld();
    remove_repeated(&mut tris, verts.len());
    let (tris, colors): (Vec<[u32; 3]>, Vec<u32>) = tris.into_iter().unzip();
    let mut shells = find_shells(&verts, &tris, &colors, all.noise);
    let area = |s: &Shell| s.tris.iter().map(|t| cross(&verts, *t).length() / 2.0).sum::<f64>();
    let total: f64 = shells.iter().map(area).sum();
    let limit = if shells.iter().any(|s| s.closed) { STRAY * total } else { 0.0 };
    shells.retain(|s| {
        let area = area(s);
        if s.closed { s.volume.abs() > MIN_VOLUME * area.powf(1.5) } else { area > limit }
    });
    if shells.iter().any(|s| s.lo.distance(s.hi) > DEBRIS) {
        shells.retain(|s| s.lo.distance(s.hi) > DEBRIS);
    }

    let hosts = find_hosts(&verts, &shells);
    for (shell, host) in shells.iter_mut().zip(&hosts) {
        // The cavities are inside out.
        if shell.closed && (shell.volume > 0.0) == host.is_some() {
            shell.tris.iter_mut().for_each(|t| t.swap(1, 2));
        }
    }
    let mut solids = vec![];
    for (i, shell) in shells.iter().enumerate().filter(|(i, _)| hosts[*i].is_none()) {
        let cavities = shells.iter().zip(&hosts).filter(|(_, h)| **h == Some(i)).map(|(s, _)| s);
        let parts = std::iter::once(shell).chain(cavities);
        let tris = parts.flat_map(|p| p.tris.iter().copied().zip(p.colors.iter().copied()));
        solids.push((Triangles::select(&verts, all.noise, tris), shell.closed));
    }
    solids
}

/// Some files have some of the solids or the faces twice, but others have no holes only because of this. This is decided for
/// each of the connected pieces.
fn remove_repeated(tris: &mut Vec<([u32; 3], u32)>, num_verts: usize) {
    let mut known = HashSet::with_capacity(tris.len());
    let is_new: Vec<bool> = tris.iter().map(|(t, _)| known.insert(*t)).collect();
    if known.len() == tris.len() {
        return;
    }
    let mut parent: Vec<u32> = (0..num_verts as u32).collect();
    for ([a, b, c], _) in &*tris {
        join(&mut parent, *a, *b);
        join(&mut parent, *a, *c);
    }
    // How many more times every edge is passed in one direction than in the other: by all of them, and by the unique ones.
    let mut balance: HashMap<[u32; 2], [i32; 2]> = HashMap::with_capacity(tris.len() * 2);
    for ((t, _), is_new) in tris.iter().zip(&is_new) {
        for (edge, sign) in directed_edges(*t) {
            let [all, unique] = balance.entry(edge).or_default();
            *all += sign;
            *unique += if *is_new { sign } else { 0 };
        }
    }
    let mut num_open: HashMap<u32, [usize; 2]> = HashMap::new();
    for ([a, _], balance) in balance {
        let counts = num_open.entry(find_root(&mut parent, a)).or_default();
        (0..2).for_each(|k| counts[k] += (balance[k] != 0) as usize);
    }
    let mut is_new = is_new.into_iter();
    tris.retain(|(t, _)| {
        let [all, unique] = num_open[&find_root(&mut parent, t[0])];
        is_new.next() == Some(true) || all < unique
    });
}

/// The edges with their ends in the ascending order, and whether they are passed in this direction or in the opposite one.
fn directed_edges([a, b, c]: [u32; 3]) -> [([u32; 2], i32); 3] {
    [(a, b), (b, c), (c, a)].map(|(p, q)| ([p.min(q), p.max(q)], if p < q { 1 } else { -1 }))
}

/// Number of edges that are not passed the same number of times in both directions.
fn count_open(tris: &[([u32; 3], u32)]) -> usize {
    let mut balance: HashMap<[u32; 2], i32> = HashMap::with_capacity(tris.len() * 2);
    for (edge, sign) in tris.iter().flat_map(|(t, _)| directed_edges(*t)) {
        *balance.entry(edge).or_default() += sign;
    }
    balance.values().filter(|n| **n != 0).count()
}

/// The solids that the cavities are in. They are oriented differently, but it is not known which way is right.
fn find_hosts(verts: &[D3], shells: &[Shell]) -> Vec<Option<usize>> {
    let mut order: Vec<usize> = (0..shells.len()).filter(|&i| shells[i].closed).collect();
    order.sort_by(|&i, &j| shells[j].volume.abs().total_cmp(&shells[i].volume.abs()));
    let mut hosts = vec![None; shells.len()];
    for (k, &i) in order.iter().enumerate() {
        let shell = &shells[i];
        let is_around = |s: &Shell| {
            let is_larger = s.lo.cmple(shell.lo).all() && s.hi.cmpge(shell.hi).all();
            is_larger && contains(verts, &s.tris, verts[shell.tris[0][0] as usize])
        };
        // There may be another solid in a cavity.
        let nearest = order[..k].iter().rev().find(|&&j| is_around(&shells[j]));
        let is_cavity = |j: &&usize| hosts[**j].is_none() && shells[**j].volume * shell.volume < 0.0;
        hosts[i] = nearest.filter(is_cavity).copied();
    }
    hosts
}

/// Whether the point is inside of a closed surface.
fn contains(verts: &[D3], tris: &[[u32; 3]], point: D3) -> bool {
    // It is unlikely to hit any edges.
    let direction = D3::new(0.36, 0.48, 0.8).rotate_axis(D3::Y, 0.1234);
    let is_hit = |t: &&[u32; 3]| {
        let [a, b, c] = t.map(|v| verts[v as usize] - point);
        let sides = [a.cross(b), b.cross(c), c.cross(a)].map(|n| n.dot(direction) > 0.0);
        let normal = (b - a).cross(c - a);
        sides[0] == sides[1] && sides[1] == sides[2] && a.dot(normal) / direction.dot(normal) > 0.0
    };
    tris.iter().filter(is_hit).count() % 2 == 1
}

fn find_shells(verts: &[D3], tris: &[[u32; 3]], colors: &[u32], noise: f64) -> Vec<Shell> {
    let mut sides: Vec<Side> = Vec::with_capacity(tris.len() * 3);
    for (i, t) in tris.iter().enumerate() {
        for k in 0..3 {
            let (a, b) = (t[k], t[(k + 1) % 3]);
            sides.push(([a.min(b), a.max(b)], i as u32, a < b));
        }
    }
    sides.sort_unstable();
    // The adjacent triangles, and whether they have the opposite orientation.
    let mut neighbors: Vec<Vec<(u32, bool)>> = vec![vec![]; tris.len()];
    let mut open: Vec<Vec<Side>> = vec![vec![]; tris.len()];
    for group in sides.chunk_by(|p, q| p.0 == q.0) {
        let pairs = if group.len() > 1 { pair(verts, tris, group) } else { vec![] };
        for [(_, t, forward), (_, u, other)] in &pairs {
            neighbors[*t as usize].push((*u, forward == other));
            neighbors[*u as usize].push((*t, forward == other));
        }
        for side in group.iter().filter(|s| !pairs.as_flattened().contains(s)) {
            open[side.1 as usize].push(*side);
        }
    }
    let mut shells = vec![];
    let mut is_known = vec![false; tris.len()];
    for seed in 0..tris.len() {
        if is_known[seed] {
            continue;
        }
        is_known[seed] = true;
        let (mut members, mut k) = (vec![(seed as u32, false)], 0);
        while let Some(&(t, flipped)) = members.get(k) {
            for &(next, is_opposite) in &neighbors[t as usize] {
                if !std::mem::replace(&mut is_known[next as usize], true) {
                    members.push((next, flipped != is_opposite));
                }
            }
            k += 1;
        }
        // Most of them are right.
        let area = |&(t, _): &(u32, bool)| cross(verts, tris[t as usize]).length();
        let total: f64 = members.iter().map(area).sum();
        let flipped: f64 = members.iter().filter(|m| m.1).map(area).sum();
        if flipped > total / 2.0 {
            members.iter_mut().for_each(|m| m.1 = !m.1);
        }
        members.sort_unstable();
        // The open sides from their ends to their starts, which is how the missing triangles go.
        let mut holes: Vec<([u32; 2], u32)> = vec![];
        let mut shell = Shell {
            tris: vec![],
            colors: vec![],
            closed: true,
            volume: 0.0,
            lo: D3::INFINITY,
            hi: D3::NEG_INFINITY,
        };
        for (t, flipped) in members {
            let [a, b, c] = tris[t as usize];
            shell.tris.push(if flipped { [a, c, b] } else { [a, b, c] });
            shell.colors.push(colors[t as usize]);
            for &([a, b], _, forward) in &open[t as usize] {
                holes.push((if forward == flipped { [a, b] } else { [b, a] }, colors[t as usize]));
            }
        }
        shell.close(verts, holes);
        shell.remove_flat(verts, FLAT + noise);
        let origin = verts[shell.tris[0][0] as usize];
        for t in &shell.tris {
            let [a, b, c] = t.map(|v| verts[v as usize]);
            shell.volume += (a - origin).dot((b - origin).cross(c - origin)) / 6.0;
            (shell.lo, shell.hi) = (shell.lo.min(a).min(b).min(c), shell.hi.max(a).max(b).max(c));
        }
        if !shell.closed {
            shell.volume = 0.0;
        }
        shells.push(shell);
    }
    shells
}

impl Shell {
    /// Closes the holes unless they are too large. Many programs leave a few of them.
    fn close(&mut self, verts: &[D3], mut sides: Vec<([u32; 2], u32)>) {
        let mut holes: Vec<(Hole, u32)> = vec![];
        while let Some(([start, mut end], color)) = sides.pop() {
            let mut border = vec![start];
            while end != start {
                border.push(end);
                // If the mesh is damaged there, the rest of the border is not known, so assume that it is straight.
                let Some(i) = sides.iter().rposition(|([a, _], _)| *a == end) else { break };
                end = sides.swap_remove(i).0[1];
            }
            holes.push((Hole::new(verts, border), color));
        }
        let area: f64 = self.tris.iter().map(|t| cross(verts, *t).length() / 2.0).sum();
        let missing: f64 = holes.iter().map(|(h, _)| h.area(verts)).sum();
        // If one of them is in another one, then it is not clear what is missing unless they are negligible.
        let visible: Vec<&Hole> =
            holes.iter().map(|(h, _)| h).filter(|h| h.area(verts) > STRAY * area).collect();
        let is_nested = visible.iter().any(|h| visible.iter().any(|other| h.surrounds(verts, other)));
        self.closed = missing < MAX_OPENING * area && !is_nested;
        if self.closed {
            for (hole, color) in holes {
                let patch = hole.fill(verts);
                self.colors.extend(patch.iter().map(|_| color));
                self.tris.extend(patch);
            }
        }
    }
}

/// The longest side of a triangle, along with the opposite vertex, unless it is higher than the given limit.
fn flat_side(verts: &[D3], t: [u32; 3], limit: f64) -> Option<[u32; 3]> {
    let side = |k: usize| [t[k], t[(k + 1) % 3], t[(k + 2) % 3]];
    let length = |[a, b, _]: [u32; 3]| verts[a as usize].distance(verts[b as usize]);
    let longest = (0..3).map(side).max_by(|p, q| length(*p).total_cmp(&length(*q)))?;
    (cross(verts, t).length() < limit * length(longest)).then_some(longest)
}

impl Shell {
    /// Gets rid of the triangles that have no area, which are there because a vertex is on a side of another triangle. If
    /// they are left, nothing knows that the triangles on both sides of them are adjacent. So the other triangle is
    /// divided instead.
    fn remove_flat(&mut self, verts: &[D3], limit: f64) {
        let is_flat = |t: &[u32; 3]| flat_side(verts, *t, limit).is_some();
        let mut queue: Vec<u32> = (0..).zip(&self.tris).filter(|(_, t)| is_flat(t)).map(|(i, _)| i).collect();
        if queue.is_empty() {
            return;
        }
        let sides = |[a, b, c]: [u32; 3]| [(a, b), (b, c), (c, a)];
        let mut owners: HashMap<(u32, u32), u32> = HashMap::with_capacity(self.tris.len() * 3);
        for (i, t) in (0..).zip(&self.tris) {
            owners.extend(sides(*t).map(|s| (s, i)));
        }
        // It may take several steps if many vertices are on the same line, but there is no guarantee that it ends.
        for _ in 0..20 * queue.len() {
            let Some(i) = queue.pop() else { break };
            let Some([a, b, c]) = flat_side(verts, self.tris[i as usize], limit) else { continue };
            let Some(&other) = owners.get(&(b, a)) else { continue };
            let Some(&d) = self.tris[other as usize].iter().find(|v| **v != a && **v != b) else { continue };
            // The edge between them is replaced with the one between the opposite vertices.
            if c == d || owners.contains_key(&(c, d)) || owners.contains_key(&(d, c)) {
                continue;
            }
            owners.remove(&(a, b));
            owners.remove(&(b, a));
            for (index, t) in [(i, [c, a, d]), (other, [d, b, c])] {
                self.tris[index as usize] = t;
                self.colors[index as usize] = self.colors[other as usize];
                owners.extend(sides(t).map(|s| (s, index)));
                if is_flat(&t) {
                    queue.insert(0, index);
                }
            }
        }
    }
}

/// A closed line that something is missing inside of.
struct Hole {
    border: Vec<u32>,
    /// Its length is twice the area.
    normal: D3,
}

impl Hole {
    fn new(verts: &[D3], border: Vec<u32>) -> Self {
        let normal = border.windows(2).map(|w| cross(verts, [border[0], w[0], w[1]])).sum();
        Self { border, normal }
    }

    /// The border may be far from flat, such as that of a cylinder that is not there completely.
    fn area(&self, verts: &[D3]) -> f64 {
        let n = self.border.len();
        let point = |i: usize| verts[self.border[i % n] as usize];
        let center = (0..n).map(point).sum::<D3>() / n as f64;
        (0..n).map(|i| (point(i) - center).cross(point(i + 1) - center).length() / 2.0).sum()
    }

    /// Projects the points onto the plane of the hole.
    fn project(&self, p: D3) -> DVec2 {
        let (x, y) = self.normal.normalize_or(D3::Z).any_orthonormal_pair();
        DVec2::new(p.dot(x), p.dot(y))
    }

    fn surrounds(&self, verts: &[D3], other: &Self) -> bool {
        let [origin, point] = [self, other].map(|h| verts[h.border[0] as usize]);
        let size = self.normal.length().sqrt();
        let is_near = (point - origin).dot(self.normal.normalize_or_zero()).abs() < 0.1 * size;
        if self.border[0] == other.border[0] || self.normal.dot(other.normal) >= 0.0 || !is_near {
            return false;
        }
        let point = self.project(point);
        let border: Vec<DVec2> =
            self.border.iter().map(|&v| self.project(verts[v as usize]) - point).collect();
        // Count the sides that are to the right of the point.
        let crosses = |i: usize| {
            let (p, q) = (border[i], border[(i + 1) % border.len()]);
            (p.y > 0.0) != (q.y > 0.0) && p.x - p.y * (q.x - p.x) / (q.y - p.y) > 0.0
        };
        (0..border.len()).filter(|&i| crosses(i)).count() % 2 == 1
    }

    /// Cuts off the corners one by one, starting from the sharpest ones.
    fn fill(&self, verts: &[D3]) -> Vec<[u32; 3]> {
        let mut rest: Vec<(u32, DVec2)> =
            self.border.iter().map(|&v| (v, self.project(verts[v as usize]))).collect();
        let mut out = vec![];
        while rest.len() >= 3 {
            let n = rest.len();
            let corner = |i: usize| [(i + n - 1) % n, i, (i + 1) % n].map(|k| rest[k].1);
            let sharpness = |i: usize| {
                let [a, b, c] = corner(i);
                let (u, v) = (b - a, c - b);
                u.perp_dot(v).atan2(u.dot(v))
            };
            let is_free = |i: usize| {
                let [a, b, c] = corner(i);
                let is_inside = |p: DVec2| {
                    p != a
                        && p != b
                        && p != c
                        && [(a, b), (b, c), (c, a)]
                            .iter()
                            .all(|(p1, p2)| (*p2 - *p1).perp_dot(p - *p1) >= 0.0)
                };
                !rest.iter().any(|(_, p)| is_inside(*p))
            };
            let mut order: Vec<(f64, usize)> = (0..n).map(|i| (sharpness(i), i)).collect();
            order.sort_by(|p, q| q.0.total_cmp(&p.0));
            // The border may cross itself, and then nothing is right.
            let i = order.iter().find(|(s, i)| *s > 0.0 && is_free(*i)).unwrap_or(&order[0]).1;
            out.push([(i + n - 1) % n, i, (i + 1) % n].map(|k| rest[k].0));
            rest.remove(i);
        }
        out
    }
}
