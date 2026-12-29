//! Models that consist of nothing but triangles. They are divided into solids, whose faces are recognized, so that the
//! rest of the application does not see much difference between them and the ones made by the CAD kernel.

use crate::geom::D3;
use crate::step::{Color, Node};
use crate::surfaces::{Face, Surface, recognize};
use glam::{DMat4, DVec2};
use std::collections::{BTreeMap, HashMap};

/// Vertices closer than this are the same, mm.
const WELD: f64 = 1.0e-4;
/// The holes are closed if their total area is less than this fraction of what is there. Otherwise, this is a surface
/// rather than a solid.
const MAX_OPENING: f64 = 0.1;
/// Volume of a solid relative to the area to the power of 1.5, below which there is nothing inside.
const MIN_VOLUME: f64 = 1.0e-7;
/// Anything smaller than this is debris left by the program that has made the model unless there is nothing larger, mm.
const DEBRIS: f64 = 0.05;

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
    pub mesh: Mesh,
    pub surfaces: Vec<Surface>,
    pub face_colors: Vec<(u32, Color)>,
    pub lo: D3,
    pub hi: D3,
    /// Largest distance between the triangles and the round faces that they approximate, mm.
    pub deviation: f64,
}

#[derive(Clone, Debug, Default)]
pub struct Model {
    pub nodes: Vec<Node>,
    pub items: Vec<Item>,
    /// Number of shapes that are supposed to be subtracted from the others, which are not there.
    pub num_negative: u32,
}

impl Model {
    pub fn add_node(&mut self, name: String, parent: Option<u32>, placement: DMat4, items: Vec<u32>) -> u32 {
        let (colors, face_colors, occurrence) = (vec![], vec![], None);
        self.nodes.push(Node { name, parent, placement, items, colors, face_colors, occurrence });
        self.nodes.len() as u32 - 1
    }

    /// Divides the triangles into solids; returns their indices.
    pub fn add_items(&mut self, triangles: &Triangles, palette: &[Color]) -> Vec<u32> {
        let first = self.items.len() as u32;
        self.items.extend(divide(triangles).iter().map(|(t, closed)| Item::new(t, *closed, palette)));
        (first..self.items.len() as u32).collect()
    }

    /// Bounding box, mm.
    pub fn extent(&self) -> (D3, D3) {
        let (mut lo, mut hi) = (D3::INFINITY, D3::NEG_INFINITY);
        for node in &self.nodes {
            for item in node.items.iter().map(|&i| &self.items[i as usize]) {
                for corner in 0..8 {
                    let pick = |k: usize| if corner >> k & 1 == 0 { item.lo[k] } else { item.hi[k] };
                    let p = node.placement.transform_point3(D3::from_array([0, 1, 2].map(pick)));
                    (lo, hi) = (lo.min(p), hi.max(p));
                }
            }
        }
        (lo, hi)
    }

    /// Largest distance between the triangles and the round faces that they approximate, mm.
    pub fn deviation(&self) -> f64 {
        self.items.iter().map(|i| i.deviation).fold(0.0, f64::max)
    }
}

impl Item {
    fn new(solid: &Triangles, closed: bool, palette: &[Color]) -> Self {
        let Triangles { verts, tris, colors, noise } = solid;
        let faces = recognize(verts, tris, colors, *noise);
        let color = |face: &Face| palette.get((colors[face.tris[0] as usize] as usize).wrapping_sub(1));
        let face_colors = (0..).zip(&faces).filter_map(|(i, f)| Some((i, *color(f)?))).collect();
        let corners = |t: u32| tris[t as usize].map(|v| verts[v as usize]);
        let depths = |f: &Face| f.tris.iter().map(|&t| f.surface.depth(corners(t))).fold(0.0, f64::max);
        let used = || tris.iter().flatten().map(|&v| verts[v as usize]);
        Self {
            closed,
            mesh: Mesh::new(verts, tris, &faces),
            face_colors,
            lo: used().fold(D3::INFINITY, D3::min),
            hi: used().fold(D3::NEG_INFINITY, D3::max),
            deviation: faces.iter().map(depths).fold(0.0, f64::max),
            surfaces: faces.into_iter().map(|f| f.surface).collect(),
        }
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

/// Merges the vertices that are at the same place. Returns the unique ones and the new index of each of the original
/// ones.
fn weld(verts: &[D3], tolerance: f64) -> (Vec<D3>, Vec<u32>) {
    let mut unique: Vec<D3> = vec![];
    let mut grid: HashMap<[i64; 3], u32> = HashMap::with_capacity(verts.len() / 4);
    let mut find = |v: D3| {
        let key = v.to_array().map(|x| (x / tolerance).round() as i64);
        for d in 0..27 {
            // The most likely one comes first.
            let shift = [0, 1, -1];
            let k = [key[0] + shift[d % 3], key[1] + shift[d / 3 % 3], key[2] + shift[d / 9]];
            if let Some(&i) = grid.get(&k)
                && unique[i as usize].distance(v) <= tolerance
            {
                return i;
            }
        }
        unique.push(v);
        grid.insert(key, unique.len() as u32 - 1);
        unique.len() as u32 - 1
    };
    let remap = verts.iter().map(|&v| find(v)).collect();
    (unique, remap)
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
fn divide(all: &Triangles) -> Vec<(Triangles, bool)> {
    let (verts, remap) = weld(&all.verts, WELD.max(3.0 * all.noise));
    let mut colors = vec![];
    let mut tris: Vec<[u32; 3]> = vec![];
    for (i, t) in all.tris.iter().enumerate() {
        let [a, b, c] = t.map(|v| remap[v as usize]);
        if a != b && b != c && c != a {
            tris.push([a, b, c]);
            colors.push(all.colors.get(i).copied().unwrap_or(0));
        }
    }
    let mut shells = find_shells(&verts, &tris, &colors);
    shells.retain(|s| {
        let area: f64 = s.tris.iter().map(|t| cross(&verts, *t).length() / 2.0).sum();
        area > 0.0 && (!s.closed || s.volume.abs() > MIN_VOLUME * area.powf(1.5))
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
        let mut solid = Triangles { noise: all.noise, ..Default::default() };
        let mut indices: HashMap<u32, u32> = HashMap::new();
        let cavities = shells.iter().zip(&hosts).filter(|(_, h)| **h == Some(i)).map(|(s, _)| s);
        for part in std::iter::once(shell).chain(cavities) {
            solid.colors.extend(&part.colors);
            for t in &part.tris {
                solid.tris.push(t.map(|v| {
                    *indices.entry(v).or_insert_with(|| {
                        solid.verts.push(verts[v as usize]);
                        solid.verts.len() as u32 - 1
                    })
                }));
            }
        }
        solids.push((solid, shell.closed));
    }
    solids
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

fn find_shells(verts: &[D3], tris: &[[u32; 3]], colors: &[u32]) -> Vec<Shell> {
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
                let Some(i) = sides.iter().rposition(|([a, _], _)| *a == end) else {
                    self.closed = false;
                    return;
                };
                end = sides.swap_remove(i).0[1];
            }
            holes.push((Hole::new(verts, border), color));
        }
        let area: f64 = self.tris.iter().map(|t| cross(verts, *t).length() / 2.0).sum();
        let missing: f64 = holes.iter().map(|(h, _)| h.normal.length() / 2.0).sum();
        // If one of them is in another one, then it is not clear what is missing.
        let is_nested = holes.iter().any(|(h, _)| holes.iter().any(|(other, _)| h.surrounds(verts, other)));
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
