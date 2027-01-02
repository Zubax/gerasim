//! Collision geometry: an indexed triangle mesh annotated with the features needed for exact
//! polyhedral contact (convex edges, vertex cones, planar patches) and a bounding-volume hierarchy.
//!
//! All lengths are in millimeters and all masses in grams.

use glam::{DMat3, Mat3};
use std::collections::{BTreeMap, HashMap};
use std::hash::{BuildHasherDefault, Hasher};

pub type V3 = glam::Vec3;
pub type D3 = glam::DVec3;

/// Vertices closer than this are considered identical.
pub(crate) const WELD: f64 = 1.0e-4;
/// Adjacent faces whose normals differ by less than this angle (radians) are coplanar.
const FLAT_ANGLE: f32 = 2.0e-3;
/// Concave edges with a smaller angle, radians, are presumed to belong to a curved surface.
const SMOOTH_ANGLE: f32 = 0.6;

pub const NONE: u32 = u32::MAX;

/// A convex edge, the only kind that can take part in an edge-edge contact. If it ends in a corner, it is extended
/// behind the other face, such that whatever lies in the corner is always supported by both of the faces.
#[derive(Copy, Clone, Debug, Default)]
pub struct Edge {
    pub a: V3,
    pub b: V3,
    /// Outward normals of the two adjacent faces, ordered so that `(n0 x n1) . (b - a) >= 0`.
    pub n0: V3,
    pub n1: V3,
    /// The largest of the adjacent faces.
    pub half_width: f32,
}

impl Edge {
    pub fn moved(&self, rotation: &Mat3, translation: V3) -> Self {
        Self {
            a: *rotation * self.a + translation,
            b: *rotation * self.b + translation,
            n0: *rotation * self.n0,
            n1: *rotation * self.n1,
            half_width: self.half_width,
        }
    }
}

#[derive(Copy, Clone, Debug)]
pub struct Tri {
    pub v: [V3; 3],
    pub n: V3,
    /// Bounding box.
    pub lo: V3,
    pub hi: V3,
    /// Whether another wall begins at the edge that goes from vertex `i` to vertex `i + 1`, so there is a concave corner.
    pub is_corner: [bool; 3],
    /// Identifier of the planar patch the triangle belongs to.
    pub patch: u32,
    /// Half of the width of the facet if this is a part of a curved surface, otherwise zero, mm.
    pub half_width: f32,
    /// Vertices and convex edges assigned to this triangle (`NONE` if owned by another one), so that
    /// each feature is tested exactly once per opposing triangle.
    pub own_v: [u32; 3],
    pub own_e: [u32; 3],
    /// The part and the triangle of that part this one was made of.
    pub source: [u32; 2],
}

impl Tri {
    fn new(v: [V3; 3], n: V3) -> Self {
        Self {
            v,
            n,
            lo: v[0].min(v[1]).min(v[2]),
            hi: v[0].max(v[1]).max(v[2]),
            is_corner: [false; 3],
            patch: 0,
            half_width: 0.0,
            own_v: [NONE; 3],
            own_e: [NONE; 3],
            source: [0; 2],
        }
    }

    /// The point of the triangle that is the closest to the given one.
    pub(crate) fn closest(&self, p: V3) -> V3 {
        let inside =
            (0..3).all(|i| (self.v[(i + 1) % 3] - self.v[i]).cross(p - self.v[i]).dot(self.n) >= 0.0);
        if inside {
            return p - self.n * (p - self.v[0]).dot(self.n);
        }
        let on_edge = |i: usize| {
            let (a, e) = (self.v[i], self.v[(i + 1) % 3] - self.v[i]);
            a + e * ((p - a).dot(e) / e.length_squared()).clamp(0.0, 1.0)
        };
        let points = [on_edge(0), on_edge(1), on_edge(2)];
        points.into_iter().min_by(|a, b| a.distance_squared(p).total_cmp(&b.distance_squared(p))).unwrap()
    }
}

#[derive(Copy, Clone, Debug)]
pub struct Node {
    pub center: V3,
    /// Index of the first triangle if `count > 0`, otherwise of the left child (right is next to it).
    pub first: u32,
    pub half: V3,
    pub count: u32,
}

#[derive(Clone, Debug, Default)]
pub struct CollisionMesh {
    pub tris: Vec<Tri>,
    pub edges: Vec<Edge>,
    pub verts: Vec<V3>,
    /// Unit directions of the edges leaving each vertex, in compressed sparse row layout.
    pub cone_start: Vec<u32>,
    pub cone_dirs: Vec<V3>,
    pub nodes: Vec<Node>,
    /// Several points right under the largest faces of every solid. They may be outside if it is very thin.
    pub samples: Vec<V3>,
    /// The largest one among the parts, see `Part::deviation`.
    pub deviation: f32,
    /// Index of the first vertex, edge, and patch of every part.
    starts: Vec<[u32; 3]>,
    /// Whether there are several parts.
    composite: bool,
    /// What closes the holes of the solids whose tessellation lacks faces, and the part that it belongs to. Only the rays that
    /// tell what is inside meet these triangles; nothing can touch them.
    caps: Vec<([V3; 3], u32)>,
}

/// Additional distance by which the concave facets are moved away, mm, such that a pin of the same nominal
/// diameter does not touch them because of the rounding errors. It does not exceed the deviation of the mesh.
const CLEARANCE: f32 = 0.003;
/// Nothing is thinner than several times this, mm.
const THIN: f32 = 0.02;
/// Distances from the surface to the points that represent the solids, mm. The first one is less than the depth of new
/// contacts, so that nothing is too deep for a contact but too shallow for an overlap. The other one is for the solids
/// whose surfaces coincide.
const SAMPLE_DEPTHS: [f32; 2] = [0.0005, 0.01];
/// Largest number of these points per solid.
const SAMPLES: usize = 12;
/// How far behind a concave edge the features may be to be supported by the adjacent faces, mm.
pub(crate) const CORNER: f32 = 0.05;
/// Solids of the same body that are closer than this to each other are considered to be fused, mm.
const SEAM: f32 = 0.005;
/// Thickness given to the surfaces that do not enclose any volume, mm.
pub(crate) const SHEET: f32 = 0.1;

/// Several points around the given one in the plane with the given normal. The directions are arbitrary, so that they
/// are unlikely to be along any edges.
fn around(p: V3, n: V3, distance: f32) -> impl Iterator<Item = V3> {
    const COUNT: usize = 8;
    let (u, v) = n.any_orthonormal_pair();
    (0..COUNT).map(move |k| {
        let (sin, cos) = (0.3 + k as f32 * std::f32::consts::TAU / COUNT as f32).sin_cos();
        p + (u * cos + v * sin) * distance
    })
}

/// One closed solid of a body.
#[derive(Clone, Debug, Default)]
pub struct Part {
    pub verts: Vec<V3>,
    pub tris: Vec<[u32; 3]>,
    /// Which face of the original model each triangle belongs to. It may be left empty.
    pub faces: Vec<u32>,
    /// Largest distance between the triangles and the curved surfaces that they approximate, mm.
    pub deviation: f32,
    /// This is a surface model, so it is not necessarily closed.
    pub surface: bool,
    /// Original indices of the triangles if they have been changed.
    pub sources: Vec<u32>,
}

impl Part {
    /// Makes a valid solid out of a surface model.
    pub fn solidify(&mut self) {
        if !self.surface {
            return;
        }
        self.surface = false;
        let (verts, remap) = weld(self.verts.iter().map(|v| v.as_dvec3()), WELD);
        let verts: Vec<V3> = verts.iter().map(|v| v.as_vec3()).collect();
        let tris: Vec<[u32; 3]> = self.tris.iter().map(|t| t.map(|i| remap[i as usize])).collect();
        // There may be several separate shells.
        let mut parent: Vec<u32> = (0..verts.len() as u32).collect();
        for [a, b, c] in &tris {
            join(&mut parent, *a, *b);
            join(&mut parent, *a, *c);
        }
        let mut shells: std::collections::BTreeMap<u32, Vec<u32>> = Default::default();
        for (i, t) in tris.iter().enumerate() {
            shells.entry(find_root(&mut parent, t[0])).or_default().push(i as u32);
        }
        let old_faces = std::mem::take(&mut self.faces);
        (self.verts, self.tris, self.sources) = (verts, vec![], vec![]);
        for shell in shells.values() {
            self.add_shell(shell, &tris);
        }
        self.faces = self.sources.iter().filter_map(|&i| old_faces.get(i as usize).copied()).collect();
    }

    /// Adds the given triangles, which are connected. If they do not enclose a volume, adds a sheet.
    fn add_shell(&mut self, shell: &[u32], tris: &[[u32; 3]]) {
        // Every edge of a closed surface is traversed the same number of times in both directions.
        let mut edges: HashMap<(u32, u32), (i32, u32)> = HashMap::new();
        // Sums over the adjacent triangles: normals multiplied by themselves, and just normals, weighted by the area.
        let mut normals: HashMap<u32, (DMat3, D3)> = HashMap::new();
        let (mut area, mut volume) = (0.0, 0.0);
        let origin = self.verts[tris[shell[0] as usize][0] as usize];
        for &i in shell {
            let t = tris[i as usize];
            let [a, b, c] = t.map(|i| self.verts[i as usize] - origin);
            let normal = (b - a).cross(c - a);
            area += normal.length() / 2.0;
            volume += a.dot(b.cross(c)) / 6.0;
            let (weight, n) = (normal.length() as f64, normal.normalize_or_zero().as_dvec3());
            let product = DMat3::from_cols(n * n.x, n * n.y, n * n.z) * weight;
            for k in 0..3 {
                let sum = normals.entry(t[k]).or_insert((DMat3::ZERO, D3::ZERO));
                *sum = (sum.0 + product, sum.1 + n * weight);
                let (a, b) = (t[k], t[(k + 1) % 3]);
                let edge = edges.entry((a.min(b), a.max(b))).or_default();
                *edge = (edge.0 + if a < b { 1 } else { -1 }, i);
            }
        }
        let mut open: Vec<_> = edges.into_iter().filter(|(_, (n, _))| *n != 0).collect();
        open.sort_unstable();
        let length: f32 =
            open.iter().map(|((a, b), _)| self.verts[*a as usize].distance(self.verts[*b as usize])).sum();
        let shell_tris = shell.iter().map(|&i| tris[i as usize]);
        // The tessellation may leave tiny cracks.
        if length < 0.01 * area.sqrt() {
            let inside_out = volume < 0.0;
            self.tris.extend(shell_tris.map(|[a, b, c]| if inside_out { [a, c, b] } else { [a, b, c] }));
            self.sources.extend(shell);
            return;
        }

        // Make two sides out of one, and connect them along the open edges.
        let mut sides: HashMap<u32, [u32; 2]> = HashMap::with_capacity(normals.len());
        let mut normals: Vec<_> = normals.into_iter().collect();
        normals.sort_unstable_by_key(|(v, _)| *v);
        for (v, (products, sum)) in normals {
            // The shift that maintains the distance from all of the adjacent faces is longer than it at a corner.
            // If there is a choice, it is the shortest one.
            let total = products.col(0).x + products.col(1).y + products.col(2).z;
            let miter = (products + DMat3::from_diagonal(D3::splat(1.0e-5 * total))).inverse() * sum;
            let miter = if miter.is_finite() { miter.clamp_length_max(3.0).as_vec3() } else { V3::ZERO };
            let miter = miter * (SHEET / 2.0);
            let (first, p) = (self.verts.len() as u32, self.verts[v as usize]);
            self.verts.extend([p + miter, p - miter]);
            sides.insert(v, [first, first + 1]);
        }
        let side = |t: [u32; 3], k: usize| t.map(|v| sides[&v][k]);
        for (&i, t) in shell.iter().zip(shell_tris) {
            let [a, b, c] = side(t, 1);
            self.tris.extend([side(t, 0), [a, c, b]]);
            self.sources.extend([i, i]);
        }
        for ((a, b), (balance, source)) in open {
            let ([a, a2], [b, b2]) =
                if balance > 0 { (sides[&a], sides[&b]) } else { (sides[&b], sides[&a]) };
            self.tris.extend([[b, a, a2], [b, a2, b2]]);
            self.sources.extend([source, source]);
        }
    }
}

impl CollisionMesh {
    pub fn new(parts: &[Part]) -> Self {
        let mut mesh = Self { cone_start: vec![0], composite: parts.len() > 1, ..Default::default() };
        let mut num_patches = 0;
        let mut sources = vec![];
        for (i, part) in parts.iter().enumerate() {
            mesh.starts.push([mesh.verts.len() as u32, mesh.edges.len() as u32, num_patches]);
            mesh.add_part(i as u32, part, &mut num_patches);
            sources.resize(mesh.edges.len(), i as u32);
        }
        mesh.build_bvh();
        if mesh.composite {
            mesh.extend_edges(&sources);
        }
        mesh
    }

    /// The corners between adjacent solids are like the ones of a single solid, see `Edge`. The part that every edge
    /// belongs to is given.
    fn extend_edges(&mut self, sources: &[u32]) {
        let mut edges = std::mem::take(&mut self.edges);
        for (edge, source) in edges.iter_mut().zip(sources) {
            let dir = (edge.b - edge.a).normalize_or_zero();
            for (end, out) in [(&mut edge.a, -dir), (&mut edge.b, dir)] {
                let is_blocked = |t: &Tri| t.source[0] != *source && t.n.dot(out) < -FLAT_ANGLE;
                if !self.visit_near(*end, SEAM, |t| !is_blocked(t)) {
                    *end += out * CORNER;
                }
            }
        }
        self.edges = edges;
    }

    pub fn is_empty(&self) -> bool {
        self.tris.is_empty()
    }

    /// The part that a vertex, an edge, or a patch belongs to; the kind is its number in this list.
    pub(crate) fn part_of(&self, kind: usize, index: u32) -> u32 {
        self.starts.partition_point(|s| s[kind] <= index) as u32 - 1
    }

    /// The diagonal of the bounding box of a part.
    pub(crate) fn part_size(&self, part: u32) -> f32 {
        let start = |i: usize| self.starts.get(i).map_or(self.verts.len(), |s| s[0] as usize);
        let (mut lo, mut hi) = (V3::INFINITY, V3::NEG_INFINITY);
        for v in &self.verts[start(part as usize)..start(part as usize + 1)] {
            (lo, hi) = (lo.min(*v), hi.max(*v));
        }
        lo.distance(hi)
    }

    /// Center and half-extents of the bounding box.
    pub fn bounds(&self) -> (V3, V3) {
        self.nodes.first().map_or((V3::ZERO, V3::ZERO), |n| (n.center, n.half))
    }

    fn add_part(&mut self, part_index: u32, part: &Part, num_patches: &mut u32) {
        let (verts, remap) = weld(part.verts.iter().map(|v| v.as_dvec3()), WELD);
        let mut verts: Vec<V3> = verts.iter().map(|v| v.as_vec3()).collect();
        let mut idx: Vec<[u32; 3]> = vec![];
        let mut normals: Vec<V3> = vec![];
        let mut sources: Vec<u32> = vec![];
        for (source, t) in part.tris.iter().enumerate() {
            let t = t.map(|i| remap[i as usize]);
            if let Some(n) = normal(t.map(|i| verts[i as usize])) {
                idx.push(t);
                normals.push(n);
                sources.push(source as u32);
            }
        }

        // Edge adjacency; the slot is `triangle * 3 + edge`.
        let mut adjacency: HashMap<(u32, u32), [u32; 2]> = HashMap::with_capacity(idx.len() * 2);
        for (t, tri) in idx.iter().enumerate() {
            for e in 0..3 {
                let (a, b) = (tri[e], tri[(e + 1) % 3]);
                let slot = (t * 3 + e) as u32;
                adjacency.entry((a.min(b), a.max(b))).and_modify(|s| s[1] = slot).or_insert([slot, NONE]);
            }
        }
        let mut edges: Vec<_> = adjacency.into_iter().collect();
        edges.sort_unstable();
        let has_holes = edges.iter().any(|(_, slots)| slots[1] == NONE);

        // Join the triangles that are in the same plane.
        let mut patch: Vec<u32> = (0..idx.len() as u32).collect();
        for (_, [s0, s1]) in edges.iter().filter(|(_, slots)| slots[1] != NONE) {
            let (n0, n1) = (normals[*s0 as usize / 3], normals[*s1 as usize / 3]);
            if n0.cross(n1).length() < FLAT_ANGLE && n0.dot(n1) > 0.0 {
                join(&mut patch, s0 / 3, s1 / 3);
            }
        }
        let patch: Vec<u32> = (0..idx.len() as u32).map(|t| find_root(&mut patch, t)).collect();
        // The edge is convex if the far vertex of one triangle lies behind the other triangle.
        let is_convex = |verts: &[V3], normals: &[V3], s0: u32, s1: u32| {
            let far = verts[idx[s1 as usize / 3][(s1 as usize + 2) % 3] as usize];
            let near = verts[idx[s1 as usize / 3][s1 as usize % 3] as usize];
            (far - near).dot(normals[s0 as usize / 3]) < 0.0
        };

        // Find which facets approximate concave surfaces.
        let mut facets = vec![Facet::default(); idx.len()];
        let face = |s: u32| part.faces.get(sources[s as usize / 3] as usize);
        for &(ends, [s0, s1]) in &edges {
            if s1 == NONE || patch[s0 as usize / 3] == patch[s1 as usize / 3] || face(s0) != face(s1) {
                continue;
            }
            let angle = normals[s0 as usize / 3].angle_between(normals[s1 as usize / 3]);
            if angle > SMOOTH_ANGLE {
                continue;
            }
            let (a, b) = (verts[ends.0 as usize], verts[ends.1 as usize]);
            let convex = is_convex(&verts, &normals, s0, s1);
            for s in [s0, s1] {
                let far = verts[idx[s as usize / 3][(s as usize + 2) % 3] as usize];
                let width = (far - a).cross((b - a).normalize_or_zero()).length();
                let facet = &mut facets[patch[s as usize / 3] as usize];
                facet.width = facet.width.max(width);
                facet.angle = facet.angle.max(angle);
                if !convex {
                    let clearance = CLEARANCE.min(part.deviation);
                    facet.relief = facet.relief.max((width * angle / 8.0).min(part.deviation) + clearance);
                }
            }
        }
        if facets.iter().any(|f| f.relief > THIN) {
            limit_relief(&verts, &idx, &normals, &patch, &mut facets);
        }
        if facets.iter().any(|f| f.relief > 0.0) {
            relieve(&mut verts, &idx, &normals, &patch, &facets);
            for (n, t) in normals.iter_mut().zip(&idx) {
                *n = normal(t.map(|i| verts[i as usize])).unwrap_or(*n);
            }
        }

        // The largest triangle of every flat face.
        let area = |t: usize| {
            let [a, b, c] = idx[t].map(|i| verts[i as usize]);
            (b - a).cross(c - a).length()
        };
        let mut largest: HashMap<u32, (f32, usize)> = HashMap::new();
        for (t, patch) in patch.iter().enumerate() {
            let best = largest.entry(*patch).or_insert((0.0, t));
            if area(t) > best.0 {
                *best = (area(t), t);
            }
        }
        let mut largest: Vec<_> = largest.into_values().collect();
        largest.sort_unstable_by(|a, b| b.0.total_cmp(&a.0).then(a.1.cmp(&b.1)));
        self.samples.extend(largest.iter().take(SAMPLES).flat_map(|&(_, t)| {
            let [a, b, c] = idx[t].map(|i| verts[i as usize]);
            SAMPLE_DEPTHS.map(|depth| (a + b + c) / 3.0 - normals[t] * depth)
        }));
        self.deviation = self.deviation.max(part.deviation);

        if has_holes {
            self.caps.extend(caps(&verts, &idx).into_iter().map(|t| (t, part_index)));
        }
        let first_vert = self.verts.len() as u32;
        let first_tri = self.tris.len();
        for (t, tri) in idx.iter().enumerate() {
            let v = tri.map(|i| verts[i as usize]);
            let source = sources[t];
            self.tris.push(Tri {
                patch: *num_patches + patch[t],
                half_width: facets[patch[t] as usize].width / 2.0,
                source: [part_index, part.sources.get(source as usize).copied().unwrap_or(source)],
                ..Tri::new(v, normals[t])
            });
        }
        *num_patches += idx.len() as u32;

        // Only the vertices on a convex or an open edge can touch anything.
        let mut active = vec![false; verts.len()];
        let mut cones: Vec<Vec<V3>> = vec![vec![]; verts.len()];
        // Triangles on both sides of the concave edges that end at the vertex, and the ends of the convex ones.
        let mut corners: HashMap<u32, Vec<[usize; 2]>> = HashMap::new();
        let mut convex_edges = vec![];
        for ((va, vb), [s0, s1]) in edges {
            let (a, b) = (verts[va as usize], verts[vb as usize]);
            let dir = (b - a).normalize_or_zero();
            cones[va as usize].push(dir);
            cones[vb as usize].push(-dir);
            if s1 == NONE {
                active[va as usize] = true;
                active[vb as usize] = true;
                continue;
            }
            let (t0, t1) = (s0 as usize / 3, s1 as usize / 3);
            if patch[t0] == patch[t1] {
                continue;
            }
            let convex = is_convex(&verts, &normals, s0, s1);
            // The facets of a hole do not continue beyond its rim, unlike the walls that meet at a corner.
            let is_corner = !convex && normals[t0].angle_between(normals[t1]) > SMOOTH_ANGLE;
            self.tris[first_tri + t0].is_corner[s0 as usize % 3] = is_corner;
            self.tris[first_tri + t1].is_corner[s1 as usize % 3] = is_corner;
            if convex {
                active[va as usize] = true;
                active[vb as usize] = true;
                let (n0, n1) = (normals[t0], normals[t1]);
                let (n0, n1) = if n0.cross(n1).dot(dir) >= 0.0 { (n0, n1) } else { (n1, n0) };
                self.tris[first_tri + t0].own_e[s0 as usize % 3] = self.edges.len() as u32;
                let width = |t: usize| facets[patch[t] as usize].width;
                convex_edges.push((self.edges.len(), [va, vb], [t0, t1]));
                self.edges.push(Edge { a, b, n0, n1, half_width: width(t0).max(width(t1)) / 2.0 });
            } else {
                for v in [va, vb] {
                    corners.entry(v).or_default().extend([[t0, t1], [t1, t0]]);
                }
            }
        }
        for (edge, ends, sides) in convex_edges {
            let Edge { a, b, .. } = &mut self.edges[edge];
            let dir = (*b - *a).normalize_or_zero();
            for (end, v, out) in [(a, ends[0], -dir), (b, ends[1], dir)] {
                // One of the faces of the edge continues to the corner, and the other face is there.
                let behind = |[t0, t1]: &[usize; 2]| {
                    sides.iter().any(|t| patch[*t] == patch[*t0]) && normals[*t1].dot(out) < -FLAT_ANGLE
                };
                if corners.get(&v).is_some_and(|c| c.iter().any(behind)) {
                    *end += out * CORNER;
                }
            }
        }
        for (t, tri) in idx.iter().enumerate() {
            for (i, &v) in tri.iter().enumerate() {
                if std::mem::take(&mut active[v as usize]) {
                    self.tris[first_tri + t].own_v[i] = first_vert + v;
                }
            }
        }

        self.verts.extend(verts);
        for cone in cones {
            self.cone_dirs.extend(cone);
            self.cone_start.push(self.cone_dirs.len() as u32);
        }
    }

    fn build_bvh(&mut self) {
        const LEAF: usize = 4;
        self.nodes.clear();
        if self.tris.is_empty() {
            return;
        }
        let boxes: Vec<(V3, V3)> = self.tris.iter().map(|t| (t.lo, t.hi)).collect();
        let mut order: Vec<u32> = (0..self.tris.len() as u32).collect();
        let empty = Node { center: V3::ZERO, first: 0, half: V3::ZERO, count: 0 };
        self.nodes.push(empty);
        let mut stack = vec![(0_usize, 0_usize, order.len())];
        while let Some((node, begin, end)) = stack.pop() {
            let range = &mut order[begin..end];
            let (mut lo, mut hi) = (V3::INFINITY, V3::NEG_INFINITY);
            let (mut clo, mut chi) = (V3::INFINITY, V3::NEG_INFINITY);
            for &t in range.iter() {
                let (l, h) = boxes[t as usize];
                lo = lo.min(l);
                hi = hi.max(h);
                clo = clo.min(l + h);
                chi = chi.max(l + h);
            }
            let (first, count) = if range.len() <= LEAF {
                (begin as u32, range.len() as u32)
            } else {
                let mid = begin + split(range, &boxes, clo, chi);
                let left = self.nodes.len();
                self.nodes.extend([empty, empty]);
                stack.push((left, begin, mid));
                stack.push((left + 1, mid, end));
                (left as u32, 0)
            };
            self.nodes[node] = Node { center: (lo + hi) * 0.5, half: (hi - lo) * 0.5, first, count };
        }
        self.tris = order.iter().map(|&t| self.tris[t as usize]).collect();
    }

    /// Triangles of a leaf.
    pub fn leaf(&self, node: &Node) -> &[Tri] {
        &self.tris[node.first as usize..(node.first + node.count) as usize]
    }

    pub fn cone(&self, vertex: u32) -> &[V3] {
        let i = vertex as usize;
        &self.cone_dirs[self.cone_start[i] as usize..self.cone_start[i + 1] as usize]
    }

    /// Whether the point is inside of any of the solids, which may overlap. Their holes are closed by `caps`.
    pub fn contains(&self, p: V3) -> bool {
        self.contains_within(p, None)
    }

    /// The same for some of the solids, which their triangles are selected by.
    fn contains_within(&self, p: V3, part: Option<u32>) -> bool {
        // The direction is arbitrary; it is unlikely to pass through an edge.
        let direction = V3::new(0.4319, 0.2713, 0.8602).normalize();
        let counts = |of: u32| part.is_none_or(|part| part == of);
        // Every solid that contains the point is left by the ray one more time than it is entered.
        let mut balance = 0;
        self.cast(p, direction, f32::MAX, |distance, t| {
            let t = &self.tris[t as usize];
            if distance > 0.0 && counts(t.source[0]) {
                balance += if t.n.dot(direction) > 0.0 { 1 } else { -1 };
            }
            f32::MAX
        });
        for (t, _) in self.caps.iter().filter(|(_, part)| counts(*part)) {
            if distance_along(p, direction, t).is_some_and(|distance| distance > 0.0) {
                balance += if (t[1] - t[0]).cross(t[2] - t[0]).dot(direction) > 0.0 { 1 } else { -1 };
            }
        }
        balance > 0
    }

    /// Whether the point is inside of the given solid and at least that far from its surface.
    pub fn is_inside_part(&self, p: V3, part: u32, depth: f32) -> bool {
        let is_own = |t: &Tri| t.source[0] == part;
        // The latter takes longer.
        self.visit_near(p, depth, |t| !is_own(t)) && self.contains_within(p, Some(part))
    }

    /// Whether the point of the surface can be touched from the outside along the given outward normal. The solids of
    /// a body may be adjacent, in which case the faces between them are not there. If the point is on an edge, its direction
    /// is given. The allowance is how deep the other shape may be in this one.
    pub fn is_exposed(&self, p: V3, n: V3, edge: Option<V3>, allowance: f32) -> bool {
        if !self.composite || !self.is_shared(p, 2.0 * SEAM) {
            return true;
        }
        // The point may be at the very edge of the face, so look around too. It may even be a little behind the corner
        // between two solids, or as deep as it may be.
        let deep = (allowance > 0.0).then_some(allowance + CORNER);
        let distances = [2.0 * SEAM, CORNER].into_iter().chain(deep);
        // Next to an edge, there is nothing except along it.
        let along = edge.zip(deep).map(|(edge, distance)| [p + edge * distance, p - edge * distance]);
        let nearby = distances.flat_map(|d| around(p, n, d)).chain(along.into_iter().flatten());
        std::iter::once(p).chain(nearby).any(|q| {
            let outside = q + n * SEAM;
            self.contains(q - n * SEAM) && !self.contains(outside) && !self.is_near(outside, 0.5 * SEAM)
        })
    }

    /// Whether several solids are within the given distance from the point.
    fn is_shared(&self, p: V3, distance: f32) -> bool {
        let mut found = None;
        !self.visit_near(p, distance, |t| *found.get_or_insert(t.source[0]) == t.source[0])
    }

    /// Whether the surface is within the given distance from the point.
    pub fn is_near(&self, p: V3, distance: f32) -> bool {
        !self.visit_near(p, distance, |_| false)
    }

    /// Visits the triangles within the given distance from the point until told to stop, which is also the result.
    fn visit_near(&self, p: V3, distance: f32, mut visit: impl FnMut(&Tri) -> bool) -> bool {
        let limit = distance * distance;
        let is_near = |t: &&Tri| {
            // Most of the triangles are rejected by their bounding boxes.
            p.clamp(t.lo, t.hi).distance_squared(p) <= limit && t.closest(p).distance_squared(p) <= limit
        };
        let mut stack = vec![0_u32];
        while let Some(i) = stack.pop() {
            let Some(node) = self.nodes.get(i as usize) else { break };
            if ((p - node.center).abs() - node.half).max_element() > distance {
                continue;
            }
            if node.count == 0 {
                stack.extend([node.first, node.first + 1]);
            } else if !self.leaf(node).iter().filter(is_near).all(&mut visit) {
                return false;
            }
        }
        true
    }

    /// Reports the intersections of a ray with the triangles. `hit` returns the distance beyond which they
    /// are not needed anymore.
    pub(crate) fn cast(&self, origin: V3, dir: V3, mut limit: f32, mut hit: impl FnMut(f32, u32) -> f32) {
        let inv = V3::ONE / dir;
        let mut stack = vec![0_u32];
        while let Some(i) = stack.pop() {
            let Some(node) = self.nodes.get(i as usize) else { break };
            let t0 = (node.center - node.half - origin) * inv;
            let t1 = (node.center + node.half - origin) * inv;
            let near = t0.min(t1).max_element().max(0.0);
            let far = t0.max(t1).min_element();
            if near > far || near > limit {
                continue;
            }
            if node.count == 0 {
                stack.extend([node.first, node.first + 1]);
                continue;
            }
            for t in node.first..node.first + node.count {
                if let Some(d) = distance_along(origin, dir, &self.tris[t as usize].v).filter(|d| *d < limit)
                {
                    limit = hit(d, t);
                }
            }
        }
    }
}

/// Where a ray passes through a triangle.
fn distance_along(origin: V3, dir: V3, [a, b, c]: &[V3; 3]) -> Option<f32> {
    let (e1, e2) = (b - a, c - a);
    let p = dir.cross(e2);
    let det = e1.dot(p);
    let s = (origin - a) / det;
    let u = s.dot(p);
    let q = s.cross(e1);
    let v = dir.dot(q);
    let d = e2.dot(q);
    (u >= 0.0 && v >= 0.0 && u + v <= 1.0 && d >= 0.0).then_some(d)
}

/// The border of a hole.
struct Border {
    /// From one vertex to the next one, in the direction in which the missing surface has them.
    edges: Vec<[u32; 2]>,
    center: V3,
    /// Normal of the missing surface if it is flat, multiplied by its area.
    normal: V3,
    /// Mean direction in which the surface continues on the other side of the edges.
    beyond: V3,
}

/// Closes the holes of a solid. The edges that belong to an odd number of triangles always form cycles, whatever is missing, so
/// a fan from any point to all of them makes the solid closed for every ray. A missing flat face is replaced exactly.
fn caps(verts: &[V3], tris: &[[u32; 3]]) -> Vec<[V3; 3]> {
    let mut balance: BTreeMap<[u32; 2], (i32, u32)> = BTreeMap::new();
    for t in tris {
        for k in 0..3 {
            let (a, b) = (t[k], t[(k + 1) % 3]);
            let sum = balance.entry([a.min(b), a.max(b)]).or_default();
            *sum = (sum.0 + if a < b { 1 } else { -1 }, t[(k + 2) % 3]);
        }
    }
    balance.retain(|_, (n, _)| *n != 0);
    let mut parent: Vec<u32> = (0..verts.len() as u32).collect();
    balance.keys().for_each(|[a, b]| join(&mut parent, *a, *b));
    let mut groups: BTreeMap<u32, Vec<([u32; 2], u32)>> = BTreeMap::new();
    for ([a, b], (n, far)) in balance {
        let edge = if n > 0 { [b, a] } else { [a, b] };
        let group = groups.entry(find_root(&mut parent, a)).or_default();
        group.extend(std::iter::repeat_n((edge, far), n.unsigned_abs() as usize));
    }
    let mut borders: Vec<Border> = groups.into_values().map(|edges| Border::new(verts, edges)).collect();
    let mut caps = vec![];
    while let Some(border) = borders.pop() {
        let distance = |i: &usize| borders[*i].center.distance_squared(border.center);
        let others = (0..borders.len()).filter(|i| border.is_opposite(&borders[*i]));
        let other = others.min_by(|i, k| distance(i).total_cmp(&distance(k)));
        let tube = other.and_then(|i| Some((i, border.connect(&borders[i], verts)?)));
        if let Some((i, tube)) = tube {
            borders.swap_remove(i);
            caps.extend(tube);
        } else {
            caps.extend(
                border.edges.iter().map(|[a, b]| [verts[*a as usize], verts[*b as usize], border.center]),
            );
        }
    }
    caps
}

impl Border {
    /// The vertex opposite to every edge is given along with it.
    fn new(verts: &[V3], edges: Vec<([u32; 2], u32)>) -> Self {
        let (mut center, mut length, mut beyond) = (V3::ZERO, 0.0, V3::ZERO);
        for ([a, b], far) in &edges {
            let [a, b, far] = [a, b, far].map(|i| verts[*i as usize]);
            let size = a.distance(b);
            center += (a + b) / 2.0 * size;
            length += size;
            beyond +=
                (far - a).reject_from_normalized((b - a).normalize_or(V3::X)).normalize_or_zero() * size;
        }
        let center = center / length.max(f32::MIN_POSITIVE);
        let edges: Vec<_> = edges.into_iter().map(|(edge, _)| edge).collect();
        let area = |[a, b]: &[u32; 2]| (verts[*a as usize] - center).cross(verts[*b as usize] - center) / 2.0;
        let normal = edges.iter().map(area).sum();
        Self { edges, center, normal, beyond: beyond / length.max(f32::MIN_POSITIVE) }
    }

    /// Whether the round or conical wall between these two outlines is missing, and not what they surround. In the latter case, the
    /// wall is there, so the surface continues from one of them towards the other one.
    fn is_opposite(&self, other: &Self) -> bool {
        const ALIGNED: f32 = 0.998;
        let axis = (other.center - self.center).normalize_or_zero();
        let (n1, n2) =
            (self.normal.normalize_or_zero().dot(axis), other.normal.normalize_or_zero().dot(axis));
        n1.abs().min(n2.abs()) > ALIGNED
            && n1 * n2 < 0.0
            && self.beyond.dot(axis) < 0.5
            && other.beyond.dot(-axis) < 0.5
    }

    /// The vertices in their order if this is a simple loop.
    fn trace(&self) -> Option<Vec<u32>> {
        let next: HashMap<u32, u32> = self.edges.iter().map(|[a, b]| (*a, *b)).collect();
        let first = self.edges.first()?[0];
        let following = |v: &u32| next.get(v).copied().filter(|v| *v != first);
        let loop_: Vec<u32> =
            std::iter::successors(Some(first), following).take(self.edges.len() + 1).collect();
        (loop_.len() == self.edges.len() && next.len() == self.edges.len()).then_some(loop_)
    }

    /// Makes the wall between two outlines.
    fn connect(&self, other: &Self, verts: &[V3]) -> Option<Vec<[V3; 3]>> {
        let p: Vec<V3> = self.trace()?.iter().map(|v| verts[*v as usize]).collect();
        let mut q: Vec<V3> = other.trace()?.iter().rev().map(|v| verts[*v as usize]).collect();
        let shift = other.center - self.center;
        let start = (0..q.len()).min_by(|i, k| {
            let distance = |i: usize| q[i].distance_squared(p[0] + shift);
            distance(*i).total_cmp(&distance(*k))
        })?;
        q.rotate_left(start);
        let (mut i, mut k) = (0, 0);
        let mut wall = vec![];
        while i < p.len() || k < q.len() {
            let (a, b) = (p[i % p.len()], q[k % q.len()]);
            let (a2, b2) = (p[(i + 1) % p.len()], q[(k + 1) % q.len()]);
            if k == q.len()
                || i < p.len() && (a2 + shift).distance_squared(b) < (a + shift).distance_squared(b2)
            {
                wall.push([a, a2, b]);
                i += 1;
            } else {
                wall.push([b2, b, a]);
                k += 1;
            }
        }
        Some(wall)
    }
}

/// Unit normal of a triangle unless it is degenerate.
fn normal(v: [V3; 3]) -> Option<V3> {
    let [a, b, c] = v.map(|v| v.as_dvec3());
    let n = (b - a).cross(c - a);
    (n.length() > 1.0e-12).then(|| n.normalize().as_vec3())
}

/// A planar patch of a tessellated surface.
#[derive(Copy, Clone, Debug, Default)]
struct Facet {
    /// Zero if it does not approximate a curved surface.
    width: f32,
    /// How far it protrudes from the concave surface that it approximates, mm.
    relief: f32,
    /// The largest one between it and the adjacent facets of the same surface.
    angle: f32,
    /// How far it may be moved because of the thickness of the wall behind it, if this is known, mm.
    room: Option<f32>,
}

/// The facets of a thin wall must not be moved to its other side. This much of its thickness may be lost.
const MAX_RELIEF: f32 = 0.75;

fn limit_relief(verts: &[V3], idx: &[[u32; 3]], normals: &[V3], patch: &[u32], facets: &mut [Facet]) {
    let corners = |t: &[u32; 3]| t.map(|i| verts[i as usize]);
    let mut mesh = CollisionMesh::default();
    mesh.tris.extend(idx.iter().zip(normals).map(|(t, n)| Tri::new(corners(t), *n)));
    mesh.build_bvh();
    let largest = facets.iter().map(|f| f.relief).fold(0.0, f32::max);
    for (t, tri) in idx.iter().enumerate() {
        let facet = &mut facets[patch[t] as usize];
        if facet.relief > THIN {
            let v = corners(tri);
            let direction = -normals[t];
            // The nearest surface that a ray leaves the solid through. The other side of the wall has its own facets.
            let far = largest / MAX_RELIEF;
            let mut thickness = far;
            for (i, j) in [(0, 0), (1, 1), (2, 2), (0, 1), (1, 2), (2, 0)] {
                let point = (v[i] + v[j]) * 0.45 + (v[0] + v[1] + v[2]) * (0.1 / 3.0);
                mesh.cast(point, direction, thickness, |distance, other| {
                    if mesh.tris[other as usize].n.dot(direction) > 0.0 {
                        thickness = thickness.min(distance);
                    }
                    thickness
                });
            }
            if thickness < far {
                facet.room = Some(facet.room.unwrap_or(f32::MAX).min(thickness * MAX_RELIEF));
            }
        }
    }
}

/// The facets of a hole are chords, so a pin of the same diameter would neither enter it nor turn in it.
/// This moves them behind the surface that they approximate, while the flat faces remain in their planes.
fn relieve(verts: &mut [V3], idx: &[[u32; 3]], normals: &[V3], patch: &[u32], facets: &[Facet]) {
    let mut around: Vec<Vec<(u32, V3)>> = vec![vec![]; verts.len()];
    for (t, tri) in idx.iter().enumerate() {
        for &v in tri {
            let known = &mut around[v as usize];
            if !known.iter().any(|(p, _)| *p == patch[t]) {
                known.push((patch[t], normals[t]));
            }
        }
    }
    for (v, planes) in verts.iter_mut().zip(&around) {
        let concave = planes.iter().filter(|(p, _)| facets[*p as usize].relief > 0.0);
        // The facets of the same surface have to be moved together, otherwise they may only meet very far from here.
        let relief = |n: V3| {
            let same = concave.clone().filter(|(_, m)| n.dot(*m) > SMOOTH_ANGLE.cos());
            let same = same.map(|(p, _)| facets[*p as usize]);
            let room = same.clone().filter_map(|f| f.room).fold(f32::MAX, f32::min);
            same.map(|f| f.relief).fold(0.0, f32::max).min(room)
        };
        let width = concave.clone().map(|(p, _)| facets[*p as usize].width).fold(f32::INFINITY, f32::min);
        if width == f32::INFINITY {
            continue;
        }
        // The directions across the flat faces are not available.
        let mut basis: Vec<V3> = vec![];
        let along = |n: V3, basis: &[V3]| basis.iter().fold(n, |n, b| n - *b * b.dot(n));
        let add = |n: V3, basis: &mut Vec<V3>| {
            let rest = along(n, basis);
            if basis.len() < 3 && rest.length() > 1.0e-3 {
                basis.push(rest.normalize());
            }
        };
        planes
            .iter()
            .filter(|(p, _)| facets[*p as usize].width == 0.0)
            .for_each(|(_, n)| add(*n, &mut basis));
        // Find the shift that moves every facet by its relief, by least squares. A shift along the facets is of no use.
        let solve = |basis: &[V3]| {
            let mut matrix = DMat3::ZERO;
            let mut vector = D3::ZERO;
            for (_, n) in concave.clone() {
                let along = along(*n, basis).as_dvec3();
                matrix += DMat3::from_cols(along * along.x, along * along.y, along * along.z);
                vector -= along * relief(*n) as f64;
            }
            let axes = eigenvectors(matrix);
            let useful = axes.iter().filter(|(value, _)| *value > 0.05 * axes[2].0 && *value > 1.0e-6);
            let shift: D3 = useful.map(|(value, axis)| axis * (axis.dot(vector) / value)).sum();
            // If a facet is tangent to a flat face, there is half of the usual angle between them, so the shift is long.
            let limit = |(p, n): &(u32, V3)| {
                relief(*n) * if basis.is_empty() { 2.0 } else { 2.5 / facets[*p as usize].angle }
            };
            let limit = concave.clone().map(limit).fold(0.0, f32::max).min(width / 2.0);
            along(shift.as_vec3(), basis).clamp_length_max(limit)
        };
        let mut shift = solve(&basis);
        // Nothing may stick out of the convex surfaces, so go along them if necessary.
        let convex = planes.iter().filter(|(p, _)| facets[*p as usize].relief == 0.0).map(|(_, n)| *n);
        let outer: V3 = convex.clone().filter(|n| shift.dot(*n) > 0.0).sum();
        if outer != V3::ZERO {
            let flat = basis.clone();
            add(outer.normalize(), &mut basis);
            shift = solve(&basis);
            for _ in 0..4 {
                convex.clone().for_each(|n| shift -= n * shift.dot(n).max(0.0));
                shift = along(shift, &flat);
            }
        }
        *v += shift;
    }
}

/// Eigenvalues and eigenvectors of a symmetric matrix from the smallest one to the largest one, by the method of Jacobi.
pub(crate) fn eigenvectors(m: DMat3) -> [(f64, D3); 3] {
    let mut a = m.to_cols_array_2d();
    let mut v = DMat3::IDENTITY.to_cols_array_2d();
    for _ in 0..16 {
        let size = a[0][0].abs() + a[1][1].abs() + a[2][2].abs();
        for (p, q) in [(0, 1), (0, 2), (1, 2)] {
            if a[p][q].abs() <= 1.0e-18 * size {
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
        if a[0][1].abs() + a[0][2].abs() + a[1][2].abs() <= 1.0e-16 * size {
            break;
        }
    }
    let mut order = [0, 1, 2];
    order.sort_by(|&i, &j| a[i][i].total_cmp(&a[j][j]));
    order.map(|k| (a[k][k], D3::new(v[0][k], v[1][k], v[2][k]).normalize_or(D3::Z)))
}

/// The representative of the set that the item belongs to, given the parents of all items.
pub fn find_root(parent: &mut [u32], mut i: u32) -> u32 {
    while parent[i as usize] != i {
        parent[i as usize] = parent[parent[i as usize] as usize];
        i = parent[i as usize];
    }
    i
}

/// Unites the sets that the items belong to.
pub fn join(parent: &mut [u32], a: u32, b: u32) {
    let (a, b) = (find_root(parent, a), find_root(parent, b));
    parent[a.max(b) as usize] = a.min(b);
}

/// Binned surface-area-heuristic split; returns the size of the left half.
fn split(range: &mut [u32], boxes: &[(V3, V3)], clo: V3, chi: V3) -> usize {
    const BINS: usize = 12;
    let extent = chi - clo;
    let axis = if extent.x >= extent.y && extent.x >= extent.z {
        0
    } else if extent.y >= extent.z {
        1
    } else {
        2
    };
    if extent[axis] <= 1.0e-9 {
        return range.len() / 2;
    }
    let scale = BINS as f32 / extent[axis];
    let bin = |t: u32| {
        let (l, h) = boxes[t as usize];
        (((l[axis] + h[axis] - clo[axis]) * scale) as usize).min(BINS - 1)
    };
    let mut bins = [(0_usize, V3::INFINITY, V3::NEG_INFINITY); BINS];
    for &t in range.iter() {
        let b = &mut bins[bin(t)];
        let (l, h) = boxes[t as usize];
        *b = (b.0 + 1, b.1.min(l), b.2.max(h));
    }
    let area = |lo: V3, hi: V3| {
        let d = (hi - lo).max(V3::ZERO);
        d.x * d.y + d.y * d.z + d.z * d.x
    };
    let mut right = [(0_usize, 0.0_f32); BINS];
    let mut acc = (0_usize, V3::INFINITY, V3::NEG_INFINITY);
    for i in (1..BINS).rev() {
        acc = (acc.0 + bins[i].0, acc.1.min(bins[i].1), acc.2.max(bins[i].2));
        right[i] = (acc.0, area(acc.1, acc.2));
    }
    let mut best = (f32::INFINITY, 0);
    let mut acc = (0_usize, V3::INFINITY, V3::NEG_INFINITY);
    for i in 0..BINS - 1 {
        acc = (acc.0 + bins[i].0, acc.1.min(bins[i].1), acc.2.max(bins[i].2));
        let cost = acc.0 as f32 * area(acc.1, acc.2) + right[i + 1].0 as f32 * right[i + 1].1;
        if acc.0 > 0 && right[i + 1].0 > 0 && cost < best.0 {
            best = (cost, i + 1);
        }
    }
    if best.1 == 0 {
        return range.len() / 2;
    }
    let mut mid = 0;
    for i in 0..range.len() {
        if bin(range[i]) < best.1 {
            range.swap(i, mid);
            mid += 1;
        }
    }
    mid
}

/// Volume, center of mass and inertia tensor (about the center of mass) at unit density.
#[derive(Copy, Clone, Debug, Default)]
pub struct Moments {
    pub volume: f64,
    pub com: D3,
    pub inertia: glam::DMat3,
}

impl Moments {
    /// The same for solids of different densities; the volume becomes the mass.
    pub fn weighted(solids: impl Iterator<Item = (Self, f64)> + Clone) -> Self {
        let mass: f64 = solids.clone().map(|(m, density)| m.volume * density).sum();
        let com = solids.clone().map(|(m, density)| m.com * (m.volume * density)).sum::<D3>() / mass;
        let mut inertia = glam::DMat3::ZERO;
        for (m, density) in solids {
            let arm = m.com - com;
            let square = glam::DMat3::from_diagonal(D3::splat(arm.length_squared()));
            let outer = glam::DMat3::from_cols(arm * arm.x, arm * arm.y, arm * arm.z);
            inertia += (m.inertia + (square - outer) * m.volume) * density;
        }
        Self { volume: mass, com, inertia }
    }

    /// Moments of a union of solids, by summation, so the overlaps are counted twice.
    pub fn of(parts: &[Part]) -> Self {
        // Raw moments: 1, x, y, z, xx, yy, zz, xy, xz, yz.
        let mut total = [0.0_f64; 10];
        for part in parts {
            let mut m = [0.0_f64; 10];
            for t in &part.tris {
                let [a, b, c] = t.map(|i| part.verts[i as usize].as_dvec3());
                let s = a + b + c;
                // Sum of the tetrahedra that connect the triangles with the origin.
                let volume = a.dot(b.cross(c)) / 6.0;
                let (first, second) = (volume / 4.0, volume / 20.0);
                m[0] += volume;
                for i in 0..3 {
                    m[1 + i] += first * s[i];
                }
                for (k, (i, j)) in [(0, 0), (1, 1), (2, 2), (0, 1), (0, 2), (1, 2)].into_iter().enumerate() {
                    m[4 + k] += second * (s[i] * s[j] + a[i] * a[j] + b[i] * b[j] + c[i] * c[j]);
                }
            }
            let sign = if m[0] < 0.0 { -1.0 } else { 1.0 };
            for (t, m) in total.iter_mut().zip(m) {
                *t += sign * m;
            }
        }
        let volume = total[0];
        if volume <= 1.0e-9 {
            return Self::default();
        }
        let com = D3::new(total[1], total[2], total[3]) / volume;
        let c = |k: usize, i: usize, j: usize| total[4 + k] - volume * com[i] * com[j];
        let (xx, yy, zz) = (c(0, 0, 0), c(1, 1, 1), c(2, 2, 2));
        let (xy, xz, yz) = (c(3, 0, 1), c(4, 0, 2), c(5, 1, 2));
        let inertia = glam::DMat3::from_cols(
            D3::new(yy + zz, -xy, -xz),
            D3::new(-xy, xx + zz, -yz),
            D3::new(-xz, -yz, xx + yy),
        );
        Self { volume, com, inertia }
    }
}

/// Much faster than the standard one, which is meant for the keys that somebody may have chosen on purpose.
#[derive(Default)]
struct QuickHasher(u64);

impl Hasher for QuickHasher {
    fn write(&mut self, bytes: &[u8]) {
        for chunk in bytes.chunks(8) {
            let mut word = [0; 8];
            word[..chunk.len()].copy_from_slice(chunk);
            self.0 = (self.0.rotate_left(5) ^ u64::from_le_bytes(word)).wrapping_mul(0x517C_C1B7_2722_0A95);
        }
    }

    fn finish(&self) -> u64 {
        // The table uses the lowest bits, which are the least mixed ones.
        self.0 ^ self.0 >> 32
    }
}

type QuickMap<K, V> = HashMap<K, V, BuildHasherDefault<QuickHasher>>;

/// Merges the vertices that are at the same place, because tessellators emit every CAD face separately.
/// Returns the unique vertices and the new index of each of the original ones.
pub(crate) fn weld(verts: impl IntoIterator<Item = D3>, tolerance: f64) -> (Vec<D3>, Vec<u32>) {
    let mut unique: Vec<D3> = vec![];
    let mut grid: QuickMap<[i64; 3], u32> = QuickMap::default();
    // There may be several vertices near a point, but the same point always becomes the same one.
    let mut known: QuickMap<[u64; 3], u32> = QuickMap::default();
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
    // Zero may be negative.
    let bits = |v: D3| v.to_array().map(|x| (x + 0.0).to_bits());
    let remap = verts.into_iter().map(|v| *known.entry(bits(v)).or_insert_with(|| find(v))).collect();
    (unique, remap)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_same_point_is_welded_to_the_same_vertex() {
        // The second one is close to both of the others.
        let points = [0.0, 0.9, 1.8, 0.9].map(|x| D3::new(x * WELD, 0.0, 0.0));
        let (unique, remap) = weld(points, WELD);
        assert_eq!((unique.len(), remap), (2, vec![0, 0, 1, 0]));
    }

    /// Points all over a cube of this size.
    fn grid(size: f32) -> impl Iterator<Item = V3> {
        const COUNT: i32 = 24;
        let at = move |i: i32| (i as f32 + 0.37) / COUNT as f32 * size - size / 2.0;
        (0..COUNT.pow(3)).map(move |i| V3::new(at(i % COUNT), at(i / COUNT % COUNT), at(i / COUNT / COUNT)))
    }

    /// A box lacks some of its triangles, and nothing changes inside and outside.
    #[test]
    fn missing_flat_faces_are_replaced() {
        let cuboid = crate::shapes::cuboid(V3::splat(-10.0), V3::splat(10.0));
        let num = cuboid.tris.len();
        // One triangle, and two of them, which are adjacent, or opposite to each other, or neither.
        for (i, k) in (0..num).flat_map(|i| (i..num).map(move |k| (i, k))) {
            let mut part = cuboid.clone();
            part.tris = (0..num).filter(|t| ![i, k].contains(t)).map(|t| cuboid.tris[t]).collect();
            part.faces.clear();
            let mesh = CollisionMesh::new(&[part]);
            assert!(!mesh.caps.is_empty());
            let normal = |t: usize| normal(cuboid.tris[t].map(|v| cuboid.verts[v as usize])).unwrap();
            // The hole at an edge of the box is not flat.
            if normal(i).dot(normal(k)).abs() < 0.5 {
                continue;
            }
            for p in grid(40.0) {
                assert_eq!(mesh.contains(p), p.abs().max_element() < 10.0, "{i}, {k}, {p}");
            }
        }
    }

    /// A plate with a hole and a pin whose round or conical walls are missing. Neither the hole is filled nor the pin is emptied.
    #[test]
    fn missing_round_walls_are_replaced() {
        const COUNT: u32 = 40;
        let (radius, side, height) = (5.0, 10.0, 3.0);
        let plate = crate::shapes::plate_with_hole(side, radius, -height, height, COUNT);
        let pin = crate::shapes::cylinder(radius, -height, height, COUNT);
        for (shape, is_plate, taper) in
            [(&plate, true, 0.0), (&pin, false, 0.0), (&plate, true, 0.4), (&pin, false, 0.4)]
        {
            let mut part = shape.clone();
            let is_round = |v: &V3| (v.truncate().length() - radius).abs() < 1.0e-3;
            let round: Vec<bool> = part.verts.iter().map(is_round).collect();
            let verts = &part.verts;
            part.tris.retain(|t| {
                let n = normal(t.map(|v| verts[v as usize])).unwrap();
                !t.iter().all(|v| round[*v as usize]) || n.z.abs() > 0.5
            });
            assert_eq!(shape.tris.len() - part.tris.len(), 2 * COUNT as usize);
            for (v, _) in part.verts.iter_mut().zip(&round).filter(|(_, is_round)| **is_round) {
                let scale = 1.0 + taper * v.z / height;
                *v = V3::new(v.x * scale, v.y * scale, v.z);
            }
            let mesh = CollisionMesh::new(&[part]);
            for p in grid(30.0) {
                let (r, wall) = (p.truncate().length(), radius * (1.0 + taper * p.z / height));
                let in_plate = r > wall && p.x.abs().max(p.y.abs()) < side;
                let inside = p.z.abs() < height && if is_plate { in_plate } else { r < wall };
                // Nothing can be told between the chords and the circle.
                if (r - wall).abs() > 0.1 {
                    assert_eq!(mesh.contains(p), inside, "{is_plate}, {taper}, {p}");
                }
            }
        }
    }

    /// The caps close the surface for every ray, even if the hole is neither flat nor round. They are not a part of the shape.
    #[test]
    fn caps_only_close_the_surface() {
        let plate = crate::shapes::plate_with_hole(20.0, 5.0, -3.0, 3.0, 40);
        for step in [2, 3, 7] {
            let mut part = plate.clone();
            part.tris =
                plate.tris.iter().enumerate().filter(|(i, _)| i % step > 0).map(|(_, t)| *t).collect();
            part.faces.clear();
            let mesh = CollisionMesh::new(&[part.clone()]);
            assert_eq!(mesh.tris.len(), part.tris.len());
            let mut balance: HashMap<[[u32; 3]; 2], i32> = HashMap::new();
            for t in mesh.tris.iter().map(|t| t.v).chain(mesh.caps.iter().map(|(t, _)| *t)) {
                for k in 0..3 {
                    let [a, b] = [t[k], t[(k + 1) % 3]].map(|v| v.to_array().map(f32::to_bits));
                    *balance.entry([a.min(b), a.max(b)]).or_default() += if a < b { 1 } else { -1 };
                }
            }
            assert!(balance.values().all(|n| *n == 0), "{step}");
        }
    }
}
