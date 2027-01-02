//! JavaScript bindings of the simulation core.

mod heap;

use gerasim_core::geom::{CollisionMesh, D3, Part, V3};
use gerasim_core::mesh;
use gerasim_core::sim::{Feature, Group, Mass, MateKind, Path, RATE, Sim, State};
use gerasim_core::step::{Model, Node};
use gerasim_core::stl::Stl;
use gerasim_core::threemf;
use glam::{DMat4, DQuat};
use serde::de::value::StrDeserializer;
use serde::{Deserialize, Serialize};
use wasm_bindgen::prelude::*;

#[global_allocator]
static HEAP: heap::Heap = heap::Heap;

#[derive(Serialize)]
#[serde(rename_all = "camelCase")]
struct NodeInfo<'a> {
    name: &'a str,
    parent: Option<u32>,
    /// Column-major 4x4 matrix, mm.
    placement: [f64; 16],
    items: &'a [u32],
    colors: &'a [(u32, [f32; 4])],
    face_colors: &'a [(u32, u32, [f32; 4])],
    /// The root of the node only repeats what the largest root contains.
    copy: bool,
}

impl<'a> NodeInfo<'a> {
    fn new(n: &'a Node) -> Self {
        Self {
            name: &n.name,
            parent: n.parent,
            placement: n.placement.to_cols_array(),
            items: &n.items,
            colors: &n.colors,
            face_colors: &n.face_colors,
            copy: n.copy,
        }
    }
}

#[derive(Serialize)]
#[serde(rename_all = "camelCase")]
struct ItemInfo<'a> {
    name: &'a str,
    solid: bool,
    shapes: u32,
    faces: u32,
    color: Option<[f32; 4]>,
    face_colors: &'a [(u32, [f32; 4])],
    /// One of the vertices, if there are any.
    probe: Option<[f64; 3]>,
    detail: bool,
}

#[derive(Serialize)]
#[serde(rename_all = "camelCase")]
struct ModelInfo<'a> {
    nodes: Vec<NodeInfo<'a>>,
    items: Vec<ItemInfo<'a>>,
    chunks: &'a [Vec<u32>],
    /// Node and item of every occurrence of a detail, then the same for the solid that it belongs to.
    hosts: Vec<[u32; 4]>,
    lo: [f64; 3],
    hi: [f64; 3],
    tolerance: f64,
    detail_thickness: f64,
}

/// A STEP file split into pieces for the CAD kernel.
#[wasm_bindgen]
pub struct StepFile {
    model: Model,
    host: ((u32, u32), CollisionMesh),
}

fn shape(positions: &[f32], indices: &[u32]) -> Part {
    let verts = positions.as_chunks().0.iter().map(|p| V3::from_array(*p)).collect();
    Part { verts, tris: indices.as_chunks().0.to_vec(), ..Default::default() }
}

#[wasm_bindgen]
impl StepFile {
    #[wasm_bindgen(constructor)]
    pub fn new(text: Vec<u8>) -> Result<StepFile, JsError> {
        let model = Model::parse(text).map_err(|e| JsError::new(&e))?;
        Ok(StepFile { model, host: Default::default() })
    }

    /// Changes the thickness, mm, below which the items lying on or inside of larger ones are considered
    /// to be details that do not collide.
    pub fn classify(&mut self, thickness: f64) {
        self.model.classify(thickness);
    }

    /// Provides the mesh of a solid that has details for the methods below.
    pub fn set_host(&mut self, node: u32, item: u32, positions: &[f32], indices: &[u32]) {
        self.host = ((node, item), CollisionMesh::new(&[shape(positions, indices)]));
    }

    /// Details of the host that do not actually lie on or inside of it, so they have to be treated as
    /// independent items.
    pub fn detached(&self) -> Vec<u32> {
        self.model.detached(self.host.0, &self.host.1)
    }

    /// Details of the host that surround or cover its openings, which have to be checked with `is_supported`.
    pub fn spanning(&self) -> Vec<u32> {
        self.model.spanning(self.host.0, &self.host.1)
    }

    /// Whether the detail with the given mesh lies on or inside of the host entirely.
    pub fn is_supported(&self, detail: u32, positions: &[f32], indices: &[u32]) -> bool {
        self.model.is_supported(self.host.0, &self.host.1, detail, &shape(positions, indices))
    }

    /// The structure of the model as JSON.
    pub fn info(&self) -> Result<String, JsError> {
        let m = &self.model;
        let (lo, hi) = m.extent();
        let info = ModelInfo {
            nodes: m.nodes.iter().map(NodeInfo::new).collect(),
            items: m
                .items
                .iter()
                .map(|i| ItemInfo {
                    name: &i.name,
                    solid: i.solid,
                    shapes: i.shapes,
                    faces: i.faces,
                    color: i.color,
                    face_colors: &i.face_colors,
                    probe: i.probe.map(|p| p.to_array()),
                    detail: i.detail,
                })
                .collect(),
            chunks: &m.chunks,
            hosts: m.hosts.iter().map(|h| [h.detail.0, h.detail.1, h.host.0, h.host.1]).collect(),
            lo: lo.to_array(),
            hi: hi.to_array(),
            tolerance: m.suggested_tolerance(),
            detail_thickness: m.detail_thickness,
        };
        Ok(serde_json::to_string(&info)?)
    }

    /// Makes a self-contained STEP file out of the items of a chunk.
    pub fn extract(&self, items: &[u32]) -> Vec<u8> {
        self.model.extract(items)
    }
}

/// An STL or a 3MF file.
#[wasm_bindgen]
pub struct MeshFile {
    /// It has no units, so the model may have to be built again.
    stl: Option<Stl>,
    model: mesh::Model,
}

/// See `ItemMesh` in `model.ts`.
#[wasm_bindgen(getter_with_clone)]
pub struct FaceMesh {
    pub positions: Vec<f32>,
    pub normals: Vec<f32>,
    pub indices: Vec<u32>,
    #[wasm_bindgen(js_name = faceStarts)]
    pub face_starts: Vec<u32>,
    pub irregular: Vec<u32>,
    pub deviation: f64,
}

#[wasm_bindgen]
impl MeshFile {
    #[wasm_bindgen(constructor)]
    pub fn new(data: &[u8], is_stl: bool) -> Result<MeshFile, JsError> {
        let stl = is_stl.then(|| Stl::parse(data)).transpose().map_err(|e| JsError::new(&e))?;
        let model = match &stl {
            Some(stl) => stl.model(stl.suggested_scale()),
            None => threemf::parse(data).map_err(|e| JsError::new(&e))?,
        };
        Ok(Self { stl, model })
    }

    /// Number of millimeters in a unit that has been assumed if it is not defined by the file.
    pub fn suggested_scale(&self) -> Option<f64> {
        self.stl.as_ref().map(|s| s.suggested_scale())
    }

    /// Changes the number of millimeters in a unit if it is not defined by the file.
    pub fn rescale(&mut self, scale: f64) {
        if let Some(stl) = &self.stl {
            self.model = stl.model(scale);
        }
    }

    /// Finds the faces, which takes a while.
    pub fn recognize(&mut self) {
        self.model.recognize();
    }

    /// Number of shapes that were supposed to be subtracted from the others.
    pub fn num_negative(&self) -> u32 {
        self.model.num_negative
    }

    /// Whether the end of the file is missing.
    pub fn is_truncated(&self) -> bool {
        self.stl.as_ref().is_some_and(|s| s.is_truncated)
    }

    /// Same as that of a STEP file. There are no faces until they are recognized.
    pub fn info(&self) -> Result<String, JsError> {
        let m = &self.model;
        let info = ModelInfo {
            nodes: m.nodes.iter().map(NodeInfo::new).collect(),
            items: m
                .items
                .iter()
                .map(|i| ItemInfo {
                    name: "",
                    solid: i.closed,
                    shapes: 1,
                    faces: i.mesh.face_starts.len().saturating_sub(1) as u32,
                    color: None,
                    face_colors: &i.face_colors,
                    probe: None,
                    detail: false,
                })
                .collect(),
            chunks: &[],
            hosts: vec![],
            lo: m.lo.to_array(),
            hi: m.hi.to_array(),
            tolerance: 0.0,
            detail_thickness: 0.0,
        };
        Ok(serde_json::to_string(&info)?)
    }

    /// Number of triangles before the faces are recognized.
    pub fn num_triangles(&self) -> usize {
        self.model.items.iter().map(|i| i.triangles.tris.len()).sum()
    }

    /// Takes the mesh away.
    pub fn mesh(&mut self, item: u32) -> FaceMesh {
        let item = &mut self.model.items[item as usize];
        let mesh::Mesh { positions, normals, indices, face_starts } = std::mem::take(&mut item.mesh);
        let irregular = std::mem::take(&mut item.irregular);
        FaceMesh { positions, normals, indices, face_starts, irregular, deviation: item.deviation }
    }
}

#[wasm_bindgen]
pub struct Hit {
    pub body: u32,
    pub distance: f64,
    pub part: u32,
    pub triangle: u32,
    /// This is where the part is cut; the triangle is behind this point.
    pub on_cut: bool,
    point: V3,
}

#[wasm_bindgen]
impl Hit {
    /// In the frame of the body.
    #[wasm_bindgen(getter)]
    pub fn point(&self) -> Vec<f32> {
        self.point.to_array().to_vec()
    }
}

fn v3(v: &[f32]) -> V3 {
    V3::from_slice(v)
}

fn d3(v: &[f64]) -> D3 {
    D3::from_slice(v)
}

fn mate_kind(name: &str) -> Result<MateKind, JsError> {
    Ok(MateKind::deserialize(StrDeserializer::<serde_json::Error>::new(name))?)
}

/// See `World::add_mate`.
fn feature(body: u32, f: &[f32], facing: bool) -> Feature {
    Feature { body, point: v3(f), direction: v3(&f[3..]), facing }
}

/// Makes the calling web worker execute parts of the computations of the others that share its memory. This never returns.
#[wasm_bindgen]
pub fn help() {
    gerasim_core::pool::help();
}

/// The simulated world. Lengths are in millimeters, masses in grams, and Z is up.
#[wasm_bindgen]
#[derive(Default)]
pub struct World {
    sim: Sim,
    parts: Vec<Part>,
    groups: Vec<Group>,
}

#[wasm_bindgen]
impl World {
    #[wasm_bindgen(constructor)]
    pub fn new() -> Self {
        Self::default()
    }

    #[wasm_bindgen(getter)]
    pub fn rate(&self) -> f64 {
        RATE
    }

    /// Adds a part to the body being built. The matrix is column-major. The deviation is the largest
    /// distance between the triangles and the curved surfaces that they approximate. `face_starts` contains
    /// the index of the first triangle of each face. Surface models are not necessarily closed.
    #[allow(clippy::too_many_arguments)]
    pub fn add_part(
        &mut self,
        positions: &[f32],
        indices: &[u32],
        face_starts: &[u32],
        matrix: &[f64],
        deviation: f32,
        surface: bool,
    ) {
        let m = DMat4::from_cols_slice(matrix);
        let place = |p: &[f32; 3]| m.transform_point3(V3::from_array(*p).as_dvec3()).as_vec3();
        let verts = positions.as_chunks().0.iter().map(place).collect();
        // Mirrored parts have to be turned inside out.
        let size = m.determinant();
        let tris = indices.as_chunks().0.iter();
        let tris = tris.map(|&[a, b, c]| if size < 0.0 { [a, c, b] } else { [a, b, c] }).collect();
        let faces = face_starts.windows(2).enumerate();
        let faces = faces.flat_map(|(i, w)| std::iter::repeat_n(i as u32, (w[1] - w[0]) as usize)).collect();
        self.parts.push(Part { verts, tris, faces, deviation, surface, ..Default::default() });
    }

    /// Where to put the origin of a model with the given bounding box, such that its center is above the
    /// given point, and it is higher than whatever is already there.
    pub fn place(&self, lo: &[f64], hi: &[f64], x: f64, y: f64, lift: f64) -> Vec<f64> {
        self.sim.landing(d3(lo), d3(hi), [x, y], lift).to_array().to_vec()
    }

    /// Makes a body out of the parts added so far. `mass` is in grams if `total` is set, otherwise it is
    /// the density in kg/m^3. The offset is the position of the origin of the model in the world.
    /// Returns the identifier unless there is nothing to make the body of.
    pub fn add_body(&mut self, mass: f64, total: bool, offset: &[f64]) -> Option<u32> {
        let mass = if total { Mass::Total(mass) } else { Mass::Density(mass) };
        self.sim.add_body(std::mem::take(&mut self.parts), mass, d3(offset))
    }

    pub fn remove_body(&mut self, id: u32) {
        self.sim.remove_body(id);
    }

    /// Position of the origin of the model in the frame of the body.
    pub fn origin(&self, id: u32) -> Vec<f32> {
        self.sim.body(id).map_or(vec![], |b| b.origin.to_array().to_vec())
    }

    /// Volume of every part, mm^3.
    pub fn volumes(&self, id: u32) -> Vec<f64> {
        self.sim.volumes(id)
    }

    /// Divides some parts of a body into groups of those that touch each other; returns the number of the group of each.
    pub fn clusters(&self, id: u32, parts: &[u32]) -> Vec<u32> {
        let clusters = self.sim.clusters(id, parts);
        let index = |part: &u32| clusters.iter().position(|c| c.contains(part)).unwrap_or(0) as u32;
        parts.iter().map(index).collect()
    }

    /// The parts of a body that are the closest to any of the given ones, except for the excluded ones.
    pub fn closest_parts(&self, id: u32, own: &[u32], excluded: &[u32]) -> Vec<u32> {
        self.sim.closest_parts(id, own, excluded).into_iter().map(|(part, _)| part).collect()
    }

    pub fn mass(&self, id: u32) -> f64 {
        self.sim.body(id).map_or(0.0, |b| b.mass)
    }

    /// Sets the density of every part, kg/m^3.
    pub fn set_densities(&mut self, id: u32, densities: &[f64]) {
        self.sim.set_densities(id, densities);
    }

    pub fn set_fixed(&mut self, id: u32, fixed: bool) {
        self.sim.set_fixed(id, fixed);
    }

    /// Identifiers of all bodies.
    pub fn bodies(&self) -> Vec<u32> {
        self.sim.bodies().collect()
    }

    /// Identifiers of all mates.
    pub fn mates(&self) -> Vec<u32> {
        self.sim.mates().collect()
    }

    /// Position and rotation of the body, the same at the previous step, linear and angular velocity, the same at the
    /// previous step.
    pub fn state(&self, id: u32) -> Vec<f64> {
        let Some(s) = self.sim.state(id) else { return vec![] };
        let pose = |(p, q): (D3, DQuat)| p.to_array().into_iter().chain(q.to_array());
        let motion = |v: D3, w: D3| v.to_array().into_iter().chain(w.to_array());
        let motions = motion(s.velocity, s.spin).chain(motion(s.last.0, s.last.1));
        pose(s.pose).chain(pose(s.past)).chain(motions).collect()
    }

    /// Continues from the given state, see `state`.
    pub fn set_state(&mut self, id: u32, state: &[f64]) {
        let pose = |s: &[f64]| (d3(s), DQuat::from_slice(&s[3..]));
        let state = State {
            pose: pose(state),
            past: pose(&state[7..]),
            velocity: d3(&state[14..]),
            spin: d3(&state[17..]),
            last: (d3(&state[20..]), d3(&state[23..])),
        };
        self.sim.set_state(id, state);
    }

    /// What `raycast` ignores, for every part of the body: the highest bit is set if it is hidden, the next
    /// one if it is hollow, and the others tell which of the cuts apply to it.
    pub fn set_masks(&mut self, id: u32, masks: &[u32]) {
        self.sim.set_masks(id, masks.to_vec());
    }

    /// Four numbers for every cut: the normal and the offset of the plane, which are positive on the side that is left.
    pub fn set_cuts(&mut self, planes: &[f64]) {
        self.sim.set_cuts(planes.as_chunks::<4>().0.iter().map(|p| (d3(p), p[3])).collect());
    }

    /// Column-major matrix from the frame of the second body to that of the first one.
    pub fn relation(&self, first: u32, second: u32) -> Vec<f64> {
        let Some((shift, turn)) = self.sim.relation(first, second) else { return vec![] };
        DMat4::from_rotation_translation(turn, shift).to_cols_array().to_vec()
    }

    /// The parts added so far are going to be one of the bodies made by `regroup` instead of the given ones. They have to
    /// be given in the frame of the first one, see `relation`. The densities are given for every part, kg/m^3.
    pub fn end_group(&mut self, sources: &[u32], densities: &[f64], fixed: bool) {
        let parts = std::mem::take(&mut self.parts);
        self.groups.push(Group { sources: sources.to_vec(), parts, densities: densities.to_vec(), fixed });
    }

    /// Replaces bodies with others that are made of the same parts, see `end_group`; returns the identifiers. For every end
    /// of the mates that have to be preserved, there are the mate, which end it is, and the index of the group.
    pub fn regroup(&mut self, mates: &[u32]) -> Result<Vec<u32>, JsError> {
        let mates: Vec<_> = mates
            .as_chunks::<3>()
            .0
            .iter()
            .map(|&[m, end, group]| (m, end as usize, group as usize))
            .collect();
        self.sim.regroup(std::mem::take(&mut self.groups), &mates).map_err(JsError::new)
    }

    pub fn step(&mut self) {
        self.sim.step();
    }

    #[wasm_bindgen(getter)]
    pub fn idle(&self) -> bool {
        self.sim.is_idle()
    }

    #[wasm_bindgen(getter)]
    pub fn num_contacts(&self) -> usize {
        self.sim.num_contacts
    }

    /// Writes the position and the rotation of every body.
    pub fn write_poses(&self, out: &mut [f32]) {
        for (id, out) in out.as_chunks_mut::<7>().0.iter_mut().enumerate().take(self.sim.num_slots()) {
            if let Some(b) = self.sim.body(id as u32) {
                let (p, q) = (b.position.as_vec3(), b.rotation.as_quat());
                *out = [p.x, p.y, p.z, q.x, q.y, q.z, q.w];
            }
        }
    }

    pub fn raycast(&self, origin: &[f64], direction: &[f64]) -> Option<Hit> {
        let h = self.sim.raycast(d3(origin), d3(direction))?;
        let [part, triangle] = h.source;
        Some(Hit { body: h.body, distance: h.distance, part, triangle, on_cut: h.on_cut, point: h.point })
    }

    pub fn grab(&mut self, id: u32, anchor: &[f32]) -> bool {
        self.sim.grab(id, v3(anchor))
    }

    pub fn move_grab(&mut self, target: &[f64]) {
        self.sim.move_grab(d3(target));
    }

    /// Whether the held body is gripped firmly or hangs freely on the held point.
    pub fn grip(&mut self, firm: bool) {
        self.sim.grip(firm);
    }

    pub fn turn_grab(&mut self, rotation: &[f64]) {
        self.sim.turn_grab(d3(rotation));
    }

    pub fn release(&mut self) {
        self.sim.release();
    }

    /// Features are given by a point and a direction in the frame of the body. If the feature is a face,
    /// this is its outward normal, otherwise it is an axis whose sign does not matter.
    #[allow(clippy::too_many_arguments)]
    pub fn add_mate(
        &mut self,
        kind: &str,
        body_a: u32,
        feature_a: &[f32],
        facing_a: bool,
        body_b: u32,
        feature_b: &[f32],
        facing_b: bool,
    ) -> Result<u32, JsError> {
        let (a, b) = (feature(body_a, feature_a, facing_a), feature(body_b, feature_b, facing_b));
        self.sim.add_mate(mate_kind(kind)?, a, b).map_err(JsError::new)
    }

    /// Adds a mate that holds already, without moving anything. The ratio is that of a gear, a belt, or a rack: how many times
    /// faster than the first body the second one turns, each about its own axis, or its displacement per radian, mm.
    #[allow(clippy::too_many_arguments)]
    pub fn add_mate_in_place(
        &mut self,
        kind: &str,
        body_a: u32,
        feature_a: &[f32],
        facing_a: bool,
        body_b: u32,
        feature_b: &[f32],
        facing_b: bool,
        ratio: f64,
    ) -> Result<u32, JsError> {
        let (a, b) = (feature(body_a, feature_a, facing_a), feature(body_b, feature_b, facing_b));
        self.sim.add_mate_in_place(mate_kind(kind)?, a, b, ratio).map_err(JsError::new)
    }

    /// Adds a mate that permits the second body to move along one to three paths relative to the first one, beginning with the
    /// present poses. Every row contains a value, a displacement, and a rotation vector; `lengths` are the numbers of rows. The
    /// column-major matrix maps their coordinates to the frame of the first body.
    pub fn add_path(
        &mut self,
        body_a: u32,
        body_b: u32,
        matrix: &[f64],
        rows: &[f64],
        lengths: &[u32],
    ) -> Result<u32, JsError> {
        let (_, turn, shift) = DMat4::from_cols_slice(matrix).to_scale_rotation_translation();
        let mut rows =
            rows.as_chunks::<7>().0.iter().map(|r| (r[0], d3(&r[1..]), DQuat::from_scaled_axis(d3(&r[4..]))));
        let paths = lengths.iter().map(|&n| Path(rows.by_ref().take(n as usize).collect())).collect();
        self.sim.add_path([body_a, body_b], (shift, turn), paths).map_err(JsError::new)
    }

    /// The complete state of a mate as JSON.
    pub fn mate(&self, id: u32) -> Result<Option<String>, JsError> {
        Ok(self.sim.mate(id).map(serde_json::to_string).transpose()?)
    }

    /// Adds a mate obtained from `mate`; the bodies are not moved.
    pub fn restore_mate(&mut self, state: &str) -> Result<u32, JsError> {
        self.sim.restore_mate(serde_json::from_str(state)?).map_err(JsError::new)
    }

    /// The contacts that have to be restored along with the bodies. For every pair of them, these are the
    /// two identifiers, the number of contacts, and seven numbers for each of the contacts.
    pub fn contact_history(&self) -> Vec<f32> {
        let mut out = vec![];
        for ([a, b], history) in self.sim.contact_history() {
            out.extend([a as f32, b as f32, history.len() as f32]);
            for (p, n, dist) in history {
                out.extend(p.to_array().into_iter().chain(n.to_array()).chain([dist]));
            }
        }
        out
    }

    /// Restores the contacts of a pair of bodies, which are given in the frame of the first one.
    pub fn restore_contacts(&mut self, a: u32, b: u32, contacts: &[f32]) {
        let contacts = contacts.as_chunks::<7>().0.iter();
        self.sim.restore_contacts([a, b], contacts.map(|c| (v3(&c[..3]), v3(&c[3..6]), c[6])));
    }

    /// Turns one of the mated bodies over.
    pub fn flip_mate(&mut self, id: u32) {
        self.sim.flip_mate(id);
    }

    /// Sets the distance between the faces of a coplanar mate.
    pub fn set_mate_distance(&mut self, id: u32, distance: f64) {
        self.sim.set_mate_distance(id, distance);
    }

    /// The mates that contradict something, so the bodies are not where they should be.
    pub fn unsatisfied_mates(&self) -> Vec<u32> {
        self.sim.unsatisfied_mates()
    }

    pub fn remove_mate(&mut self, id: u32) {
        self.sim.remove_mate(id);
    }

    /// Finds the contacts without moving anything.
    pub fn refresh(&mut self) {
        self.sim.refresh();
    }

    /// Positions of the contacts that carry load.
    pub fn contacts(&self) -> Vec<f32> {
        self.sim.contacts()
    }
}
