//! A light STEP (ISO 10303-21) reader that extracts the product structure, colors and extents, and
//! cuts the file into small independent files for the CAD kernel.
//!
//! The kernel needs about a third of a second per megabyte and gigabytes of memory for a detailed
//! circuit board, which does not fit into a browser tab. Everything except the geometry itself is
//! therefore read here, and the solids are handed over in pieces that can be processed in parallel.

use crate::geom::{CollisionMesh, Part};
use glam::{DMat3, DMat4, DVec3};
use std::collections::{BTreeMap, HashMap, HashSet};

type Id = u32;

#[derive(Clone, Debug, PartialEq)]
enum Arg<'a> {
    Ref(Id),
    Num(f64),
    Str(&'a [u8]),
    Word(&'a [u8]),
    List(Vec<Arg<'a>>),
    None,
}

impl<'a> Arg<'a> {
    fn id(&self) -> Option<Id> {
        if let Arg::Ref(i) = self { Some(*i) } else { None }
    }
    fn num(&self) -> Option<f64> {
        if let Arg::Num(x) = self { Some(*x) } else { None }
    }
    fn list(&self) -> &[Arg<'a>] {
        if let Arg::List(v) = self { v } else { &[] }
    }
    fn text(&self) -> String {
        if let Arg::Str(s) = self { decode(s) } else { String::new() }
    }
}

/// One `NAME(args)` record; a complex entity has several.
struct Record<'a> {
    name: &'a [u8],
    args: Vec<Arg<'a>>,
}

struct Entity<'a>(Vec<Record<'a>>);

impl<'a> Entity<'a> {
    fn args(&self, name: &str) -> Option<&[Arg<'a>]> {
        self.0.iter().find(|r| r.name == name.as_bytes()).map(|r| &r.args[..])
    }
    fn name(&self) -> &'a [u8] {
        self.0.first().map_or(b"", |r| r.name)
    }
    fn first(&self) -> &[Arg<'a>] {
        self.0.first().map_or(&[], |r| &r.args)
    }
}

/// Entity types that have to be found without following references.
const INDEXED: &[&str] = &[
    "SHAPE_DEFINITION_REPRESENTATION",
    "SHAPE_REPRESENTATION_RELATIONSHIP",
    "NEXT_ASSEMBLY_USAGE_OCCURRENCE",
    "CONTEXT_DEPENDENT_SHAPE_REPRESENTATION",
    "STYLED_ITEM",
    "OVER_RIDING_STYLED_ITEM",
];

struct File {
    text: Vec<u8>,
    header: std::ops::Range<usize>,
    /// Position of the text following the equals sign for each identifier, zero if undefined.
    offsets: Vec<u32>,
    index: HashMap<&'static str, Vec<Id>>,
}

impl File {
    fn new(text: Vec<u8>) -> Result<Self, String> {
        let header = memchr::memmem::find(&text, b"HEADER;").ok_or("not a STEP file")?;
        // The same word may occur in the strings of the header.
        let mut data = header;
        while word(&text, data) != b"DATA" {
            let end = statement_end(&text, data).ok_or("no data section in the STEP file")?;
            data = skip_space(&text, end + 1);
        }
        if text.len() > u32::MAX as usize {
            return Err("the file is too large".into());
        }
        let mut offsets = vec![0; text.len() / 32];
        let mut index: HashMap<_, Vec<Id>> = HashMap::new();
        let mut pos = data;
        while let Some(end) = statement_end(&text, pos) {
            let start = skip_space(&text, pos);
            pos = end + 1;
            if text.get(start) != Some(&b'#') {
                continue; // ENDSEC, another DATA section, etc.
            }
            let (id, next) = number(&text, start + 1);
            let next = skip_space(&text, next);
            if text.get(next) != Some(&b'=') {
                continue;
            }
            let body = skip_space(&text, next + 1);
            let i = id as usize;
            if i >= offsets.len() {
                if i > 64 * text.len() {
                    return Err("invalid entity identifier".into());
                }
                offsets.resize(i + i / 2 + 1, 0);
            }
            offsets[i] = body as u32;
            if text[body] == b'(' {
                // The only complex entities of interest are the placements of components, which are
                // reached by reference.
                continue;
            }
            let word = word(&text, body);
            // Quick rejection: all the names of interest are long except for STYLED_ITEM.
            if (word.len() == 11 || word.len() >= 23)
                && let Some(name) = INDEXED.iter().find(|n| n.as_bytes() == word)
            {
                index.entry(*name).or_default().push(id);
            }
        }
        Ok(Self { text, header: header..data, offsets, index })
    }

    fn all(&self, name: &str) -> &[Id] {
        self.index.get(name).map_or(&[], |v| v)
    }

    fn body(&self, id: Id) -> Option<usize> {
        self.offsets.get(id as usize).map(|&x| x as usize).filter(|&x| x != 0)
    }

    fn type_name(&self, id: Id) -> &[u8] {
        self.body(id).map_or(b"", |p| word(&self.text, p))
    }

    fn entity(&self, id: Id) -> Entity<'_> {
        let mut records = vec![];
        if let Some(mut pos) = self.body(id) {
            let t = &self.text;
            let complex = t[pos] == b'(';
            if complex {
                pos = skip_space(t, pos + 1);
            }
            loop {
                let name = word(t, pos);
                pos = skip_space(t, pos + name.len());
                if name.is_empty() || t.get(pos) != Some(&b'(') {
                    break;
                }
                let (args, next) = parse_list(t, pos + 1);
                records.push(Record { name, args });
                pos = skip_space(t, next);
                if !complex {
                    break;
                }
            }
        }
        Entity(records)
    }

    /// Calls the function for every reference made by the entity.
    fn references(&self, id: Id, mut f: impl FnMut(Id)) {
        let Some(start) = self.body(id) else { return };
        let Some(end) = statement_end(&self.text, start) else { return };
        let t = &self.text[..end];
        let mut pos = start;
        while let Some(i) = memchr::memchr3(b'#', b'\'', b'/', &t[pos..]) {
            pos += i + 1;
            match t[pos - 1] {
                b'#' => {
                    let (id, next) = number(t, pos);
                    pos = next;
                    f(id);
                }
                b'\'' => pos = memchr::memchr(b'\'', &t[pos..]).map_or(end, |i| pos + i + 1),
                _ => pos = skip_space(t, pos - 1).max(pos), // This may be a comment.
            }
        }
    }

    fn point(&self, id: Id) -> Option<DVec3> {
        let e = self.entity(id);
        let xyz = e.first().get(1)?.list();
        Some(DVec3::new(xyz.first()?.num()?, xyz.get(1)?.num()?, xyz.get(2)?.num()?))
    }

    /// Bounding box of an item that consists of closed surfaces. It may be too large if they are free-form ones.
    fn closed_box(&self, item: Id) -> (DVec3, DVec3) {
        let (mut lo, mut hi) = (DVec3::INFINITY, DVec3::NEG_INFINITY);
        let mut include = |p: DVec3, r: DVec3| (lo, hi) = (lo.min(p - r), hi.max(p + r));
        let (mut stack, mut seen) = (vec![item], HashSet::new());
        while let Some(id) = stack.pop() {
            if !seen.insert(id) {
                continue;
            }
            let e = self.entity(id);
            let round = ["SPHERICAL_SURFACE", "TOROIDAL_SURFACE"].iter().find_map(|name| e.args(name));
            if let Some(a) = round {
                let radius = |i: usize| a.get(i).and_then(Arg::num).unwrap_or(0.0);
                if let Some(m) = arg_id(a, 1).and_then(|p| self.placement(p, 1.0)) {
                    // The axis of a ring; a ball is a ring whose larger radius is zero.
                    let axis = m.z_axis.truncate();
                    let (major, minor) = if a.len() > 3 { (radius(2), radius(3)) } else { (0.0, radius(2)) };
                    let across = axis.to_array().map(|x| (1.0 - x * x).max(0.0).sqrt());
                    include(m.w_axis.truncate(), DVec3::from(across) * major + minor);
                }
                continue;
            }
            // These are the control points of free-form surfaces, among other things.
            if let Some(p) = self.point(id).filter(|_| e.name() == b"CARTESIAN_POINT") {
                include(p, DVec3::ZERO);
            }
            self.references(id, |r| stack.push(r));
        }
        (lo, hi)
    }

    /// Placement and radii of a `CIRCLE` or an `ELLIPSE`.
    fn ellipse(&self, id: Id) -> Option<(DMat4, [f64; 2])> {
        let e = self.entity(id);
        let a = e.args("CIRCLE").or_else(|| e.args("ELLIPSE"))?;
        let radius = a.get(2)?.num()?;
        let other = a.get(3).and_then(Arg::num).unwrap_or(radius);
        let placement = self.placement(arg_id(a, 1)?, 1.0)?;
        (radius > 0.0 && other > 0.0).then_some((placement, [radius, other]))
    }

    fn vertex(&self, id: Id) -> Option<DVec3> {
        self.point(arg_id(self.entity(id).first(), 1)?)
    }

    /// Bounding box of an edge. It is exact for lines and arcs, otherwise it may be too large.
    /// The outermost points of arcs are added to `extremes`.
    fn edge_box(&self, edge: Id, extremes: &mut Vec<DVec3>) -> Option<(DVec3, DVec3)> {
        let e = self.entity(edge);
        let mut ends = [self.vertex(arg_id(e.first(), 1)?)?, self.vertex(arg_id(e.first(), 2)?)?];
        let forward = !matches!(e.first().get(4), Some(Arg::Word(b".F.")));
        // The curve may be accompanied by its projections on the adjacent surfaces.
        let mut curve = arg_id(e.first(), 3)?;
        while matches!(self.type_name(curve), b"SURFACE_CURVE" | b"SEAM_CURVE" | b"INTERSECTION_CURVE") {
            curve = arg_id(self.entity(curve).first(), 1)?;
        }
        let (mut lo, mut hi) = (ends[0].min(ends[1]), ends[0].max(ends[1]));
        if self.type_name(curve) == b"LINE" {
            return Some((lo, hi));
        }
        if let Some((m, [a, b])) = self.ellipse(curve) {
            if !forward {
                ends.swap(0, 1);
            }
            // The curve is `center + x * a * cos(t) + y * b * sin(t)`.
            let center = m.w_axis.truncate();
            let (x, y) = (m.x_axis.truncate() * a, m.y_axis.truncate() * b);
            let parameter = |p: DVec3| {
                let d = p - center;
                (d.dot(y) / (b * b)).atan2(d.dot(x) / (a * a))
            };
            let start = parameter(ends[0]);
            let from_start = |t: f64| (t - start).rem_euclid(std::f64::consts::TAU);
            let closed = ends[0].distance(ends[1]) < 1.0e-6 * a.max(b);
            let end = if closed { std::f64::consts::TAU } else { from_start(parameter(ends[1])) };
            for k in 0..3 {
                // If the arc is across the axis, all of its points are at the same level.
                if x[k].hypot(y[k]) < 1.0e-6 * a.max(b) {
                    continue;
                }
                let t = y[k].atan2(x[k]);
                for t in [t, t + std::f64::consts::PI].into_iter().filter(|&t| from_start(t) <= end) {
                    let p = center + x * t.cos() + y * t.sin();
                    (lo, hi) = (lo.min(p), hi.max(p));
                    extremes.push(p);
                }
            }
            return Some((lo, hi));
        }
        // A spline is within the hull of its control points.
        let mut stack = vec![(curve, 0)];
        while let Some((id, depth)) = stack.pop() {
            if let Some(p) = self.point(id).filter(|_| self.type_name(id) == b"CARTESIAN_POINT") {
                (lo, hi) = (lo.min(p), hi.max(p));
            } else if depth < 3 {
                self.references(id, |r| stack.push((r, depth + 1)));
            }
        }
        Some((lo, hi))
    }

    /// `AXIS2_PLACEMENT_3D` as a matrix, with the translation scaled.
    fn placement(&self, id: Id, scale: f64) -> Option<DMat4> {
        let e = self.entity(id);
        let a = e.args("AXIS2_PLACEMENT_3D")?;
        let origin = self.point(a.get(1)?.id()?)? * scale;
        let dir = |i: usize| a.get(i).and_then(Arg::id).and_then(|i| self.point(i));
        let z = dir(2).unwrap_or(DVec3::Z).normalize_or(DVec3::Z);
        let x = dir(3).unwrap_or(if z.x.abs() < 0.9 { DVec3::X } else { DVec3::Y });
        let x = (x - z * x.dot(z)).normalize_or(z.any_orthonormal_vector());
        Some(DMat4::from_mat3_translation(DMat3::from_cols(x, z.cross(x), z), origin))
    }

    /// `CARTESIAN_TRANSFORMATION_OPERATOR_3D` as a matrix, with the translation scaled. It may scale and mirror.
    fn operator(&self, id: Id, scale: f64) -> Option<DMat4> {
        let e = self.entity(id);
        // It may be written as a complex entity, where the third axis is separate.
        let last = e.args("CARTESIAN_TRANSFORMATION_OPERATOR_3D")?;
        let a = e.args("CARTESIAN_TRANSFORMATION_OPERATOR").unwrap_or(last);
        let is_point = |a: &Arg| a.id().is_some_and(|i| self.type_name(i) == b"CARTESIAN_POINT");
        let origin = a.iter().position(is_point)?;
        let dir = |a: Option<&Arg>| a.and_then(Arg::id).and_then(|i| self.point(i));
        let before = |k: usize| dir(origin.checked_sub(k).and_then(|i| a.get(i)));
        let z = dir(last.last().filter(|a| !is_point(a))).unwrap_or(DVec3::Z).normalize_or(DVec3::Z);
        let x = before(2).unwrap_or(if z.x.abs() < 0.9 { DVec3::X } else { DVec3::Y });
        let x = (x - z * x.dot(z)).normalize_or(z.any_orthonormal_vector());
        let y = z.cross(x);
        let y = if before(1).is_some_and(|d| d.dot(y) < 0.0) { -y } else { y };
        let factor = a.get(origin + 1).and_then(Arg::num).filter(|&f| f > 0.0).unwrap_or(1.0);
        let origin = self.point(a[origin].id()?)? * scale;
        Some(DMat4::from_mat3_translation(DMat3::from_cols(x, y, z) * factor, origin))
    }
}

fn skip_space(t: &[u8], mut i: usize) -> usize {
    loop {
        match t.get(i) {
            Some(c) if c.is_ascii_whitespace() => i += 1,
            Some(b'/') if t.get(i + 1) == Some(&b'*') => {
                i = memchr::memmem::find(&t[i + 2..], b"*/").map_or(t.len(), |n| i + n + 4);
            }
            _ => return i,
        }
    }
}

fn number(t: &[u8], mut i: usize) -> (Id, usize) {
    let mut id: Id = 0;
    while let Some(c @ b'0'..=b'9') = t.get(i) {
        id = id.saturating_mul(10).saturating_add((c - b'0') as Id);
        i += 1;
    }
    (id, i)
}

fn word(t: &[u8], start: usize) -> &[u8] {
    let is_word = |c: &u8| c.is_ascii_alphanumeric() || matches!(c, b'_' | b'-' | b'.' | b'+');
    let len = t[start..].iter().take_while(|c| is_word(c)).count();
    &t[start..start + len]
}

/// Position of the semicolon that terminates the statement.
fn statement_end(t: &[u8], mut i: usize) -> Option<usize> {
    loop {
        i += memchr::memchr3(b';', b'\'', b'*', &t[i..])?;
        match t[i] {
            b';' => return Some(i),
            b'\'' => i += memchr::memchr(b'\'', &t[i + 1..])? + 2,
            _ if t[i - 1] == b'/' => i += memchr::memmem::find(&t[i + 1..], b"*/")? + 3,
            _ => i += 1, // A derived attribute.
        }
    }
}

/// Parses the arguments up to the closing parenthesis; returns the position after it.
fn parse_list(t: &[u8], mut i: usize) -> (Vec<Arg<'_>>, usize) {
    let mut out = vec![];
    loop {
        i = skip_space(t, i);
        match t.get(i) {
            None | Some(b';') => return (out, i),
            Some(b')') => return (out, i + 1),
            Some(b',') => i += 1,
            Some(b'(') => {
                let (list, next) = parse_list(t, i + 1);
                out.push(Arg::List(list));
                i = next;
            }
            Some(b'#') => {
                let (id, next) = number(t, i + 1);
                out.push(Arg::Ref(id));
                i = next;
            }
            Some(b'\'') => {
                let start = i + 1;
                i = start;
                loop {
                    i += memchr::memchr(b'\'', &t[i..]).unwrap_or(t.len() - i);
                    if t.get(i + 1) != Some(&b'\'') {
                        break;
                    }
                    i += 2;
                }
                let end = i.min(t.len());
                out.push(Arg::Str(&t[start..end]));
                i = end + 1;
            }
            Some(b'$' | b'*') => {
                out.push(Arg::None);
                i += 1;
            }
            Some(_) => {
                let w = word(t, i);
                if w.is_empty() {
                    i += 1;
                    continue;
                }
                i += w.len();
                let parsed = std::str::from_utf8(w).ok().and_then(|s| s.parse().ok());
                match parsed {
                    // Some words are numbers too, such as `INF`.
                    Some(x) if !w[0].is_ascii_alphabetic() => out.push(Arg::Num(x)),
                    _ => out.push(Arg::Word(w)),
                }
            }
        }
    }
}

/// Decodes the escape sequences of ISO 10303-21 strings.
fn decode(s: &[u8]) -> String {
    // Long strings are divided into lines, possibly in the middle of a character.
    let s: Vec<u8> = s.iter().copied().filter(|c| !matches!(c, b'\r' | b'\n')).collect();
    let raw = String::from_utf8_lossy(&s).replace("''", "'");
    let mut out = String::new();
    let mut rest = &raw[..];
    while let Some(i) = rest.find('\\') {
        out.push_str(&rest[..i]);
        rest = &rest[i..];
        let hex = |s: &str| u32::from_str_radix(s, 16).ok();
        let wide = |digits: usize| {
            let end = rest.find("\\X0\\")?;
            let codes: Option<Vec<u32>> = rest
                .get(4..end)?
                .as_bytes()
                .chunks(digits)
                .map(|c| hex(std::str::from_utf8(c).ok()?))
                .collect();
            Some((codes?, end + 4))
        };
        let (text, used) = if rest.starts_with("\\X2\\")
            && let Some((codes, used)) = wide(4)
        {
            let units: Vec<u16> = codes.iter().map(|&c| c as u16).collect();
            (String::from_utf16_lossy(&units), used)
        } else if rest.starts_with("\\X4\\")
            && let Some((codes, used)) = wide(8)
        {
            (codes.iter().filter_map(|&c| char::from_u32(c)).collect(), used)
        } else if rest.starts_with("\\X\\")
            && let Some(c) = rest.get(3..5).and_then(hex)
        {
            (char::from_u32(c).map(String::from).unwrap_or_default(), 5)
        } else if rest.starts_with("\\S\\")
            && let Some(c) = rest[3..].chars().next()
        {
            (char::from_u32(c as u32 + 128).map(String::from).unwrap_or_default(), 3 + c.len_utf8())
        } else {
            ("\\".into(), 1)
        };
        out.push_str(&text);
        rest = &rest[used..];
    }
    out + rest
}

/// Red, green, blue, and opacity.
pub type Color = [f32; 4];

/// A solid or a surface model in the coordinate system of its product.
#[derive(Clone, Debug)]
pub struct Item {
    id: Id,
    /// It is often empty.
    pub name: String,
    context: Id,
    /// Millimeters per length unit.
    scale: f64,
    pub solid: bool,
    /// Number of solids or shells that the kernel is expected to produce.
    pub shapes: u32,
    pub faces: u32,
    /// Bounding box, mm. It is an estimate if some of the surfaces are curved in two directions.
    pub lo: DVec3,
    pub hi: DVec3,
    /// The surfaces may protrude beyond the edges that bound them.
    bulging: bool,
    /// Several outermost vertices.
    pub samples: Vec<DVec3>,
    /// One of the vertices, if there are any.
    pub probe: Option<DVec3>,
    /// Red, green, blue, and opacity.
    pub color: Option<Color>,
    /// Colors of the individual faces by their index.
    pub face_colors: Vec<(u32, Color)>,
    /// The item is a thin layer on or inside of a larger solid, so it is irrelevant for collisions.
    pub detail: bool,
    bytes: usize,
}

/// A node of the assembly tree.
#[derive(Clone, Debug)]
pub struct Node {
    /// Name of this occurrence, such as a reference designator.
    pub name: String,
    pub parent: Option<u32>,
    /// Placement in the root coordinate system, mm.
    pub placement: DMat4,
    pub items: Vec<u32>,
    /// Colors of the items that are different in this occurrence.
    pub colors: Vec<(u32, Color)>,
    /// Same for the individual faces: the item, the index of the face, and the color. The last one takes precedence.
    pub face_colors: Vec<(u32, u32, Color)>,
    /// The node belongs to a root that only repeats what the largest one contains, see `mark_copies`.
    pub copy: bool,
    /// `NEXT_ASSEMBLY_USAGE_OCCURRENCE` that it has been made of.
    pub(crate) occurrence: Option<Id>,
}

/// Possible default thicknesses of the details, mm. The first one is used unless the model is complex.
const DETAIL_THICKNESS: [f64; 5] = [0.1, 0.15, 0.2, 0.3, 0.5];
/// Number of faces that is certainly not a problem.
const FACE_BUDGET: u64 = 40_000;

pub struct Model {
    file: File,
    pub nodes: Vec<Node>,
    pub items: Vec<Item>,
    /// Items grouped for processing, in the order of importance.
    pub chunks: Vec<Vec<u32>>,
    /// Occurrences of the detail items along with those of the solids that they belong to.
    pub hosts: Vec<Host>,
    /// Thickness of the details that the current classification is based on, mm.
    pub detail_thickness: f64,
}

/// An occurrence is a node and one of its items.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub struct Host {
    pub detail: (u32, u32),
    pub host: (u32, u32),
}

impl Model {
    pub fn parse(text: Vec<u8>) -> Result<Self, String> {
        let file = File::new(text)?;
        let mut model =
            Self { file, nodes: vec![], items: vec![], chunks: vec![], hosts: vec![], detail_thickness: 0.0 };
        model.build_tree()?;
        model.measure();
        model.read_colors();
        // Complex models are simplified more, but only if it helps.
        let counts = DETAIL_THICKNESS.map(|t| {
            model.find_details(t);
            model.num_colliding_faces()
        });
        let acceptable = FACE_BUDGET.max(counts[counts.len() - 1] * 3 / 2);
        let best = counts.iter().position(|&n| n <= acceptable).unwrap_or(0);
        model.classify(DETAIL_THICKNESS[best]);
        Ok(model)
    }

    /// Changes the thickness of the details, see `find_details`.
    pub fn classify(&mut self, thickness: f64) {
        self.detail_thickness = thickness;
        self.find_details(thickness);
        self.make_chunks();
    }

    /// The classification is based on bounding boxes, which may be deceptive. Given the mesh of a host,
    /// finds its details whose outermost points do not actually lie on or inside of it.
    pub fn detached(&self, host: (u32, u32), mesh: &CollisionMesh) -> Vec<u32> {
        self.select_details(host, mesh, |item, _, on_host| {
            !item.samples.iter().all(|p| on_host(*p, self.detail_thickness))
        })
    }

    /// Finds the details that surround an opening of the host or cover it. The latter ones are found with
    /// `is_supported`. The complex ones are presumed to be prints, coatings, and the like, which are not worth
    /// the time.
    pub fn spanning(&self, host: (u32, u32), mesh: &CollisionMesh) -> Vec<u32> {
        self.select_details(host, mesh, |item, scale, on_host| {
            item.bytes <= MAX_COVER_SIZE && !self.openings(item, scale, on_host).is_empty()
        })
    }

    /// Whether the detail does not cover any openings of the host, except for small ones.
    pub fn is_supported(&self, host: (u32, u32), mesh: &CollisionMesh, detail: u32, shape: &Part) -> bool {
        let shape = CollisionMesh::new(std::slice::from_ref(shape));
        let covering = self.select_details(host, mesh, |item, scale, on_host| {
            let covers = |p: &DVec3| shape.is_near(p.as_vec3(), (self.detail_thickness / scale) as f32);
            std::ptr::eq(item, &self.items[detail as usize])
                && self.openings(item, scale, on_host).iter().any(covers)
        });
        covering.is_empty()
    }

    /// Points in the plane of a thin layer, within its bounding box, under and around which there is no host.
    fn openings(&self, item: &Item, scale: f64, on_host: &dyn Fn(DVec3, f64) -> bool) -> Vec<DVec3> {
        const DIRECTIONS: usize = 8;
        let reach = OPENING / scale;
        let size = item.hi - item.lo;
        let count = size.to_array().map(|x| (x / reach).ceil().clamp(1.0, 256.0) as u32);
        let at = |k: usize, i: u32| item.lo[k] + size[k] * (i as f64 + 0.5) / count[k] as f64;
        let grid = (0..count[0])
            .flat_map(|x| (0..count[1]).flat_map(move |y| (0..count[2]).map(move |z| [x, y, z])));
        let grid = grid.map(|i| DVec3::from([0, 1, 2].map(|k| at(k, i[k]))));
        let [u, v] = [1, 2].map(|k| DVec3::AXES[(size.min_position() + k) % 3]);
        let around = (0..DIRECTIONS).map(|k| {
            let (sin, cos) = (k as f64 * std::f64::consts::TAU / DIRECTIONS as f64).sin_cos();
            (u * cos + v * sin) * reach
        });
        let around: Vec<DVec3> = std::iter::once(DVec3::ZERO).chain(around).collect();
        grid.filter(|p| around.iter().all(|d| !on_host(p + d, self.detail_thickness))).collect()
    }

    /// Finds the details of the host that meet the condition. It is given the scale of the detail, and a function that
    /// tells whether a point of the detail is inside of the host or within the given distance from it, mm.
    fn select_details(
        &self,
        host: (u32, u32),
        mesh: &CollisionMesh,
        condition: impl Fn(&Item, f64, &dyn Fn(DVec3, f64) -> bool) -> bool,
    ) -> Vec<u32> {
        let from_root = self.nodes[host.0 as usize].placement.inverse();
        let scale = scale_of(&from_root);
        let details = self.hosts.iter().filter(|h| h.host == host).map(|h| h.detail);
        let selected = details.filter(|(node, item)| {
            let placement = &self.nodes[*node as usize].placement;
            let m = from_root * *placement;
            condition(&self.items[*item as usize], scale_of(placement), &|p, distance| {
                let p = m.transform_point3(p).as_vec3();
                mesh.is_near(p, (distance * scale) as f32) || mesh.contains(p)
            })
        });
        let mut out: Vec<u32> = selected.map(|(_, item)| item).collect();
        out.sort_unstable();
        out.dedup();
        out
    }

    fn num_colliding_faces(&self) -> u64 {
        let items = self.nodes.iter().flat_map(|n| &n.items).map(|&i| &self.items[i as usize]);
        items.filter(|i| !i.detail).map(|i| i.faces as u64).sum()
    }

    /// Finds the items that are thinner than specified, mm, and lie on or inside of a larger solid.
    /// They make a negligible difference in collisions but there may be a lot of them.
    fn find_details(&mut self, thickness: f64) {
        struct Occurrence {
            id: (u32, u32),
            lo: DVec3,
            hi: DVec3,
            volume: f64,
        }
        let mut all: Vec<Occurrence> = vec![];
        for (n, node) in self.nodes.iter().enumerate() {
            for &i in &node.items {
                let (lo, hi) =
                    transform_box(&node.placement, self.items[i as usize].lo, self.items[i as usize].hi);
                let volume = (hi - lo).element_product();
                all.push(Occurrence { id: (n as u32, i), lo, hi, volume });
            }
        }
        // The smallest suitable host is preferred, such that it is not the case that contains everything.
        let mut solids: Vec<&Occurrence> = all.iter().filter(|o| self.items[o.id.1 as usize].solid).collect();
        solids.sort_by(|a, b| a.volume.total_cmp(&b.volume));
        let margin = DVec3::splat(thickness);
        let find = |lo: DVec3, hi: DVec3, volume: f64| {
            let start = solids.partition_point(|s| s.volume <= volume * (1.0 + 1.0e-9));
            let fits = |s: &&&Occurrence| (s.lo - margin).cmple(lo).all() && (s.hi + margin).cmpge(hi).all();
            solids[start..].iter().find(fits).map(|s| s.id)
        };
        let thin = |(node, i): (u32, u32)| {
            let item = &self.items[i as usize];
            let scale = scale_of(&self.nodes[node as usize].placement);
            !item.bulging && (item.hi - item.lo).min_element() * scale < thickness
        };

        let mut hosts: HashMap<(u32, u32), (u32, u32)> = HashMap::new();
        for siblings in all.chunk_by(|a, b| a.id.0 == b.id.0) {
            let details: Vec<&Occurrence> = siblings.iter().filter(|o| thin(o.id)).collect();
            // Parts of the same component most likely belong to the same host.
            let lo = details.iter().fold(DVec3::INFINITY, |a, o| a.min(o.lo));
            let hi = details.iter().fold(DVec3::NEG_INFINITY, |a, o| a.max(o.hi));
            let largest = details.iter().map(|o| o.volume).fold(0.0, f64::max);
            let common = if details.is_empty() { None } else { find(lo, hi, largest) };
            for o in details {
                if let Some(host) = common.or_else(|| find(o.lo, o.hi, o.volume)) {
                    hosts.insert(o.id, host);
                }
            }
        }

        // An item collides if any of its occurrences does.
        self.items.iter_mut().for_each(|i| i.detail = true);
        for o in all.iter().filter(|o| !hosts.contains_key(&o.id)) {
            self.items[o.id.1 as usize].detail = false;
        }
        self.hosts.clear();
        for o in all.iter().filter(|o| self.items[o.id.1 as usize].detail) {
            // Hosts are ever larger, so this terminates.
            let mut host = hosts[&o.id];
            while self.items[host.1 as usize].detail {
                host = hosts[&host];
            }
            self.hosts.push(Host { detail: o.id, host });
        }
    }

    fn build_tree(&mut self) -> Result<(), String> {
        let f = &self.file;
        // Product definition -> representations.
        let mut reps: HashMap<Id, Vec<Id>> = HashMap::new();
        for &sdr in f.all("SHAPE_DEFINITION_REPRESENTATION") {
            let e = f.entity(sdr);
            let (Some(pds), Some(rep)) = (arg_id(e.first(), 0), arg_id(e.first(), 1)) else { continue };
            // There are also the shapes of component placements and of individual features.
            let definition = arg_id(f.entity(pds).first(), 2);
            if let Some(def) = definition.filter(|&d| is_product_definition(f.type_name(d))) {
                reps.entry(def).or_default().push(rep);
            }
        }
        // Component occurrence -> relationship that places it.
        let mut placed: HashMap<Id, Id> = HashMap::new();
        for &cdsr in f.all("CONTEXT_DEPENDENT_SHAPE_REPRESENTATION") {
            let e = f.entity(cdsr);
            let (Some(rel), Some(pds)) = (arg_id(e.first(), 0), arg_id(e.first(), 1)) else { continue };
            if let Some(def) = arg_id(f.entity(pds).first(), 2) {
                placed.insert(def, rel);
            }
        }
        // Representations that describe the same product.
        let placing: HashSet<Id> = placed.values().copied().collect();
        let mut same: HashMap<Id, Vec<Id>> = HashMap::new();
        for &srr in f.all("SHAPE_REPRESENTATION_RELATIONSHIP").iter().filter(|r| !placing.contains(r)) {
            let e = f.entity(srr);
            if let (Some(a), Some(b)) = (arg_id(e.first(), 2), arg_id(e.first(), 3)) {
                same.entry(a).or_default().push(b);
                same.entry(b).or_default().push(a);
            }
        }
        let expand = |list: &mut Vec<Id>| {
            let mut i = 0;
            while i < list.len() {
                for &r in same.get(&list[i]).into_iter().flatten() {
                    if !list.contains(&r) {
                        list.push(r);
                    }
                }
                i += 1;
            }
        };
        reps.values_mut().for_each(expand);

        struct Child {
            product: Id,
            name: String,
            placement: DMat4,
            occurrence: Id,
        }
        let mut children: HashMap<Id, Vec<Child>> = HashMap::new();
        let mut used = HashSet::new();
        let mut scales: HashMap<Id, f64> = HashMap::new();
        for &nauo in f.all("NEXT_ASSEMBLY_USAGE_OCCURRENCE") {
            let e = f.entity(nauo);
            let (Some(parent), Some(product)) = (arg_id(e.first(), 3), arg_id(e.first(), 4)) else {
                continue;
            };
            used.insert(product);
            let placement = placed
                .get(&nauo)
                .and_then(|&rel| relationship_placement(f, rel, reps.get(&product), &mut scales));
            // The shape of the assembly may have all of its components mapped already.
            let of = |product: Id| reps.get(&product).map_or(&[][..], |r| r);
            let maps = |rep: &Id| mapped_representations(f, *rep).iter().any(|r| of(product).contains(r));
            if placement.is_none() && of(parent).iter().any(maps) {
                continue;
            }
            let placement = placement.unwrap_or(DMat4::IDENTITY);
            let name = e.first().get(1).map(Arg::text).unwrap_or_default().trim().to_string();
            children.entry(parent).or_default().push(Child { product, name, placement, occurrence: nauo });
        }

        // The root of an assembly does not necessarily have a shape of its own.
        let mut roots: Vec<Id> =
            reps.keys().chain(children.keys()).copied().filter(|p| !used.contains(p)).collect();
        roots.sort_unstable();
        roots.dedup();
        let mut seen_items: HashMap<Id, u32> = HashMap::new();
        let mut seen_places: HashSet<(u32, u32)> = HashSet::new();
        let root = |product| {
            let node = Node {
                name: String::new(),
                parent: None,
                placement: DMat4::IDENTITY,
                items: vec![],
                colors: vec![],
                face_colors: vec![],
                copy: false,
                occurrence: None,
            };
            (product, node, 0)
        };
        let mut stack: Vec<(Id, Node, u32)> = roots.iter().rev().map(|&r| root(r)).collect();
        while let Some((product, mut node, depth)) = stack.pop() {
            if depth > 64 || self.nodes.len() > 1_000_000 {
                return Err("the assembly structure is recursive".into());
            }
            let index = self.nodes.len() as u32;
            // OpenCASCADE writes internal labels in place of missing names, and Creo always writes the same phrase.
            let is_generic = |name: &str| {
                name.is_empty()
                    || name.starts_with("=>[")
                    || name.eq_ignore_ascii_case("Next assembly relationship")
            };
            if is_generic(&node.name) {
                node.name = product_name(f, product);
            }
            for c in children.get(&product).into_iter().flatten().rev() {
                let child = Node {
                    name: c.name.clone(),
                    parent: Some(index),
                    placement: node.placement * c.placement,
                    items: vec![],
                    colors: vec![],
                    face_colors: vec![],
                    copy: false,
                    occurrence: Some(c.occurrence),
                };
                stack.push((c.product, child, depth + 1));
            }
            self.nodes.push(node);

            // Geometry; mapped items are placements of other representations. Every instance is a separate
            // component.
            let mut queue: Vec<(Id, u32, u32)> =
                reps.get(&product).into_iter().flatten().map(|&r| (r, index, 0)).collect();
            while let Some((rep, node, level)) = queue.pop() {
                let e = f.entity(rep);
                let Some(items) = e.first().get(1).filter(|_| level < 16) else { continue };
                let context = arg_id(e.first(), 2).unwrap_or(0);
                let scale = *scales.entry(context).or_insert_with(|| length_unit(f, context));
                for item in items.list().iter().filter_map(Arg::id) {
                    match f.type_name(item) {
                        b"MAPPED_ITEM" => {
                            if let Some((rep, m)) = mapped_item(f, item, scale, &mut scales) {
                                let mut mapped = vec![rep];
                                expand(&mut mapped);
                                let instance = self.nodes.len() as u32;
                                let original = &self.nodes[node as usize];
                                self.nodes.push(Node {
                                    name: original.name.clone(),
                                    parent: Some(node),
                                    placement: original.placement * m,
                                    items: vec![],
                                    colors: vec![],
                                    face_colors: vec![],
                                    copy: false,
                                    occurrence: None,
                                });
                                queue.extend(mapped.into_iter().map(|rep| (rep, instance, level + 1)));
                            }
                        }
                        b"MANIFOLD_SOLID_BREP"
                        | b"BREP_WITH_VOIDS"
                        | b"SHELL_BASED_SURFACE_MODEL"
                        | b"FACE_BASED_SURFACE_MODEL"
                        | b"FACETED_BREP" => {
                            let i = *seen_items.entry(item).or_insert_with(|| {
                                self.items.push(new_item(f, item, context, scale));
                                self.items.len() as u32 - 1
                            });
                            // Related representations may refer to the same solid.
                            if seen_places.insert((node, i)) {
                                self.nodes[node as usize].items.push(i);
                            }
                        }
                        _ => {}
                    }
                }
            }
        }
        if self.items.is_empty() {
            return Err("no solids found".into());
        }
        // The same component may be both mapped into the shape of the assembly and described as its occurrence.
        let is_mapped = |n: &Node| n.occurrence.is_none() && n.parent.is_some();
        let place = |n: &Node| n.placement.to_cols_array().map(|x| (x * 1.0e4).round() as i64);
        let occurrences = self.nodes.iter().filter(|n| !is_mapped(n));
        let known: HashSet<_> =
            occurrences.flat_map(|n| n.items.iter().map(move |&item| (item, place(n)))).collect();
        for node in self.nodes.iter_mut().filter(|n| is_mapped(n)) {
            let place = place(node);
            node.items.retain(|&item| !known.contains(&(item, place)));
        }
        self.mark_copies();
        Ok(())
    }

    /// Some files list the subassemblies of a machine beside the machine itself, so they appear twice. Marks the roots
    /// whose items all occur in the largest root as well. These must be the same items and not merely similar ones.
    fn mark_copies(&mut self) {
        // The parents come before their children.
        let mut roots: Vec<usize> = vec![];
        let mut items: BTreeMap<usize, Vec<u32>> = BTreeMap::new();
        for (i, node) in self.nodes.iter().enumerate() {
            let root = node.parent.map_or(i, |p| roots[p as usize]);
            roots.push(root);
            items.entry(root).or_default().extend(&node.items);
        }
        // The first one of several equal roots is the original.
        let Some((&largest, known)) = items.iter().min_by_key(|(_, i)| std::cmp::Reverse(i.len())) else {
            return;
        };
        let known: HashSet<u32> = known.iter().copied().collect();
        let is_copy = |root: usize| {
            root != largest && !items[&root].is_empty() && items[&root].iter().all(|i| known.contains(i))
        };
        for (node, &root) in self.nodes.iter_mut().zip(&roots) {
            node.copy = is_copy(root);
        }
    }

    /// Finds the extents and the amount of data of every item.
    fn measure(&mut self) {
        let f = &self.file;
        let mut stamp = vec![u32::MAX; f.offsets.len()];
        let mut stack = vec![];
        for (i, item) in self.items.iter_mut().enumerate() {
            let (mut lo, mut hi) = (DVec3::INFINITY, DVec3::NEG_INFINITY);
            let mut include =
                |l: DVec3, h: DVec3| (lo, hi) = (lo.min(l * item.scale), hi.max(h * item.scale));
            let mut outermost = [DVec3::NAN; 6];
            let add = |p: DVec3, outermost: &mut [DVec3; 6]| {
                for (k, best) in outermost.iter_mut().enumerate() {
                    let sign = if k < 3 { 1.0 } else { -1.0 };
                    if best.is_nan() || (p[k % 3] - best[k % 3]) * sign > 0.0 {
                        *best = p;
                    }
                }
            };
            stack.push(item.id);
            while let Some(id) = stack.pop() {
                let Some(mark) = stamp.get_mut(id as usize) else { continue };
                if std::mem::replace(mark, i as u32) == i as u32 {
                    continue;
                }
                let Some(start) = f.body(id) else { continue };
                item.bytes += statement_end(&f.text, start).map_or(0, |e| e - start) + 12;
                match word(&f.text, start) {
                    b"VERTEX_POINT" => {
                        if let Some(p) = f.vertex(id) {
                            item.probe = Some(p * item.scale);
                            add(p, &mut outermost);
                        }
                    }
                    // Faceted models have no edges.
                    b"POLY_LOOP" => {
                        let e = f.entity(id);
                        let points = e.first().get(1).map_or(&[][..], |a| a.list());
                        for p in points.iter().filter_map(|p| f.point(p.id()?)) {
                            item.probe = Some(p * item.scale);
                            add(p, &mut outermost);
                        }
                    }
                    b"EDGE_CURVE" => {
                        let mut extremes = vec![];
                        if let Some((l, h)) = f.edge_box(id, &mut extremes) {
                            include(l, h);
                        }
                        extremes.into_iter().for_each(|p| add(p, &mut outermost));
                    }
                    b"CYLINDRICAL_SURFACE" | b"CONICAL_SURFACE" | b"SURFACE_OF_LINEAR_EXTRUSION" => {}
                    // Rational splines are written as complex entities.
                    b"" => item.bulging |= f.entity(id).args("B_SPLINE_SURFACE").is_some(),
                    name => {
                        item.bulging |= name.ends_with(b"_SURFACE")
                            || name.starts_with(b"B_SPLINE_SURFACE")
                            || name.starts_with(b"SURFACE_OF_");
                    }
                }
                f.references(id, |r| stack.push(r));
            }
            for p in outermost.iter().filter(|p| !p.is_nan()) {
                (lo, hi) = (lo.min(p * item.scale), hi.max(p * item.scale));
            }
            // Closed surfaces, such as balls and rings, have no edges that would bound them, except for a seam.
            let size = hi - lo;
            if item.bulging && size.min_element() <= 1.0e-6 * size.max_element().max(0.0) {
                let (l, h) = f.closed_box(item.id);
                (lo, hi) = (lo.min(l * item.scale), hi.max(h * item.scale));
            }
            if lo.x <= hi.x {
                (item.lo, item.hi) = (lo, hi);
            }
            item.samples = outermost.iter().filter(|p| !p.is_nan()).map(|p| *p * item.scale).collect();
        }
    }

    fn read_colors(&mut self) {
        let f = &self.file;
        let items: HashMap<Id, usize> = self.items.iter().enumerate().map(|(i, x)| (x.id, i)).collect();
        let mut faces: Option<HashMap<Id, (usize, u32)>> = None;
        let mut cache: HashMap<Id, Option<Color>> = HashMap::new();
        // A style may be limited to one of the occurrences, which is specified by its own representation.
        let mut contexts: HashMap<Id, Id> = HashMap::new();
        for &sdr in f.all("SHAPE_DEFINITION_REPRESENTATION") {
            let e = f.entity(sdr);
            let (Some(shape), Some(rep)) = (arg_id(e.first(), 0), arg_id(e.first(), 1)) else { continue };
            let definition = arg_id(f.entity(shape).first(), 2);
            let is_occurrence = |d: &Id| f.type_name(*d) == b"NEXT_ASSEMBLY_USAGE_OCCURRENCE";
            if let Some(occurrence) = definition.filter(is_occurrence) {
                contexts.insert(rep, occurrence);
            }
        }
        let context = |style: Id| {
            let limited = f.type_name(style) == b"PRESENTATION_STYLE_BY_CONTEXT";
            contexts.get(&arg_id(f.entity(style).first(), 1).filter(|_| limited)?).copied()
        };
        let mut special: HashMap<(Id, u32), Color> = HashMap::new();
        let mut special_faces: HashMap<(Id, u32), Vec<(u32, Color)>> = HashMap::new();
        for &id in f.all("STYLED_ITEM").iter().chain(f.all("OVER_RIDING_STYLED_ITEM")) {
            let e = f.entity(id);
            let (Some(styles), Some(target)) = (e.first().get(1), arg_id(e.first(), 2)) else { continue };
            let color = styles
                .list()
                .iter()
                .filter_map(Arg::id)
                .find_map(|s| *cache.entry(s).or_insert_with(|| style_color(f, s)));
            let Some(color) = color else { continue };
            let occurrence = styles.list().iter().filter_map(Arg::id).find_map(context);
            if let Some(&i) = items.get(&target) {
                match occurrence {
                    Some(occurrence) => _ = special.insert((occurrence, i as u32), color),
                    None => self.items[i].color = Some(color),
                }
            } else if f.type_name(target) == b"ADVANCED_FACE" {
                let faces = faces.get_or_insert_with(|| {
                    let mut map = HashMap::new();
                    for (i, item) in self.items.iter().enumerate() {
                        for (k, face) in item_faces(f, item.id).into_iter().enumerate() {
                            map.insert(face, (i, k as u32));
                        }
                    }
                    map
                });
                if let Some(&(i, k)) = faces.get(&target) {
                    match occurrence {
                        Some(o) => special_faces.entry((o, i as u32)).or_default().push((k, color)),
                        None => self.items[i].face_colors.push((k, color)),
                    }
                }
            }
        }
        if special.is_empty() && special_faces.is_empty() {
            return;
        }
        for n in 0..self.nodes.len() {
            let (mut colors, mut face_colors) = (vec![], vec![]);
            for &item in &self.nodes[n].items {
                // The assembly overrides the colors of its parts.
                let above = std::iter::successors(Some(n), |&n| self.nodes[n].parent.map(|p| p as usize));
                let above = above.filter_map(|n| Some((self.nodes[n].occurrence?, item)));
                colors.extend(above.clone().filter_map(|key| special.get(&key)).last().map(|c| (item, *c)));
                let faces = above.filter_map(|key| special_faces.get(&key)).flatten();
                face_colors.extend(faces.map(|&(face, color)| (item, face, color)));
            }
            (self.nodes[n].colors, self.nodes[n].face_colors) = (colors, face_colors);
        }
    }

    fn make_chunks(&mut self) {
        self.chunks.clear();
        const TARGET: usize = 1_000_000;
        let mut order: Vec<u32> = (0..self.items.len() as u32).collect();
        // Items of the same kind and context go together, the important and the large ones first.
        let key = |i: &u32| {
            let x = &self.items[*i as usize];
            (x.detail, !x.solid, x.context, std::cmp::Reverse(x.bytes), *i)
        };
        order.sort_by_key(key);
        let mut size = 0;
        let mut last = None;
        for i in order {
            let x = &self.items[i as usize];
            let kind = Some((x.detail, x.solid, x.context));
            if kind != last || size + x.bytes > TARGET {
                self.chunks.push(vec![]);
                size = 0;
            }
            last = kind;
            size += x.bytes;
            self.chunks.last_mut().unwrap().push(i);
        }
        let bytes = |c: &Vec<u32>| c.iter().map(|&i| self.items[i as usize].bytes).sum::<usize>();
        self.chunks.sort_by_cached_key(|c| (self.items[c[0] as usize].detail, std::cmp::Reverse(bytes(c))));
    }

    /// Writes a self-contained STEP file with the specified items of the same kind.
    pub fn extract(&self, items: &[u32]) -> Vec<u8> {
        let f = &self.file;
        let Some(first) = items.first().map(|&i| &self.items[i as usize]) else { return vec![] };
        let mut out = b"ISO-10303-21;\n".to_vec();
        out.extend(&f.text[f.header.clone()]);
        out.extend(b"DATA;\n");
        let mut seen = HashSet::new();
        let mut stack = vec![first.context];
        stack.extend(items.iter().map(|&i| self.items[i as usize].id));
        while let Some(id) = stack.pop() {
            if !seen.insert(id) {
                continue;
            }
            let Some(start) = f.body(id) else { continue };
            let Some(end) = statement_end(&f.text, start) else { continue };
            out.extend(format!("#{id}=").as_bytes());
            out.extend(&f.text[start..=end]);
            out.push(b'\n');
            f.references(id, |r| stack.push(r));
        }
        let base = f.offsets.len() as u64;
        let list: Vec<String> = items.iter().map(|&i| format!("#{}", self.items[i as usize].id)).collect();
        let kind = if first.solid {
            "ADVANCED_BREP_SHAPE_REPRESENTATION"
        } else {
            "MANIFOLD_SURFACE_SHAPE_REPRESENTATION"
        };
        let id = |k: u64| base + k;
        out.extend(
            format!(
                "#{}=APPLICATION_CONTEXT('automotive design');\n\
                 #{}=PRODUCT_CONTEXT('',#{},'mechanical');\n\
                 #{}=PRODUCT('p','p','',(#{}));\n\
                 #{}=PRODUCT_DEFINITION_FORMATION('','',#{});\n\
                 #{}=PRODUCT_DEFINITION_CONTEXT('part definition',#{},'design');\n\
                 #{}=PRODUCT_DEFINITION('design','',#{},#{});\n\
                 #{}=PRODUCT_DEFINITION_SHAPE('','',#{});\n\
                 #{}={kind}('',({}),#{});\n\
                 #{}=SHAPE_DEFINITION_REPRESENTATION(#{},#{});\n\
                 ENDSEC;\nEND-ISO-10303-21;\n",
                id(0),
                id(1),
                id(0),
                id(2),
                id(1),
                id(3),
                id(2),
                id(4),
                id(0),
                id(5),
                id(3),
                id(4),
                id(6),
                id(5),
                id(7),
                list.join(","),
                first.context,
                id(8),
                id(6),
                id(7),
            )
            .as_bytes(),
        );
        out
    }

    /// Bounding box of the model without the details, mm. It is an estimate because the exact extents of
    /// curved surfaces are not known before the tessellation.
    pub fn extent(&self) -> (DVec3, DVec3) {
        let (mut lo, mut hi) = (DVec3::INFINITY, DVec3::NEG_INFINITY);
        for node in &self.nodes {
            for item in node.items.iter().map(|&i| &self.items[i as usize]).filter(|i| !i.detail) {
                let (l, h) = transform_box(&node.placement, item.lo, item.hi);
                lo = lo.min(l);
                hi = hi.max(h);
            }
        }
        (lo, hi)
    }

    /// Chord deviation, mm, that suits the size and the complexity of the model.
    pub fn suggested_tolerance(&self) -> f64 {
        let faces = self.num_colliding_faces();
        let complexity = (faces as f64 / 20.0e3).max(1.0).sqrt();
        let (lo, hi) = self.extent();
        (hi.distance(lo) * 1.0e-4 * complexity).clamp(0.005, 1.0)
    }
}

/// Radius of the openings that thin layers may cover without being noticed, mm.
const OPENING: f64 = 1.0;
/// Largest description of a layer that is checked for covering an opening, bytes. Processing the complex ones takes
/// too long, and it is wanted before anything can be displayed.
const MAX_COVER_SIZE: usize = 100_000;

/// Uniform scale of a placement.
fn scale_of(placement: &DMat4) -> f64 {
    placement.determinant().abs().cbrt()
}

/// Bounding box of a transformed box.
fn transform_box(m: &DMat4, lo: DVec3, hi: DVec3) -> (DVec3, DVec3) {
    let center = m.transform_point3((lo + hi) / 2.0);
    let half = (hi - lo) / 2.0;
    let half = m.x_axis.truncate().abs() * half.x
        + m.y_axis.truncate().abs() * half.y
        + m.z_axis.truncate().abs() * half.z;
    (center - half, center + half)
}

fn is_product_definition(name: &[u8]) -> bool {
    matches!(name, b"PRODUCT_DEFINITION" | b"PRODUCT_DEFINITION_WITH_ASSOCIATED_DOCUMENTS")
}

fn arg_id(args: &[Arg], i: usize) -> Option<Id> {
    args.get(i)?.id()
}

fn new_item(f: &File, id: Id, context: Id, scale: f64) -> Item {
    let e = f.entity(id);
    let solid = !matches!(f.type_name(id), b"SHELL_BASED_SURFACE_MODEL" | b"FACE_BASED_SURFACE_MODEL");
    let shapes = if solid { 1 } else { e.first().get(1).map_or(1, |a| a.list().len() as u32) };
    Item {
        id,
        name: e.first().first().map(Arg::text).unwrap_or_default().trim().to_string(),
        context,
        scale,
        solid,
        shapes,
        faces: item_faces(f, id).len() as u32,
        lo: DVec3::ZERO,
        hi: DVec3::ZERO,
        bulging: false,
        samples: vec![],
        probe: None,
        color: None,
        face_colors: vec![],
        detail: false,
        bytes: 0,
    }
}

/// The faces of all shells in the order of definition.
fn item_faces(f: &File, item: Id) -> Vec<Id> {
    let mut faces = vec![];
    let mut stack = vec![item];
    while let Some(id) = stack.pop() {
        match f.type_name(id) {
            b"MANIFOLD_SOLID_BREP"
            | b"BREP_WITH_VOIDS"
            | b"SHELL_BASED_SURFACE_MODEL"
            | b"FACE_BASED_SURFACE_MODEL"
            | b"FACETED_BREP"
            | b"ORIENTED_CLOSED_SHELL" => {
                let mut inner = vec![];
                f.references(id, |r| inner.push(r));
                stack.extend(inner.into_iter().rev());
            }
            b"CLOSED_SHELL" | b"OPEN_SHELL" | b"CONNECTED_FACE_SET" => f.references(id, |r| faces.push(r)),
            _ => {}
        }
    }
    faces
}

fn product_name(f: &File, definition: Id) -> String {
    arg_id(f.entity(definition).first(), 2)
        .and_then(|formation| arg_id(f.entity(formation).first(), 2))
        .and_then(|product| {
            let e = f.entity(product);
            let text = |i: usize| e.first().get(i).map(Arg::text).filter(|s| !s.trim().is_empty());
            text(1).or_else(|| text(0))
        })
        .unwrap_or_else(|| "Unnamed".into())
}

/// Placement of a component in its assembly.
fn relationship_placement(
    f: &File,
    rel: Id,
    child_reps: Option<&Vec<Id>>,
    scales: &mut HashMap<Id, f64>,
) -> Option<DMat4> {
    let e = f.entity(rel);
    let ends = e.args("REPRESENTATION_RELATIONSHIP")?;
    let (r1, r2) = (arg_id(ends, 2)?, arg_id(ends, 3)?);
    let transform = arg_id(e.args("REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION")?, 0)?;
    let t = f.entity(transform);
    let mut scale = |rep: Id| {
        let context = arg_id(f.entity(rep).first(), 2).unwrap_or(0);
        *scales.entry(context).or_insert_with(|| length_unit(f, context))
    };
    let m = if let Some(items) = t.args("ITEM_DEFINED_TRANSFORMATION") {
        let (first, second) = (arg_id(items, 2)?, arg_id(items, 3)?);
        // The first one is supposed to be an item of the first representation, but some systems name them the other way
        // around. Each belongs to the representation that lists it.
        let lists = |rep: Id, item: Id| {
            f.entity(rep).first().get(1).is_some_and(|a| a.list().iter().any(|i| i.id() == Some(item)))
        };
        let is_crossed = !lists(r1, first) && lists(r1, second) && lists(r2, first);
        let (from, to) = if is_crossed { (second, first) } else { (first, second) };
        f.placement(to, scale(r2))? * f.placement(from, scale(r1))?.inverse()
    } else {
        f.operator(transform, scale(r2))?
    };
    // The component is supposed to come first but some systems do it the other way around.
    let swapped = child_reps.is_some_and(|c| c.contains(&r2) && !c.contains(&r1));
    Some(if swapped { m.inverse() } else { m })
}

/// The representations whose instances the given one consists of.
fn mapped_representations(f: &File, rep: Id) -> Vec<Id> {
    let e = f.entity(rep);
    let items = e.first().get(1).map_or(&[][..], |a| a.list());
    let mapped = items.iter().filter_map(Arg::id).filter(|&i| f.type_name(i) == b"MAPPED_ITEM");
    mapped.filter_map(|i| arg_id(f.entity(arg_id(f.entity(i).first(), 1)?).first(), 1)).collect()
}

fn mapped_item(f: &File, id: Id, scale: f64, scales: &mut HashMap<Id, f64>) -> Option<(Id, DMat4)> {
    let e = f.entity(id);
    let map = f.entity(arg_id(e.first(), 1)?);
    let rep = arg_id(map.first(), 1)?;
    // The origin belongs to the mapped representation, which may have its own units.
    let context = arg_id(f.entity(rep).first(), 2).unwrap_or(0);
    let inner = *scales.entry(context).or_insert_with(|| length_unit(f, context));
    let origin = f.placement(arg_id(map.first(), 0)?, inner)?;
    let target = arg_id(e.first(), 2)?;
    let target = f.placement(target, scale).or_else(|| f.operator(target, scale))?;
    Some((rep, target * origin.inverse()))
}

/// Millimeters per unit of length in the given representation context.
fn length_unit(f: &File, context: Id) -> f64 {
    let e = f.entity(context);
    let units = e.args("GLOBAL_UNIT_ASSIGNED_CONTEXT").and_then(|a| a.first());
    units
        .into_iter()
        .flat_map(|u| u.list())
        .filter_map(Arg::id)
        .find_map(|u| unit_in_mm(f, u, 0))
        .unwrap_or(1.0)
}

fn unit_in_mm(f: &File, unit: Id, depth: u32) -> Option<f64> {
    let e = f.entity(unit);
    e.args("LENGTH_UNIT").filter(|_| depth < 8)?;
    if let Some(si) = e.args("SI_UNIT") {
        let prefix = match si.iter().find_map(|a| if let Arg::Word(w) = a { Some(*w) } else { None }) {
            Some(b".KILO.") => 1.0e6,
            Some(b".DECI.") => 1.0e2,
            Some(b".CENTI.") => 1.0e1,
            Some(b".MILLI.") => 1.0,
            Some(b".MICRO.") => 1.0e-3,
            Some(b".NANO.") => 1.0e-6,
            _ => 1.0e3,
        };
        return Some(prefix);
    }
    // Inches and the like are defined as a multiple of another unit.
    let measure = f.entity(arg_id(e.args("CONVERSION_BASED_UNIT")?, 1)?);
    let args = &measure.0.iter().find(|r| r.args.len() >= 2)?.args;
    let value = args.iter().find_map(|a| match a {
        Arg::Num(x) => Some(*x),
        Arg::List(v) => v.first()?.num(),
        _ => None,
    })?;
    Some(value * unit_in_mm(f, args.iter().find_map(Arg::id)?, depth + 1)?)
}

fn style_color(f: &File, style: Id) -> Option<Color> {
    let mut stack = vec![(style, false)];
    let (mut surface, mut other, mut alpha) = (None, None, 1.0);
    let mut budget = 200;
    while let Some((id, on_surface)) = stack.pop() {
        budget -= 1;
        if budget == 0 {
            break;
        }
        let e = f.entity(id);
        let name = e.name();
        let color = match name {
            b"COLOUR_RGB" => {
                let c = |i: usize| e.first().get(i).and_then(Arg::num).unwrap_or(0.5) as f32;
                Some([c(1), c(2), c(3)])
            }
            b"DRAUGHTING_PRE_DEFINED_COLOUR" | b"PRE_DEFINED_COLOUR" => {
                Some(match e.first().first().map(Arg::text).unwrap_or_default().as_str() {
                    "red" => [1.0, 0.0, 0.0],
                    "green" => [0.0, 1.0, 0.0],
                    "blue" => [0.0, 0.0, 1.0],
                    "yellow" => [1.0, 1.0, 0.0],
                    "magenta" => [1.0, 0.0, 1.0],
                    "cyan" => [0.0, 1.0, 1.0],
                    "black" => [0.0; 3],
                    _ => [1.0; 3],
                })
            }
            _ => None,
        };
        if let Some(c) = color {
            *(if on_surface { &mut surface } else { &mut other }) = Some(c);
        }
        if name == b"SURFACE_STYLE_TRANSPARENT" {
            alpha = 1.0 - e.first().first().and_then(Arg::num).unwrap_or(0.0) as f32;
        }
        if name == b"PRESENTATION_STYLE_BY_CONTEXT" {
            // The context is not a style.
            let styles = e.first().first().map(Arg::list).unwrap_or_default();
            stack.extend(styles.iter().filter_map(Arg::id).map(|r| (r, on_surface)));
            continue;
        }
        let on_surface = on_surface || name == b"SURFACE_STYLE_USAGE";
        f.references(id, |r| stack.push((r, on_surface)));
    }
    let [r, g, b] = surface.or(other)?;
    Some([r, g, b, alpha])
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn strings() {
        assert_eq!(decode(b"it''s \\X2\\041F0440\\X0\\ \\X\\E9 a\\b"), "it's Пр é a\\b");
        assert_eq!(decode(b"\xD0\r\n\x9F\xD1\x80\\X2\\04\n1F\\X0\\"), "ПрП");
    }

    #[test]
    fn lexer() {
        let t = b"A('x;''y',(#1,2.5E-1,.T.),$,*); B";
        assert_eq!(statement_end(t, 0), Some(t.len() - 3));
        let (args, _) = parse_list(t, 2);
        assert_eq!(args[0], Arg::Str(b"x;''y"));
        assert_eq!(args[1], Arg::List(vec![Arg::Ref(1), Arg::Num(0.25), Arg::Word(b".T.")]));
        assert_eq!(args[2..], [Arg::None, Arg::None]);
        assert_eq!(parse_list(b".5,-.5E1,INF)", 0).0, [Arg::Num(0.5), Arg::Num(-5.0), Arg::Word(b"INF")]);
    }

    /// The axes of a placement belong to the representations that list them, whatever their order is.
    #[test]
    fn crossed_axes() {
        let place = |text: &str| Model::parse(text.to_string().into()).unwrap().nodes[2].placement;
        let regular = place(ASSEMBLY);
        let crossed = place(&ASSEMBLY.replace("('','',#30,#31)", "('','',#31,#30)"));
        assert_ne!(regular, DMat4::IDENTITY);
        assert!(regular.abs_diff_eq(crossed, 1.0e-9), "{crossed}");
        // Nothing is known about the axes if the representations do not list them, so the order counts.
        let unlisted = ASSEMBLY.replace("'',(#30,#31),#90", "'',(#30),#90");
        assert!(regular.abs_diff_eq(place(&unlisted), 1.0e-9));
    }

    /// The header mentions the data, and two related representations contain the same solid.
    #[test]
    fn redundant_representations() {
        let text = ASSEMBLY.replace("'a;b'", "'PCB DATA; REV B'").replace(
            "#90=(",
            "#95=SHAPE_DEFINITION_REPRESENTATION(#14,#96);#96=SHAPE_REPRESENTATION('',(#30,#50),#90);
             #97=SHAPE_REPRESENTATION_RELATIONSHIP('','',#96,#16);
             #90=(",
        );
        let m = Model::parse(text.into()).unwrap();
        let items: Vec<_> = m.nodes.iter().map(|n| n.items.len()).collect();
        assert_eq!(items, [0, 1, 1]);
    }

    /// A subassembly is listed beside the machine. It is a copy only if all of its solids are the very same ones.
    #[test]
    fn copied_roots() {
        let copies = |solids: &str| {
            let extra = format!(
                "#101=PRODUCT('sub','sub','',());#102=PRODUCT_DEFINITION_FORMATION('','',#101);
                 #103=PRODUCT_DEFINITION('design','',#102,$);
                 #111=PRODUCT('piece','piece','',());#112=PRODUCT_DEFINITION_FORMATION('','',#111);
                 #113=PRODUCT_DEFINITION('design','',#112,$);#114=PRODUCT_DEFINITION_SHAPE('','',#113);
                 #115=SHAPE_DEFINITION_REPRESENTATION(#114,#116);
                 #116=ADVANCED_BREP_SHAPE_REPRESENTATION('',(#30{solids}),#90);#117=MANIFOLD_SOLID_BREP('',#51);
                 #121=NEXT_ASSEMBLY_USAGE_OCCURRENCE('3','piece','',#103,#113,$);#90=("
            );
            let m = Model::parse(ASSEMBLY.replace("#90=(", &extra).into()).unwrap();
            assert_eq!(m.nodes.iter().map(|n| n.parent).collect::<Vec<_>>()[3..], [None, Some(3)]);
            // Nothing is removed.
            let items: usize = m.nodes.iter().map(|n| n.items.len()).sum();
            assert_eq!(items, 2 + solids.matches('#').count());
            m.nodes.iter().map(|n| n.copy).collect::<Vec<_>>()
        };
        assert_eq!(copies(",#50"), [false, false, false, true, true]);
        // The same shape but another solid, a solid of its own beside the copy, and no solids at all.
        for solids in [",#117", ",#50,#117", ""] {
            assert_eq!(copies(solids), [false; 5], "{solids}");
        }
    }

    /// Two instances of a one-inch tetrahedron, one of them turned and shifted.
    const ASSEMBLY: &str = "ISO-10303-21;HEADER;FILE_NAME('a;b');ENDSEC;DATA;
        #1=PRODUCT('asm','asm','',());#2=PRODUCT_DEFINITION_FORMATION('','',#1);
        #3=PRODUCT_DEFINITION('design','',#2,$);#4=PRODUCT_DEFINITION_SHAPE('','',#3);
        #5=SHAPE_DEFINITION_REPRESENTATION(#4,#6);#6=SHAPE_REPRESENTATION('',(#30,#31),#90);
        #11=PRODUCT('part','part','',());#12=PRODUCT_DEFINITION_FORMATION('','',#11);
        #13=PRODUCT_DEFINITION('design','',#12,$);#14=PRODUCT_DEFINITION_SHAPE('','',#13);
        #15=SHAPE_DEFINITION_REPRESENTATION(#14,#16);
        #16=ADVANCED_BREP_SHAPE_REPRESENTATION('',(#30,#50),#90);
        #21=NEXT_ASSEMBLY_USAGE_OCCURRENCE('1','left','',#3,#13,$);
        #22=NEXT_ASSEMBLY_USAGE_OCCURRENCE('2','right','',#3,#13,$);
        #23=PRODUCT_DEFINITION_SHAPE('Placement','',#22);
        #24=CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#25,#23);
        #25=(REPRESENTATION_RELATIONSHIP('','',#16,#6)
            REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#26)SHAPE_REPRESENTATION_RELATIONSHIP());
        #26=ITEM_DEFINED_TRANSFORMATION('','',#30,#31);
        #27=SHAPE_DEFINITION_REPRESENTATION(#23,#6);
        #30=AXIS2_PLACEMENT_3D('',#60,$,$);#31=AXIS2_PLACEMENT_3D('',#61,#70,#71);
        #50=MANIFOLD_SOLID_BREP('',#51);#51=CLOSED_SHELL('',(#52,#53));
        #52=ADVANCED_FACE('',(#54),#30,.T.);#53=ADVANCED_FACE('',(#55),#30,.T.);
        #54=VERTEX_POINT('',#60);#55=VERTEX_POINT('',#62);
        #60=CARTESIAN_POINT('',(0.,0.,0.));#61=CARTESIAN_POINT('',(2.,0.,0.));
        #62=CARTESIAN_POINT('',(1.,1.,1.));
        #70=DIRECTION('',(0.,0.,1.));#71=DIRECTION('',(0.,1.,0.));
        #80=STYLED_ITEM('',(#81),#50);#82=STYLED_ITEM('',(#83),#53);
        #81=PRESENTATION_STYLE_ASSIGNMENT((#84));#84=SURFACE_STYLE_USAGE(.BOTH.,#85);
        #85=COLOUR_RGB('',1.,0.5,0.);#83=PRESENTATION_STYLE_ASSIGNMENT((#86));
        #86=SURFACE_STYLE_USAGE(.BOTH.,#87);#87=DRAUGHTING_PRE_DEFINED_COLOUR('blue');
        #90=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNIT_ASSIGNED_CONTEXT((#91))REPRESENTATION_CONTEXT('',''));
        #91=(CONVERSION_BASED_UNIT('INCH',#92)LENGTH_UNIT()NAMED_UNIT(#94));
        #92=LENGTH_MEASURE_WITH_UNIT(LENGTH_MEASURE(25.4),#93);
        #93=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));#94=DIMENSIONAL_EXPONENTS(1.,0.,0.,0.,0.,0.,0.);
        ENDSEC;END-ISO-10303-21;";

    #[test]
    fn assembly() {
        let m = Model::parse(ASSEMBLY.into()).unwrap();
        let names: Vec<_> = m.nodes.iter().map(|n| (n.name.as_str(), n.parent)).collect();
        assert_eq!(names, [("asm", None), ("left", Some(0)), ("right", Some(0))]);
        assert_eq!((m.items.len(), &m.nodes[2].items[..]), (1, &[0][..]));
        let item = &m.items[0];
        assert!(item.hi.distance(DVec3::splat(25.4)) < 1.0e-9, "{}", item.hi);
        assert_eq!((item.color, item.faces), (Some([1.0, 0.5, 0.0, 1.0]), 2));
        assert_eq!(item.face_colors, [(1, [0.0, 0.0, 1.0, 1.0])]);
        // X is turned to Y and the origin is shifted by two inches.
        let p = m.nodes[2].placement.transform_point3(DVec3::X);
        assert!(p.distance(DVec3::new(50.8, 1.0, 0.0)) < 1.0e-9, "{p}");
        // The piece for the kernel must be a valid file with the same geometry.
        let piece = Model::parse(m.extract(&[0])).unwrap();
        assert_eq!((piece.nodes.len(), piece.items[0].hi), (1, item.hi));
    }

    /// The occurrences have no names of their own.
    #[test]
    fn generic_names() {
        for name in ["", "=>[0:1:1:2]", "Next assembly relationship"] {
            let text = ASSEMBLY.replace("'left'", &format!("'{name}'"));
            let m = Model::parse(text.into()).unwrap();
            let names: Vec<_> = m.nodes.iter().map(|n| &n.name[..]).collect();
            assert_eq!(names, ["asm", "part", "right"]);
        }
    }

    /// One of the instances has its own color.
    #[test]
    fn colors_of_occurrences() {
        let text = ASSEMBLY.replace(
            "#90=(",
            "#75=OVER_RIDING_STYLED_ITEM('',(#76),#50,#80);#76=PRESENTATION_STYLE_BY_CONTEXT((#86),#78);
             #77=SHAPE_DEFINITION_REPRESENTATION(#23,#78);#78=SHAPE_REPRESENTATION('',(#31),#90);
             #90=(",
        );
        let m = Model::parse(text.into()).unwrap();
        assert_eq!(m.items[0].color, Some([1.0, 0.5, 0.0, 1.0]));
        let colors: Vec<_> = m.nodes.iter().map(|n| &n.colors[..]).collect();
        assert_eq!(colors, [&[][..], &[], &[(0, [0.0, 0.0, 1.0, 1.0])]]);
    }

    /// The color of a face may be different too.
    #[test]
    fn face_colors_of_occurrences() {
        let text = ASSEMBLY.replace(
            "#90=(",
            "#75=OVER_RIDING_STYLED_ITEM('',(#76),#53,#82);#76=PRESENTATION_STYLE_BY_CONTEXT((#84),#78);
             #77=SHAPE_DEFINITION_REPRESENTATION(#23,#78);#78=SHAPE_REPRESENTATION('',(#31),#90);
             #90=(",
        );
        let m = Model::parse(text.into()).unwrap();
        assert_eq!(m.items[0].face_colors, [(1, [0.0, 0.0, 1.0, 1.0])]);
        let colors: Vec<_> = m.nodes.iter().map(|n| &n.face_colors[..]).collect();
        assert_eq!(colors, [&[][..], &[], &[(0, 1, [1.0, 0.5, 0.0, 1.0])]]);
    }

    /// The assembly describes the placement of its component in two ways.
    #[test]
    fn redundant_placements() {
        let text = ASSEMBLY.replace(
            "#30,#31),#90)",
            "#100),#90);#100=MAPPED_ITEM('',#101,#31);#101=REPRESENTATION_MAP(#30,#16",
        );
        let m = Model::parse(text.into()).unwrap();
        let names: Vec<_> = m.nodes.iter().filter(|n| !n.items.is_empty()).map(|n| &n.name[..]).collect();
        assert_eq!(names, ["right"]);
    }

    /// A millimeter assembly that maps a part defined in inches, whose origin is off by one inch.
    #[test]
    fn mapped_units() {
        let text = ASSEMBLY.replace(
            "#30,#31),#90)",
            "#100),#95);#95=(GLOBAL_UNIT_ASSIGNED_CONTEXT((#93))REPRESENTATION_CONTEXT('',''));
             #100=MAPPED_ITEM('',#101,#30);#101=REPRESENTATION_MAP(#102,#16);
             #102=AXIS2_PLACEMENT_3D('',#103,$,$);#103=CARTESIAN_POINT('',(1.,0.,0.))",
        );
        let m = Model::parse(text.into()).unwrap();
        let node = m.nodes.iter().find(|n| n.name == "asm" && !n.items.is_empty()).unwrap();
        assert!(node.placement.w_axis.truncate().distance(DVec3::new(-25.4, 0.0, 0.0)) < 1.0e-9);
    }

    /// A thin plate lies on a cube, and another one is far from it.
    #[test]
    fn details() {
        let mut m = Model::parse(ASSEMBLY.into()).unwrap();
        let template = m.items[0].clone();
        let mut item = |lo: [f64; 3], hi: [f64; 3]| {
            let (lo, hi) = (DVec3::from(lo), DVec3::from(hi));
            m.items.push(Item { lo, hi, samples: vec![lo, hi], ..template.clone() });
            m.items.len() as u32 - 1
        };
        let cube = item([0.0; 3], [10.0; 3]);
        let on_cube = item([1.0, 1.0, 10.0], [5.0, 5.0, 10.05]);
        let on_plate = item([2.0, 2.0, 10.05], [3.0, 3.0, 10.08]);
        let far = item([50.0, 0.0, 0.0], [55.0, 5.0, 0.05]);
        let node = |items: Vec<u32>| Node { items, ..m.nodes[0].clone() };
        m.nodes = vec![node(vec![cube, far]), node(vec![on_cube]), node(vec![on_plate])];
        m.classify(0.1);
        let details: Vec<u32> = m.hosts.iter().map(|h| h.detail.1).collect();
        assert_eq!(details, [on_cube, on_plate]);
        assert!(m.hosts.iter().all(|h| h.host == (0, cube)));
        assert!(!m.items[far as usize].detail);
        let solid =
            |hi: f32| CollisionMesh::new(&[crate::shapes::cuboid(glam::Vec3::ZERO, glam::Vec3::splat(hi))]);
        assert!(m.detached((0, cube), &solid(10.0)).is_empty());
        assert_eq!(m.detached((0, cube), &solid(4.0)), [on_cube, on_plate]);
        // The corners of the layer are supported, but there is nothing under its middle.
        let mut frame = crate::shapes::plate_with_hole(3.0, 2.4, 0.0, 10.0, 48);
        frame.verts.iter_mut().for_each(|v| *v += glam::Vec3::new(3.0, 3.0, 0.0));
        let frame = CollisionMesh::new(&[frame]);
        assert!(!m.detached((0, cube), &frame).contains(&on_cube));
        assert_eq!(m.spanning((0, cube), &frame).first(), Some(&on_cube));
        let cover = crate::shapes::cuboid(glam::Vec3::new(1.0, 1.0, 10.0), glam::Vec3::new(5.0, 5.0, 10.05));
        assert!(!m.is_supported((0, cube), &frame, on_cube, &cover));
        let mut ring = crate::shapes::plate_with_hole(2.9, 2.5, 10.0, 10.05, 48);
        ring.verts.iter_mut().for_each(|v| *v += glam::Vec3::new(3.0, 3.0, 0.0));
        assert!(m.is_supported((0, cube), &frame, on_cube, &ring));
        // The bottom of the opening is near, but not near enough.
        let bottom = crate::shapes::cuboid(glam::Vec3::ZERO, glam::Vec3::new(6.0, 6.0, 9.5));
        let mut rim = crate::shapes::plate_with_hole(3.0, 2.4, 9.5, 10.0, 48);
        rim.verts.iter_mut().for_each(|v| *v += glam::Vec3::new(3.0, 3.0, 0.0));
        let recess = CollisionMesh::new(&[bottom, rim]);
        assert_eq!(m.spanning((0, cube), &recess).first(), Some(&on_cube));
        assert!(!m.is_supported((0, cube), &recess, on_cube, &cover));
        assert!(m.is_supported((0, cube), &recess, on_cube, &ring));
        m.classify(0.0);
        assert!(m.hosts.is_empty());
    }

    #[test]
    fn ball_extent() {
        let text = ASSEMBLY
            .replace("ADVANCED_FACE('',(#55),#30,.T.)", "ADVANCED_FACE('',(),#110,.T.)")
            .replace("#90=(", "#110=SPHERICAL_SURFACE('',#30,2.);#90=(");
        let m = Model::parse(text.clone().into()).unwrap();
        assert!(m.items[0].lo.distance(DVec3::splat(-50.8)) < 1.0e-9, "{}", m.items[0].lo);
        // A ring about the axis Y.
        let ring = text.replace(
            "#110=SPHERICAL_SURFACE('',#30,2.);",
            "#110=TOROIDAL_SURFACE('',#111,2.,0.5);
            #111=AXIS2_PLACEMENT_3D('',#60,#71,$);",
        );
        let m = Model::parse(ring.into()).unwrap();
        assert!(m.items[0].hi.distance(DVec3::new(2.5, 0.5, 2.5) * 25.4) < 1.0e-9, "{}", m.items[0].hi);
        // The seam is flat up to the rounding errors.
        let text = text.replace("(1.,1.,1.)", "(1.,1.E-15,1.)");
        let m = Model::parse(text.into()).unwrap();
        assert!(m.items[0].lo.distance(DVec3::splat(-50.8)) < 1.0e-9, "{}", m.items[0].lo);
    }

    /// Extents of arcs, including the ones accompanied by their projections on surfaces.
    #[test]
    fn arc_extent() {
        let extent = |edge: &str| {
            let text = format!(
                "HEADER;DATA;#1=EDGE_CURVE('',#2,#3,{edge};#2=VERTEX_POINT('',#4);#3=VERTEX_POINT('',#5);
                #4=CARTESIAN_POINT('',(1.,0.,0.));#5=CARTESIAN_POINT('',(-1.,0.,0.));#6=CIRCLE('',#7,1.);
                #7=AXIS2_PLACEMENT_3D('',#8,$,$);#8=CARTESIAN_POINT('',(0.,0.,0.));
                #9=SURFACE_CURVE('',#6,(),.PCURVE_S1.);#10=EDGE_CURVE('',#2,#2,#9,.T.);"
            );
            let f = File::new(text.into()).unwrap();
            let mut extremes = vec![];
            let boxes = (f.edge_box(1, &mut vec![]).unwrap(), f.edge_box(10, &mut extremes).unwrap());
            assert_eq!(extremes.len(), 4);
            boxes
        };
        let (upper, full) = extent("#6,.T.)");
        assert!(
            upper.0.distance(DVec3::new(-1.0, 0.0, 0.0)) < 1e-9
                && upper.1.distance(DVec3::new(1.0, 1.0, 0.0)) < 1e-9
        );
        assert!(
            full.0.distance(DVec3::new(-1.0, -1.0, 0.0)) < 1e-9
                && full.1.distance(DVec3::new(1.0, 1.0, 0.0)) < 1e-9
        );
        let (lower, _) = extent("#9,.F.)");
        assert!(
            lower.0.distance(DVec3::new(-1.0, -1.0, 0.0)) < 1e-9
                && lower.1.distance(DVec3::new(1.0, 0.0, 0.0)) < 1e-9
        );
    }

    /// The center of a short arc of a large radius is far outside of it.
    #[test]
    fn short_arc_extent() {
        let f = File::new(
            b"HEADER;DATA;#1=EDGE_CURVE('',#2,#3,#6,.T.);#2=VERTEX_POINT('',#4);#3=VERTEX_POINT('',#5);
            #4=CARTESIAN_POINT('',(1000.,0.,5.));#5=CARTESIAN_POINT('',(999.8,19.998,5.));#6=CIRCLE('',#7,1000.);
            #7=AXIS2_PLACEMENT_3D('',#8,$,$);#8=CARTESIAN_POINT('',(0.,0.,5.));"
                .to_vec(),
        )
        .unwrap();
        let (lo, hi) = f.edge_box(1, &mut vec![]).unwrap();
        assert!(lo.distance(DVec3::new(999.8, 0.0, 5.0)) < 1.0e-6, "{lo}");
        assert!(hi.distance(DVec3::new(1000.0, 19.998, 5.0)) < 1.0e-6, "{hi}");
    }

    /// An oblique cut of a thin rod may belong to a huge ellipse.
    #[test]
    fn ellipse_extent() {
        let f = File::new(
            b"HEADER;DATA;#1=EDGE_CURVE('',#2,#3,#6,.T.);#2=VERTEX_POINT('',#4);#3=VERTEX_POINT('',#5);
            #4=CARTESIAN_POINT('',(0.,1.,0.));#5=CARTESIAN_POINT('',(0.,-1.,0.));#6=ELLIPSE('',#7,500.,1.);
            #7=AXIS2_PLACEMENT_3D('',#8,$,$);#8=CARTESIAN_POINT('',(0.,0.,0.));
            #9=EDGE_CURVE('',#10,#2,#6,.T.);#10=VERTEX_POINT('',#11);#11=CARTESIAN_POINT('',(4.99979,0.99995,0.));"
                .to_vec(),
        )
        .unwrap();
        // Half of it, counterclockwise from the top.
        let (lo, hi) = f.edge_box(1, &mut vec![]).unwrap();
        assert!(lo.distance(DVec3::new(-500.0, -1.0, 0.0)) < 1.0e-6, "{lo}");
        assert!(hi.distance(DVec3::new(0.0, 1.0, 0.0)) < 1.0e-6, "{hi}");
        let (lo, hi) = f.edge_box(9, &mut vec![]).unwrap();
        assert!(lo.distance(DVec3::new(0.0, 0.99995, 0.0)) < 1.0e-6, "{lo}");
        assert!(hi.distance(DVec3::new(4.99979, 1.0, 0.0)) < 1.0e-6, "{hi}");
    }

    #[test]
    fn comments() {
        let f = File::new(b"HEADER;DATA;#1=A(#2,/* Part's #9 other; sides */#3,'it''s #8',#4);".to_vec())
            .unwrap();
        let mut found = vec![];
        f.references(1, |r| found.push(r));
        assert_eq!(found, [2, 3, 4]);
    }

    /// The components are listed, but only the mapped items tell where they are.
    #[test]
    fn mapped_components() {
        let text = ASSEMBLY
            .replace(
                "#30,#31),#90)",
                "#100,#104),#90);#100=MAPPED_ITEM('',#101,#30);#101=REPRESENTATION_MAP(#30,#16);
             #104=MAPPED_ITEM('',#101,#31",
            )
            .replace("#24=CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#25,#23);", "");
        let m = Model::parse(text.into()).unwrap();
        assert_eq!(m.nodes.iter().map(|n| n.items.len()).sum::<usize>(), 2);
    }

    /// Every instance is a component of its own, wherever it is. An instance may be scaled and mirrored.
    #[test]
    fn mapped_instances() {
        let text = ASSEMBLY.replace(
            "#30,#31),#90)",
            "#100,#104,#105),#90);#100=MAPPED_ITEM('',#101,#30);#101=REPRESENTATION_MAP(#30,#16);
             #104=MAPPED_ITEM('',#101,#106);#105=MAPPED_ITEM('',#101,#107);
             #106=CARTESIAN_TRANSFORMATION_OPERATOR_3D('','','',#71,$,#61,2.,$);
             #107=(CARTESIAN_TRANSFORMATION_OPERATOR($,#108,#61,$)CARTESIAN_TRANSFORMATION_OPERATOR_3D(#70)
             FUNCTIONALLY_DEFINED_TRANSFORMATION('','')GEOMETRIC_REPRESENTATION_ITEM()REPRESENTATION_ITEM(''));
             #108=DIRECTION('',(0.,-1.,0.)",
        );
        let m = Model::parse(text.into()).unwrap();
        let placed: Vec<_> = m.nodes.iter().filter(|n| n.name == "asm" && !n.items.is_empty()).collect();
        assert_eq!(placed.len(), 3);
        let mut points: Vec<_> =
            placed.iter().map(|n| n.placement.transform_point3(DVec3::new(1.0, 2.0, 3.0))).collect();
        points.sort_by(|a, b| a.x.total_cmp(&b.x));
        let expected = [[1.0, 2.0, 3.0], [50.8 - 4.0, 2.0, 6.0], [50.8 + 1.0, -2.0, 3.0]];
        for (p, e) in points.iter().zip(expected) {
            assert!(p.distance(DVec3::from(e)) < 1.0e-9, "{points:?}");
        }
    }

    /// The mapped representation refers to the one that has the geometry.
    #[test]
    fn mapped_relationship() {
        let text = ASSEMBLY.replace(
            "#30,#31),#90)",
            "#100),#90);#100=MAPPED_ITEM('',#101,#30);#101=REPRESENTATION_MAP(#30,#102);
             #102=SHAPE_REPRESENTATION('',(#30),#90);#103=SHAPE_REPRESENTATION_RELATIONSHIP('','',#102,#16",
        );
        let m = Model::parse(text.into()).unwrap();
        assert!(m.nodes.iter().any(|n| n.name == "asm" && !n.items.is_empty()));
    }

    /// Every instance of a sub-assembly keeps its parts together.
    #[test]
    fn nested_instances() {
        let text = ASSEMBLY.replace(
            "#30,#31),#90)",
            "#100,#104),#90);#100=MAPPED_ITEM('',#101,#30);#101=REPRESENTATION_MAP(#30,#102);
             #104=MAPPED_ITEM('',#101,#31);#102=SHAPE_REPRESENTATION('',(#105,#106),#90);
             #105=MAPPED_ITEM('',#107,#30);#106=MAPPED_ITEM('',#107,#31);#107=REPRESENTATION_MAP(#30,#16",
        );
        let m = Model::parse(text.into()).unwrap();
        let children = |parent: u32| m.nodes.iter().filter(|n| n.parent == Some(parent)).count();
        let instances = (0..m.nodes.len() as u32).filter(|&i| children(i) == 2);
        assert_eq!(instances.count(), 2);
    }

    /// The component is placed by an operator instead of a pair of axes.
    #[test]
    fn placement_by_operator() {
        let text = ASSEMBLY.replace(
            "#26=ITEM_DEFINED_TRANSFORMATION('','',#30,#31);",
            "#26=CARTESIAN_TRANSFORMATION_OPERATOR_3D('','','',#71,$,#61,1.,$);",
        );
        let m = Model::parse(text.into()).unwrap();
        let p = m.nodes[2].placement.transform_point3(DVec3::X);
        assert!(p.distance(DVec3::new(50.8, 1.0, 0.0)) < 1.0e-9, "{p}");
    }

    /// The thickness of a layer depends on the scale of its instance.
    #[test]
    fn scaled_details() {
        let mut m = Model::parse(ASSEMBLY.into()).unwrap();
        let template = m.items[0].clone();
        let mut item = |hi: [f64; 3]| {
            let (lo, hi) = (DVec3::ZERO, DVec3::from(hi));
            m.items.push(Item { lo, hi, samples: vec![lo, hi], ..template.clone() });
            m.items.len() as u32 - 1
        };
        let (cube, layer) = (item([10.0; 3]), item([5.0, 5.0, 0.12]));
        let cover = item([60.0, 60.0, 0.6]);
        let root = m.nodes[0].clone();
        let node = |items: Vec<u32>, scale: f64| {
            let placement = DMat4::from_scale(DVec3::splat(scale));
            Node { items, placement, ..root.clone() }
        };
        for (scale, expected) in [(0.5, true), (1.0, false)] {
            m.nodes = vec![node(vec![cube], 1.0), node(vec![layer], scale)];
            m.classify(0.1);
            assert_eq!(m.items[layer as usize].detail, expected, "{scale}");
        }
        // A cover of a hole is modeled ten times larger than it is.
        let on_top =
            DMat4::from_translation(DVec3::new(0.0, 0.0, 10.0)) * DMat4::from_scale(DVec3::splat(0.1));
        m.nodes = vec![node(vec![cube], 1.0), Node { placement: on_top, ..node(vec![cover], 1.0) }];
        m.classify(0.1);
        let mut frame = crate::shapes::plate_with_hole(3.0, 2.4, 0.0, 10.0, 48);
        frame.verts.iter_mut().for_each(|v| *v += glam::Vec3::new(3.0, 3.0, 0.0));
        let frame = CollisionMesh::new(&[frame]);
        assert_eq!(m.spanning((0, cube), &frame), [cover]);
        let shape = crate::shapes::cuboid(glam::Vec3::ZERO, glam::Vec3::new(60.0, 60.0, 0.6));
        assert!(!m.is_supported((0, cube), &frame, cover, &shape));
    }

    /// A component is placed without a transformation, by a relationship that looks like the ones between
    /// the representations of the same product.
    #[test]
    fn plain_placements() {
        let i = ASSEMBLY.find("#25=(").unwrap();
        let j = i + ASSEMBLY[i..].find(';').unwrap();
        let text = ASSEMBLY.replace(
            &ASSEMBLY[i..j],
            "#25=SHAPE_REPRESENTATION_RELATIONSHIP('','',#16,#6);#28=PRODUCT_DEFINITION_SHAPE('','',#21);
             #29=CONTEXT_DEPENDENT_SHAPE_REPRESENTATION(#40,#28);
             #40=(REPRESENTATION_RELATIONSHIP('','',#16,#6)
             REPRESENTATION_RELATIONSHIP_WITH_TRANSFORMATION(#26)SHAPE_REPRESENTATION_RELATIONSHIP())",
        );
        let m = Model::parse(text.into()).unwrap();
        let items: Vec<_> = m.nodes.iter().map(|n| n.items.len()).collect();
        assert_eq!(items, [0, 1, 1]);
        assert_eq!(m.nodes[2].placement, DMat4::IDENTITY);
    }
}
