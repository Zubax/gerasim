//! STL files, both binary and text.

use crate::geom::D3;
use crate::mesh::{Model, Precision, Triangles, divide, stored_error};
use glam::DMat4;

/// Size of the header and of the number of triangles.
const HEADER: usize = 84;
const TRIANGLE: usize = 50;

pub struct Stl {
    /// Every solid of a text file has its own name.
    solids: Vec<(String, Triangles)>,
    /// The end of the file is missing.
    pub is_truncated: bool,
}

impl Stl {
    pub fn parse(data: &[u8]) -> Result<Self, String> {
        // The text may begin with a byte order mark.
        let data = data.strip_prefix(b"\xEF\xBB\xBF").unwrap_or(data);
        let stl = if is_text(data) { Self::parse_text(data)? } else { Self::parse_binary(data)? };
        let triangles = || stl.solids.iter().map(|(_, t)| t);
        if triangles().any(|t| t.verts.iter().any(|v| !v.is_finite())) {
            return Err("some of the coordinates are not numbers".into());
        }
        if triangles().all(|t| t.tris.is_empty()) {
            return Err("there are no triangles in the file".into());
        }
        Ok(stl)
    }

    fn parse_binary(data: &[u8]) -> Result<Self, String> {
        let count = data.get(HEADER - 4..HEADER).ok_or("not an STL file")?;
        let count = u32::from_le_bytes(count.try_into().unwrap()) as usize;
        let body = &data[HEADER..];
        let is_truncated = count > body.len() / TRIANGLE;
        // Anything may be mistaken for a binary file, but then the number of triangles makes no sense.
        if is_truncated && count > 1000 * (body.len() / TRIANGLE + 1) {
            return Err("not an STL file".into());
        }
        let mut solid = Triangles::default();
        for t in body.as_chunks::<TRIANGLE>().0.iter().take(count) {
            let number = |i: usize| f32::from_le_bytes(t[i * 4..][..4].try_into().unwrap()) as f64;
            // The first three numbers are the normal, which is redundant.
            solid.add([3, 6, 9].map(|i| D3::new(number(i), number(i + 1), number(i + 2))));
        }
        solid.noise = stored_error(solid.largest());
        Ok(Self { solids: vec![(String::new(), solid)], is_truncated })
    }

    fn parse_text(data: &[u8]) -> Result<Self, String> {
        let mut solids: Vec<(String, Triangles)> = vec![];
        let mut corners: Vec<D3> = vec![];
        let mut precisions: Vec<Precision> = vec![];
        let mut is_ended = false;
        for line in data.split(|c| matches!(c, b'\n' | b'\r')) {
            let line = String::from_utf8_lossy(line);
            let line = line.trim();
            let (keyword, rest) = line.split_once(char::is_whitespace).unwrap_or((line, ""));
            match keyword.to_ascii_lowercase().as_str() {
                "solid" => {
                    solids.push((rest.trim().into(), Triangles::default()));
                    precisions.push(Precision::new());
                    is_ended = false;
                }
                "endsolid" => is_ended = true,
                "outer" => corners.clear(),
                "vertex" => {
                    if solids.is_empty() {
                        solids.push(Default::default());
                        precisions.push(Precision::new());
                    }
                    let precision = precisions.last_mut().unwrap();
                    let mut numbers = rest.split_whitespace().map(|x| precision.parse(x));
                    let mut next = || numbers.next().flatten().unwrap_or(f64::NAN);
                    corners.push(D3::new(next(), next(), next()));
                }
                "endloop" => {
                    let Some((_, solid)) = solids.last_mut() else { continue };
                    // There are only triangles in valid files.
                    for k in 2..corners.len() {
                        solid.add([corners[0], corners[k - 1], corners[k]]);
                    }
                    corners.clear();
                }
                _ => {}
            }
        }
        for ((_, solid), precision) in solids.iter_mut().zip(precisions) {
            solid.noise = precision.error(solid.largest());
        }
        Ok(Self { solids, is_truncated: !is_ended })
    }

    /// Millimeters in a unit, as far as this can be guessed: hardly any part is smaller than a millimeter.
    pub fn suggested_scale(&self) -> f64 {
        let verts = || self.solids.iter().flat_map(|(_, t)| &t.verts);
        let size =
            verts().fold(D3::NEG_INFINITY, |m, v| m.max(*v)) - verts().fold(D3::INFINITY, |m, v| m.min(*v));
        if size.max_element() < 1.0 { 1000.0 } else { 1.0 }
    }

    /// There are no units in the file, so the number of millimeters in one has to be given.
    pub fn model(&self, scale: f64) -> Model {
        let mut scaled = self.solids.clone();
        for (_, solid) in &mut scaled {
            solid.verts.iter_mut().for_each(|v| *v *= scale);
            solid.noise *= scale;
        }
        // Some programs write every side of a solid separately, and then most of the open edges meet others.
        let is_single = scaled.len() == 1;
        let counts: Vec<usize> =
            scaled.iter().map(|(_, t)| if is_single { 0 } else { t.count_open() }).collect();
        let open = || scaled.iter().zip(&counts).filter(|(_, n)| **n > 0).map(|((_, t), _)| t);
        if open().count() > 1 {
            let mut all = Triangles::default();
            for solid in open() {
                let first = all.verts.len() as u32;
                all.verts.extend(&solid.verts);
                all.tris.extend(solid.tris.iter().map(|t| t.map(|v| first + v)));
                all.noise = all.noise.max(solid.noise);
            }
            // It must not lose anything that is separate on purpose.
            let area: f64 = divide(&all).iter().map(|(t, _)| t.area()).sum();
            if all.count_open() < counts.iter().sum::<usize>() / 2 && area > 0.9999 * all.area() {
                let mut counts = counts.into_iter();
                scaled.retain(|_| counts.next() == Some(0));
                scaled.push((String::new(), all));
            }
        }
        let mut model = Model::new(vec![]);
        for (k, (name, solid)) in scaled.iter().enumerate() {
            let items = model.add_items(solid);
            let name = match name.as_str() {
                _ if scaled.len() == 1 => String::new(),
                "" => format!("Solid {}", k + 1),
                name => name.into(),
            };
            model.add_node(name, None, DMat4::IDENTITY, items);
        }
        model
    }
}

/// The binary files may start with the same word as the text ones.
fn is_text(data: &[u8]) -> bool {
    let start = &data[..data.len().min(1000)];
    let count = data.get(HEADER - 4..HEADER).map(|c| u32::from_le_bytes(c.try_into().unwrap()) as usize);
    if count.is_some_and(|n| n.checked_mul(TRIANGLE).is_some_and(|n| n + HEADER == data.len())) {
        return false;
    }
    let is_solid = start.trim_ascii_start().get(..5).is_some_and(|s| s.eq_ignore_ascii_case(b"solid"));
    is_solid && !start.contains(&0)
}
