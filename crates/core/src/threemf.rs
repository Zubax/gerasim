//! 3MF files: archives with one or several models in XML. The coordinates are in the units given in the file.

use crate::geom::D3;
use crate::mesh::{Model, Triangles};
use crate::step::Color;
use crate::stl::Precision;
use crate::zip::Archive;
use glam::{DMat3, DMat4, DQuat};
use quick_xml::events::{BytesStart, Event};
use quick_xml::reader::Reader;
use serde::Deserialize;
use std::borrow::Cow;
use std::collections::{HashMap, HashSet};

/// Where the model is unless told otherwise.
const DEFAULT_PATH: &str = "3D/3dmodel.model";
/// Nobody makes assemblies this deep, so they must contain themselves.
const MAX_DEPTH: usize = 64;

/// Path of the file that the object is defined in, and its identifier there.
type Key = (String, u32);

struct Component {
    object: Key,
    placement: DMat4,
    /// If it is different from that of the object.
    name: Option<String>,
    role: Role,
}

#[derive(Copy, Clone, Debug, PartialEq)]
enum Role {
    Solid,
    /// It is to be subtracted from the others.
    Negative,
    /// It has no effect on the shape.
    Auxiliary,
}

impl Role {
    fn parse(text: &str) -> Self {
        match text {
            "negative_part" | "NegativeVolume" => Self::Negative,
            // The number is used by the old versions.
            "modifier_part" | "ParameterModifier" | "1" => Self::Auxiliary,
            "support_blocker" | "support_enforcer" | "SupportBlocker" | "SupportEnforcer" => Self::Auxiliary,
            _ => Self::Solid,
        }
    }
}

/// What a slicer has to say about a part of an object.
#[derive(Debug)]
struct Note {
    /// The component, or the triangles if they are all in the same mesh.
    component: Option<u32>,
    triangles: Option<(usize, usize)>,
    name: String,
    role: Role,
}

#[derive(Default)]
struct Object {
    name: String,
    triangles: Triangles,
    precision: Precision,
    components: Vec<Component>,
    /// Auxiliary shapes such as the supports for printing.
    hidden: bool,
    /// Its color is used for the triangles that have none.
    color: u32,
}

#[derive(Default)]
struct Reader3mf {
    objects: HashMap<Key, Object>,
    /// The objects in the order of their appearance.
    order: Vec<Key>,
    palette: Vec<Color>,
    items: Vec<Component>,
}

/// Attributes of an element by their names without the prefixes.
struct Attributes<'a>(Vec<(&'a str, Cow<'a, str>)>);

impl<'a> Attributes<'a> {
    fn new(element: &'a BytesStart) -> Self {
        let decode = |value: Cow<'a, str>| {
            let decoded = quick_xml::escape::unescape(&value).ok().filter(|d| **d != *value);
            decoded.map(|d| d.into_owned()).map_or(value, Cow::Owned)
        };
        let mut all = element.attributes();
        let all = all.with_checks(false).flatten();
        Self(all.map(|a| (a.key.local_name().into_inner(), decode(a.value))).collect())
    }

    fn get(&self, name: &str) -> Option<&str> {
        self.0.iter().find(|(n, _)| *n == name).map(|(_, v)| v.as_ref())
    }

    fn number(&self, name: &str) -> Option<u32> {
        self.get(name)?.trim().parse().ok()
    }
}

/// What PrusaSlicer 3 knows about the objects.
#[derive(Deserialize)]
struct Project {
    objects: Vec<ProjectObject>,
}

#[derive(Deserialize)]
struct ProjectObject {
    id: u32,
    volumes: Vec<ProjectVolume>,
}

#[derive(Deserialize)]
struct ProjectVolume {
    id: u32,
    #[serde(rename = "type")]
    kind: String,
}

/// Reads the model; its items are the solids of its objects.
pub fn parse(data: &[u8]) -> Result<Model, String> {
    if !Archive::is_archive(data) {
        return Err("not a 3MF file".into());
    }
    let archive = Archive::open(data)?;
    let mut reader = Reader3mf::default();
    let root = find_root(&archive)?;
    // The items of the other files are not used.
    let mut queue = reader.read(&archive, &root)?;
    let mut known = HashSet::from([root.to_lowercase()]);
    while let Some(path) = queue.pop() {
        if known.insert(path.to_lowercase()) {
            let items = std::mem::take(&mut reader.items);
            queue.extend(reader.read(&archive, &path)?);
            reader.items = items;
        }
    }
    reader.read_notes(&archive, &root)?;
    let mut model = Model::new(std::mem::take(&mut reader.palette));
    let mut items = std::mem::take(&mut reader.items);
    if items.is_empty() {
        let used: HashSet<&Key> =
            reader.objects.values().flat_map(|o| &o.components).map(|c| &c.object).collect();
        let free = reader.order.iter().filter(|key| !used.contains(key));
        items = free.map(|key| Component::new(key.clone(), DMat4::IDENTITY)).collect();
    }
    let mut baked = HashMap::new();
    for item in &items {
        reader.add(&mut model, &mut baked, item, None, DMat4::IDENTITY, 0)?;
    }
    if model.items.is_empty() {
        return Err("there are no triangles in the file".into());
    }
    Ok(model)
}

/// The relationships of the archive tell which model is the main one.
fn find_root(archive: &Archive) -> Result<String, String> {
    let mut found = None;
    if let Some(text) = archive.read("_rels/.rels")? {
        visit(&text, |event| {
            if let Element::Start(name, attributes) = event
                && name == "Relationship"
                && attributes.get("Type").is_some_and(|t| t.ends_with("/3dmodel"))
            {
                found = found.take().or(attributes.get("Target").map(String::from));
            }
            Ok(())
        })?;
    }
    Ok(found.unwrap_or_else(|| DEFAULT_PATH.into()))
}

enum Element<'a> {
    Start(&'a str, &'a Attributes<'a>),
    End(&'a str),
}

/// Visits the elements in the order of the document.
fn visit(text: &[u8], mut visitor: impl FnMut(Element) -> Result<(), String>) -> Result<(), String> {
    let text = String::from_utf8_lossy(text);
    let mut reader = Reader::from_str(&text);
    loop {
        match reader.read_event().map_err(|e| format!("the file is damaged: {e}"))? {
            Event::Start(e) => visitor(Element::Start(e.local_name().as_ref(), &Attributes::new(&e)))?,
            Event::Empty(e) => {
                visitor(Element::Start(e.local_name().as_ref(), &Attributes::new(&e)))?;
                visitor(Element::End(e.local_name().as_ref()))?;
            }
            Event::End(e) => visitor(Element::End(e.local_name().as_ref()))?,
            Event::Eof => return Ok(()),
            _ => {}
        }
    }
}

/// Fails if a part of the shape would be missing. The namespace is like `http://schemas.microsoft.com/3dmanufacturing/...`.
fn check_extension(namespace: &str) -> Result<(), String> {
    const NAMES: [(&str, &str); 4] = [
        ("/beamlattice/", "beam lattices"),
        ("/displacement/", "displaced surfaces"),
        ("/booleanoperations/", "boolean operations"),
        ("/volumetric/", "volumetric data"),
    ];
    let found = NAMES.iter().find(|(part, _)| namespace.contains(part));
    found.map_or(Ok(()), |(_, name)| Err(format!("{name} are not supported")))
}

/// Millimeters.
fn unit(name: &str) -> f64 {
    match name {
        "micron" => 0.001,
        "centimeter" => 10.0,
        "inch" => 25.4,
        "foot" => 304.8,
        "meter" => 1000.0,
        _ => 1.0,
    }
}

/// `#RRGGBB` or `#RRGGBBAA`.
fn color(text: &str) -> Option<Color> {
    let digits = text.trim().strip_prefix('#')?;
    let channel = |k: usize| Some(u8::from_str_radix(digits.get(2 * k..2 * k + 2)?, 16).ok()? as f32 / 255.0);
    Some([channel(0)?, channel(1)?, channel(2)?, channel(3).unwrap_or(1.0)])
}

/// The first nine numbers are the images of the axes, and the last three are the translation.
fn placement(text: Option<&str>, scale: f64) -> Result<DMat4, String> {
    let Some(text) = text else { return Ok(DMat4::IDENTITY) };
    let numbers: Vec<f64> = text.split_whitespace().filter_map(|x| x.parse().ok()).collect();
    let m: [f64; 12] = numbers.try_into().map_err(|_| "a placement is not valid")?;
    let column = |k: usize| D3::new(m[k * 3], m[k * 3 + 1], m[k * 3 + 2]);
    let linear = DMat3::from_cols(column(0), column(1), column(2));
    Ok(DMat4::from_mat3_translation(linear, column(3) * scale))
}

impl Component {
    fn new(object: Key, placement: DMat4) -> Self {
        Self { object, placement, name: None, role: Role::Solid }
    }
}

/// The paths are compared like this.
fn key(path: &str, id: u32) -> Key {
    (path.trim_start_matches('/').to_lowercase(), id)
}

impl Reader3mf {
    /// The slicers keep the names and the roles of the parts in their own files. The ones based on the same program use
    /// similar formats.
    fn read_notes(&mut self, archive: &Archive, root: &str) -> Result<(), String> {
        // The format may change, in which case there is nothing to be known.
        let project = archive.read("Metadata/PrusaSlicer3_project.json")?;
        let project: Option<Project> = project.and_then(|text| serde_json::from_slice(&text).ok());
        for ProjectObject { id, volumes } in project.into_iter().flat_map(|p| p.objects) {
            let note = |v: ProjectVolume| Note {
                component: Some(v.id),
                triangles: None,
                name: String::new(),
                role: Role::parse(&v.kind),
            };
            self.apply_notes(key(root, id), String::new(), volumes.into_iter().map(note).collect());
        }
        for path in ["Metadata/model_settings.config", "Metadata/Slic3r_PE_model.config"] {
            let Some(text) = archive.read(path)? else { continue };
            // The object that is being described, its name, and its parts.
            let mut current: Option<(u32, String, Vec<Note>)> = None;
            let mut is_part = false;
            visit(&text, |event| {
                match event {
                    Element::Start("object", a) => {
                        current = a.number("id").map(|id| (id, String::new(), vec![]))
                    }
                    Element::Start("part" | "volume", a) => {
                        is_part = true;
                        if let Some((_, _, notes)) = &mut current {
                            let index = |name| a.number(name).map(|i| i as usize);
                            notes.push(Note {
                                component: a.number("id"),
                                triangles: index("firstid").zip(index("lastid")),
                                name: String::new(),
                                role: a.get("subtype").map_or(Role::Solid, Role::parse),
                            });
                        }
                    }
                    Element::Start("metadata", a) => {
                        let (Some(key), Some(value)) = (a.get("key"), a.get("value")) else { return Ok(()) };
                        match (key, &mut current) {
                            ("name", Some((_, name, notes))) => {
                                let note = notes.last_mut().filter(|_| is_part).map(|n| &mut n.name);
                                *note.unwrap_or(name) = value.trim().into();
                            }
                            ("volume_type", Some((_, _, notes))) if is_part => {
                                notes.last_mut().into_iter().for_each(|n| n.role = Role::parse(value));
                            }
                            ("modifier", Some((_, _, notes))) if is_part && value == "1" => {
                                notes.last_mut().into_iter().for_each(|n| n.role = Role::Auxiliary);
                            }
                            _ => {}
                        }
                    }
                    Element::End("part" | "volume") => is_part = false,
                    Element::End("object") => {
                        if let Some((id, name, notes)) = current.take() {
                            self.apply_notes(key(root, id), name, notes);
                        }
                    }
                    _ => {}
                }
                Ok(())
            })?;
        }
        Ok(())
    }

    fn apply_notes(&mut self, key: Key, name: String, notes: Vec<Note>) {
        let Some(object) = self.objects.get_mut(&key) else { return };
        if !name.is_empty() {
            object.name = name;
        }
        let (mut parts, mut added) = (vec![], vec![]);
        // There may be several components with the same shape, whose notes are in the same order.
        let mut counts: HashMap<u32, usize> = HashMap::new();
        for component in &mut object.components {
            let id = component.object.1;
            let own: Vec<&Note> = notes.iter().filter(|n| n.component == Some(id)).collect();
            let count = counts.entry(id).or_default();
            if let Some(note) = own.get(*count).or(own.last()) {
                component.name = Some(note.name.clone()).filter(|n| !n.is_empty());
                component.role = note.role;
            }
            *count += 1;
        }
        for note in notes {
            let Some((first, last)) = note.triangles else { continue };
            let all = &object.triangles;
            let Some(tris) = all.tris.get(first..=last) else { return };
            // Only take the vertices that it needs.
            let mut indices: HashMap<u32, u32> = HashMap::new();
            let mut triangles = Triangles {
                colors: all.colors[first..=last].to_vec(),
                noise: all.noise,
                ..Default::default()
            };
            for t in tris {
                triangles.tris.push(t.map(|v| {
                    *indices.entry(v).or_insert_with(|| {
                        triangles.verts.push(all.verts[v as usize]);
                        triangles.verts.len() as u32 - 1
                    })
                }));
            }
            parts.push((Object { name: note.name, triangles, ..Default::default() }, note.role));
        }
        // There is nothing to divide otherwise.
        if parts.len() > 1 {
            object.triangles = Default::default();
            for (k, (part, role)) in (0..).zip(parts) {
                let key = (format!("{} {}", key.0, key.1), k);
                object.components.push(Component { role, ..Component::new(key.clone(), DMat4::IDENTITY) });
                added.push((key, part));
            }
        }
        self.objects.extend(added);
    }

    /// Reads one of the models; returns the paths of the others that it refers to.
    fn read(&mut self, archive: &Archive, path: &str) -> Result<Vec<String>, String> {
        let text = archive.read(path)?.ok_or("there is no model in the file")?;
        let (own, _) = key(path, 0);
        let mut others = vec![];
        let mut refer = |attributes: &Attributes| -> Result<Key, String> {
            let id = attributes.number("objectid").ok_or("an object is not valid")?;
            Ok(match attributes.get("path") {
                Some(path) => {
                    others.push(path.to_string());
                    key(path, id)
                }
                None => (own.clone(), id),
            })
        };
        let mut scale = 1.0;
        // Palettes by their identifiers.
        let mut groups: HashMap<u32, Vec<u32>> = HashMap::new();
        let mut group = 0;
        let mut object: Option<(u32, Object, Option<u32>)> = None;
        let coordinate = |a: &Attributes, name: &str, precision: &mut Precision| -> Result<f64, String> {
            let value = a.get(name).and_then(|x| precision.parse(x.trim()));
            value.filter(|x| x.is_finite()).ok_or_else(|| "some of the coordinates are not valid".into())
        };
        let find = |groups: &HashMap<u32, Vec<u32>>, pid: Option<u32>, index: Option<u32>| -> Option<u32> {
            groups.get(&pid?)?.get(index? as usize).copied()
        };
        visit(&text, |event| {
            match event {
                Element::Start(name, a) => match name {
                    "model" => {
                        scale = unit(a.get("unit").unwrap_or_default());
                        for prefix in a.get("requiredextensions").unwrap_or_default().split_whitespace() {
                            check_extension(a.get(prefix).unwrap_or_default())?;
                        }
                    }
                    "basematerials" | "colorgroup" => group = a.number("id").unwrap_or(0),
                    "base" | "color" => {
                        let color = a.get("displaycolor").or(a.get("color")).and_then(color);
                        let index = color.map_or(0, |c| {
                            self.palette.push(c);
                            self.palette.len() as u32
                        });
                        groups.entry(group).or_default().push(index);
                    }
                    "object" => {
                        let id = a.number("id").ok_or("an object is not valid")?;
                        let kind = a.get("type").unwrap_or("model");
                        let found = Object {
                            name: a.get("name").or(a.get("partnumber")).unwrap_or_default().trim().into(),
                            hidden: !matches!(kind, "model" | "surface"),
                            color: find(&groups, a.number("pid"), a.number("pindex")).unwrap_or(0),
                            ..Default::default()
                        };
                        object = Some((id, found, a.number("pid")));
                    }
                    "vertex" => {
                        if let Some((_, object, _)) = &mut object {
                            let p = D3::new(
                                coordinate(a, "x", &mut object.precision)?,
                                coordinate(a, "y", &mut object.precision)?,
                                coordinate(a, "z", &mut object.precision)?,
                            );
                            object.triangles.verts.push(p);
                        }
                    }
                    "triangle" => {
                        if let Some((_, object, pid)) = &mut object {
                            let count = object.triangles.verts.len() as u32;
                            let vertex = |name| a.number(name).filter(|v| *v < count);
                            let [Some(v1), Some(v2), Some(v3)] = ["v1", "v2", "v3"].map(vertex) else {
                                return Err("some of the triangles are not valid".into());
                            };
                            object.triangles.tris.push([v1, v2, v3]);
                            let color = find(&groups, a.number("pid").or(*pid), a.number("p1"));
                            object.triangles.colors.push(color.unwrap_or(object.color));
                        }
                    }
                    "component" => {
                        let found = Component::new(refer(a)?, placement(a.get("transform"), scale)?);
                        if let Some((_, object, _)) = &mut object {
                            object.components.push(found);
                        }
                    }
                    "item" => {
                        let placement = placement(a.get("transform"), scale)?;
                        self.items.push(Component::new(refer(a)?, placement));
                    }
                    _ => {}
                },
                Element::End("object") => {
                    if let Some((id, object, _)) = object.take() {
                        let key = (own.clone(), id);
                        self.order.push(key.clone());
                        self.objects.insert(key, object);
                    }
                }
                Element::End(_) => {}
            }
            Ok(())
        })?;
        for object in self.objects.iter_mut().filter(|((path, _), _)| *path == own).map(|(_, o)| o) {
            let triangles = &mut object.triangles;
            triangles.noise = object.precision.error(triangles.largest()) * scale;
            triangles.verts.iter_mut().for_each(|v| *v *= scale);
        }
        Ok(others)
    }

    /// Adds an occurrence of an object along with its components. `baked` are the items of the objects that have been
    /// added already with the given deformation.
    fn add(
        &self,
        model: &mut Model,
        baked: &mut HashMap<(Key, [u64; 9]), Vec<u32>>,
        component: &Component,
        parent: Option<u32>,
        placement: DMat4,
        depth: usize,
    ) -> Result<(), String> {
        let object = self.objects.get(&component.object).ok_or("an object is missing")?;
        if depth > MAX_DEPTH {
            return Err("an object contains itself".into());
        }
        model.num_negative += (component.role == Role::Negative) as u32;
        if object.hidden || component.role != Role::Solid {
            return Ok(());
        }
        let total = placement * component.placement;
        let mut items = vec![];
        let mut place = total;
        if !object.triangles.tris.is_empty() {
            // The shapes may be stretched, and then a cylinder is not one anymore.
            let linear = DMat3::from_mat4(total);
            let error = linear.transpose() * linear - DMat3::IDENTITY;
            let is_rigid =
                error.to_cols_array().iter().all(|x| x.abs() < 1.0e-5) && linear.determinant() > 0.0;
            let translation = total.w_axis.truncate();
            let deformation = if is_rigid { DMat3::IDENTITY } else { linear };
            let rotation = if is_rigid { DQuat::from_mat3(&linear).normalize() } else { DQuat::IDENTITY };
            place = DMat4::from_rotation_translation(rotation, translation);
            let key = (component.object.clone(), deformation.to_cols_array().map(f64::to_bits));
            items = baked
                .entry(key)
                .or_insert_with(|| {
                    if is_rigid {
                        return model.add_items(&object.triangles);
                    }
                    let mut triangles = object.triangles.clone();
                    triangles.verts.iter_mut().for_each(|v| *v = linear * *v);
                    triangles.noise *= linear.to_cols_array().iter().fold(0.0, |m: f64, x| m.max(x.abs()));
                    if linear.determinant() < 0.0 {
                        triangles.tris.iter_mut().for_each(|t| t.swap(1, 2));
                    }
                    model.add_items(&triangles)
                })
                .clone();
        }
        let name = component.name.as_ref().unwrap_or(&object.name);
        let name = if name.is_empty() { format!("Object {}", component.object.1) } else { name.clone() };
        let node = model.add_node(name, parent, place, items);
        for child in &object.components {
            self.add(model, baked, child, Some(node), total, depth + 1)?;
        }
        Ok(())
    }
}
