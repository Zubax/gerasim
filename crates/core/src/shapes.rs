//! Simple solids for tests and benchmarks.

use crate::geom::{Part, V3};
use std::f32::consts::{FRAC_PI_4, TAU};

pub fn cuboid(lo: V3, hi: V3) -> Part {
    let verts = (0..8)
        .map(|i| {
            let pick = |k: usize| if i >> k & 1 == 1 { hi[k] } else { lo[k] };
            V3::new(pick(0), pick(1), pick(2))
        })
        .collect();
    let quads = [[0, 2, 3, 1], [4, 5, 7, 6], [0, 1, 5, 4], [2, 6, 7, 3], [0, 4, 6, 2], [1, 3, 7, 5]];
    let tris = quads.iter().flat_map(|&[a, b, c, d]| [[a, b, c], [a, c, d]]).collect();
    Part { verts, tris, ..Part::default() }
}

/// Number of segments for the given chord deviation.
pub fn segments(radius: f32, deviation: f32) -> u32 {
    let half = (1.0 - deviation / radius).acos();
    ((std::f32::consts::PI / half / 8.0).ceil() as u32 * 8).max(8)
}

fn chord_deviation(radius: f32, segments: u32) -> f32 {
    radius * (1.0 - (std::f32::consts::PI / segments as f32).cos())
}

/// A cylinder along Z, between `z0` and `z1`.
pub fn cylinder(r: f32, z0: f32, z1: f32, n: u32) -> Part {
    let mut part = Part { deviation: chord_deviation(r, n), ..Part::default() };
    for i in 0..n {
        let (s, c) = (i as f32 * TAU / n as f32).sin_cos();
        part.verts.extend([V3::new(r * c, r * s, z0), V3::new(r * c, r * s, z1)]);
    }
    for i in 0..n {
        let j = (i + 1) % n;
        part.tris.extend([[2 * i, 2 * j, 2 * j + 1], [2 * i, 2 * j + 1, 2 * i + 1]]);
        if i > 0 && i + 1 < n {
            part.tris.extend([[0, 2 * j, 2 * i], [1, 2 * i + 1, 2 * j + 1]]);
        }
    }
    part
}

/// A square plate of half-width `w` with a round hole of radius `r` along Z.
/// `n` must be a multiple of 8.
pub fn plate_with_hole(w: f32, r: f32, z0: f32, z1: f32, n: u32) -> Part {
    let mut part = Part { deviation: chord_deviation(r, n), ..Part::default() };
    for i in 0..n {
        let a = i as f32 * TAU / n as f32;
        let (s, c) = a.sin_cos();
        // Distance to the square along this direction.
        let folded = (a + FRAC_PI_4).rem_euclid(2.0 * FRAC_PI_4) - FRAC_PI_4;
        let q = w / folded.cos();
        for (k, z) in [(r, z0), (r, z1), (q, z0), (q, z1)] {
            part.verts.push(V3::new(k * c, k * s, z));
        }
    }
    for i in 0..n {
        let [a, b, c, d] = [4 * i, 4 * i + 1, 4 * i + 2, 4 * i + 3];
        let j = (i + 1) % n;
        let [e, f, g, h] = [4 * j, 4 * j + 1, 4 * j + 2, 4 * j + 3];
        part.tris.extend([
            [a, f, e],
            [a, b, f], // Hole wall, facing the axis.
            [c, g, h],
            [c, h, d], // Outer wall.
            [b, d, h],
            [b, h, f], // Top.
            [a, g, c],
            [a, e, g], // Bottom.
        ]);
    }
    part
}

pub fn translated(mut part: Part, by: V3) -> Part {
    part.verts.iter_mut().for_each(|v| *v += by);
    part
}

/// An open box with walls of the given thickness and four round standoffs. The cavity spans
/// `size` (x, y, z) starting at the origin of the floor's upper surface, centered in x and y.
pub fn enclosure(size: V3, wall: f32, standoff: f32) -> Vec<Part> {
    let (x, y) = (size.x / 2.0, size.y / 2.0);
    let mut parts = vec![
        cuboid(V3::new(-x - wall, -y - wall, -wall), V3::new(x + wall, y + wall, 0.0)),
        cuboid(V3::new(-x - wall, -y - wall, 0.0), V3::new(-x, y + wall, size.z)),
        cuboid(V3::new(x, -y - wall, 0.0), V3::new(x + wall, y + wall, size.z)),
        cuboid(V3::new(-x, -y - wall, 0.0), V3::new(x, -y, size.z)),
        cuboid(V3::new(-x, y, 0.0), V3::new(x, y + wall, size.z)),
    ];
    if standoff > 0.0 {
        for (sx, sy) in [(1.0, 1.0), (1.0, -1.0), (-1.0, 1.0), (-1.0, -1.0)] {
            let at = V3::new(sx * (x - 5.0), sy * (y - 5.0), 0.0);
            parts.push(translated(cylinder(3.0, 0.0, standoff, 40), at));
        }
    }
    parts
}

/// A solid with the given profile in the XZ plane, counterclockwise. It must be visible from its fourth point.
pub fn extrude(profile: &[[f32; 2]], length: f32) -> Part {
    let n = profile.len() as u32;
    let side = |y: f32| profile.iter().map(move |[x, z]| V3::new(*x, y, *z));
    let mut part = Part { verts: side(-length / 2.0).chain(side(length / 2.0)).collect(), ..Part::default() };
    for i in 0..n {
        let j = (i + 1) % n;
        part.tris.extend([[i, j + n, j], [i, i + n, j + n]]);
        part.faces.extend([i, i]);
        if i != 3 && j != 3 {
            part.tris.extend([[3, i, j], [3 + n, j + n, i + n]]);
            part.faces.extend([100, 101]);
        }
    }
    part
}
