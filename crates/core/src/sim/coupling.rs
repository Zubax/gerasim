//! Couplings tie the rotation of a wheel to that of another wheel or to the motion of a rack. Something else has to hold the
//! axes, which may move as well, so planets are like any other wheels.

use super::twist::Twist;
use crate::contact::Teeth;
use crate::geom::{D3, V3};
use serde::{Deserialize, Serialize};
use std::f64::consts::TAU;

/// The axes of both bodies and the marks, see `Coupling::marks`, in the same frame.
#[derive(Copy, Clone, Debug)]
pub(super) struct Axes {
    pub centers: [D3; 2],
    pub directions: [D3; 2],
    pub marks: [D3; 2],
}

impl Axes {
    /// The radii of a worm and its wheel up to the tips of the teeth, in the order of the bodies. Nothing if the axes are parallel
    /// or meet, or if there are no wheels.
    fn tips(&self, surface: impl Fn(usize, D3, D3) -> Option<f64>) -> Option<[f64; 2]> {
        let Self { centers, directions: [a, b], .. } = *self;
        let (gap, normal) = (centers[1] - centers[0], a.cross(b));
        // The shortest way from one axis to the other one.
        let start = centers[0] + a * (gap.cross(b).dot(normal) / normal.length_squared());
        let way = gap.project_onto(normal);
        let (length, direction) = (way.length(), way.try_normalize()?);
        // How far the surfaces are from the other axis, which depends on the place along the worm.
        let radii = |shift: D3| {
            let second = surface(1, start + shift, direction).filter(|d| *d < length)?;
            let first = surface(0, start + shift + way, -direction).filter(|d| *d < length)?;
            Some([length - first, length - second])
        };
        // It may slip through between two triangles.
        let here = (0..10).find_map(|k| radii((a + b * 0.7) * (0.001 * k as f64 * length)))?;
        let (worm, radius) = if here[0] < here[1] { (a, here[0]) } else { (b, here[1]) };
        // This is more than one turn of the thread.
        let shifts = (-10..=10).map(|k| worm * (0.0501 * k as f64 * radius));
        Some(shifts.filter_map(radii).fold(here, |tips, r| [tips[0].max(r[0]), tips[1].max(r[1])]))
    }
}

#[derive(Copy, Clone, Debug, Serialize, Deserialize)]
enum Layout {
    Parallel,
    /// The axes meet, or at least they are not parallel. This is the radius of the smaller wheel, mm.
    Crossing(f64),
    /// The second body moves along its axis.
    Rack,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Coupling {
    /// How many times faster than the first wheel the second one turns; positive if both turn the same way about their own
    /// axes. This is the displacement in millimeters per radian if the second body is a rack.
    ratio: f64,
    layout: Layout,
    /// See `Teeth::tips`.
    tips: Option<[f64; 2]>,
    /// Directions across the axes in the frames of the bodies, which show how far the wheels have turned.
    pub(super) marks: [V3; 2],
    /// How far they have turned, rad, or how far the rack has moved, mm. Full turns count, so nothing drifts.
    pub(super) ways: [f64; 2],
}

/// The place where the bodies roll on each other, so both of them have the same velocity there.
pub(super) struct Mesh {
    /// The direction of that velocity, and its moment about the origin. If both wheels turn equally fast, this place is
    /// infinitely far away, so both vectors are scaled.
    pub along: Twist,
    /// How far the second body is ahead of the first one there, mm.
    pub error: f64,
    /// See `Coupling::ways`.
    pub ways: [f64; 2],
    /// Where the marks are if nothing has turned.
    zeros: [D3; 2],
}

impl Coupling {
    /// The ratio must not be zero. The radius is that of the smaller body about its axis. Returns nothing if the bodies cannot
    /// roll on each other, e.g., because the axes of the wheels are the same. The marks are in the frame of the axes at first. The
    /// function tells how far the surface of a body is from a point in a direction.
    pub(super) fn new(
        ratio: f64,
        is_rack: bool,
        axes: &Axes,
        radius: f64,
        surface: impl Fn(usize, D3, D3) -> Option<f64>,
    ) -> Option<Self> {
        let layout = match axes.directions[0].cross(axes.directions[1]).length() {
            _ if is_rack => Layout::Rack,
            sine if sine < 0.02 => Layout::Parallel,
            _ => Layout::Crossing(radius),
        };
        let new = Self { ratio, layout, tips: None, marks: [V3::ZERO; 2], ways: [0.0; 2] };
        let apart = (axes.centers[1] - axes.centers[0]).reject_from_normalized(axes.directions[0]).length();
        if matches!(layout, Layout::Parallel) && apart < 0.001 * radius {
            return None;
        }
        let marks = new.mesh(axes)?.zeros.map(|z| z.as_vec3());
        let tips = matches!(layout, Layout::Crossing(_)).then(|| axes.tips(surface)).flatten();
        Some(Self { marks, tips, ..new })
    }

    /// Nothing if there is no such place because the wheels have the same axis.
    pub(super) fn mesh(&self, axes: &Axes) -> Option<Mesh> {
        let Axes { centers, directions: [a, b], marks } = *axes;
        let (ratio, gap, normal) = (self.ratio, centers[1] - centers[0], a.cross(b));
        let across = [b.reject_from_normalized(a), a.reject_from_normalized(b)].map(D3::normalize_or_zero);
        // The weight is the speed there if the second body moves at the unit speed and the first one does not.
        let (along, weight, zeros) = match self.layout {
            Layout::Parallel => {
                // The directions of the axes may be opposite.
                let (sign, scale) = (a.dot(b).signum(), 1.0 / (1.0 + ratio.abs()));
                let line = gap.reject_from_normalized(a);
                let zero = line.try_normalize()?;
                let along = a.cross(zero);
                let part = scale * (ratio * sign - 1.0);
                let scaled = centers[0] * part + line * (scale * ratio * sign);
                ([along * part, scaled.cross(along)], scale * sign * line.length(), [zero; 2])
            }
            Layout::Crossing(radius) => {
                let meeting = centers[0] + a * (gap.cross(b).dot(normal) / normal.length_squared());
                let line = a - b * ratio;
                // Any point of this line will do.
                let point = meeting + line.normalize() * radius;
                let along = normal.try_normalize()?;
                let weight = -radius * normal.length() / line.length();
                ([along, point.cross(along)], weight, across)
            }
            Layout::Rack => {
                let point = centers[0] - normal.try_normalize()? * ratio;
                ([b, point.cross(b)], 1.0, across)
            }
        };
        let way = |k: usize| {
            let (zero, mark) = (zeros[k], marks[k]);
            let angle = zero.cross(mark).dot(axes.directions[k]).atan2(zero.dot(mark));
            // The nearest possibility to what is known.
            angle + ((self.ways[k] - angle) / TAU).round() * TAU
        };
        let ways = [way(0), if matches!(self.layout, Layout::Rack) { gap.dot(b) } else { way(1) }];
        Some(Mesh { along, error: weight * (ways[1] - ratio * ways[0]), ways, zeros })
    }

    /// Nothing if both wheels turn equally fast, so they do not roll on each other.
    pub(super) fn teeth(&self, axes: &Axes) -> Option<Teeth> {
        let Axes { centers: [center, other], directions: [a, b], .. } = *axes;
        // The velocity of the second body relative to the first one at the center of the latter, and the relative rotation, while
        // the first one turns at the unit speed and something holds the axes.
        let (velocity, spin) = match self.layout {
            Layout::Rack => (b * self.ratio, -a),
            _ => (b.cross(center - other) * self.ratio, b * self.ratio - a),
        };
        let direction = spin.try_normalize().filter(|_| spin.length() > 0.001)?;
        let line = [center + spin.cross(velocity) / spin.length_squared(), direction];
        let is_rack = matches!(self.layout, Layout::Rack);
        let wheels = [[center, a], [other, b]].map(|wheel| wheel.map(|x| x.as_vec3()));
        Some(Teeth {
            line: line.map(|x| x.as_vec3()),
            wheels: wheels[..if is_rack { 1 } else { 2 }].to_vec(),
            tips: self.tips.map(|tips| tips.map(|r| r as f32)),
            rack: is_rack.then(|| a.cross(b).normalize().as_vec3()),
        })
    }

    /// How far the second body is ahead of the first one, rad or mm.
    pub(super) fn error(&self, axes: &Axes) -> f64 {
        self.mesh(axes).map_or(0.0, |m| m.ways[1] - self.ratio * m.ways[0])
    }
}
