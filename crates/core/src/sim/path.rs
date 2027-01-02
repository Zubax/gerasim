//! The general mate: the second body keeps to a set of poses relative to the first one. The set is given by one to three
//! paths, one after the other, each of them a table of poses: one path is a curve of any shape, two or three are a surface or
//! a volume of poses. A hinge is a path that turns, a cylinder in a bore one that turns after one that slides, a pin in a
//! curved slot one that turns after the curve of the slot, a screw a helix. Three paths that turn do not replace a ball, because
//! two of the axes may coincide.

use super::mates::{SPIN_ARM, SPIN_DAMPING, corrected, lighter};
use super::twist::{
    Measure, Measured, Pose, Twist, complement, duals, exp, extend, inverse, log, moved, then,
};
use super::{Body, RECOVERY};
use crate::geom::D3;
use crate::solver::Row;
use glam::DQuat;
use serde::{Deserialize, Serialize};

/// Ascending values, and the displacements of the second body relative to the first one that they stand for. There is no
/// displacement at the value zero, which has to be within their range. From one to the next, the motion is a screw of less
/// than half a turn. The ends are stops.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Path(pub Vec<(f64, D3, DQuat)>);

/// The body that the paths are measured by, in their coordinates. This is the one that is moved more easily, e.g., a wheel and not
/// the distant frame that its axis belongs to.
#[derive(Copy, Clone, Debug, Serialize, Deserialize)]
struct Reference {
    /// Where it is at the value zero.
    start: Measure,
    /// Whether it is the second one, which moves along the paths.
    moves: bool,
}

impl Reference {
    /// The same if the second body is displaced.
    fn at(&self, (shift, turn): Pose) -> Measure {
        let center = if self.moves { turn * self.start.center + shift } else { self.start.center };
        Measure { center, ..self.start }
    }

    /// Whether the way from one row to another one is definite.
    fn is_motion(&self, a: (f64, D3, DQuat), b: (f64, D3, DQuat)) -> bool {
        a.0 < b.0 && self.distance((a.1, a.2), (b.1, b.2)) > 1.0e-6 && a.2.angle_between(b.2) < 3.1
    }

    fn distance(&self, a: Pose, b: Pose) -> f64 {
        self.at(a).motion(log(then(b, inverse(a)))).length()
    }
}

impl Path {
    fn is_valid(&self, reference: &Reference) -> bool {
        let is_finite = |p: &(f64, D3, DQuat)| p.0.is_finite() && p.1.is_finite() && p.2.is_normalized();
        self.0.len() > 1
            && self.0.iter().all(is_finite)
            && self.0.windows(2).all(|p| reference.is_motion(p[0], p[1]))
            && (self.range().0..=self.range().1).contains(&0.0)
    }

    /// The same with the length of the way as the value, so nothing depends on how the given values are distributed.
    fn by_length(mut self, reference: &Reference) -> Self {
        let zero = self.segment(0.0);
        let part = -self.0[zero - 1].0 / (self.0[zero].0 - self.0[zero - 1].0);
        let mut ends = vec![0.0];
        for p in self.0.windows(2) {
            ends.push(ends[ends.len() - 1] + reference.distance((p[0].1, p[0].2), (p[1].1, p[1].2)));
        }
        let start =
            if part == 1.0 { ends[zero] } else { ends[zero - 1] + part * (ends[zero] - ends[zero - 1]) };
        self.0.iter_mut().zip(ends).for_each(|(row, end)| row.0 = end - start);
        self
    }

    /// Leaves out the rows that are on the way between others, because there may be hundreds of them, and everything is copied
    /// whenever something may have to be undone.
    fn simplified(self, reference: &Reference) -> Self {
        let mut rows: Vec<(f64, D3, DQuat)> = vec![];
        for row in self.0 {
            while let [.., a, b] = rows[..] {
                let direct = Self(vec![a, row]);
                let off = reference.distance((b.1, b.2), direct.at(b.0, 1).0);
                if !reference.is_motion(a, row) || off > 1.0e-7 {
                    break;
                }
                rows.pop();
            }
            rows.push(row);
        }
        Self(rows)
    }

    /// The one that the value is in, given by the index of its end.
    fn segment(&self, value: f64) -> usize {
        self.0.partition_point(|p| p.0 <= value).clamp(1, self.0.len() - 1)
    }

    /// The values that belong to a segment. The first one and the last one continue beyond the ends.
    fn span(&self, segment: usize) -> (f64, f64) {
        let lo = if segment == 1 { f64::NEG_INFINITY } else { self.0[segment - 1].0 };
        (lo, if segment == self.0.len() - 1 { f64::INFINITY } else { self.0[segment].0 })
    }

    /// Where the segment meets another one, and which one this is, if the value is that close to it.
    fn neighbor(&self, value: f64, segment: usize, tolerance: f64) -> Option<(f64, usize)> {
        let (lo, hi) = self.span(segment);
        let is_near = |end: f64| (value - end).abs() <= tolerance;
        if is_near(lo) { Some((lo, segment - 1)) } else { is_near(hi).then_some((hi, segment + 1)) }
    }

    /// The displacement at the value, which is in the given segment, and its change with the value.
    fn at(&self, value: f64, segment: usize) -> (Pose, Twist) {
        let [a, b] = [self.0[segment - 1], self.0[segment]];
        let first = (a.1, a.2);
        let twist = log(then((b.1, b.2), inverse(first))).map(|x| x / (b.0 - a.0));
        (then(exp(twist.map(|x| x * (value - a.0))), first), twist)
    }

    fn range(&self) -> (f64, f64) {
        (self.0[0].0, self.0[self.0.len() - 1].0)
    }
}

/// The cosine of twenty degrees. Where a path bends by more than that, the body comes to a stop before it continues along the
/// next segment. Everything else is like a curve.
const BEND: f64 = 0.94;

/// How far from a row the direction begins to turn, mm. This is much more than what a body that rests there moves by within a step,
/// and too little for the next segment to pull it there.
const TURN: f64 = 0.5;

/// How close to a sharp bend the body may take either of the segments, mm. This is more than what it moves by because of its load.
const CORNER: f64 = 0.01;

/// Limits of a value that are none.
const ANYWHERE: (f64, f64) = (f64::NEG_INFINITY, f64::INFINITY);

/// The state of the general mate.
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Guide {
    paths: Vec<Path>,
    /// The rows of every path where it bends sharply.
    bends: Vec<Vec<usize>>,
    /// The present ones, mm, see `Path::by_length`. They are kept from step to step, so nothing drifts.
    values: Vec<f64>,
    /// Where the coordinates of the paths are in the frames of both bodies. They coincide at the value zero.
    pub(super) frames: [Pose; 2],
    reference: Reference,
}

/// The place on the paths that is the nearest to some pose.
struct Nearest {
    values: Vec<f64>,
    segments: Vec<usize>,
    /// The pose is beyond a corner between two segments, so neither of them leads any closer.
    corners: Vec<bool>,
    /// What is left of the deviation.
    rest: Measured,
}

impl Guide {
    /// The bodies are at the value zero. The coordinates of the paths are given in the frame of the first body.
    pub(super) fn new(paths: Vec<Path>, frame: Pose, bodies: [&Body; 2]) -> Option<Self> {
        let [a, b] = bodies.map(Body::pose);
        let back = inverse(then(a, frame));
        let [first, second] =
            [0, 1].map(|k| Reference { start: Measure::of(bodies[k], back), moves: k == 1 });
        let reference = if std::ptr::eq(lighter(bodies), bodies[0]) { first } else { second };
        if !(1..=3).contains(&paths.len()) || !paths.iter().all(|path| path.is_valid(&reference)) {
            return None;
        }
        let paths: Vec<Path> =
            paths.into_iter().map(|path| path.by_length(&reference).simplified(&reference)).collect();
        let bends = |path: &Path| {
            let is_bend = |row: &usize| {
                let (value, shift, turn) = path.0[*row];
                let measure = reference.at((shift, turn));
                let [a, b] = [*row, row + 1].map(|k| measure.motion(path.at(value, k).1).normalized());
                a.dot(b) < BEND
            };
            (1..path.0.len() - 1).filter(is_bend).collect()
        };
        Some(Self {
            values: vec![0.0; paths.len()],
            bends: paths.iter().map(bends).collect(),
            paths,
            frames: [frame, inverse(then(back, b))],
            reference,
        })
    }

    /// The values between which the body can move without passing a sharp bend, given the segment.
    fn limits(&self, i: usize, segment: usize) -> (f64, f64) {
        let (bends, rows) = (&self.bends[i], &self.paths[i].0);
        let next = bends.partition_point(|&b| b < segment);
        let lo = next.checked_sub(1).map_or(ANYWHERE.0, |k| rows[bends[k]].0);
        (lo, bends.get(next).map_or(ANYWHERE.1, |&b| rows[b].0))
    }

    fn segments(&self, values: &[f64]) -> Vec<usize> {
        self.paths.iter().zip(values).map(|(path, &value)| path.segment(value)).collect()
    }

    /// The displacement at the given values, and how it changes with every one of them.
    fn at(&self, values: &[f64], segments: &[usize]) -> (Pose, Vec<Twist>) {
        let mut pose = (D3::ZERO, DQuat::IDENTITY);
        let mut twists = vec![];
        for (path, (&value, &segment)) in self.paths.iter().zip(values.iter().zip(segments)) {
            let (next, twist) = path.at(value, segment);
            twists.push(moved(pose, twist));
            pose = then(pose, next);
        }
        (pose, twists)
    }

    /// The next segment and how much of it there is at the value, which is a half at the row between them and nothing if it is not
    /// near. Nothing continues beyond a sharp bend either.
    fn beyond(&self, i: usize, segment: usize, value: f64) -> Option<(usize, f64)> {
        let (rows, (least, most)) = (&self.paths[i].0, self.limits(i, segment));
        let length = |segment: usize| rows[segment].0 - rows[segment - 1].0;
        let (lo, hi) = (rows[segment - 1].0, rows[segment].0);
        let (end, next) = if value - lo < hi - value { (lo, segment - 1) } else { (hi, segment + 1) };
        if !(1..rows.len()).contains(&next) || end == least || end == most {
            return None;
        }
        let reach = TURN.min(0.5 * length(segment)).min(0.5 * length(next));
        let part = 0.5 - 0.5 * (value - end).abs() / reach;
        (part > 0.0).then_some((next, part))
    }

    /// How the displacement changes with every one of the values on the way between two places. The direction turns steadily around
    /// the rows, otherwise it would jump there and nothing could rest.
    fn ways(&self, from: &Nearest, to: &Nearest, measure: &Measure) -> Vec<Measured> {
        let mut pose = (D3::ZERO, DQuat::IDENTITY);
        let way = |(i, path): (usize, &Path)| {
            // At a sharp corner, only the segment that is taken matters.
            let segment = if from.corners[i] { to.segments[i] } else { from.segments[i] };
            let (value, way) = (from.values[i], to.values[i] - from.values[i]);
            let (first, twist) = path.at(value, segment);
            let of = |twist: Twist| measure.motion(moved(pose, twist));
            let (lo, hi) = (path.0[segment - 1].0, path.0[segment].0);
            let result = if way.abs() > 0.5 * (hi - lo) {
                let (last, _) = path.at(to.values[i], to.segments[i]);
                of(log(then(last, inverse(first)))) * (1.0 / way)
            } else {
                match self.beyond(i, segment, value) {
                    Some((next, part)) => of(twist) * (1.0 - part) + of(path.at(value, next).1) * part,
                    None => of(twist),
                }
            };
            pose = then(pose, first);
            result
        };
        self.paths.iter().enumerate().map(way).collect()
    }

    /// The displacement of the second body in the coordinates of the paths.
    fn displacement(&self, place: [Pose; 2]) -> Pose {
        then(inverse(then(place[0], self.frames[0])), then(place[1], self.frames[1]))
    }

    /// Newton's method, which begins at the present values and stays within the limits. Where two segments meet, both of them are
    /// tried.
    fn nearest(&self, pose: Pose, measure: &Measure, limits: &[(f64, f64)]) -> Nearest {
        const ROUNDS: usize = 12;
        /// How many times it may leap over other segments. This may go on forever at a corner.
        const LEAPS: usize = 4;
        const NEAR: f64 = 1.0e-9;
        let mut values = self.values.clone();
        let mut segments = self.segments(&values);
        let mut corners = vec![false; values.len()];
        // What is left of the deviation, what every value has to be changed by, and the displacement per unit of the value.
        let look = |values: &[f64], segments: &[usize]| {
            let (place, twists) = self.at(values, segments);
            let rest = measure.motion(log(then(pose, inverse(place))));
            let ways: Vec<Measured> = twists.into_iter().map(|t| measure.motion(t)).collect();
            let changes = duals(&ways).into_iter().zip(&ways).map(|(d, w)| (rest.dot(d), w.length()));
            (rest, changes.collect::<Vec<_>>())
        };
        let mut round = 0;
        loop {
            round += 1;
            let (rest, mut changes) = look(&values, &segments);
            // Choose between two segments.
            for (i, path) in self.paths.iter().enumerate() {
                corners[i] = false;
                let neighbor = path.neighbor(values[i], segments[i], CORNER / changes[i].1);
                let is_close = |end: f64| (values[i] - end).abs() <= NEAR / changes[i].1;
                let is_bend = |end: f64| self.bends[i].iter().any(|&b| path.0[b].0 == end);
                let Some((end, other)) = neighbor.filter(|&(end, _)| is_close(end) || is_bend(end)) else {
                    continue;
                };
                if end == limits[i].0 || end == limits[i].1 {
                    continue;
                }
                let (mut ends, mut others) = (values.clone(), segments.clone());
                (ends[i], others[i]) = (end, other);
                let change = look(&ends, &others).1[i];
                // How far the segments lead from there towards the pose.
                let sign = if other > segments[i] { 1.0 } else { -1.0 };
                let own = sign * (end - values[i] - changes[i].0) * changes[i].1;
                let foreign = sign * change.0 * change.1;
                corners[i] = own.max(foreign) < NEAR;
                if corners[i] || foreign > own {
                    values[i] = end;
                }
                if !corners[i] && foreign > own {
                    (segments[i], changes[i]) = (other, change);
                }
            }
            let mut is_near = true;
            for (i, path) in self.paths.iter().enumerate().filter(|(i, _)| !corners[*i]) {
                let (lo, hi) = path.span(segments[i]);
                let (least, most) = limits[i];
                let wanted = (values[i] + changes[i].0).clamp(least, most);
                let wanted = if round <= LEAPS { wanted } else { wanted.clamp(lo, hi) };
                is_near &= (wanted - values[i]).abs() * changes[i].1 < NEAR;
                if round < ROUNDS {
                    values[i] = wanted;
                    if !(lo..=hi).contains(&wanted) {
                        // What ends at the limit belongs to the segment before it.
                        segments[i] = path.segment(wanted) - usize::from(wanted == most);
                    }
                }
            }
            if is_near || round == ROUNDS {
                return Nearest { values, segments, corners, rest };
            }
        }
    }

    /// See `Mate::error`.
    pub(super) fn error(&self, place: [Pose; 2]) -> (D3, D3) {
        let (pose, carried) = (self.displacement(place), then(place[0], self.frames[0]));
        let (measure, limits) = (self.reference.at(pose), vec![ANYWHERE; self.paths.len()]);
        let mut values = self.nearest(pose, &measure, &limits).values;
        for (value, path) in values.iter_mut().zip(&self.paths) {
            let (lo, hi) = path.range();
            *value = value.clamp(lo, hi);
        }
        let [v, w] = log(then(self.at(&values, &self.segments(&values)).0, inverse(pose)));
        (carried.1 * (v + w.cross(measure.center)), carried.1 * w)
    }

    /// Generates the constraints: what is across all the permitted motions, the stops, and the friction, whose limit for a slider
    /// is given.
    pub(super) fn rows(
        &mut self,
        bodies: [&Body; 2],
        slots: [u32; 2],
        stiffness: f64,
        friction: f64,
        dt: f64,
        out: &mut Vec<Row>,
    ) {
        let light = lighter(bodies);
        let size = bodies.iter().filter(|b| b.dynamic()).map(|b| b.radius).fold(1.0e-3, f64::max);
        let carried = then(bodies[0].pose(), self.frames[0]);
        let point = light.com();
        let measure = Measure { center: inverse(carried).1 * (point - carried.0), size };
        let mut limits = vec![ANYWHERE; self.paths.len()];
        let now = self.nearest(self.displacement(bodies.map(Body::pose)), &measure, &limits);
        self.values.clone_from(&now.values);
        // Where the present motion leads to, because of the curves and the rotations.
        let ahead = self.displacement(bodies.map(|b| b.ahead(dt)));
        let mut next = self.nearest(ahead, &measure, &limits);
        for (i, limits) in limits.iter_mut().enumerate() {
            let (value, later) = (now.values[i], next.values[i]);
            let (lo, hi) = self.limits(i, now.segments[i]);
            *limits = match now.corners[i] {
                false => (lo, hi),
                // Nothing can move there until it is known which segment is taken.
                true if next.corners[i] && later == value => (value, value),
                true if later > value => self.limits(i, self.paths[i].segment(value)),
                true => self.limits(i, self.paths[i].segment(value) - 1),
            };
        }
        if next.values.iter().zip(&limits).any(|(v, (lo, hi))| v < lo || v > hi) {
            next = self.nearest(ahead, &measure, &limits);
        }
        let ways = self.ways(&now, &next, &measure);
        let duals = duals(&ways);
        let row = |Measured([v, w]): Measured| {
            let (linear, turn) = (carried.1 * v, carried.1 * w * size);
            let angular = bodies.map(|b| (point - b.com()).cross(linear) + turn);
            let (speed, limit) = (0.0, f64::INFINITY);
            Row { bodies: slots, linear, angular, speed, stiffness, limit, one_sided: false }
        };

        let mut basis = vec![];
        ways.iter().for_each(|w| _ = extend(&mut basis, w.normalized(), 1.0e-6));
        for &way in &basis {
            let Measured([v, w]) = way;
            // What goes around an axis next to the body rubs like a hinge, and the rest like a slider.
            let spin = w / size;
            let swing = v.length().min(spin.length() * light.radius);
            let limit = friction * (v.length() - swing + SPIN_ARM * w.length());
            out.push(Row { limit, ..row(way) });
            let spin = carried.1 * spin;
            let inertia = spin.dot(light.inertia() * spin) + light.mass * swing * swing;
            out.push(Row { stiffness: inertia * SPIN_DAMPING * dt, ..row(way) });
        }
        for (i, path) in self.paths.iter().enumerate() {
            let ((lo, hi), (least, most)) = (path.range(), limits[i]);
            let (lo, hi) = (lo.max(least), hi.min(most));
            let scale = ways[i].length();
            // The pose may be beyond the corner.
            let values = [&now, &next].map(|n| n.values[i] + n.rest.dot(duals[i]));
            for (end, sign) in [(lo, 1.0), (hi, -1.0)] {
                let gaps = values.map(|value| (value - end) * sign * scale);
                let row = row(duals[i] * (scale * sign));
                let steps = if gaps[0] > 0.0 { 1.0 } else { RECOVERY };
                out.push(Row { speed: corrected(gaps, steps, bodies, &row, dt), one_sided: true, ..row });
            }
        }
        for across in complement(basis, 1.0e-6) {
            let errors = [&now, &next].map(|n| n.rest.dot(across));
            out.push(Row { speed: corrected(errors, RECOVERY, bodies, &row(across), dt), ..row(across) });
        }
    }

    /// The permitted motions given the pose of the first body, and by what they are measured. Where two segments meet, both of
    /// them are permitted.
    pub(super) fn motions(&self, first: Pose, measure: &Measure) -> Vec<Measured> {
        let frame = then(first, self.frames[0]);
        let segments = self.segments(&self.values);
        let mut motions = vec![];
        for (i, path) in self.paths.iter().enumerate() {
            let other = path.neighbor(self.values[i], segments[i], 0.0).map(|(_, other)| other);
            for segment in other.into_iter().chain([segments[i]]) {
                let mut segments = segments.clone();
                segments[i] = segment;
                motions.push(measure.motion(moved(frame, self.at(&self.values, &segments).1[i])));
            }
        }
        motions
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A hinge needs few rows, no matter how many are given, and nothing else is left out.
    #[test]
    fn redundant_rows_are_left_out() {
        let point = D3::new(1000.0, -200.0, 30.0);
        let turned = |k: i32| {
            let turn = DQuat::from_rotation_z((5.0 * k as f64).to_radians());
            (k as f64, point - turn * point, turn)
        };
        let reference = Reference { start: Measure { center: point, size: 10.0 }, moves: true };
        let hinge = Path((-35..=35).map(turned).collect());
        let simple = hinge.clone().simplified(&reference);
        assert!(simple.0.len() < 5 && simple.range() == hinge.range(), "{}", simple.0.len());
        for (value, shift, turn) in hinge.0 {
            let (pose, _) = simple.at(value, simple.segment(value));
            assert!(pose.0.distance(shift) < 1.0e-6 && pose.1.angle_between(turn) < 1.0e-7);
        }
        let curve = |k: i32| (k as f64, D3::new(k as f64, 0.01 * (k * k) as f64, 0.0), DQuat::IDENTITY);
        assert_eq!(Path((0..50).map(curve).collect()).simplified(&reference).0.len(), 50);
    }
}
