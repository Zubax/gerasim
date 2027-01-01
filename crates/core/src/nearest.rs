//! Which parts of a body are next to each other.

use crate::geom::{CollisionMesh, Tri, V3};

/// Parts that are farther than the closest one by less than this are as close as that one, mm.
const SAME: f32 = 0.05;

impl CollisionMesh {
    /// Divides the parts into groups of those that touch each other.
    pub fn clusters(&self, parts: &[u32]) -> Vec<Vec<u32>> {
        let wanted = self.mask(parts);
        // The number of the group of every part.
        let mut group: Vec<usize> = (0..wanted.len()).collect();
        let mut left = parts.len();
        let any = self.eligible(&wanted);
        let mut eligible = any.clone();
        // How many triangles have been looked at although it is known already that their parts belong together. They are left
        // out if there are too many.
        let mut wasted = 0;
        let mut chosen = None;
        for t in self.tris.iter().filter(|t| wanted[t.source[0] as usize]) {
            let own = t.source[0] as usize;
            if chosen.is_some_and(|c| c != own) {
                chosen = None;
                eligible.clone_from(&any);
            }
            while left > 1 {
                let mut touched = None;
                self.visit_close(t, &eligible, SAME, |between, other| {
                    let part = other.source[0] as usize;
                    if wanted[part] && between <= SAME {
                        if group[part] == group[own] {
                            wasted += 1;
                        } else if t.distance(other) <= SAME {
                            touched = Some(part);
                            return f32::NEG_INFINITY;
                        }
                    }
                    SAME
                });
                if let Some(part) = touched {
                    let (from, to) = (group[part], group[own]);
                    group.iter_mut().filter(|g| **g == from).for_each(|g| *g = to);
                    left -= 1;
                }
                if wasted > self.tris.len() {
                    let others = |(wanted, g): (&bool, &usize)| *wanted && *g != group[own];
                    eligible = self.eligible(&wanted.iter().zip(&group).map(others).collect::<Vec<_>>());
                    (wasted, chosen) = (0, Some(own));
                }
                if touched.is_none() {
                    break;
                }
            }
        }
        let mut clusters: Vec<Vec<u32>> = vec![vec![]; wanted.len()];
        for &part in parts.iter().filter(|p| (**p as usize) < wanted.len()) {
            clusters[group[part as usize]].push(part);
        }
        clusters.retain(|c| !c.is_empty());
        clusters
    }

    /// The parts that are the closest to any of the given ones, and the distances, mm. The excluded ones do not count.
    pub fn closest_parts(&self, own: &[u32], excluded: &[u32]) -> Vec<(u32, f32)> {
        let is_own = self.mask(own);
        let mut is_other: Vec<bool> = is_own.iter().map(|own| !own).collect();
        for (other, is_excluded) in is_other.iter_mut().zip(self.mask(excluded)) {
            *other &= !is_excluded;
        }
        let eligible = self.eligible(&is_other);
        let mut known = vec![f32::INFINITY; is_own.len()];
        let mut best = f32::INFINITY;
        for t in self.tris.iter().filter(|t| is_own[t.source[0] as usize]) {
            self.visit_close(t, &eligible, best + SAME, |between, other| {
                let part = other.source[0] as usize;
                // It is enough to know that the part is close, unless this changes what is the closest.
                let limit = if known[part] <= best + SAME { best } else { best + SAME };
                if is_other[part] && between < limit {
                    let distance = t.distance(other);
                    best = best.min(distance);
                    known[part] = known[part].min(distance);
                }
                best + SAME
            });
        }
        (0..).zip(known).filter(|(_, distance)| *distance <= best + SAME && distance.is_finite()).collect()
    }

    /// Which of the parts are in the list.
    fn mask(&self, parts: &[u32]) -> Vec<bool> {
        let count = self.tris.iter().map(|t| t.source[0] + 1).max().unwrap_or(0);
        let mut mask = vec![false; count as usize];
        for part in parts.iter().filter(|p| **p < count) {
            mask[*part as usize] = true;
        }
        mask
    }

    /// Which of the nodes contain anything of these parts. The children come after their parents.
    fn eligible(&self, wanted: &[bool]) -> Vec<bool> {
        let mut eligible = vec![false; self.nodes.len()];
        for (i, node) in self.nodes.iter().enumerate().rev() {
            eligible[i] = if node.count > 0 {
                self.leaf(node).iter().any(|t| wanted[t.source[0] as usize])
            } else {
                let first = node.first as usize;
                eligible[first] || eligible[first + 1]
            };
        }
        eligible
    }

    /// Visits the triangles in the eligible nodes that are not farther from the given one than the limit, the closer ones
    /// first. `visit` gets the distance between the boxes, and returns the new limit.
    fn visit_close(
        &self,
        t: &Tri,
        eligible: &[bool],
        mut limit: f32,
        mut visit: impl FnMut(f32, &Tri) -> f32,
    ) {
        let (center, half) = ((t.lo + t.hi) * 0.5, (t.hi - t.lo) * 0.5);
        let gap = |i: u32| {
            let node = &self.nodes[i as usize];
            ((node.center - center).abs() - node.half - half).max(V3::ZERO).length()
        };
        let mut stack = vec![(gap(0), 0)];
        while let Some((distance, i)) = stack.pop() {
            if distance > limit || !eligible[i as usize] {
                continue;
            }
            let node = &self.nodes[i as usize];
            if node.count == 0 {
                // The closer one is looked at first.
                let mut children = [node.first, node.first + 1].map(|i| (gap(i), i));
                children.sort_by(|a, b| b.0.total_cmp(&a.0));
                stack.extend(children);
                continue;
            }
            for other in self.leaf(node) {
                limit = visit((other.lo - t.hi).max(t.lo - other.hi).max(V3::ZERO).length(), other);
            }
        }
    }
}

impl Tri {
    /// Zero if they cross each other.
    fn distance(&self, other: &Self) -> f32 {
        let edges = |t: &Self| [0, 1, 2].map(|i| (t.v[i], t.v[(i + 1) % 3]));
        let crosses = |t: &Self, (a, b): (V3, V3)| {
            let (da, db) = ((a - t.v[0]).dot(t.n), (b - t.v[0]).dot(t.n));
            let p = a + (b - a) * (da / (da - db));
            da * db < 0.0 && t.closest(p).distance_squared(p) < 1.0e-8
        };
        let (own, others) = (edges(self), edges(other));
        if own.iter().any(|&e| crosses(other, e)) || others.iter().any(|&e| crosses(self, e)) {
            return 0.0;
        }
        let corners = self.v.iter().map(|&p| other.closest(p).distance_squared(p));
        let corners = corners.chain(other.v.iter().map(|&p| self.closest(p).distance_squared(p)));
        let pairs = own.iter().flat_map(|&e| others.iter().map(move |&f| between(e, f)));
        corners.chain(pairs).fold(f32::INFINITY, f32::min).sqrt()
    }
}

/// Squared distance between two segments.
fn between((a, b): (V3, V3), (c, d): (V3, V3)) -> f32 {
    let (u, v, w) = (b - a, d - c, a - c);
    let (uu, vv, uv) = (u.length_squared().max(1.0e-12), v.length_squared().max(1.0e-12), u.dot(v));
    let (uw, vw) = (u.dot(w), v.dot(w));
    let det = uu * vv - uv * uv;
    let s = if det > 1.0e-9 * uu * vv { ((uv * vw - vv * uw) / det).clamp(0.0, 1.0) } else { 0.0 };
    let t = ((uv * s + vw) / vv).clamp(0.0, 1.0);
    // The closest point of the first one again, because that of the second one might have been outside.
    let s = ((uv * t - uw) / uu).clamp(0.0, 1.0);
    (w + u * s - v * t).length_squared()
}

#[cfg(test)]
mod tests {
    use crate::geom::V3;
    use crate::geom::{CollisionMesh, Part};
    use crate::shapes::{cuboid, cylinder, plate_with_hole, translated};

    fn closest(parts: &[Part], own: &[u32], excluded: &[u32]) -> Vec<(u32, f32)> {
        let mut found = CollisionMesh::new(parts).closest_parts(own, excluded);
        found.sort_by_key(|f| f.0);
        found
    }

    #[test]
    fn holes_are_empty() {
        // The pin is inside of the ring, but next to the shaft.
        let ring = plate_with_hole(45.0, 40.0, 0.0, 10.0, 64);
        let pin = translated(cylinder(1.0, 0.0, 10.0, 32), V3::new(5.2, 0.0, 0.0));
        let parts = [ring, cylinder(4.0, 0.0, 10.0, 64), pin];
        let found = closest(&parts, &[2], &[]);
        assert!(found.len() == 1 && found[0].0 == 1 && (found[0].1 - 0.2).abs() < 0.01, "{found:?}");
        let found = closest(&parts, &[2], &[1]);
        assert!(found.len() == 1 && found[0].0 == 0 && (found[0].1 - 33.8).abs() < 0.1, "{found:?}");
    }

    #[test]
    fn clusters() {
        let cube = |x: f32| cuboid(V3::new(x, 0.0, 0.0), V3::new(x + 1.0, 1.0, 1.0));
        let mesh = CollisionMesh::new(&[cube(0.0), cube(5.0), cube(2.0), cube(1.0), cube(6.02)]);
        let mut found = mesh.clusters(&[0, 1, 2, 4]);
        found.iter_mut().for_each(|c| c.sort_unstable());
        found.sort();
        assert_eq!(found, [vec![0], vec![1, 4], vec![2]]);
        assert_eq!(mesh.clusters(&[0, 2, 3]).len(), 1);
    }

    #[test]
    fn dense_parts_are_not_a_problem() {
        let disk = |z: f32| cylinder(20.0, z, z + 4.0, 5000);
        let mesh = CollisionMesh::new(&[disk(0.0), disk(4.0), cuboid(V3::splat(50.0), V3::splat(60.0))]);
        let start = std::time::Instant::now();
        assert_eq!(mesh.clusters(&[0]), [[0]]);
        assert_eq!(mesh.clusters(&[0, 1, 2]), [vec![0, 1], vec![2]]);
        assert_eq!(mesh.closest_parts(&[0], &[1])[0].0, 2);
        let elapsed = start.elapsed().as_secs_f32();
        assert!(elapsed < 2.0, "{elapsed:.1} s");
    }

    #[test]
    fn crossing_bars() {
        let bar = cuboid(V3::new(-50.0, -1.0, 0.0), V3::new(50.0, 1.0, 2.0));
        let across = |z: f32| cuboid(V3::new(-1.0, -50.0, z), V3::new(1.0, 50.0, z + 2.0));
        let found = closest(&[bar.clone(), across(2.5), across(-3.0)], &[0], &[]);
        assert!(found.len() == 1 && found[0].0 == 1 && (found[0].1 - 0.5).abs() < 1e-4, "{found:?}");
        // One is a little farther than the other one, which makes no difference, and one is in the way.
        let found = closest(&[bar.clone(), across(2.02), across(-2.03)], &[0], &[]);
        assert_eq!(found.len(), 2, "{found:?}");
        let found = closest(&[bar, across(1.0), across(-3.0)], &[0], &[]);
        assert!(found.len() == 1 && found[0] == (1, 0.0), "{found:?}");
    }
}
