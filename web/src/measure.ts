// Distances and angles between features.

import { angleBetween } from "./features.ts";
import { type Vec3, cross, distance, dot, normalize, scale, subtract } from "./model.ts";

export type Shape =
  | { kind: "point"; point: Vec3 }
  /** The ends are given if this is an edge, and the radius if this is the axis of a cylinder. */
  | { kind: "line"; point: Vec3; direction: Vec3; ends?: [Vec3, Vec3]; radius?: number }
  | { kind: "circle"; point: Vec3; direction: Vec3; radius: number; length: number }
  | { kind: "curve"; point: Vec3; length: number; points: Vec3[] }
  | { kind: "plane"; point: Vec3; direction: Vec3; area: number };

export interface Measurement {
  /** mm */
  distance?: number;
  /** mm² */
  area?: number;
  /** Between two lines or planes, from zero to a right angle, rad. */
  angle?: number;
  /** The points that the distance is measured between. */
  span?: [Vec3, Vec3];
  /** Where the angle is measured: the vertex and the points on its sides. */
  corner?: [Vec3, Vec3, Vec3];
  /** What else may be of interest. */
  notes: string[];
}

/** Lines and planes whose directions differ by less than this are parallel, rad. */
const PARALLEL = 1e-4;

const add = (a: Vec3, b: Vec3, factor = 1): Vec3 => [0, 1, 2].map((k) => a[k]! + b[k]! * factor) as Vec3;

/** Own size of a feature. */
export function measureOne(shape: Shape): Measurement | null {
  switch (shape.kind) {
    case "line":
      if (shape.ends) return { distance: distance(...shape.ends), span: shape.ends, notes: axes(...shape.ends) };
      if (shape.radius === undefined) return null;
      return { distance: 2 * shape.radius, notes: [`R ${formatLength(shape.radius)}`] };
    case "circle": {
      const side = scale(perpendicular(shape.direction), shape.radius);
      const span: [Vec3, Vec3] = [add(shape.point, side), add(shape.point, side, -1)];
      return { distance: 2 * shape.radius, span, notes: [`R ${formatLength(shape.radius)}`, `length ${formatLength(shape.length)}`] };
    }
    case "curve":
      return { distance: shape.length, notes: [] };
    case "plane":
      return { area: shape.area, notes: [] };
    default:
      return null;
  }
}

/** Relation between two features. Circles are represented by their centers, and other curves by their nearest points. */
export function measure(a: Shape, b: Shape): Measurement {
  if (a.kind === "curve") return between(...approach(a.points, b));
  if (b.kind === "curve") return between(...(approach(b.points, a).reverse() as [Vec3, Vec3]));
  const [directionA, directionB] = [a, b].map((s) => ("direction" in s ? s.direction : null)) as [Vec3 | null, Vec3 | null];
  const isPoint = (s: Shape) => s.kind === "point" || s.kind === "circle";
  if (isPoint(a) && isPoint(b)) {
    const result: Measurement = { ...between(a.point, b.point) };
    if (directionA && directionB) {
      const angle = acute(angleBetween(directionA, directionB));
      const offset = subtract(b.point, a.point);
      const apart = Math.hypot(...cross(offset, directionA));
      if (angle > PARALLEL) result.notes.push(`axes ${formatAngle(angle)}`);
      else if (Math.abs(apart - result.distance!) > 1e-4) result.notes.push(`axes ${formatLength(apart)} apart`);
    }
    return result;
  }
  // The other one has a direction, because it is a line or a plane.
  if (isPoint(a) || isPoint(b)) {
    const [point, other] = isPoint(a) ? [a, b] : [b, a];
    const { ends } = other as Directed;
    const result = between(point.point, project(point.point, other as Directed));
    return ends ? withEnds(result, [point.point, projectOnSegment(point.point, ...ends)]) : result;
  }
  const [first, second] = [a, b] as [Directed, Directed];
  const between90 = acute(angleBetween(first.direction, second.direction));
  // The direction of a plane is perpendicular to it.
  const mixed = first.kind !== second.kind;
  const angle = mixed ? Math.PI / 2 - between90 : between90;
  if (angle < PARALLEL) {
    const [from, onto] = first.kind === "plane" && second.kind === "line" ? [second, first] : [first, second];
    const start = from.kind === "line" && from.ends ? middle(...from.ends) : from.point;
    const result = between(start, project(start, onto));
    return first.ends && second.ends ? withEnds(result, approachSegment(...first.ends, ...second.ends)) : result;
  }
  const result: Measurement = { angle, notes: Math.PI / 2 - angle > PARALLEL ? [`or ${formatAngle(Math.PI - angle)}`] : [] };
  if (first.kind === "line" && second.kind === "line") {
    const [p, q] = nearest(first, second);
    const gap = distance(p, q);
    if (gap > 1e-3) Object.assign(result, { distance: gap, span: [p, q] });
    const size = 0.5 * Math.max(extent(first), extent(second), 1);
    const arm = (line: Directed, from: Vec3) => {
      const to = line.ends ? middle(...line.ends) : add(from, line.direction);
      const side = dot(subtract(to, from), line.direction) < 0 ? -1 : 1;
      return scale(line.direction, side);
    };
    const [u, v] = [arm(first, p), arm(second, q)];
    // Show the angle whose value is displayed.
    const w = dot(u, v) < 0 ? scale(v, -1) : v;
    result.corner = [p, add(p, u, size), add(p, w, size)];
  } else {
    // Both sides are in the plane that is perpendicular to the line where these ones meet.
    const both = cross(first.direction, second.direction);
    // A line that is perpendicular to a plane has the same direction as the normal.
    const line = Math.hypot(...both) > 1e-6 ? normalize(both) : perpendicular(first.direction);
    const side = (s: Directed) => (s.kind === "plane" ? normalize(cross(line, s.direction)) : s.direction);
    const [u, v] = [side(first), side(second)];
    const size = 0.5 * Math.max(distance(first.point, second.point), 1);
    const vertex = meeting(first, second, line);
    const toward = (d: Vec3, p: Vec3) => (dot(subtract(p, vertex), d) < 0 ? scale(d, -1) : d);
    const from = toward(u, first.point);
    const to = dot(from, v) < 0 ? scale(v, -1) : v;
    result.corner = [vertex, add(vertex, from, size), add(vertex, to, size)];
  }
  return result;
}

/** Lines are measured as if they were infinite, but the nearest points of the actual edges matter too. */
function withEnds(result: Measurement, nearest: [Vec3, Vec3]): Measurement {
  const gap = distance(...nearest);
  if (gap - result.distance! < 1e-3) return result;
  // One of them is on the extension of the other.
  if (result.distance! < 1e-3) return between(...nearest);
  return { ...result, notes: [...result.notes, `nearest ${formatLength(gap)}`] };
}

type Directed = Extract<Shape, { direction: Vec3 }> & { ends?: [Vec3, Vec3] };

function between(a: Vec3, b: Vec3): Measurement {
  return { distance: distance(a, b), span: [a, b], notes: axes(a, b) };
}

/** The components of the distance unless it is along an axis. */
function axes(a: Vec3, b: Vec3): string[] {
  const d = subtract(b, a).map(Math.abs);
  if (d.filter((x) => x > 5e-4).length < 2) return [];
  return [d.map((x, k) => `${"XYZ"[k]} ${formatNumber(x)}`).join(", ")];
}

/** The nearest points of a sequence of segments and something else. */
function approach(points: Vec3[], other: Shape): [Vec3, Vec3] {
  if (other.kind === "curve") return approachCurve(points, other.points);
  const target = (p: Vec3) => (other.kind === "line" || other.kind === "plane" ? project(p, other) : other.point);
  const gap = (p: Vec3) => distance(p, target(p));
  const gaps = points.map(gap);
  let best = points[gaps.indexOf(Math.min(...gaps))]!;
  let least = gap(best);
  points.slice(1).forEach((end, i) => {
    let [from, to] = [points[i]!, end];
    // The distance changes by no more than the length of the way.
    if ((gaps[i]! + gaps[i + 1]! - distance(from, to)) / 2 >= least) return;
    // There is only one minimum.
    for (let k = 0; k < 40; k++) {
      const [p, q] = [add(from, subtract(to, from), 1 / 3), add(from, subtract(to, from), 2 / 3)];
      if (gap(p) <= gap(q)) to = q;
      else from = p;
    }
    if (gap(from) < least) [best, least] = [from, gap(from)];
  });
  return [best, target(best)];
}

/** Segments in a group. */
const GROUP = 16;

/** The same for two sequences. They may be long, so the segments are examined in groups that are near each other. */
function approachCurve(a: Vec3[], b: Vec3[]): [Vec3, Vec3] {
  const groups = (points: Vec3[]) =>
    Array.from({ length: Math.ceil((points.length - 1) / GROUP) }, (_, i) => {
      const own = points.slice(i * GROUP, (i + 1) * GROUP + 1);
      const center = own[own.length >> 1]!;
      return { own, center, radius: Math.max(...own.map((p) => distance(p, center))) };
    });
  const others = groups(b);
  const pairs = groups(a).flatMap((u) => others.map((v) => ({ u, v, bound: distance(u.center, v.center) - u.radius - v.radius })));
  let best: [Vec3, Vec3] = [a[0]!, b[0]!];
  let least = distance(...best);
  for (const { u, v, bound } of pairs.sort((x, y) => x.bound - y.bound)) {
    if (bound >= least) break;
    for (let i = 1; i < u.own.length; i++) {
      for (let k = 1; k < v.own.length; k++) {
        const found = approachSegment(u.own[i - 1]!, u.own[i]!, v.own[k - 1]!, v.own[k]!);
        const gap = distance(...found);
        if (gap < least) [best, least] = [found, gap];
      }
    }
  }
  return best;
}

function projectOnSegment(p: Vec3, a: Vec3, b: Vec3): Vec3 {
  const side = subtract(b, a);
  return add(a, side, Math.min(Math.max(dot(subtract(p, a), side) / (dot(side, side) || 1), 0), 1));
}

/** The nearest points of two segments. */
function approachSegment(a: Vec3, b: Vec3, c: Vec3, d: Vec3): [Vec3, Vec3] {
  const [u, v, w] = [subtract(b, a), subtract(d, c), subtract(a, c)];
  const [uu, vv, uv, uw, vw] = [dot(u, u), dot(v, v), dot(u, v), dot(u, w), dot(v, w)];
  const clamp = (x: number) => Math.min(Math.max(x, 0), 1);
  const square = uu * vv - uv * uv;
  let s = square > 1e-12 * uu * vv ? clamp((uv * vw - uw * vv) / square) : 0;
  const t = clamp((uv * s + vw) / (vv || 1));
  s = clamp((uv * t - uw) / (uu || 1));
  return [add(a, u, s), add(c, v, t)];
}

/** The nearest point of the line or the plane. */
function project(p: Vec3, { kind, point, direction }: Directed): Vec3 {
  const along = dot(subtract(p, point), direction);
  return kind === "plane" ? add(p, direction, -along) : add(point, direction, along);
}

/** The nearest points of two lines that are not parallel. */
export function nearest(a: { point: Vec3; direction: Vec3 }, b: { point: Vec3; direction: Vec3 }): [Vec3, Vec3] {
  const offset = subtract(b.point, a.point);
  const n = cross(a.direction, b.direction);
  const square = dot(n, n);
  const s = dot(cross(offset, b.direction), n) / square;
  const t = dot(cross(offset, a.direction), n) / square;
  return [add(a.point, a.direction, s), add(b.point, b.direction, t)];
}

/** A point where a plane meets a line or another plane, near the middle between them. */
function meeting(a: Directed, b: Directed, along: Vec3): Vec3 {
  const [plane, other] = a.kind === "plane" ? [a, b] : [b, a];
  if (other.kind !== "plane") {
    const speed = dot(other.direction, plane.direction);
    return add(other.point, other.direction, dot(subtract(plane.point, other.point), plane.direction) / speed);
  }
  // Go along the other plane until this one is reached.
  const start = project(middle(a.point, b.point), other);
  const direction = cross(along, other.direction);
  return add(start, direction, dot(subtract(plane.point, start), plane.direction) / dot(direction, plane.direction));
}

function middle(a: Vec3, b: Vec3): Vec3 {
  return add(a, subtract(b, a), 0.5);
}

function extent(s: Directed): number {
  return s.ends ? distance(...s.ends) : 0;
}

function perpendicular(d: Vec3): Vec3 {
  return normalize(cross(d, Math.abs(d[2]) < 0.9 ? [0, 0, 1] : [1, 0, 0]));
}

function acute(angle: number): number {
  return Math.min(angle, Math.PI - angle);
}

function formatNumber(x: number): string {
  return String(Number(x.toFixed(3)));
}

export function formatLength(x: number): string {
  return `${formatNumber(x)} mm`;
}

export function formatAngle(x: number): string {
  return `${Number(((x * 180) / Math.PI).toFixed(2))}°`;
}

export function formatMeasurement({ distance: d, area, angle }: Measurement): string {
  if (area !== undefined) return `${formatNumber(area)} mm²`;
  return [angle !== undefined && formatAngle(angle), d !== undefined && formatLength(d)].filter(Boolean).join(", ");
}
