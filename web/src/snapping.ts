// Finds the feature under the cursor: a corner, a center, an edge, an axis, or a flat face, but never an arbitrary point.

import { Matrix4, Vector3 } from "three/webgpu";
import { type Piece, type Source, cutsOf, opacityAt, physics, pieceAt, structureChanged, viewer } from "./app.ts";
import { DEPTH } from "./cuts.ts";
import { type Cut, type Edge, type Features, featuresOf, outlineOf, surfaceOf } from "./features.ts";
import { type Shape, nearest } from "./measure.ts";
import { type ItemMesh, type Vec3, areaOf, cross, distance, faceOfTriangle, normalize, subtract } from "./model.ts";
import type { PickHit } from "./protocol.ts";

/** A feature of a part, in the coordinates of the file that it came from. */
export interface Anchor {
  source: Source;
  part: number;
  name: string;
  shape: Shape;
  /** What has to be displayed besides the shape itself. */
  lines: Vec3[][];
  /** The face, if this is one. */
  face?: number;
}

/** How far the cursor may be from a feature, pixels. */
const REACH = 10;
/** The same for the edges whose extensions meet under the cursor. */
const NEIGHBORHOOD = 90;
/** Points are preferred to the edges that they are on. */
const POINT_BONUS = 5;
/** Features of the parts that were under the cursor recently are found as well, because a center may be in the air. */
const NUM_RECENT = 4;

/** How many of the edges are checked for intersections, and how many of the features are checked for being visible. */
const MAX_STRAIGHT = 60;
const NUM_TESTED = 12;

/** A straight edge in the world. */
interface Straight {
  source: Source;
  part: number;
  ends: [Vec3, Vec3];
  matrix: Matrix4;
  /** Distance from the cursor, pixels. */
  off: number;
}

const recent: { source: Source; part: number }[] = [];

// Do not keep the files that have been removed.
structureChanged.connect(() => void recent.splice(0, recent.length, ...recent.filter((r) => r.source.owners[r.part])));

/** From the coordinates of the file to the world. */
export function sourceMatrix({ id }: Piece): Matrix4 {
  const { group } = viewer.pieces.get(id)!;
  group.updateWorldMatrix(true, false);
  return group.matrixWorld.clone();
}

const apply = (m: Matrix4, p: Vec3): Vec3 => new Vector3(...p).applyMatrix4(m).toArray();
const turn = (m: Matrix4, d: Vec3): Vec3 => new Vector3(...d).transformDirection(m).toArray();

export function moveShape(shape: Shape, m: Matrix4): Shape {
  const moved = { ...shape, point: apply(m, shape.point) };
  if ("direction" in moved) moved.direction = turn(m, moved.direction);
  if (moved.kind === "line" && moved.ends) moved.ends = moved.ends.map((p) => apply(m, p)) as [Vec3, Vec3];
  if (moved.kind === "curve") moved.points = moved.points.map((p) => apply(m, p));
  // The items may be scaled.
  const factor = Math.cbrt(Math.abs(m.determinant()));
  if ("radius" in moved && moved.radius !== undefined) moved.radius *= factor;
  if ("length" in moved) moved.length *= factor;
  if (moved.kind === "plane") moved.area *= factor ** 2;
  return moved;
}

interface Candidate {
  source: Source;
  part: number;
  name: string;
  /** In the coordinates of the item. */
  shape: Shape;
  lines: Vec3[][];
  /** Position in the world. */
  at: Vec3;
  /** Distance from the cursor, pixels; smaller is better. */
  score: number;
}

/** Points in the window along with their distances. */
class Projection {
  private readonly matrix: Matrix4;
  private readonly box = viewer.canvas.getBoundingClientRect();
  private readonly near: number;
  private readonly behind: number;
  private readonly inverse: Matrix4;
  private readonly eye: Vector3;
  /** Of the rays, if they are parallel. */
  private readonly direction: Vector3 | null;

  constructor() {
    viewer.navigation.update();
    const { camera } = viewer;
    this.near = camera.near;
    this.behind = viewer.navigation.behind;
    this.inverse = camera.matrixWorldInverse.clone();
    this.eye = camera.position.clone();
    this.direction = viewer.navigation.orthographic ? camera.getWorldDirection(new Vector3()) : null;
    this.matrix = camera.projectionMatrix.clone().multiply(camera.matrixWorldInverse);
  }

  /** The position in the window, and how much smaller something looks there; null if it is behind the camera. */
  project(p: Vec3): [number, number, number] | null {
    const depth = this.depth(p);
    if (depth <= this.near) return null;
    const { x, y } = new Vector3(...p).applyMatrix4(this.matrix);
    const { left, top, width, height } = this.box;
    return [left + ((x + 1) / 2) * width, top + ((1 - y) / 2) * height, this.direction ? 1 : depth];
  }

  private depth(p: Vec3): number {
    return -new Vector3(...p).applyMatrix4(this.inverse).z;
  }

  /** What is in front of the camera; null if it is nothing. */
  clip(a: Vec3, b: Vec3): [Vec3, Vec3] | null {
    const [u, v] = [this.depth(a) - this.near, this.depth(b) - this.near];
    if (u <= 0 && v <= 0) return null;
    if (u > 0 && v > 0) return [a, b];
    // Slightly farther, because of the rounding errors.
    const middle = a.map((x, k) => x + (b[k]! - x) * (u / (u - v))) as Vec3;
    const inside = (p: Vec3) => middle.map((x, k) => x + (p[k]! - x) * 1e-3) as Vec3;
    return u > 0 ? [a, inside(a)] : [inside(b), b];
  }

  /** Along the ray, see `rayTo`. */
  distance(p: Vec3): number {
    return this.direction ? this.depth(p) + this.behind : this.eye.distanceTo(new Vector3(...p));
  }

  /** The origin and the direction of the ray that passes through the point, same as `Navigation.ray`. */
  rayTo(p: Vec3): [Vec3, Vec3] {
    const at = new Vector3(...p);
    if (this.direction) return [at.addScaledVector(this.direction, -this.distance(p)).toArray(), this.direction.toArray()];
    return [this.eye.toArray(), at.sub(this.eye).normalize().toArray()];
  }
}

export async function snap(x: number, y: number): Promise<Anchor | null> {
  // The edges are at the very border of the part, and the center of a hole is far from it, so look around as well.
  const around = Array.from({ length: 8 }, (_, k) => [Math.cos((k * Math.PI) / 4), Math.sin((k * Math.PI) / 4)] as const);
  const points = [0.8 * REACH, 3 * REACH, NEIGHBORHOOD, 3 * NEIGHBORHOOD].flatMap((r) => around.map(([c, s]) => [x + c * r, y + s * r] as const));
  points.unshift([x, y]);
  const rays = points.map(([px, py]) => viewer.navigation.ray(px, py));
  // The camera may move before the reply.
  const view = new Projection();
  const hits = await physics.call.probe(rays.map((r) => [r.origin.toArray(), r.direction.toArray()]));
  const found = hits.map((hit) => hit && locate(hit));
  const parts = new Map<string, { source: Source; part: number }>();
  for (const f of [...found, ...recent]) if (f && f.source.owners[f.part]) parts.set(`${f.source.id}/${f.part}`, f);

  const isCutAway = (source: Source, part: number, p: Vec3): boolean =>
    cutsOf(source, part).planes.some(({ plane }) => plane.distanceToPoint(new Vector3(...p)) < -2 * DEPTH);
  /** Whether nothing is in front of the point, judging by the nearest of the rays. */
  const isVisible = (source: Source, part: number, p: Vec3): boolean => {
    if (opacityAt(source, part) === 0) return false;
    if (isCutAway(source, part, p)) return false;
    const at = view.project(p);
    if (!at) return false;
    const offsets = points.map(([px, py]) => Math.hypot(px - at[0], py - at[1]));
    const { distance: limit } = hits[offsets.indexOf(Math.min(...offsets))] ?? { distance: Infinity };
    const far = view.distance(p);
    return far < limit + viewer.pixelSize(new Vector3(...p)) * REACH + 1e-3 * far;
  };

  const candidates: Candidate[] = [];
  const offer = (c: Omit<Candidate, "score">, bonus: number, reach = REACH) => {
    const at = view.project(c.at);
    const off = at ? Math.hypot(at[0] - x, at[1] - y) : Infinity;
    if (off < reach && isVisible(c.source, c.part, c.at)) candidates.push({ ...c, score: off - bonus });
  };
  /** The edges whose extensions pass under the cursor. */
  const straight: Straight[] = [];
  const corners: Vec3[] = [];
  for (const { source, part } of parts.values()) {
    if (opacityAt(source, part) === 0 || isRemoved(source, part)) continue;
    const ref = source.parts[part]!;
    const mesh = source.items.get(ref.item)!;
    const matrix = sourceMatrix(source.owners[part]!).multiply(new Matrix4().fromArray(ref.matrix));
    const world = (p: Vec3) => apply(matrix, p);
    const all = [featuresOf(mesh), outlineAt(source, part, mesh, matrix)].filter((f) => f !== null);
    const base = { source, part, lines: [] };
    for (const p of all.flatMap((f) => f.corners)) {
      const at = world(p);
      corners.push(at);
      offer({ ...base, name: "Corner", shape: { kind: "point", point: p }, at }, POINT_BONUS);
    }
    for (const edge of all.flatMap((f) => f.edges)) {
      const near = nearestOnPath(edge.points.map(world), view, x, y);
      if (!near) continue;
      const lines = [edge.points];
      // The center may be left without the arc.
      if (edge.kind === "arc" && edge.points.some((p) => !isCutAway(source, part, world(p)))) {
        const shape: Shape = { kind: "point", point: edge.center };
        offer({ ...base, lines, name: "Center", shape, at: world(edge.center) }, POINT_BONUS);
      }
      if (near.off < NEIGHBORHOOD && edge.kind === "line") {
        const ends = edge.points.map(world) as [Vec3, Vec3];
        // Its extension has to pass under the cursor.
        const isAhead = offLine((view.clip(...ends) ?? []).map((p) => view.project(p)), x, y) < REACH;
        const isLeft = [near.point, ...ends].some((p) => !isCutAway(source, part, p));
        if (isAhead && isLeft && (isVisible(source, part, near.point) || near.off > REACH)) {
          straight.push({ source, part, ends, matrix, off: near.off });
        }
        const middle = edge.points[0]!.map((a, k) => (a + edge.points[1]![k]!) / 2) as Vec3;
        offer({ ...base, lines, name: "Midpoint", shape: { kind: "point", point: middle }, at: world(middle) }, POINT_BONUS - 2);
      }
      offer({ ...base, lines, name: EDGE_NAMES[edge.kind], shape: edgeShape(edge), at: near.point }, 0);
    }
  }
  const closest = straight.sort((a, b) => a.off - b.off).slice(0, MAX_STRAIGHT);
  const isUnderCursor = (p: Vec3) => {
    const at = view.project(p);
    return at !== null && Math.hypot(at[0] - x, at[1] - y) < REACH;
  };
  for (const c of virtualCorners(closest, corners, isUnderCursor)) offer(c, POINT_BONUS);

  const [center] = found;
  if (center) {
    recent.splice(0, recent.length, center, ...recent.filter((r) => r.source !== center.source || r.part !== center.part).slice(0, NUM_RECENT - 1));
  }
  // The test above is approximate, so look at the best ones directly.
  // The nearest one is preferred if they are at the same place in the window.
  const farthest = Math.max(...candidates.map(({ at }) => view.distance(at)));
  const rank = ({ score, at }: Candidate) => score + (0.5 * view.distance(at)) / farthest;
  const best = candidates.sort((a, b) => rank(a) - rank(b)).slice(0, NUM_TESTED);
  const lengths = best.map(({ at }) => view.distance(at));
  const direct = await physics.call.probe(best.map(({ at }) => view.rayTo(at)));
  const visible = best.find(({ source, part }, i) => {
    const hit = direct[i];
    if (!hit) return true;
    const obstacle = locate(hit);
    const isSelf = obstacle?.source === source && obstacle.part === part;
    // The surfaces are thicker in the simulation, especially if they are seen at an angle.
    const thickness = source.parts[part]!.surface ? 4 * SURFACE_THICKNESS : 0;
    const allowance = 0.01 + 2e-5 * lengths[i]! + (isSelf ? thickness : 0);
    return hit.distance > lengths[i]! - allowance;
  });
  if (visible && visible.source.owners[visible.part]) return toAnchor(visible);
  return center && !center.hit.onCut ? faceAnchor(center) : null;
}

/** See `Part::solidify` in the simulation, mm. */
const SURFACE_THICKNESS = 0.1;

/** Whether a cut has left nothing of the part. */
function isRemoved(source: Source, part: number): boolean {
  const { planes } = cutsOf(source, part);
  const [box] = planes.length ? viewer.boxes(source.owners[part]!.id, new Set([part])) : [];
  if (!box) return false;
  return planes.some(({ plane }) => {
    const { x, y, z } = plane.normal;
    return plane.distanceToPoint(new Vector3(x > 0 ? box.max.x : box.min.x, y > 0 ? box.max.y : box.min.y, z > 0 ? box.max.z : box.min.z)) < 0;
  });
}

/** The edges that appear where the part is cut; what is measured to them stays there when the plane is moved. */
function outlineAt(source: Source, part: number, mesh: ItemMesh, matrix: Matrix4): Features | null {
  const { planes } = cutsOf(source, part);
  if (!planes.length || source.parts[part]!.surface) return null;
  const inverse = matrix.clone().invert();
  const cuts = planes.map(({ plane }): Cut => {
    const { normal, constant } = plane.clone().applyMatrix4(inverse);
    return { normal: normal.toArray(), offset: constant };
  });
  // The items may be scaled.
  return outlineOf(mesh, cuts, DEPTH * Math.cbrt(Math.abs(inverse.determinant())));
}

const EDGE_NAMES = { line: "Edge", arc: "Circle", curve: "Curve" };

function locate(hit: PickHit): { source: Source; part: number; hit: PickHit } | null {
  const found = pieceAt(hit);
  return found ? { source: found.piece.source, part: found.part, hit } : null;
}

function edgeShape({ kind, points, center, axis, radius, length }: Edge): Shape {
  const ends: [Vec3, Vec3] = [points[0]!, points.at(-1)!];
  if (kind === "line") return { kind, point: ends[0], direction: normalize(subtract(ends[1], ends[0])), ends };
  if (kind === "arc") return { kind: "circle", point: center, direction: axis, radius, length };
  return { kind, point: points[points.length >> 1]!, length, points };
}

/** Distance from the cursor to the line through two points of the window. */
function offLine(ends: ([number, number, number] | null)[], x: number, y: number): number {
  const [a, b] = ends;
  if (!a || !b) return Infinity;
  const [dx, dy] = [b[0] - a[0], b[1] - a[1]];
  const length = Math.hypot(dx, dy);
  return length < 1 ? Infinity : Math.abs((x - a[0]) * dy - (y - a[1]) * dx) / length;
}

/** The point of a polyline that is the nearest to the cursor. */
function nearestOnPath(points: Vec3[], view: Projection, x: number, y: number): { off: number; point: Vec3 } | null {
  let best: { off: number; point: Vec3 } | null = null;
  for (let i = 1; i < points.length; i++) {
    const ends = view.clip(points[i - 1]!, points[i]!);
    const [a, b] = ends ? ends.map((p) => view.project(p)) : [];
    if (!ends || !a || !b) continue;
    const [dx, dy] = [b[0] - a[0], b[1] - a[1]];
    const t = Math.min(Math.max(((x - a[0]) * dx + (y - a[1]) * dy) / (dx * dx + dy * dy || 1), 0), 1);
    const off = Math.hypot(a[0] + dx * t - x, a[1] + dy * t - y);
    if (best && best.off <= off) continue;
    // The perspective makes the closer half of the segment look longer.
    const [u, v] = [a[2], b[2]];
    const s = (t * u) / (t * u + (1 - t) * v);
    best = { off, point: ends[0].map((p, k) => p + (ends[1][k]! - p) * s) as Vec3 };
  }
  return best;
}

/** Where the extensions of straight edges meet, such as the corners that have been rounded or beveled. */
function* virtualCorners(
  edges: Straight[],
  corners: Vec3[],
  isUnderCursor: (p: Vec3) => boolean,
): Generator<Omit<Candidate, "score">> {
  const lines = edges.map((e) => ({ ...e, point: e.ends[0], direction: normalize(subtract(e.ends[1], e.ends[0])) }));
  for (const [i, a] of lines.entries()) {
    for (const b of lines.slice(i + 1)) {
      // The parts may move relative to each other.
      if (a.source !== b.source || a.part !== b.part) continue;
      if (Math.hypot(...cross(a.direction, b.direction)) < 0.05) continue;
      const [p, q] = nearest(a, b);
      if (distance(p, q) > 2e-3 + 1e-5 * (distance(...a.ends) + distance(...b.ends))) continue;
      if (!isUnderCursor(p) || corners.some((c) => distance(c, p) < 1e-2)) continue;
      const inverse = a.matrix.clone().invert();
      const extension = ({ ends }: typeof a): Vec3[] => {
        const [from, to] = [...ends].sort((u, v) => distance(u, p) - distance(v, p)) as [Vec3, Vec3];
        return [to, from, p].map((u) => apply(inverse, u));
      };
      const shape: Shape = { kind: "point", point: apply(inverse, p) };
      yield { source: a.source, part: a.part, name: "Intersection", shape, lines: [extension(a), extension(b)], at: p };
    }
  }
}

function toAnchor({ source, part, name, shape, lines }: Candidate): Anchor {
  const matrix = new Matrix4().fromArray(source.parts[part]!.matrix);
  return { source, part, name, shape: moveShape(shape, matrix), lines: lines.map((l) => l.map((p) => apply(matrix, p))) };
}

function faceAnchor({ source, part, hit }: { source: Source; part: number; hit: PickHit }): Anchor | null {
  const ref = source.parts[part]!;
  const mesh = source.items.get(ref.item)!;
  const face = faceOfTriangle(mesh, hit.triangle);
  const { kind, point, direction, radius } = surfaceOf(mesh, face);
  if (kind === "other") return null;
  const matrix = new Matrix4().fromArray(ref.matrix);
  if (kind === "plane") {
    return { source, part, name: "Face", face, lines: [], shape: moveShape({ kind, point, direction, area: areaOf(mesh, face) }, matrix) };
  }
  const shape = moveShape({ kind: "line", point, direction, ...(radius !== undefined && { radius }) }, matrix) as Shape & { kind: "line" };
  // Show it along the whole part.
  const size = 0.7 * Math.max(...boxSize(source, part));
  const line = [-size, size].map((s) => shape.point.map((c, k) => c + shape.direction[k]! * s) as Vec3);
  return { source, part, name: "Axis", face, lines: [line], shape };
}

function boxSize(source: Source, part: number): Vec3 {
  return viewer.pieces.get(source.owners[part]!.id)!.boxes.get(part)!.getSize(new Vector3()).toArray();
}
