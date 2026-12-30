// Edges and corners of solids, recovered from the meshes of their faces. The kernel meshes every face separately, but
// the points along their common edges are the same.

import { type ItemMesh, type Surface, type Vec3, cross, distance, dot, faceOfTriangle, fitSurface, normalize, scale, subtract, weld } from "./model.ts";
import { meet, slice } from "./section.ts";

/** A corner may be smoother than that, but then it cannot be told from a coarse arc, rad. */
const CORNER_ANGLE = 0.6;

export interface Edge {
  kind: "line" | "arc" | "curve";
  /** Points on the edge; the last one is the same as the first one if it is closed. */
  points: Vec3[];
  length: number;
  /** The rest is only defined for arcs. */
  center: Vec3;
  axis: Vec3;
  radius: number;
}

export interface Features {
  edges: Edge[];
  /** The points where edges meet. */
  corners: Vec3[];
}

/** Pairs of vertices along the borders of the faces. The borders that belong to two faces are listed once. */
export function borders(mesh: ItemMesh): Uint32Array<ArrayBuffer> {
  const out: number[] = [];
  const known = new Set<number>();
  const ids = weld(mesh);
  for (const [a, b] of faceBorders(mesh)) {
    const [p, q] = [ids[a]!, ids[b]!];
    const key = Math.min(p, q) * 2 ** 26 + Math.max(p, q);
    if (known.has(key)) continue;
    known.add(key);
    out.push(a, b);
  }
  return new Uint32Array(out);
}

/** The sides of the triangles that have no neighbor in the same face: two vertices and the face. */
function* faceBorders({ faceStarts, indices }: ItemMesh): Generator<[number, number, number]> {
  for (let face = 0; face + 1 < faceStarts.length; face++) {
    const [begin, end] = [faceStarts[face]! * 3, faceStarts[face + 1]! * 3];
    const sides = new Map<number, [number, number]>();
    for (let i = begin; i < end; i++) {
      const a = indices[i]!;
      const b = indices[i % 3 === 2 ? i - 2 : i + 1]!;
      // The neighbor goes in the opposite direction.
      if (!sides.delete(b * 2 ** 26 + a)) sides.set(a * 2 ** 26 + b, [a, b]);
    }
    for (const [a, b] of sides.values()) yield [a, b, face];
  }
}

/** A piece of an edge between two points, along with the faces on its sides. */
interface Segment {
  ends: [number, number];
  faces: number[];
}

/** Finds the edges and the corners. */
export function findFeatures(mesh: ItemMesh): Features {
  const points: Vec3[] = [];
  const ids = weld(mesh);
  const indices = new Map<number, number>();
  const indexOf = (v: number): number => {
    const id = ids[v]!;
    let index = indices.get(id);
    if (index === undefined) indices.set(id, (index = points.push([...mesh.positions.subarray(id * 3, id * 3 + 3)] as Vec3) - 1));
    return index;
  };
  const pieces = new Map<string, Segment>();
  for (const [u, v, face] of faceBorders(mesh)) {
    const [a, b] = [indexOf(u), indexOf(v)];
    if (a === b) continue;
    const key = a < b ? `${a} ${b}` : `${b} ${a}`;
    const piece = pieces.get(key);
    if (piece) piece.faces.push(face);
    else pieces.set(key, { ends: [a, b], faces: [face] });
  }
  // A round face is closed by a seam. It is displayed, but there is no use in measuring it.
  return connect(points, [...pieces.values()].filter(({ faces }) => faces.length !== 2 || faces[0] !== faces[1]));
}

/** A plane that cuts a solid: `normal . p + offset = 0`; what is left is on its positive side. */
export interface Cut {
  normal: Vec3;
  offset: number;
}

/**
 * The edges and the corners that appear where a solid is cut. The planes are this much deeper than they are supposed to
 * be, which is corrected here.
 */
function findOutline(mesh: ItemMesh, cuts: Cut[], depth: number): Features {
  const count = mesh.faceStarts.length - 1;
  const height = ({ normal, offset }: Cut, p: Vec3) => dot(normal, p) + offset;
  /** Where the plane crosses the line between the points, which are on its different sides. */
  const crossing = (cut: Cut, a: Vec3, b: Vec3) => meet(a, b, height(cut, a), height(cut, b), depth);
  const isCrossed = (cut: Cut, a: Vec3, b: Vec3) => height(cut, a) < 0 !== height(cut, b) < 0;
  // The planes are numbered after the faces.
  const pieces: { ends: [Vec3, Vec3]; faces: number[] }[] = [];
  for (const [i, cut] of cuts.entries()) {
    const { positions, edges, sources } = slice(mesh, cut.normal, cut.offset, depth);
    const at = (v: number) => positions.slice(v * 3, v * 3 + 3) as Vec3;
    const own = sources.map((triangle, k): [Vec3, Vec3, number] => [at(edges[2 * k]!), at(edges[2 * k + 1]!), faceOfTriangle(mesh, triangle)]);
    for (const [a, b, face] of own) pieces.push({ ends: [a, b], faces: [face, count + i] });
    // The sections meet there.
    for (const [k, other] of cuts.entries()) {
      const direction = cross(cut.normal, other.normal);
      if (k <= i || Math.hypot(...direction) < 1e-6) continue;
      const points = own.filter(([a, b]) => isCrossed(other, a, b)).map(([a, b]) => crossing(other, a, b));
      points.sort((a, b) => dot(a, direction) - dot(b, direction));
      for (let n = 1; n < points.length; n += 2) pieces.push({ ends: [points[n - 1]!, points[n]!], faces: [count + i, count + k] });
    }
  }
  const left = pieces.flatMap(({ ends, faces }) => {
    let [a, b] = ends;
    for (const cut of cuts.filter((_, i) => !faces.includes(count + i))) {
      if (height(cut, a) < 0 && height(cut, b) < 0) return [];
      if (!isCrossed(cut, a, b)) continue;
      const middle = crossing(cut, a, b);
      if (height(cut, a) < 0) a = middle;
      else b = middle;
    }
    return [{ ends: [a, b], faces }];
  });
  const all = left.flatMap(({ ends }) => ends);
  const ids = weld({ positions: new Float32Array(all.flat()) });
  const segments = left
    .map(({ faces }, i): Segment => ({ ends: [ids[2 * i]!, ids[2 * i + 1]!], faces }))
    .filter(({ ends: [a, b] }) => a !== b);
  const planes = cuts.map(({ normal, offset }): Surface => ({ kind: "plane", point: scale(normal, -offset - depth), direction: normal }));
  const surface = (face: number) => planes[face - count] ?? surfaceOf(mesh, face);
  const around = all.map(() => new Set<number>());
  for (const { ends, faces } of segments) for (const p of ends) for (const f of faces) around[p]!.add(f);
  // The planes go first.
  const points = all.map((p, i) => refine(p, [...around[i]!].sort((a, b) => b - a).map(surface)));
  const describe: Classifier = (path, [face, plane]) => {
    const { kind, point, direction, radius, cone } = surface(face!);
    const { normal } = cuts[plane! - count]!;
    if (kind === "axis" && Math.abs(dot(direction, normal)) > 1 - 1e-6) {
      const along = dot(subtract(path[0]!, point), direction);
      const center = subtract(point, scale(direction, -along));
      return makeArc(path, center, direction, radius ?? cone!.radius + cone!.growth * along);
    }
    // A short piece of an ellipse looks like that of a circle.
    const edge = classify(path);
    return edge.kind === "arc" ? { ...edge, kind: "curve" } : edge;
  };
  // A section of a cylinder may turn sharply too, but there are no corners.
  return connect(points, segments, describe, (faces) => faces.every((f) => surface(f).kind !== "other"));
}

/** Moves a point from the facets to where the surfaces that they stand for meet. */
function refine(point: Vec3, surfaces: Surface[]): Vec3 {
  // It gets there at once if all of them are flat.
  for (let k = 0; k < 8; k++) {
    const used: Vec3[] = [];
    for (const surface of surfaces) {
      if (surface.kind === "other") continue;
      const { off, normal } = distanceTo(surface, point);
      // Stay on the other ones.
      const way = used.reduce((d, u) => subtract(d, scale(u, dot(d, u))), normal);
      const slope = dot(way, normal);
      // They touch each other, or it is the same one again.
      if (slope < (surface.kind === "plane" ? 1e-5 : 1e-2)) continue;
      point = subtract(point, scale(way, off / slope));
      used.push(normalize(way));
    }
  }
  return point;
}

/** How far the point is from the surface, which may be on either side of it, and the direction that this grows in. */
function distanceTo({ kind, point, direction, radius, cone }: Surface, p: Vec3): { off: number; normal: Vec3 } {
  const arm = subtract(p, point);
  const along = dot(arm, direction);
  if (kind === "plane") return { off: along, normal: direction };
  const across = subtract(arm, scale(direction, along));
  const growth = cone?.growth ?? 0;
  const excess = Math.hypot(...across) - (radius ?? cone!.radius + growth * along);
  return { off: excess / Math.hypot(1, growth), normal: normalize(subtract(normalize(across), scale(direction, growth))) };
}

/** The path goes between two faces, which are given in the ascending order. */
type Classifier = (path: Vec3[], faces: number[]) => Edge;

/** An edge is divided where it turns sharply, unless `isSmooth` tells that the faces next to it have no creases. */
function connect(points: Vec3[], segments: Segment[], describe: Classifier = classify, isSmooth = (_faces: number[]) => false): Features {
  const around: { to: number; faces: string; segment: Segment; used: boolean[] }[][] = points.map(() => []);
  for (const segment of segments) {
    const { ends: [a, b], faces } = segment;
    const [name, used] = [faces.sort((x, y) => x - y).join(), [false]];
    around[a]!.push({ to: b, faces: name, segment, used });
    around[b]!.push({ to: a, faces: name, segment, used });
  }
  const isCorner = points.map((p, i) => {
    const [first, second, ...rest] = around[i]!;
    if (!first) return false;
    if (!second || rest.length || first.faces !== second.faces) return true;
    const [u, v] = [subtract(p, points[first.to]!), subtract(points[second.to]!, p)];
    return angleBetween(u, v) > CORNER_ANGLE && !isSmooth(first.segment.faces);
  });
  const edges: Edge[] = [];
  const follow = (start: number, next: (typeof around)[0][0]) => {
    const path = [start];
    for (let step: typeof next | undefined = next; step; ) {
      step.used[0] = true;
      path.push(step.to);
      step = isCorner[step.to] ? undefined : around[step.to]!.find((s) => !s.used[0]);
    }
    edges.push(describe(path.map((i) => points[i]!), next.segment.faces));
  };
  // The closed ones without corners are left after the others.
  for (const corners of [true, false]) {
    around.forEach((steps, i) => {
      if (isCorner[i] === corners) for (const step of steps) if (!step.used[0]) follow(i, step);
    });
  }
  return { edges, corners: points.filter((_, i) => isCorner[i]) };
}

/** Finds out the shape of a sequence of points. */
function classify(points: Vec3[]): Edge {
  const [first, last] = [points[0]!, points.at(-1)!];
  const length = points.slice(1).reduce((sum, p, i) => sum + distance(p, points[i]!), 0);
  const curve: Edge = { kind: "curve", points, length, center: first, axis: [0, 0, 1], radius: 0 };
  const tolerance = 2e-4 + 1e-5 * length;
  const chord = subtract(last, first);
  const size = Math.hypot(...chord);
  if (size > tolerance) {
    const direction = scale(chord, 1 / size);
    const off = (p: Vec3) => Math.hypot(...cross(subtract(p, first), direction));
    // Some of the straight edges are divided, and their points are only as exact as the numbers in the file.
    const allowed = Math.max(tolerance, Math.min(1e-3 * length, 1e-3));
    if (points.every((p) => off(p) < allowed)) return { ...curve, kind: "line", points: [first, last], length: size };
  }
  // Three points that are far from each other define the circle. The numbers are rounded, which matters for short arcs.
  const at = (fraction: number) => points[Math.round((points.length - 1) * fraction)]!;
  const [a, b, c] = size > tolerance ? [first, at(1 / 2), last] : [first, at(1 / 3), at(2 / 3)];
  const [u, v] = [subtract(b, a), subtract(c, a)];
  const n = cross(u, v);
  const square = dot(n, n);
  if (points.length < 4 || square < 1e-12 * dot(u, u) * dot(v, v)) return curve;
  const [p, q] = [cross(n, u), cross(v, n)];
  const offset = [0, 1, 2].map((k) => (p[k]! * dot(v, v) + q[k]! * dot(u, u)) / (2 * square)) as Vec3;
  const center = [0, 1, 2].map((k) => a[k]! + offset[k]!) as Vec3;
  const [axis, radius] = [normalize(n), Math.hypot(...offset)];
  const isOn = (p: Vec3) =>
    Math.abs(distance(p, center) - radius) < tolerance && Math.abs(dot(subtract(p, center), axis)) < tolerance;
  if (!points.every(isOn)) return curve;
  return makeArc(points, center, axis, radius);
}

function makeArc(points: Vec3[], center: Vec3, axis: Vec3, radius: number): Edge {
  // The points are connected with chords.
  const angle = points.slice(1).reduce((sum, p, i) => sum + angleBetween(subtract(points[i]!, center), subtract(p, center)), 0);
  return { kind: "arc", points, center, axis, radius, length: angle * radius };
}

export function angleBetween(a: Vec3, b: Vec3): number {
  return Math.atan2(Math.hypot(...cross(a, b)), dot(a, b));
}

/** Surfaces and features of the meshes are found when they are needed for the first time. */
const cache = new WeakMap<ItemMesh, { features?: Features; surfaces: Map<number, Surface>; outlines: Map<string, Features> }>();
/** How many of the latest sections are remembered for every mesh. */
const MAX_OUTLINES = 8;

function cached(mesh: ItemMesh) {
  let entry = cache.get(mesh);
  if (!entry) cache.set(mesh, (entry = { surfaces: new Map(), outlines: new Map() }));
  return entry;
}

export function featuresOf(mesh: ItemMesh): Features {
  return (cached(mesh).features ??= findFeatures(mesh));
}

/** What appears where the solid is cut, see `findOutline`. */
export function outlineOf(mesh: ItemMesh, cuts: Cut[], depth: number): Features {
  const { outlines } = cached(mesh);
  const key = cuts.map(({ normal, offset }) => [...normal, offset].join()).join();
  let outline = outlines.get(key);
  if (!outline) outlines.set(key, (outline = findOutline(mesh, cuts, depth)));
  if (outlines.size > MAX_OUTLINES) outlines.delete(outlines.keys().next().value!);
  return outline;
}

export function surfaceOf(mesh: ItemMesh, face: number): Surface {
  const { surfaces } = cached(mesh);
  let surface = surfaces.get(face);
  if (!surface) surfaces.set(face, (surface = fitSurface(mesh, face)));
  return surface;
}
