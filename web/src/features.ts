// Edges and corners of solids, recovered from the meshes of their faces. The kernel meshes every face separately, but
// the points along their common edges are the same.

import { type ItemMesh, type Surface, type Vec3, cross, distance, dot, faceOfTriangle, fitSurface, normalize, scale, subtract, weld } from "./model.ts";
import { slice } from "./section.ts";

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

/** The same for the outline of the surface that appears where the solid is cut, see `outlineOf`. */
function findOutline(mesh: ItemMesh, normal: Vec3, offset: number, depth: number): Features {
  const { positions, edges, sources } = slice(mesh, normal, offset);
  const segments = sources.map((triangle, i): Segment => ({ ends: [edges[2 * i]!, edges[2 * i + 1]!], faces: [faceOfTriangle(mesh, triangle)] }));
  const around: Surface[][] = Array.from({ length: positions.length / 3 }, () => []);
  for (const { ends, faces } of segments) for (const p of ends) around[p]!.push(surfaceOf(mesh, faces[0]!));
  const points = around.map((surfaces, i) => refine(positions.slice(i * 3, i * 3 + 3) as Vec3, surfaces, normal));
  return connect(points.map((p) => subtract(p, scale(normal, depth))), segments);
}

/** Moves a point of a section from the facets to the cylinders that they stand for, along the section and the flat faces. */
function refine(point: Vec3, surfaces: Surface[], normal: Vec3): Vec3 {
  const walls = [normal];
  for (const { kind, direction } of surfaces) {
    if (kind !== "plane") continue;
    const across = walls.reduce((d, w) => subtract(d, scale(w, dot(d, w))), direction);
    if (Math.hypot(...across) > 1e-3) walls.push(normalize(across));
  }
  // Two cylinders may meet there.
  for (let k = 0; k < 10; k++) {
    for (const { direction, point: center, radius } of surfaces) {
      if (radius === undefined) continue;
      const arm = subtract(point, center);
      const across = subtract(arm, scale(direction, dot(arm, direction)));
      const outward = normalize(across);
      const way = walls.reduce((d, w) => subtract(d, scale(w, dot(d, w))), outward);
      const slope = dot(way, outward);
      // It touches the cylinder there otherwise.
      if (slope > 0.01) point = subtract(point, scale(way, (Math.hypot(...across) - radius) / slope));
    }
  }
  return point;
}

function connect(points: Vec3[], segments: Segment[]): Features {
  const around: { to: number; faces: string; used: boolean[] }[][] = points.map(() => []);
  for (const { ends: [a, b], faces } of segments) {
    const [name, used] = [faces.sort((x, y) => x - y).join(), [false]];
    around[a]!.push({ to: b, faces: name, used });
    around[b]!.push({ to: a, faces: name, used });
  }
  const isCorner = points.map((p, i) => {
    const [first, second, ...rest] = around[i]!;
    if (!first) return false;
    if (!second || rest.length || first.faces !== second.faces) return true;
    const [u, v] = [subtract(p, points[first.to]!), subtract(points[second.to]!, p)];
    return angleBetween(u, v) > CORNER_ANGLE;
  });
  const edges: Edge[] = [];
  const follow = (start: number, next: (typeof around)[0][0]) => {
    const path = [start];
    for (let step: typeof next | undefined = next; step; ) {
      step.used[0] = true;
      path.push(step.to);
      step = isCorner[step.to] ? undefined : around[step.to]!.find((s) => !s.used[0]);
    }
    edges.push(classify(path.map((i) => points[i]!)));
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
  // The points are connected with chords.
  const arc = points.slice(1).reduce((sum, p, i) => sum + angleBetween(subtract(points[i]!, center), subtract(p, center)), 0);
  return { ...curve, kind: "arc", center, axis, radius, length: arc * radius };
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

/** What appears where the solid is cut with the plane `normal . p + offset = 0`, which is this much deeper than it is supposed to be. */
export function outlineOf(mesh: ItemMesh, normal: Vec3, offset: number, depth: number): Features {
  const { outlines } = cached(mesh);
  const key = [...normal, offset].join();
  let outline = outlines.get(key);
  if (!outline) outlines.set(key, (outline = findOutline(mesh, normal, offset, depth)));
  if (outlines.size > MAX_OUTLINES) outlines.delete(outlines.keys().next().value!);
  return outline;
}

export function surfaceOf(mesh: ItemMesh, face: number): Surface {
  const { surfaces } = cached(mesh);
  let surface = surfaces.get(face);
  if (!surface) surfaces.set(face, (surface = fitSurface(mesh, face)));
  return surface;
}
