// Data exchanged between the importer, the physics, and the viewer. Lengths are in millimeters.

export type Color = [number, number, number, number];
export type Vec3 = [number, number, number];

/** Structure of a file as reported by the simulation core. */
export interface ModelInfo {
  nodes: NodeInfo[];
  items: ItemInfo[];
  /** Items grouped for processing, in the order of importance. */
  chunks: number[][];
  /** Estimated bounding box of what collides. */
  lo: Vec3;
  hi: Vec3;
  /** Suggested chord deviation. */
  tolerance: number;
  /** Items thinner than this may be considered to be details. */
  detailThickness: number;
  /** Node and item of every occurrence of a detail, then the same for the solid that it belongs to. */
  hosts: [number, number, number, number][];
}

export interface NodeInfo {
  name: string;
  parent: number | null;
  /** Column-major 4x4 matrix in the root coordinate system. */
  placement: number[];
  items: number[];
  /** Colors of the items that are different in this occurrence. */
  colors: [number, Color][];
  /** Same for the individual faces: the item, the index of the face, and the color. */
  faceColors: [number, number, Color][];
  /** The root of the node only repeats what the largest root of the file contains. */
  copy: boolean;
}

/** A solid or a surface model in the coordinate system of its product. */
export interface ItemInfo {
  /** It is often empty. */
  name: string;
  solid: boolean;
  /** Number of solids or shells that the kernel is expected to produce. */
  shapes: number;
  faces: number;
  color: Color | null;
  faceColors: [number, Color][];
  /** One of the vertices, if there are any. */
  probe: Vec3 | null;
  /** A thin layer on or inside of a larger solid: visible but irrelevant for collisions. */
  detail: boolean;
}

/**
 * Surface parameters that can be used for mating: the center and the normal of a flat face, or a point and
 * the direction of the axis of a cylinder or a cone.
 */
export interface Surface {
  kind: "plane" | "axis" | "other";
  point: Vec3;
  direction: Vec3;
  /** This is a cylinder rather than a cone. */
  radius?: number;
  /** The radius of a cone at the point, and how much larger it becomes per millimeter along the direction. */
  cone?: { radius: number; growth: number };
}

export interface ItemMesh {
  positions: Float32Array;
  normals: Float32Array;
  indices: Uint32Array;
  /** Index of the first triangle of each face, followed by the total number of triangles. */
  faceStarts: Uint32Array;
  /** Indices of the faces in the file, in the order of `faceStarts`. */
  faceIds: Uint32Array;
  /** Faces that are known to be neither flat nor round, even if they look like that; the same kind of indices. */
  irregular?: Uint32Array;
  /** Chord deviation if it is not the one that has been asked for. */
  deviation?: number;
}

/** Face of the item that the triangle belongs to, as an index into `faceStarts`. */
export function faceOfTriangle(mesh: ItemMesh, triangle: number): number {
  let lo = 0;
  let hi = mesh.faceStarts.length - 2;
  while (lo < hi) {
    const mid = (lo + hi + 1) >> 1;
    if (mesh.faceStarts[mid]! <= triangle) lo = mid;
    else hi = mid - 1;
  }
  return lo;
}

/** Recovers the parameters from the mesh of a face, whose vertices are on the surface, and the normals are exact. */
export function fitSurface(mesh: ItemMesh, face: number): Surface {
  const [begin, end] = [mesh.faceStarts[face]! * 3, mesh.faceStarts[face + 1]! * 3];
  const vertices = regularVertices(mesh, begin, end);
  const point = (i: number) => mesh.positions.subarray(i * 3, i * 3 + 3);
  const normal = (i: number) => mesh.normals.subarray(i * 3, i * 3 + 3);
  const [center, mean] = [average(vertices.map(point)), average(vertices.map(normal))];
  const other: Surface = { kind: "other", point: center, direction: [0, 0, 1] };
  if (vertices.length < 3 || mesh.irregular?.includes(face)) return other;
  const flatness = Math.hypot(...mean);
  if (flatness > 0.999999) {
    return { kind: "plane", point: centroid(mesh, begin, end), direction: scale(mean, 1 / flatness) };
  }

  // The normals of a cylinder or a cone make a constant angle with its axis, so their ends are in a plane.
  // If they are all perpendicular to the same direction, it is a cylinder.
  const n0 = normal(vertices[0]!);
  const candidates = [
    sumAligned(vertices.map((i) => cross(n0, normal(i)))),
    sumAligned(vertices.map((i) => cross(subtract(normal(vertices[1]!), n0), subtract(normal(i), n0)))),
    sumAligned(vertices.slice(1).map((i, k) => cross(subtract(normal(vertices[k]!), n0), subtract(normal(i), n0)))),
  ];
  for (const axis of candidates) {
    const length = Math.hypot(...axis);
    if (length < 1e-6) continue;
    const direction = scale(axis, 1 / length);
    const slope = dot(n0, direction);
    if (vertices.some((i) => Math.abs(dot(normal(i), direction) - slope) > 1e-3)) continue;
    const origin = fitAxis(vertices.map(point), vertices.map(normal), direction);
    if (!origin) continue;
    const radii = vertices.map((i) => Math.hypot(...cross(subtract(point(i), origin), direction)));
    const radius = radii.reduce((most, r) => Math.max(most, r), 0);
    // If the mesh has not been made by the CAD kernel, then some of the vertices may be in the middle of a chord.
    const isCylinder = Math.abs(slope) < 1e-5 || (Math.abs(slope) < 1e-3 && radii.every((r) => radius - r < 2e-3 + 2e-5 * radius));
    if (isCylinder) return { kind: "axis", point: origin, direction, radius };
    // The vertices may all be at the same height if there is an apex, but the normals are the same everywhere.
    const isInside = dot(subtract(point(vertices[0]!), origin), subtract(n0, scale(direction, slope))) < 0;
    const growth = ((isInside ? 1 : -1) * slope) / Math.sqrt(1 - slope ** 2);
    const own = vertices.map((i, k) => radii[k]! - growth * dot(subtract(point(i), origin), direction));
    return { kind: "axis", point: origin, direction, cone: { radius: own.reduce((most, r) => Math.max(most, r)), growth } };
  }
  return other;
}

/**
 * Finds the line of the given direction that all of the normals point at, near the center of the points.
 * Returns null if there is no such line.
 */
function fitAxis(points: ArrayLike<number>[], normals: ArrayLike<number>[], direction: Vec3): Vec3 | null {
  const center = average(points);
  const u = cross(direction, Math.abs(direction[0]) < 0.7 ? [1, 0, 0] : [0, 1, 0]);
  const x = scale(u, 1 / Math.hypot(...u));
  const y = cross(direction, x);
  // Every point defines a line in the plane across the axis; find the nearest point to all of them.
  let [a, b, c, p, q] = [0, 0, 0, 0, 0];
  const lines = points.map((point, i) => {
    const [nx, ny] = [dot(normals[i]!, x), dot(normals[i]!, y)];
    const length = Math.hypot(nx, ny) || 1;
    const [tx, ty] = [-ny / length, nx / length];
    const d = subtract(point, center);
    const offset = tx * dot(d, x) + ty * dot(d, y);
    a += tx * tx;
    b += tx * ty;
    c += ty * ty;
    p += tx * offset;
    q += ty * offset;
    return { tx, ty, offset, size: Math.hypot(...d) };
  });
  const determinant = a * c - b * b;
  if (determinant < 1e-6 * points.length ** 2) return null;
  const [ox, oy] = [(c * p - b * q) / determinant, (a * q - b * p) / determinant];
  const error = ({ tx, ty, offset, size }: (typeof lines)[0]) =>
    Math.abs(tx * ox + ty * oy - offset) - 1e-3 * (1 + size + Math.hypot(ox, oy));
  if (lines.some((l) => error(l) > 0)) return null;
  return center.map((z, k) => z + ox * x[k]! + oy * y[k]!) as Vec3;
}

/** Vertices of a face except for the apex of a cone, where the normal is not defined. */
function regularVertices(mesh: ItemMesh, begin: number, end: number): number[] {
  // The largest deviation of the normal from those of the adjacent triangles.
  const deviations = new Map<number, number>();
  for (let i = begin; i < end; i += 3) {
    const triangle = [...mesh.indices.subarray(i, i + 3)];
    const normal = triangleNormal(mesh, i);
    const area = Math.hypot(...normal);
    if (area === 0) continue;
    for (const v of triangle) {
      const deviation = 1 - dot(mesh.normals.subarray(v * 3, v * 3 + 3), normal) / area;
      deviations.set(v, Math.max(deviations.get(v) ?? 0, deviation));
    }
  }
  const typical = [...deviations.values()].sort((a, b) => a - b)[deviations.size >> 1] ?? 0;
  return [...deviations].filter(([, deviation]) => deviation < 10 * typical + 1e-3).map(([v]) => v);
}

/** Its length is twice the area. */
function triangleNormal(mesh: ItemMesh, start: number): Vec3 {
  const [a, b, c] = [0, 1, 2].map((k) => {
    const v = mesh.indices[start + k]! * 3;
    return mesh.positions.subarray(v, v + 3);
  }) as [Float32Array, Float32Array, Float32Array];
  return cross(subtract(b, a), subtract(c, a));
}

export function areaOf(mesh: ItemMesh, face: number): number {
  let sum = 0;
  for (let t = mesh.faceStarts[face]!; t < mesh.faceStarts[face + 1]!; t++) sum += Math.hypot(...triangleNormal(mesh, t * 3)) / 2;
  return sum;
}

/** Center of the area. */
function centroid(mesh: ItemMesh, begin: number, end: number): Vec3 {
  const sum: Vec3 = [0, 0, 0];
  let total = 0;
  for (let i = begin; i < end; i += 3) {
    const area = Math.hypot(...triangleNormal(mesh, i));
    for (const v of mesh.indices.subarray(i, i + 3)) {
      for (let k = 0; k < 3; k++) sum[k]! += (area * mesh.positions[v * 3 + k]!) / 3;
    }
    total += area;
  }
  return scale(sum, 1 / total);
}

function average(vectors: ArrayLike<number>[]): Vec3 {
  const sum: Vec3 = [0, 0, 0];
  for (const v of vectors) for (let k = 0; k < 3; k++) sum[k]! += v[k]! / vectors.length;
  return sum;
}

/** Adds up vectors that are parallel except for the sign. */
function sumAligned(vectors: Vec3[]): Vec3 {
  const sum: Vec3 = [0, 0, 0];
  for (const v of vectors) {
    const sign = dot(v, sum) < 0 ? -1 : 1;
    for (let k = 0; k < 3; k++) sum[k]! += sign * v[k]!;
  }
  return sum;
}

export function scale(v: Vec3, factor: number): Vec3 {
  return [v[0] * factor, v[1] * factor, v[2] * factor];
}

export function subtract(a: ArrayLike<number>, b: ArrayLike<number>): Vec3 {
  return [a[0]! - b[0]!, a[1]! - b[1]!, a[2]! - b[2]!];
}

export function dot(a: ArrayLike<number>, b: ArrayLike<number>): number {
  return a[0]! * b[0]! + a[1]! * b[1]! + a[2]! * b[2]!;
}

export function cross(a: ArrayLike<number>, b: ArrayLike<number>): Vec3 {
  return [
    a[1]! * b[2]! - a[2]! * b[1]!,
    a[2]! * b[0]! - a[0]! * b[2]!,
    a[0]! * b[1]! - a[1]! * b[0]!,
  ];
}

export function distance(a: ArrayLike<number>, b: ArrayLike<number>): number {
  return Math.hypot(...subtract(a, b));
}

export function normalize(v: Vec3): Vec3 {
  return scale(v, 1 / (Math.hypot(...v) || 1));
}

/** Points that are closer than this are the same, mm. */
const WELD = 1e-4;
const welded = new WeakMap<object, Uint32Array>();

/** Gives the same number to the vertices at the same place; the kernel does not share them between the faces. */
export function weld(mesh: Pick<ItemMesh, "positions">): Uint32Array {
  let ids = welded.get(mesh);
  if (ids) return ids;
  const { positions } = mesh;
  const hash = (p: number[], seed: number) => {
    let h = seed;
    for (const x of p) {
      h = Math.imul(h ^ x, 0x5bd1e995);
      h ^= h >>> 15;
      h = Math.imul(h, 0x27d4eb2f);
      h ^= h >>> 13;
    }
    return h >>> 0;
  };
  ids = new Uint32Array(positions.length / 3);
  // Collisions of 53 bits are not worth looking for.
  const known = new Map<number, number>();
  const keyOf = (p: number[]) => hash(p, 1) * 2 ** 21 + (hash(p, 2) >>> 11);
  const cell = [0, 0, 0];
  for (let v = 0; v < ids.length; v++) {
    for (let k = 0; k < 3; k++) cell[k] = Math.round(positions[v * 3 + k]! / WELD);
    // The same point may have been rounded to the next cell if it is near the border.
    let cells = [cell];
    for (let k = 0; k < 3; k++) {
      const rest = positions[v * 3 + k]! / WELD - cell[k]!;
      if (Math.abs(rest) < 0.4) continue;
      cells = cells.flatMap((c) => [c, c.with(k, cell[k]! + Math.sign(rest))]);
    }
    let id: number | undefined;
    for (const c of cells) id ??= known.get(keyOf(c));
    if (id === undefined) known.set(keyOf(cell), (id = v));
    ids[v] = id;
  }
  welded.set(mesh, ids);
  return ids;
}

/** The product of two column-major 4×4 matrices. */
export function multiply(a: ArrayLike<number>, b: ArrayLike<number>): number[] {
  return Array.from({ length: 16 }, (_, i) => {
    const [row, column] = [i % 4, 4 * Math.floor(i / 4)];
    return [0, 1, 2, 3].reduce((sum, k) => sum + a[row + 4 * k]! * b[column + k]!, 0);
  });
}

export const IDENTITY: readonly number[] = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1];

/** The product of such a matrix and a vector; the last coordinate is zero for directions. */
export function transform(m: ArrayLike<number>, x: number, y: number, z: number, w: number): Vec3 {
  return [
    m[0]! * x + m[4]! * y + m[8]! * z + m[12]! * w,
    m[1]! * x + m[5]! * y + m[9]! * z + m[13]! * w,
    m[2]! * x + m[6]! * y + m[10]! * z + m[14]! * w,
  ];
}

/** It is negative if the matrix makes a mirror image. */
export function determinant([a, b, c, , d, e, f, , g, h, i]: number[]): number {
  return a! * (e! * i! - f! * h!) - d! * (b! * i! - c! * h!) + g! * (b! * f! - c! * e!);
}
