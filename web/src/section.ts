// The surfaces that appear where solids are cut by a plane.

import { ShapeUtils, Vector2 } from "three/webgpu";
import { type ItemMesh, type Vec3, cross, distance, dot, normalize } from "./model.ts";

export interface Section {
  /** Three coordinates per vertex. */
  positions: number[];
  /** Triangles. */
  indices: number[];
  /** Pairs of vertices along the outline. */
  edges: number[];
}

/** Vertices at the same place have the same number; the kernel does not share them between the faces. */
const welded = new WeakMap<ItemMesh, Uint32Array>();

function weld(mesh: ItemMesh): Uint32Array {
  let ids = welded.get(mesh);
  if (ids) return ids;
  const { positions } = mesh;
  ids = new Uint32Array(positions.length / 3);
  const known = new Map<string, number>();
  for (let i = 0; i < ids.length; i++) {
    const key = `${Math.round(positions[i * 3]! * 1e4)} ${Math.round(positions[i * 3 + 1]! * 1e4)} ${Math.round(positions[i * 3 + 2]! * 1e4)}`;
    const id = known.get(key) ?? i;
    known.set(key, id);
    ids[i] = id;
  }
  welded.set(mesh, ids);
  return ids;
}

/**
 * Cuts a solid with the plane `normal . p + offset = 0`, and leaves what is on its positive side. Everything is in the
 * coordinates of the mesh.
 */
export function slice(mesh: ItemMesh, normal: Vec3, offset: number): Section {
  const { positions, indices } = mesh;
  const ids = weld(mesh);
  const heights = new Float64Array(ids.length);
  for (let i = 0; i < ids.length; i++) {
    const k = ids[i]! * 3;
    heights[i] = normal[0] * positions[k]! + normal[1] * positions[k + 1]! + normal[2] * positions[k + 2]! + offset;
  }
  // Every triangle that crosses the plane adds a piece of the outline between two of its sides. A point of the outline is
  // identified by the side of the triangle that it is on, so the pieces always fit together.
  const next = new Map<number, number>();
  for (let i = 0; i < indices.length; i += 3) {
    let [from, to] = [-1, -1];
    for (let k = 0; k < 3; k++) {
      const [a, b] = [indices[i + k]!, indices[i + ((k + 1) % 3)]!];
      const [up, down] = [heights[a]! < 0 && heights[b]! >= 0, heights[a]! >= 0 && heights[b]! < 0];
      if (!up && !down) continue;
      const [p, q] = [ids[a]!, ids[b]!];
      const key = p < q ? p * 2 ** 26 + q : q * 2 ** 26 + p;
      if (up) to = key;
      else from = key;
    }
    if (from >= 0) next.set(from, to);
  }
  const out: Section = { positions: [], indices: [], edges: [] };
  const u = normalize(cross(normal, Math.abs(normal[2]) < 0.9 ? [0, 0, 1] : [1, 0, 0]));
  const v = cross(normal, u);
  const place = (key: number): Vec3 => {
    const [a, b] = [Math.floor(key / 2 ** 26), key % 2 ** 26];
    const t = heights[a]! / (heights[a]! - heights[b]!);
    return [0, 1, 2].map((k) => positions[a * 3 + k]! + (positions[b * 3 + k]! - positions[a * 3 + k]!) * t) as Vec3;
  };
  interface Loop {
    points: Vector2[];
    /** Index of the first vertex. */
    first: number;
    area: number;
    holes: Loop[];
  }
  const loops: Loop[] = [];
  while (next.size) {
    const [start] = next.keys();
    const keys: number[] = [];
    let key: number | undefined = start!;
    while (key !== undefined && next.has(key)) {
      keys.push(key);
      const to: number = next.get(key)!;
      next.delete(key);
      key = to;
    }
    // The solid may have a crack.
    if (key !== start || keys.length < 3) continue;
    // Several points are the same if the plane goes through a vertex.
    const places = keys.map(place).filter((p, i, all) => distance(p, all.at(i - 1)!) > 1e-6);
    if (places.length < 3) continue;
    const first = out.positions.length / 3;
    places.forEach((p) => out.positions.push(...p));
    places.forEach((_, i) => out.edges.push(first + i, first + ((i + 1) % places.length)));
    const points = places.map((p) => new Vector2(dot(p, u), dot(p, v)));
    loops.push({ points, first, area: ShapeUtils.area(points), holes: [] });
  }
  // The outer outlines and the holes go in the opposite directions.
  const outer = loops.filter((l) => l.area > 0).sort((a, b) => a.area - b.area);
  for (const hole of loops.filter((l) => l.area < 0)) {
    outer.find((l) => l.area > -hole.area && isInside(hole.points[0]!, l.points))?.holes.push(hole);
  }
  for (const { points, first, holes } of outer) {
    const numbers = [first, ...holes.map((h) => h.first)].flatMap((at, i) =>
      Array.from({ length: (i ? holes[i - 1]!.points : points).length }, (_, k) => at + k),
    );
    for (const triangle of ShapeUtils.triangulateShape(points, holes.map((h) => h.points))) {
      // The normal points at what is left, and the surface is seen from the other side.
      out.indices.push(...triangle.map((i) => numbers[i]!).reverse());
    }
  }
  return out;
}

function isInside(p: Vector2, polygon: Vector2[]): boolean {
  let inside = false;
  polygon.forEach((a, i) => {
    const b = polygon[(i + 1) % polygon.length]!;
    if (a.y > p.y !== b.y > p.y && p.x < a.x + ((b.x - a.x) * (p.y - a.y)) / (b.y - a.y)) inside = !inside;
  });
  return inside;
}
