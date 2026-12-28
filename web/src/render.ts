// What is displayed: triangles and edges of many parts together, which may be divided between bodies later.

import type { RenderMesh } from "./protocol.ts";

/** Numbers per range: the part, then the beginning and the end of its vertices, triangle indices, and edge indices. */
export const RANGE_SIZE = 7;

export interface Range {
  part: number;
  vertices: [number, number];
  indices: [number, number];
  edges: [number, number];
}

export function rangesOf({ ranges }: RenderMesh): Range[] {
  return Array.from({ length: ranges.length / RANGE_SIZE }, (_, i) => {
    const [part, v0, v1, i0, i1, e0, e1] = ranges.subarray(i * RANGE_SIZE, (i + 1) * RANGE_SIZE) as unknown as number[];
    return { part: part!, vertices: [v0!, v1!], indices: [i0!, i1!], edges: [e0!, e1!] };
  });
}

/** Copies the given pieces of an array one after another. */
export function gather(array: Uint32Array, pieces: [number, number][]): Uint32Array<ArrayBuffer> {
  const out = new Uint32Array(pieces.reduce((n, [a, b]) => n + b - a, 0));
  let at = 0;
  for (const [a, b] of pieces) {
    out.set(array.subarray(a, b), at);
    at += b - a;
  }
  return out;
}

/** Extracts some of the parts; returns null if there are none of them. */
export function extractParts(mesh: RenderMesh, parts: ReadonlySet<number>): RenderMesh | null {
  const all = rangesOf(mesh);
  const chosen = all.filter((r) => parts.has(r.part));
  if (chosen.length === 0) return null;
  if (chosen.length === all.length) return mesh;
  const count = (key: "vertices" | "indices" | "edges") => chosen.reduce((n, r) => n + r[key][1] - r[key][0], 0);
  const vertices = count("vertices");
  const out: RenderMesh = {
    ...mesh,
    positions: new Float32Array(vertices * 3),
    normals: new Int8Array(vertices * 4),
    colors: new Uint16Array(vertices * 4),
    indices: new Uint32Array(count("indices")),
    edges: new Uint32Array(count("edges")),
    ranges: new Uint32Array(chosen.length * RANGE_SIZE),
  };
  let [v, i, e] = [0, 0, 0];
  chosen.forEach((r, k) => {
    const [begin, end] = r.vertices;
    out.positions.set(mesh.positions.subarray(begin * 3, end * 3), v * 3);
    out.normals.set(mesh.normals.subarray(begin * 4, end * 4), v * 4);
    out.colors.set(mesh.colors.subarray(begin * 4, end * 4), v * 4);
    const start = [v, i, e];
    for (let n = r.indices[0]; n < r.indices[1]; n++) out.indices[i++] = mesh.indices[n]! - begin + v;
    for (let n = r.edges[0]; n < r.edges[1]; n++) out.edges[e++] = mesh.edges[n]! - begin + v;
    v += end - begin;
    out.ranges.set([r.part, start[0]!, v, start[1]!, i, start[2]!, e], k * RANGE_SIZE);
  });
  return out;
}
