// Makes files that have nothing but triangles.

import { deflateRawSync } from "node:zlib";
import type { Vec3 } from "../src/model.ts";

/** A binary file with the given triangles. */
export function stl(triangles: Vec3[][], header = ""): Uint8Array {
  const data = new Uint8Array(84 + 50 * triangles.length);
  data.set(new TextEncoder().encode(header));
  const view = new DataView(data.buffer);
  view.setUint32(80, triangles.length, true);
  triangles.forEach((t, i) => t.flat().forEach((x, k) => view.setFloat32(84 + 50 * i + 12 + 4 * k, x, true)));
  return data;
}

/** A prism with the given outline. */
export function prism(outline: [number, number][], height: number, at: Vec3 = [0, 0, 0]): Vec3[][] {
  const [low, high] = [0, height].map((z) => outline.map(([x, y]): Vec3 => [x + at[0], y + at[1], z + at[2]])) as [Vec3[], Vec3[]];
  const out: Vec3[][] = [];
  for (let i = 0; i < outline.length; i++) {
    const k = (i + 1) % outline.length;
    out.push([low[i]!, low[k]!, high[k]!], [low[i]!, high[k]!, high[i]!]);
    if (i > 0 && k > 0) out.push([low[0]!, low[k]!, low[i]!], [high[0]!, high[i]!, high[k]!]);
  }
  return out;
}

/** The outline of a regular polygon. */
export const polygon = (n: number, radius: number) =>
  Array.from({ length: n }, (_, i): [number, number] => [radius * Math.cos((2 * Math.PI * i) / n), radius * Math.sin((2 * Math.PI * i) / n)]);

/** An archive with the given files, some of which are compressed. */
export function zip(files: Record<string, string>): Uint8Array {
  const [bodies, list]: [Buffer[], Buffer[]] = [[], []];
  let offset = 0;
  for (const [i, [name, content]] of Object.entries(files).entries()) {
    const [raw, path] = [Buffer.from(content), Buffer.from(name)];
    const data = i % 2 ? raw : deflateRawSync(raw);
    const common = Buffer.alloc(26);
    common.writeUInt16LE(20, 0);
    common.writeUInt16LE(i % 2 ? 0 : 8, 4);
    common.writeUInt32LE(data.length, 14);
    common.writeUInt32LE(raw.length, 18);
    common.writeUInt16LE(path.length, 22);
    const place = Buffer.alloc(14);
    place.writeUInt32LE(offset, 10);
    list.push(Buffer.from("PK\x01\x02\x14\0"), common, place, path);
    bodies.push(Buffer.from("PK\x03\x04"), common, path, data);
    offset += 30 + path.length + data.length;
  }
  const end = Buffer.alloc(22);
  end.write("PK\x05\x06");
  end.writeUInt16LE(Object.keys(files).length, 8);
  end.writeUInt16LE(Object.keys(files).length, 10);
  end.writeUInt32LE(Buffer.concat(list).length, 12);
  end.writeUInt32LE(offset, 16);
  return new Uint8Array(Buffer.concat([...bodies, ...list, end]));
}

/** The vertices are shared, as they have to be. */
export function meshOf(triangles: Vec3[][], property = (_: number) => ""): string {
  const points = [...new Set(triangles.flat().map((p) => p.join(" ")))];
  const vertices = points.map((p) => p.split(" ")).map(([x, y, z]) => `<vertex x="${x}" y="${y}" z="${z}"/>`);
  const faces = triangles.map((t, i) => {
    const [a, b, c] = t.map((p) => points.indexOf(p.join(" ")));
    return `<triangle v1="${a}" v2="${b}" v3="${c}"${property(i)}/>`;
  });
  return `<mesh><vertices>${vertices.join("")}</vertices><triangles>${faces.join("")}</triangles></mesh>`;
}
