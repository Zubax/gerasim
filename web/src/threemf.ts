// Writes 3MF files, which are what the slicers for 3D printers read.

import { type ItemMesh, weld } from "./model.ts";
import { zip } from "./zip.ts";

export interface PrintedPart {
  name: string;
  mesh: ItemMesh;
  /** Column-major matrix to the common coordinates, mm. */
  matrix: ArrayLike<number>;
}

const TYPES = `<?xml version="1.0" encoding="UTF-8"?>
<Types xmlns="http://schemas.openxmlformats.org/package/2006/content-types"><Default Extension="rels" ContentType="application/vnd.openxmlformats-package.relationships+xml"/><Default Extension="model" ContentType="application/vnd.ms-package.3dmanufacturing-3dmodel+xml"/></Types>`;
const RELATIONS = `<?xml version="1.0" encoding="UTF-8"?>
<Relationships xmlns="http://schemas.openxmlformats.org/package/2006/relationships"><Relationship Target="/3D/3dmodel.model" Id="rel0" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>`;

const ENTITIES: Record<string, string> = { "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" };
// The control characters are not permitted at all.
const escape = (text: string) => text.replace(/[\0-\x1f]/g, " ").replace(/[&<>"]/g, (c) => ENTITIES[c]!);

/** All of the parts are one object, which stands on the bed at the origin. */
export async function write3mf(name: string, parts: PrintedPart[]): Promise<Blob> {
  const solids = parts.map(place);
  const lowest = [0, 1, 2].map((k) => solids.reduce((least, { points }) => points.reduce((a, p) => Math.min(a, p[k]!), least), Infinity));
  const objects = solids.map(({ points, triangles }, i) => {
    const vertices = points.map((p) => {
      const [x, y, z] = p.map((c, k) => Number((c - lowest[k]!).toFixed(5)));
      return `<vertex x="${x}" y="${y}" z="${z}"/>`;
    });
    const faces = triangles.map(([a, b, c]) => `<triangle v1="${a}" v2="${b}" v3="${c}"/>`);
    return `<object id="${i + 1}" type="model" name="${escape(parts[i]!.name)}"><mesh><vertices>${vertices.join("")}</vertices><triangles>${faces.join("")}</triangles></mesh></object>`;
  });
  if (parts.length > 1) {
    const components = parts.map((_, i) => `<component objectid="${i + 1}"/>`);
    objects.push(`<object id="${parts.length + 1}" type="model" name="${escape(name)}"><components>${components.join("")}</components></object>`);
  }
  const model = [
    `<?xml version="1.0" encoding="UTF-8"?>`,
    `<model unit="millimeter" xml:lang="en-US" xmlns="http://schemas.microsoft.com/3dmanufacturing/core/2015/02">`,
    `<metadata name="Title">${escape(name)}</metadata><metadata name="Application">Zubax Gerasim</metadata>`,
    `<resources>`,
    ...objects,
    `</resources><build><item objectid="${objects.length}"/></build></model>`,
  ].join("\n");
  const encode = (text: string) => new TextEncoder().encode(text);
  const files = Object.entries({ "[Content_Types].xml": TYPES, "_rels/.rels": RELATIONS, "3D/3dmodel.model": model });
  return zip(files.map(([path, text]) => [path, encode(text)]), "model/3mf");
}

/** The faces are meshed separately, but they have to share their vertices, otherwise the solid would not be closed. */
function place({ mesh, matrix: m }: PrintedPart): { points: number[][]; triangles: number[][] } {
  const { positions: p, indices } = mesh;
  const ids = weld(mesh);
  const points: number[][] = [];
  const known = new Map<number, number>();
  const indexOf = (vertex: number): number => {
    const i = ids[vertex]! * 3;
    let index = known.get(i);
    if (index === undefined) {
      known.set(i, (index = points.length));
      points.push([0, 1, 2].map((k) => m[k]! * p[i]! + m[k + 4]! * p[i + 1]! + m[k + 8]! * p[i + 2]! + m[k + 12]!));
    }
    return index;
  };
  const [a, b, c] = [[m[0]!, m[1]!, m[2]!], [m[4]!, m[5]!, m[6]!], [m[8]!, m[9]!, m[10]!]] as const;
  const isMirrored =
    a[0]! * (b[1]! * c[2]! - b[2]! * c[1]!) - a[1]! * (b[0]! * c[2]! - b[2]! * c[0]!) + a[2]! * (b[0]! * c[1]! - b[1]! * c[0]!) < 0;
  const triangles: number[][] = [];
  for (let i = 0; i < indices.length; i += 3) {
    const triangle = [indices[i]!, indices[i + 1]!, indices[i + 2]!].map(indexOf);
    // Some of them have no area.
    if (new Set(triangle).size === 3) triangles.push(isMirrored ? triangle.reverse() : triangle);
  }
  return { points, triangles };
}
