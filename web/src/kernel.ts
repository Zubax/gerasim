// Tessellation of small STEP files made by the simulation core.

import type { OcctKernel, ShapeHandle } from "occt-wasm";
import type { ItemInfo, ItemMesh } from "./model.ts";

export interface MeshOptions {
  linearDeflection: number;
  angularDeflection: number;
}

/**
 * Tessellates the items of one chunk. An item that could not be processed yields `null`.
 * `extract` makes a STEP file for a subset of the items.
 */
export async function tessellate(
  kernel: OcctKernel,
  step: Uint8Array,
  items: Pick<ItemInfo, "solid" | "shapes" | "probe">[],
  options: MeshOptions,
  extract: (index: number) => Promise<Uint8Array>,
): Promise<(ItemMesh | null)[]> {
  let shapes: ShapeHandle[] = [];
  try {
    shapes = load(kernel, step, items[0]!.solid);
  } catch (error) {
    failIfExhausted(error); // The rest is handled below.
  }
  const expected = items.reduce((sum, i) => sum + i.shapes, 0);
  let next = 0;
  const result: (ItemMesh | null)[] = [];
  for (const [index, item] of items.entries()) {
    // The kernel returns the shapes in the order of the file, but it may drop or split invalid ones.
    let mesh: ItemMesh | null = null;
    if (shapes.length === expected) {
      mesh = meshItem(kernel, shapes.slice(next, next + item.shapes), options);
      next += item.shapes;
    }
    if (!mesh || !matches(mesh, item)) {
      try {
        const step = await extract(index);
        mesh = meshItem(kernel, load(kernel, step, item.solid), options) ?? mesh;
      } catch (error) {
        failIfExhausted(error); // Otherwise keep what we have.
      }
    }
    result.push(mesh);
  }
  kernel.releaseAll();
  return result;
}

/** Nothing works after that. */
function failIfExhausted(error: unknown): void {
  const code = "OUT_OF_MEMORY";
  if ((error as { code?: string }).code !== code) return;
  throw Object.assign(new Error("not enough memory, try a larger tolerance"), { code });
}

function load(kernel: OcctKernel, step: Uint8Array, solid: boolean): ShapeHandle[] {
  const shape = kernel.importStep(new TextDecoder("latin1").decode(step));
  return kernel.getSubShapes(shape, solid ? "solid" : "shell");
}

/** Whether this is the mesh of the item: every vertex of a solid is a vertex of its mesh too. */
function matches({ positions }: ItemMesh, { probe }: Pick<ItemInfo, "probe">): boolean {
  if (!probe) return true;
  for (let i = 0; i < positions.length; i += 3) {
    const d = Math.hypot(positions[i]! - probe[0], positions[i + 1]! - probe[1], positions[i + 2]! - probe[2]);
    if (d < 1e-3 + 1e-6 * Math.hypot(...probe)) return true;
  }
  return false;
}

function meshItem(kernel: OcctKernel, shapes: ShapeHandle[], options: MeshOptions): ItemMesh | null {
  const positions: Float32Array[] = [];
  const normals: Float32Array[] = [];
  const indices: Uint32Array[] = [];
  const starts: number[] = [];
  const ids: number[] = [];
  let [vertices, triangles, faces] = [0, 0, 0];
  for (const shape of shapes) {
    let mesh;
    try {
      mesh = kernel.meshShape(shape, options);
    } catch (error) {
      failIfExhausted(error);
      return null;
    }
    // The groups are given in terms of indices despite what the documentation says.
    const groups = mesh.faceGroups ?? new Int32Array([0, mesh.indices.length, 0]);
    for (let g = 0; g < groups.length / 3; g++) {
      starts.push(triangles + groups[g * 3]! / 3);
      ids.push(faces + (mesh.faceGroupsIndexed?.[g] ?? g));
    }
    positions.push(mesh.positions);
    normals.push(mesh.normals);
    indices.push(vertices === 0 ? mesh.indices : mesh.indices.map((i) => i + vertices));
    vertices += mesh.positions.length / 3;
    triangles += mesh.triangleCount;
    faces += kernel.getSubShapes(shape, "face").length;
  }
  if (triangles === 0) return null;
  starts.push(triangles);
  return {
    positions: concat(Float32Array, positions),
    normals: concat(Float32Array, normals),
    indices: concat(Uint32Array, indices),
    faceStarts: new Uint32Array(starts),
    faceIds: new Uint32Array(ids),
  };
}

function concat<T extends Float32Array | Uint32Array>(type: new (n: number) => T, parts: T[]): T {
  if (parts.length === 1) return parts[0]!;
  const out = new type(parts.reduce((n, p) => n + p.length, 0));
  let at = 0;
  for (const p of parts) {
    out.set(p, at);
    at += p.length;
  }
  return out;
}
