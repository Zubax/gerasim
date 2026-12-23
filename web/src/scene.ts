// Saved scenes. A file contains everything that is needed to continue, including the meshes, so the original
// STEP files are not needed and nothing has to be tessellated again.
//
// This is a gzip stream with the length of the header (32 bits, little endian), the header, which is a JSON
// where the typed arrays are replaced with references, and the contents of the arrays.

import type { ItemMesh, Vec3 } from "./model.ts";
import type { MateKind, PartRef, RenderMesh } from "./protocol.ts";

export const EXTENSION = ".gerasim";
/** To be incremented with every change of the format; the older files are not supported. */
const VERSION = 2;

export interface Scene {
  /** Meshes are shared between the bodies that come from the same file. */
  files: { items: [number, ItemMesh][] }[];
  bodies: SavedBody[];
  mates: SavedMate[];
  /** See `World.contact_history`; the bodies are identified by their indices. */
  contacts: Float32Array;
  view: { position: Vec3; rotation: number[]; center: Vec3 };
  paused: boolean;
}

export interface SavedBody {
  file: number;
  name: string;
  parts: PartRef[];
  render: { mesh: RenderMesh; detail: boolean }[];
  tolerance: number;
  detailThickness: number;
  /** g */
  mass: number;
  fixed: boolean;
  visible: boolean;
  /** Position and motion, see `World.state`. */
  state: number[];
}

/** The rest of the fields are only known to the simulation core. */
export interface SavedMate {
  kind: MateKind;
  /** Indices of the bodies. */
  bodies: [number, number];
  distance: number;
}

const ARRAYS = { Float32Array, Uint32Array, Uint16Array, Int8Array };
type ArrayName = keyof typeof ARRAYS;
type Reference = { $array: [ArrayName, number, number] };
/** All of the arrays are aligned to this many bytes. */
const ALIGNMENT = 8;

export async function encode(scene: Scene): Promise<Blob> {
  const chunks: Uint8Array<ArrayBuffer>[] = [];
  let size = 0;
  const append = (data: Uint8Array<ArrayBuffer>) => {
    const padding = -data.length & (ALIGNMENT - 1);
    chunks.push(data, new Uint8Array(padding));
    size += data.length + padding;
  };
  const replace = (_: string, value: unknown) => {
    const name = value instanceof Object ? (value.constructor.name as ArrayName) : null;
    if (!name || !(name in ARRAYS)) return value;
    const array = value as Float32Array<ArrayBuffer>;
    const reference: Reference = { $array: [name, size, array.length] };
    append(new Uint8Array(array.buffer, array.byteOffset, array.byteLength));
    return reference;
  };
  const header = new TextEncoder().encode(JSON.stringify({ format: "gerasim", version: VERSION, scene }, replace));
  const blob = new Blob([new Uint32Array([header.length]), header, ...chunks]);
  return new Response(blob.stream().pipeThrough(new CompressionStream("gzip"))).blob();
}

export async function decode(file: Blob): Promise<Scene> {
  let data: ArrayBuffer;
  try {
    data = await new Response(file.stream().pipeThrough(new DecompressionStream("gzip"))).arrayBuffer();
  } catch {
    throw new Error("this is not a scene, or it is damaged");
  }
  const length = new Uint32Array(data.slice(0, 4))[0]!;
  const start = 4 + length;
  const restore = (_: string, value: unknown) => {
    if (!(value instanceof Object && "$array" in value)) return value;
    const [name, offset, count] = (value as Reference).$array;
    const type = ARRAYS[name];
    return new type(data.slice(start + offset, start + offset + count * type.BYTES_PER_ELEMENT));
  };
  const { format, version, scene } = JSON.parse(new TextDecoder().decode(new Uint8Array(data, 4, length)), restore);
  if (format !== "gerasim") throw new Error("this is not a scene");
  if (version !== VERSION) throw new Error("it was saved by an incompatible version of the application");
  return scene;
}
