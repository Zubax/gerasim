// Saved scenes. A file contains everything that is needed to continue, including the meshes, so the original
// STEP files are not needed and nothing has to be tessellated again.
//
// This is a gzip stream with the length of the header (32 bits, little endian), the header, which is a JSON
// where the typed arrays are replaced with references, and the contents of the arrays.

import type { SavedCuts } from "./cuts.ts";
import type { SavedMeasurements } from "./measuring.ts";
import type { ItemMesh } from "./model.ts";
import type { View } from "./navigation.ts";
import type { MateKind, PieceSpec, RenderMesh, SourceData } from "./protocol.ts";

export const EXTENSION = ".gerasim";
/** To be incremented with every change of the format. */
const VERSION = 8;
/** The oldest version that can still be opened; what is missing in it is optional. */
const OLDEST = 6;

export interface Scene {
  sources: SavedSource[];
  bodies: SavedBody[];
  mates: SavedMate[];
  /** See `World.contact_history`; the bodies are identified by their indices. */
  contacts: Float32Array;
  cuts: SavedCuts;
  measurements: SavedMeasurements;
  view: View;
  paused: boolean;
  showEdges: boolean;
  showGrid: boolean;
}

/** An imported file. */
export interface SavedSource extends Omit<SourceData, "items"> {
  items: [number, ItemMesh][];
  /** Of every part. */
  opacity: number[];
  hidden: boolean[];
}

export interface SavedPiece extends PieceSpec {
  /** See `Piece`; they are missing in older files. */
  node?: number;
  isGuest?: boolean;
  render: { mesh: RenderMesh; detail: boolean }[];
}

/**
 * How a body has been made of several ones: how many of its pieces, which are in the same order, come from each of them,
 * whether it was fixed, and how it had been made itself. There may be other pieces after these.
 */
export type Glue = { pieces: number; fixed: boolean; glue: Glue | null }[];

export interface SavedBody {
  pieces: SavedPiece[];
  glue: Glue | null;
  fixed: boolean;
  /** Position and motion, see `World.state`. */
  state: number[];
  /** If it exists already; this is not saved. */
  id?: number;
}

/** State of a mate in the simulation; it has other fields, which are of no interest here. */
export interface MateState {
  kind: MateKind;
  /** Indices of the bodies. */
  bodies: [number, number];
  /** What was in the way when the mate gave up; indices of the bodies too. */
  obstacles: number[];
  distance: number;
}

export interface SavedEnd {
  source: number;
  part: number;
  face?: number | undefined;
}

export interface SavedMate extends MateState {
  /** What is mated; the files are given by their indices. */
  ends: [SavedEnd, SavedEnd];
  /** It is marked as conflicting. */
  conflict: boolean;
}

const ARRAYS = { Float32Array, Uint32Array, Uint16Array, Int8Array };
type ArrayName = keyof typeof ARRAYS;
type Reference = { $array: [ArrayName, number, number] };

export async function encode(scene: Scene): Promise<Blob> {
  const chunks: Uint8Array<ArrayBuffer>[] = [];
  let size = 0;
  const replace = (_: string, value: unknown) => {
    const name = value instanceof Object ? (value.constructor.name as ArrayName) : null;
    if (!name || !(name in ARRAYS)) return value;
    const array = value as Float32Array<ArrayBuffer>;
    const reference: Reference = { $array: [name, size, array.length] };
    chunks.push(new Uint8Array(array.buffer, array.byteOffset, array.byteLength));
    size += array.byteLength;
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
    throw new Error("not a valid scene");
  }
  const length = new Uint32Array(data.slice(0, 4))[0]!;
  const start = 4 + length;
  if (!(start <= data.byteLength)) throw new Error("not a valid scene");
  const restore = (_: string, value: unknown) => {
    if (!(value instanceof Object && "$array" in value)) return value;
    const [name, offset, count] = (value as Reference).$array;
    const type = ARRAYS[name];
    return new type(data.slice(start + offset, start + offset + count * type.BYTES_PER_ELEMENT));
  };
  const { format, version, scene } = JSON.parse(new TextDecoder().decode(new Uint8Array(data, 4, length)), restore);
  if (format !== "gerasim") throw new Error("not a valid scene");
  if (version < OLDEST || version > VERSION) throw new Error("saved by an incompatible version");
  return scene;
}
