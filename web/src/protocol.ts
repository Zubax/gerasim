// Messages exchanged between the main thread and the workers.

import type { ItemMesh, Vec3 } from "./model.ts";
import type { MateState, Scene } from "./scene.ts";

/** How to divide an imported file into bodies. */
export type Split = "whole" | "components" | "solids";

/** Triangles ready for rendering, in the coordinates of the model. */
export interface RenderMesh {
  positions: Float32Array;
  /** Four normalized components per vertex, the last one is unused. */
  normals: Int8Array;
  /** Linear color; four normalized components per vertex. */
  colors: Uint16Array;
  indices: Uint32Array;
  /** Pairs of vertices. */
  edges: Uint32Array;
  /** Which part everything belongs to, see `rangesOf`. */
  ranges: Uint32Array;
  transparent: boolean;
  /** It is visible from both sides. */
  surface: boolean;
}

export interface PartRef {
  item: number;
  /** It is a surface model, so it is not necessarily closed. */
  surface: boolean;
  /** Column-major matrix from the item to the model. */
  matrix: number[];
}

/** An assembly, a component, or a solid. */
export interface TreeNode {
  name: string;
  parent: number | null;
  /** Index of the part if there is nothing to divide. */
  part: number | null;
  /** This is one of the solids of the parent rather than its component. */
  own: boolean;
}

/** The contents of an imported file. */
export interface SourceData {
  name: string;
  items: Map<number, ItemMesh>;
  parts: PartRef[];
  /** The first one is the root, and the parents precede their children. */
  tree: TreeNode[];
  /** The chord deviation that has been used. */
  tolerance: number;
  /** Thickness of the layers that are displayed but do not collide. */
  detailThickness: number;
}

export interface BodyPlan {
  /** Indices of the parts. */
  parts: number[];
  render: RenderMesh[];
}

/** Bounding box in the coordinates of the model. */
export interface Extent {
  lo: Vec3;
  hi: Vec3;
}

export interface Summary {
  components: number;
  solids: number;
  /** Number of faces that collide. */
  faces: number;
  /** Millimeters in a unit of the file if it does not tell what they are. */
  scale: number | undefined;
  /** There is nothing to divide. */
  single: boolean;
  tolerance: number;
  detailThickness: number;
  /** Number of solids that the file lists once more beside the machine that they belong to. */
  copies: number;
  size: Vec3;
}

export type Format = "step" | "stl" | "3mf";

export type ImportRequest =
  | { type: "open"; file: File; format: Format }
  /** It may take a while to download. */
  | { type: "kernel"; module: WebAssembly.Module }
  /** The tessellation may start. */
  | { type: "start" }
  /** Somebody else needs the processor more. */
  | { type: "yield" }
  /** Changes which items collide; a new summary follows. */
  | { type: "classify"; detailThickness: number }
  /** Changes the number of millimeters in a unit of a file that has no units; a new summary follows. */
  | { type: "scale"; scale: number }
  /** Changes whether what is listed twice is imported twice; a new summary follows. */
  | { type: "copies"; included: boolean }
  | { type: "build"; split: Split; tolerance: number; detailThickness: number };

export type ImportEvent =
  | { type: "summary"; summary: Summary }
  | { type: "progress"; done: number; total: number; details: boolean }
  | {
      type: "bodies";
      source: SourceData;
      bodies: BodyPlan[];
      extent: Extent;
      /** Number of items that could not be processed. */
      failed: number;
      /** Number of items that lack some of their faces, so their mass and collisions may be wrong. */
      incomplete: number;
      /** Number of shapes that were supposed to be subtracted from the others. */
      negative: number;
      /** Number of items that do not enclose any volume although they are supposed to. */
      open: number;
      /** The end of the file is missing. */
      isTruncated: boolean;
    }
  /** The layers that do not collide; they belong to the parts that they are on. */
  | { type: "details"; render: RenderMesh[] }
  | { type: "done" }
  | { type: "error"; message: string };

export interface MassSpec {
  /** Grams if `total`, otherwise kg/m^3. */
  value: number;
  total: boolean;
}

export interface NewBody {
  parts: PartRef[];
  mass: MassSpec;
}

export interface BodyInfo {
  id: number;
  /** Position of the origin of the model in the frame of the body. */
  origin: Vec3;
  /** Of every part, mm³. */
  volumes: Float64Array;
  /** g */
  mass: number;
}

/** What the solids are made from. */
export type SolidData = Pick<SourceData, "items" | "parts" | "tolerance">;

/** Some parts of a file that belong to one body. */
export interface PieceSpec {
  /** Index of the file. */
  source: number;
  parts: number[];
  /** Column-major matrix from the model of the file to that of the body. */
  place: number[];
  /** kg/m³ */
  density: number;
}

/** An end of a mate that goes to one of the new bodies. */
export type MovedEnd = [mate: number, end: number, group: number, from: number];

/** State of the world that changes with time. */
export interface Snapshot {
  /** See `World.state`. */
  bodies: Map<number, number[]>;
  /** States of the mates; the bodies are given by their identifiers. */
  mates: Map<number, MateState>;
  contacts: Float32Array;
}

export interface PickHit {
  body: number;
  part: number;
  triangle: number;
  /** In the frame of the body. */
  point: Vec3;
  distance: number;
  /** The part is cut there; the triangle is behind this point. */
  onCut: boolean;
}

/** The mates that the user makes out of two faces. */
export type FaceMateKind = "coaxial" | "coplanar" | "parallel";
/** The others can only be added where the bodies are. */
export type MateKind = FaceMateKind | "ball" | "gear" | "belt" | "rack" | "path";

/** A point and a direction in the frame of the body. */
export interface FeatureSpec {
  body: number;
  point: Vec3;
  direction: Vec3;
  /** This is a face, and the direction is its outward normal. Otherwise, the sign does not matter. */
  facing: boolean;
}

export interface MateSpec {
  kind: FaceMateKind;
  a: FeatureSpec;
  b: FeatureSpec;
}

/** A value, and the displacement and the rotation vector (rad) that it stands for. */
export type PathRow = [value: number, x: number, y: number, z: number, rx: number, ry: number, rz: number];

/**
 * How the second body can move relative to the first one: along one to three paths, one after the other. The values are
 * ascending, but it does not matter how they are distributed, and what is between two rows is a screw of less than half a turn.
 * The ends are stops. The present pose has the value zero and no displacement. If there are walls along a curve, it should have
 * so many rows that this and the walls do not differ by more than 0.05 mm.
 */
export interface PathSpec {
  kind: "path";
  bodies: [number, number];
  /** Column-major matrix from the coordinates of the paths to the frame of the first body. */
  place: number[];
  paths: PathRow[][];
}

/** A mate that holds already. */
export interface PlacedSpec {
  kind: Exclude<MateKind, "path">;
  a: FeatureSpec;
  b: FeatureSpec;
  /**
   * Of gears, belts, and racks: how many times faster than the first body the second one turns, each about its own axis, or
   * how far the rack moves along its axis per radian, mm.
   */
  ratio?: number;
}

/** Functions provided by the physics worker. */
export interface PhysicsApi {
  /** Creates the bodies of one file, keeping their relative positions, above the given point. */
  addBodies(
    items: Map<number, ItemMesh>,
    bodies: NewBody[],
    extent: Extent,
    tolerance: number,
    at: [number, number],
  ): (BodyInfo | null)[];
  removeBody(id: number): void;
  /**
   * Replaces bodies with others that are made of the same pieces, which stay where they are and keep moving; `from` is the
   * body that a piece is from. The ends of the mates are given along with the group that they go to; the others are removed.
   * The masks are the same as in `setMasks`.
   */
  regroup(
    sources: SolidData[],
    groups: { pieces: (PieceSpec & { from: number })[]; fixed: boolean }[],
    mates: MovedEnd[],
    masks: Uint32Array[],
  ): { id: number; origin: Vec3; places: number[][]; volumes: Float64Array }[];
  /** Divides some parts of a body into groups that touch each other, and finds the other parts that are the closest to each. */
  closestParts(id: number, parts: number[]): { parts: number[]; closest: number[] }[];
  snapshot(): Snapshot;
  /**
   * Puts everything that was saved in place of the given bodies and of all the mates; returns the identifiers. If it
   * fails, nothing changes.
   */
  restore(scene: Pick<Scene, "sources" | "bodies" | "mates" | "contacts">, replaced: number[]): {
    /** The volumes are those of the parts. */
    bodies: { id: number; origin: Vec3; volumes: Float64Array }[];
    mates: number[];
  };
  setFixed(id: number, fixed: boolean): void;
  /** Of every part of the bodies, kg/m³. This is done at once, such that whatever is balanced stays so. */
  setDensities(densities: [id: number, densities: number[]][]): void;
  /** What is transparent to the rays, for every part of the body: `HIDDEN`, or one bit for every cut of this part and perhaps `OPEN`. */
  setMasks(id: number, masks: Uint32Array): void;
  /** The normals and the offsets of the planes; what is left is on the positive side. */
  setCuts(planes: Float64Array): void;
  raycast(origin: Vec3, direction: Vec3): PickHit | null;
  /** The same for several rays at once. */
  probe(rays: [Vec3, Vec3][]): (PickHit | null)[];
  /** Takes the body that the ray hits by that point at once, before it moves. Tells whether it can be held. */
  pickUp(origin: Vec3, direction: Vec3): (PickHit & { held: boolean }) | null;
  moveGrab(target: Vec3): void;
  /** Turning takes a firm grip. */
  turnGrab(rotation: Vec3): void;
  /** Whether the held body is gripped firmly or hangs freely on the held point. */
  grip(firm: boolean): void;
  release(): void;
  addMate(mate: MateSpec): number;
  /** Adds mates at once without moving anything; the results are their identifiers, or what is wrong with them. */
  addMatesInPlace(mates: (PlacedSpec | PathSpec)[]): (number | string)[];
  flipMate(id: number): void;
  /** Sets the distance between the faces of a coplanar mate. */
  setMateDistance(id: number, distance: number): void;
  removeMate(id: number): void;
  setPaused(paused: boolean): void;
  setShowContacts(show: boolean): void;
}

/** The simulation core and its memory, which are shared between the threads. */
export interface PhysicsModule {
  module: WebAssembly.Module;
  memory: WebAssembly.Memory;
}

export interface PhysicsStats {
  /** Simulated time over the real time; 1 means real-time. */
  speed: number;
  /** Mean duration of a step, ms, and the time that it represents. */
  stepTime: number;
  stepBudget: number;
  contacts: number;
  idle: boolean;
  /** Mates that contradict something. */
  conflicts: number[];
}

export const HIDDEN = 2 ** 31;
/** The inside of the part is visible too. */
export const OPEN = 2 ** 30;
export const MAX_CUTS = 8;

/** Limit on the number of bodies ever created, because the identifiers are not reused. */
export const MAX_BODIES = 65536;
/** Position and rotation. */
export const POSE_SIZE = 7;

/** Layout of the shared memory: a sequence counter followed by the poses. */
export function sharedPoses(buffer: SharedArrayBuffer) {
  return { sequence: new Int32Array(buffer, 0, 1), poses: new Float32Array(buffer, 16) };
}

export const SHARED_SIZE = 16 + MAX_BODIES * POSE_SIZE * 4;
