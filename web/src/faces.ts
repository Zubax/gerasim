// Faces of the parts under the cursor.

import { Matrix4, type Plane, Vector3 } from "three/webgpu";
import { type Piece, type Source, cutsOf, physics, pieceAt, stateChanged, toBody, viewer } from "./app.ts";
import { surfaceOf } from "./features.ts";
import { type Surface, type Vec3, faceOfTriangle } from "./model.ts";
import type { Ray } from "./navigation.ts";
import type { PickHit } from "./protocol.ts";

/** Everything is in the coordinates of the file. */
export interface FacePick {
  piece: Piece;
  part: number;
  face: number;
  surface: Surface["kind"];
  /** A point of the plane or the axis, and the normal or the direction. */
  point: Vec3;
  direction: Vec3;
  /** Where the ray has hit it. */
  at: Vec3;
  /** How far above the face its mark has to be, see `showFace`. */
  lift: number;
}

export function cast({ origin, direction }: Ray): Promise<PickHit | null> {
  return physics.call.raycast(origin.toArray(), direction.toArray());
}

function placeFaceExactly(source: Source, part: number, face: number) {
  const { item, matrix } = source.parts[part]!;
  const surface = surfaceOf(source.items.get(item)!, face);
  const place = new Matrix4().fromArray(matrix);
  const position = new Vector3(...surface.point).applyMatrix4(place);
  return { kind: surface.kind, position, normal: new Vector3(...surface.direction).transformDirection(place) };
}

/** A point of the plane or the axis, and the normal or the direction, in the coordinates of the file. */
export function placeFace(source: Source, part: number, face: number): { point: Vec3; direction: Vec3 } {
  const { position, normal } = placeFaceExactly(source, part, face);
  return { point: position.toArray(), direction: normal.toArray() };
}

export async function pickFace(ray: Ray): Promise<FacePick | null> {
  const hit = await cast(ray);
  const found = hit && pieceAt(hit);
  if (!found || hit.onCut) return null;
  const { piece, part } = found;
  const { source } = piece;
  const ref = source.parts[part]!;
  const face = faceOfTriangle(source.items.get(ref.item)!, hit.triangle);
  const { kind, position, normal } = placeFaceExactly(source, part, face);
  const at = new Vector3(...hit.point).applyMatrix4(toBody(piece).invert());
  // The mark is above the thin layers that may cover the face.
  let lift = source.detailThickness;
  if (kind === "axis") {
    // It must not get to the axis of a hole.
    const radius = at.clone().sub(position).cross(normal).length();
    lift = Math.min(lift, radius / 4);
  }
  if (kind === "plane" && ref.surface) {
    // A surface has two sides at some distance from it, or it may be inside out; take the side that is visible.
    const offset = at.clone().sub(position).dot(normal);
    position.addScaledVector(normal, offset);
    const [from, to] = [position, position.clone().add(normal)].map((p) => viewer.toWorld(piece.id, p.toArray()));
    if (to!.sub(from!).dot(ray.direction) > 0) {
      normal.negate();
      lift = -lift;
    }
  }
  const [point, direction] = [position.toArray(), normal.toArray()];
  return { piece, part, face, surface: kind, point, direction, at: at.toArray(), lift };
}

/** The highlighted faces, which are cut together with the parts. */
const marks = new Set<Mark>();

interface Mark {
  source: Source;
  part: number;
  planes: Plane[];
}

function updatePlanes({ source, part, planes }: Mark): void {
  planes.splice(0, planes.length, ...cutsOf(source, part).planes);
}

stateChanged.connect(() => marks.forEach(updatePlanes));

/** Highlights a face or the entire part, perhaps `through` everything that is in front of it; the result removes the mark. */
export function showFace(piece: Piece, part: number, face: number | undefined, color: number, { lift = 0, through = false } = {}): () => void {
  const { source, id } = piece;
  const ref = source.parts[part]!;
  const matrix = new Matrix4().fromArray(ref.matrix);
  // The items may be scaled.
  lift /= Math.cbrt(Math.abs(matrix.determinant()));
  const planes: Plane[] = [];
  const mark = { source, part, planes };
  const remove = viewer.makeFaceOverlay(id, source.items.get(ref.item)!, face, matrix, lift, color, planes, through);
  marks.add(mark);
  updatePlanes(mark);
  return () => {
    marks.delete(mark);
    remove();
  };
}
