// Faces of the parts under the cursor.

import { Matrix4, type Plane, Vector3 } from "three/webgpu";
import { type Body, type Source, bodies, cutsOf, physics, stateChanged, viewer } from "./app.ts";
import { surfaceOf } from "./features.ts";
import { type Surface, type Vec3, faceOfTriangle } from "./model.ts";
import type { Ray } from "./navigation.ts";
import type { PickHit } from "./protocol.ts";

export interface FacePick {
  body: Body;
  part: number;
  face: number;
  surface: Surface["kind"];
  /** In the frame of the body: a point of the plane or the axis, and the normal or the direction. */
  point: Vec3;
  direction: Vec3;
  hit: PickHit;
  /** How far above the face its mark has to be, see `showFace`. */
  lift: number;
}

export function cast({ origin, direction }: Ray): Promise<PickHit | null> {
  return physics.call.raycast(origin.toArray(), direction.toArray());
}

export async function pickFace(ray: Ray): Promise<FacePick | null> {
  const hit = await cast(ray);
  const body = hit && bodies.get(hit.body);
  if (!body || hit.onCut) return null;
  const { source, origin } = body;
  const part = body.parts[hit.part]!;
  const ref = source.parts[part]!;
  const mesh = source.items.get(ref.item)!;
  const face = faceOfTriangle(mesh, hit.triangle);
  const surface = surfaceOf(mesh, face);
  const matrix = new Matrix4().makeTranslation(...origin).multiply(new Matrix4().fromArray(ref.matrix));
  const position = new Vector3(...surface.point).applyMatrix4(matrix);
  const normal = new Vector3(...surface.direction).transformDirection(matrix);
  // The mark is above the thin layers that may cover the face.
  let lift = source.detailThickness;
  if (surface.kind === "axis") {
    // It must not get to the axis of a hole.
    const radius = new Vector3(...hit.point).sub(position).cross(normal).length();
    lift = Math.min(lift, radius / 4);
  }
  if (surface.kind === "plane" && ref.surface) {
    // A surface has two sides at some distance from it, or it may be inside out; take the side that is visible.
    const offset = new Vector3(...hit.point).sub(position).dot(normal);
    position.addScaledVector(normal, offset);
    const [from, to] = [position, position.clone().add(normal)].map((p) => viewer.toWorld(body.id, p.toArray()));
    if (to!.sub(from!).dot(ray.direction) > 0) {
      normal.negate();
      lift = -lift;
    }
  }
  const [point, direction] = [position.toArray(), normal.toArray()];
  return { body, part, face, surface: surface.kind, point, direction, hit, lift };
}

/** The highlighted faces, which are cut together with the parts. */
const marks = new Set<Mark>();

interface Mark {
  source: Source;
  part: number;
  planes: Plane[];
}

function updatePlanes({ source, part, planes }: Mark): void {
  planes.splice(0, planes.length, ...cutsOf(source, part).planes.map((c) => c.plane));
}

stateChanged.connect(() => marks.forEach(updatePlanes));

/** Highlights a face; the result removes the mark. */
export function showFace(body: Body, part: number, face: number, color: number, lift = 0): () => void {
  const { source, id, origin } = body;
  const ref = source.parts[part]!;
  const matrix = new Matrix4().makeTranslation(...origin).multiply(new Matrix4().fromArray(ref.matrix));
  // The items may be scaled.
  lift /= Math.cbrt(Math.abs(matrix.determinant()));
  const planes: Plane[] = [];
  const mark = { source, part, planes };
  const remove = viewer.makeFaceOverlay(id, source.items.get(ref.item)!, face, matrix, lift, color, planes);
  marks.add(mark);
  updatePlanes(mark);
  return () => {
    marks.delete(mark);
    remove();
  };
}
