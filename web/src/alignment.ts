// Aligns the plane of a cut that is being moved with the given axes and with the flat faces of the parts.

import { Matrix3, Matrix4, type Object3D, Quaternion, Vector3 } from "three/webgpu";
import { type PartSet, opacityAt, viewer } from "./app.ts";
import { surfaceOf } from "./features.ts";
import { type ItemMesh, type Vec3, areaOf } from "./model.ts";
import { sourceMatrix } from "./snapping.ts";

/** Directions closer than this are the same as those of the axes, rad, and of the faces. */
const NEAR_AXIS = 0.09;
const NEAR_FACE = 0.045;
/** How far from the plane of a face it sticks to that, pixels. */
const REACH = 8;
/** Faces that are smaller than the largest one by this factor do not matter for the direction and for the position. */
const MIN_AREA = [0.1, 1e-3] as const;
const MAX_FACES = 3000;

const Z = new Vector3(0, 0, 1);

/** A flat face in the world. */
interface Face {
  normal: Vector3;
  point: Vector3;
  area: number;
}

const known = new WeakMap<ItemMesh, { normal: Vec3; point: Vec3; area: number }[]>();

function facesOf(mesh: ItemMesh) {
  let faces = known.get(mesh);
  if (!faces) {
    faces = Array.from({ length: mesh.faceStarts.length - 1 }, (_, f) => f).flatMap((f) => {
      const { kind, point, direction } = surfaceOf(mesh, f);
      return kind === "plane" ? [{ normal: direction, point, area: areaOf(mesh, f) }] : [];
    });
    known.set(mesh, faces);
  }
  return faces;
}

/** The visible faces of the given parts that a plane can be aligned with, the largest first. */
export function findFaces(parts: PartSet): Face[] {
  const faces = [...parts].flatMap(([source, set]) =>
    [...set].flatMap((part) => {
      const [piece, { item, matrix }] = [source.owners[part], source.parts[part]!];
      const mesh = source.items.get(item);
      if (!piece || !mesh || !opacityAt(source, part)) return [];
      const place = sourceMatrix(piece).multiply(new Matrix4().fromArray(matrix));
      const turn = new Matrix3().getNormalMatrix(place);
      const scale = Math.cbrt(Math.abs(place.determinant())) ** 2;
      return facesOf(mesh).map(({ normal, point, area }) => ({
        normal: new Vector3(...normal).applyMatrix3(turn).normalize(),
        point: new Vector3(...point).applyMatrix4(place),
        area: area * scale,
      }));
    }),
  );
  faces.sort((a, b) => b.area - a.area);
  const least = MIN_AREA[1] * (faces[0]?.area ?? 0);
  return faces.filter((f) => f.area >= least).slice(0, MAX_FACES);
}

/** Turns the handle, whose Z axis is the normal of the plane, if it is almost aligned with something. */
export function alignDirection({ quaternion }: Object3D, axes: readonly Vector3[], faces: Face[]): void {
  const normal = Z.clone().applyQuaternion(quaternion);
  const least = MIN_AREA[0] * (faces[0]?.area ?? 0);
  const bothWays = (list: readonly Vector3[]) => list.flatMap((d) => [d, d.clone().negate()]);
  const large = bothWays(faces.filter((f) => f.area >= least).map((f) => f.normal));
  // The axes are more important.
  for (const [directions, limit] of [[bothWays(axes), NEAR_AXIS], [large, NEAR_FACE]] as const) {
    const angles = directions.map((d) => d.angleTo(normal));
    const best = angles.reduce((k, angle, i) => (angle < angles[k]! ? i : k), 0);
    if (!(angles[best]! < limit)) continue;
    quaternion.premultiply(new Quaternion().setFromUnitVectors(normal, directions[best]!)).normalize();
    return;
  }
}

/** Moves the handle along its normal if there is a parallel face nearby. */
export function alignPosition({ position, quaternion }: Object3D, faces: Face[]): void {
  const normal = Z.clone().applyQuaternion(quaternion);
  let best = REACH * viewer.pixelSize(position);
  let shift = 0;
  for (const face of faces) {
    if (Math.abs(face.normal.dot(normal)) < 1 - 1e-6) continue;
    const offset = normal.dot(face.point) - normal.dot(position);
    if (Math.abs(offset) < best) [best, shift] = [Math.abs(offset), offset];
  }
  position.addScaledVector(normal, shift);
}
