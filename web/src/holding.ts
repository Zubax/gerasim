// The part that is held by the mouse.

import { Vector3 } from "three/webgpu";
import { type Body, bodies, bodyDisturbed, isVisible, itemAt, itemsOf, nameOf, physics, pieceAt, select, setHeld, viewer } from "./app.ts";
import { checkpoint } from "./history.ts";
import { prompt, toast } from "./ui.ts";

type Axis = "up" | "right" | "view";

/** The held part and the target position of the point it is held by. */
let held: { body: Body; target: Vector3; firm: boolean } | null = null;
/** A part is being picked up; the replies of the simulation may take a while. */
let picking: {
  cancelled: boolean;
  /** Where the pointer has moved in the meantime. */
  pointer: [number, number] | null;
} | null = null;

export const isHolding = () => held !== null;
/** Something is held or is being picked up. */
export const isBusy = () => held !== null || picking !== null;

export async function pickUp(x: number, y: number): Promise<void> {
  if (picking) return;
  const attempt = { cancelled: false, pointer: null };
  picking = attempt;
  const cancel = checkpoint("world");
  try {
    const ray = viewer.navigation.ray(x, y);
    const hit = await physics.call.pickUp(ray.origin.toArray(), ray.direction.toArray());
    if (!hit) return;
    // The part may have been removed or fixed in the meantime, in which case the grab is void.
    const body = bodies.get(hit.body);
    if (attempt.cancelled || !body || !isVisible(body)) return void (hit.held && physics.call.release());
    if (!hit.held) {
      const { piece, part } = pieceAt(hit)!;
      return toast(`${nameOf(itemAt(piece.source, part))} is fixed`, "info");
    }
    if (body.fixed) return;
    held = { body, target: ray.origin.addScaledVector(ray.direction, hit.distance), firm: false };
    select(itemsOf(body));
    setHeld(body);
    prompt("Shift+click: release · Wheel: distance · QE RF ZX: turn · G: grip");
    if (picking.pointer) dragHeld(...picking.pointer);
  } finally {
    if (!held) cancel();
    picking = null;
  }
}

export function release(): void {
  if (picking) picking.cancelled = true;
  if (!held) return;
  held = null;
  void physics.call.release();
  setHeld(null);
  prompt("");
}

bodyDisturbed.connect((body) => {
  if (picking || held?.body === body) release();
});

/** Moves the held part to the given point of the window. */
export function dragHeld(x: number, y: number): void {
  if (picking) picking.pointer = [x, y];
  const target = held && viewer.navigation.acrossView(x, y, held.target);
  if (target) moveHeld(target);
}

function moveHeld(target: Vector3): void {
  if (!held) return;
  target.z = Math.max(target.z, 0);
  held.target = target;
  void physics.call.moveGrab(target.toArray());
}

/** Changes the distance from the camera. */
export function pushHeld(factor: number): void {
  if (!held) return;
  moveHeld(viewer.navigation.push(held.target, factor));
}

export function toggleGrip(): void {
  if (!held) return;
  held.firm = !held.firm;
  void physics.call.grip(held.firm);
}

export function turnHeld(axis: Axis, angle: number): void {
  if (held) held.firm = true;
  const view = viewer.camera.getWorldDirection(new Vector3());
  const right = new Vector3(1, 0, 0).applyQuaternion(viewer.camera.quaternion);
  // If it is viewed from above or from below, two of these would be the same.
  const up = Math.abs(view.z) > 0.99 ? right.clone().cross(view) : new Vector3(0, 0, 1);
  const vector = { up, right, view }[axis];
  // Exact turns are made about the nearest axis of the world, otherwise nothing would ever be aligned.
  if (Math.abs(angle) > 1) vector.copy(nearestAxes(up, right, view)[axis]);
  void physics.call.turnGrab(vector.multiplyScalar(angle).toArray());
}

/** Every direction gets an axis of its own. */
function nearestAxes(up: Vector3, right: Vector3, view: Vector3): Record<Axis, Vector3> {
  const free = new Set([0, 1, 2]);
  const take = (v: Vector3): Vector3 => {
    const k = [...free].reduce((a, b) => (Math.abs(v.getComponent(b)) > Math.abs(v.getComponent(a)) ? b : a));
    free.delete(k);
    return new Vector3().setComponent(k, Math.sign(v.getComponent(k)) || 1);
  };
  return { up: take(up), right: take(right), view: take(view) };
}
