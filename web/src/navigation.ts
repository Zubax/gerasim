// Movement of the camera with the mouse. The camera orbits a center that is set by the user and does not have to
// be in the middle of the view. The speed of everything else depends on the distance to what is under the
// cursor, so it works equally well for small parts that are far from each other.

import { Matrix4, OrthographicCamera, PerspectiveCamera, Plane, Quaternion, Vector2, Vector3 } from "three/webgpu";
import type { Vec3 } from "./model.ts";

/** Pointer displacement, pixels, that distinguishes dragging from clicking. */
const CLICK_TOLERANCE = 4;
/** Zoom per unit of wheel rotation. One notch is usually 100 to 120, which makes about 6%. */
const ZOOM_SPEED = 0.0005;
/** Some systems accelerate the wheel, which would make it hard to control. */
const MAX_WHEEL = 120;
const MIN_DISTANCE = 0.3;
const MAX_DISTANCE = 10_000;
/** The view direction must not become exactly vertical, rad. */
const POLE = 1e-3;
const UP = new Vector3(0, 0, 1);
/** Vertical field of view, degrees, and the height of the view at the unit distance. */
const FIELD = 40;
const HEIGHT = 2 * Math.tan(((FIELD / 2) * Math.PI) / 180);
/** How long it takes to turn the view, ms. */
const TURN_TIME = 250;
const NEAR = 0.1;
const FAR = 20_000;

export interface Ray {
  origin: Vector3;
  direction: Vector3;
}

/** Wheel rotation in pixels, regardless of the units that the browser uses. */
export function wheelRotation(e: WheelEvent): number {
  const unit = [1, 33, 400][e.deltaMode] ?? 1; // Pixels, lines, or pages.
  return Math.min(Math.max(e.deltaY * unit, -MAX_WHEEL), MAX_WHEEL);
}

interface Drag {
  button: number;
  start: Vector2;
  last: Vector2;
  moved: boolean;
  /** The point being dragged when panning. It is an estimate until the actual one is found. */
  point: Vector3 | null;
  /** See `Navigation.moves`; when the camera was moved by this drag, or when the drag began. */
  moves: number;
}

/** Everything that defines the view. */
export interface View {
  position: Vec3;
  rotation: number[];
  center: Vec3;
  orthographic: boolean;
  distance: number;
}

export class Navigation {
  readonly center = new Vector3();
  /** How far behind the camera there may be parts. The orthographic projection displays them as well. */
  depthBehind: () => number = () => 0;
  private readonly cameras = [new PerspectiveCamera(FIELD, 1, NEAR, FAR), new OrthographicCamera()] as const;
  private current: PerspectiveCamera | OrthographicCamera = this.cameras[0];
  private readonly outer = new OrthographicCamera();
  /** The scale of the orthographic projection is that of the perspective one at this distance, mm. */
  private distance = 1;
  /** Finds what is visible at the given point of the window; the ground is not included. */
  probe: (x: number, y: number) => Promise<Vector3 | null> = async () => null;
  /**
   * The left button has been pressed and released at the same place. `add` tells that the control key is pressed, or the
   * command key on computers made by Apple.
   */
  onClick: (x: number, y: number, add: boolean) => void = () => {};
  /** Same for the right button. */
  onMenu: (x: number, y: number) => void = () => {};
  private drag: Drag | null = null;
  /** Wheel rotation that has not been processed yet. */
  private wheel = 0;
  private zooming = false;
  /** How many times the camera has been moved. */
  moves = 0;
  private focus: { x: number; y: number; time: number; point: Vector3 } | null = null;
  /** When the view began to turn, and the rotation from where the camera is now to where it was displayed then. */
  private turning: { start: number; from: Quaternion } | null = null;

  constructor(
    private readonly canvas: HTMLElement,
    private readonly onChange: () => void,
  ) {
    for (const camera of this.cameras) camera.up.copy(UP);
    canvas.addEventListener("pointerdown", (e) => this.onDown(e));
    canvas.addEventListener("pointermove", (e) => this.onMove(e));
    canvas.addEventListener("pointerup", (e) => this.onUp(e));
    canvas.addEventListener("pointercancel", () => (this.drag = null));
    canvas.addEventListener("wheel", (e) => this.onWheel(e), { passive: false });
    // Otherwise the middle button would start scrolling.
    canvas.addEventListener("mousedown", (e) => e.button === 1 && e.preventDefault());
  }

  get camera(): PerspectiveCamera | OrthographicCamera {
    return this.current;
  }

  get orthographic(): boolean {
    return this.current === this.cameras[1];
  }

  /** The size of whatever is at the depth of the center does not change. */
  set orthographic(value: boolean) {
    if (value === this.orthographic) return;
    const { position, quaternion } = this.current;
    const depth = this.depth(this.center);
    if (value) this.distance = depth > MIN_DISTANCE ? depth : position.distanceTo(this.center);
    else position.addScaledVector(this.direction, depth - this.distance);
    this.current = this.cameras[value ? 1 : 0];
    this.current.position.copy(position);
    this.current.quaternion.copy(quaternion);
    if (this.drag) this.drag.point = null;
    this.focus = null;
    this.moved();
  }

  /**
   * A camera that sees the same from the distance that corresponds to the scale. The orthographic projection displays what
   * is behind the camera as well, but not everything can deal with that.
   */
  cameraFor(p: Vector3): PerspectiveCamera | OrthographicCamera {
    const { current, outer } = this;
    if (current instanceof PerspectiveCamera) return current;
    const { top, right, bottom, left, far, position, quaternion } = current;
    Object.assign(outer, { top, right, bottom, left, near: 0, far });
    outer.position.copy(position).addScaledVector(this.direction, this.depth(p) - this.distance);
    outer.quaternion.copy(quaternion);
    outer.updateProjectionMatrix();
    outer.updateMatrixWorld();
    return outer;
  }

  private get direction(): Vector3 {
    return this.camera.getWorldDirection(new Vector3());
  }

  /** Distance from the plane of the camera. */
  depth(p: Vector3): number {
    return p.clone().sub(this.camera.position).dot(this.direction);
  }

  /** Width divided by height. */
  get aspect(): number {
    return this.canvas.clientWidth / Math.max(this.canvas.clientHeight, 1);
  }

  /** Height of what is visible at the distance of the point, mm. */
  viewHeight(p: Vector3): number {
    return HEIGHT * (this.orthographic ? this.distance : p.distanceTo(this.camera.position));
  }

  /** Distance to the center of the view from which a box of the given size, centered there, is entirely visible. */
  distanceToFit(p: Vector3): number {
    const distance = (2 * Math.max(Math.abs(p.y), Math.abs(p.x) / this.aspect)) / HEIGHT;
    // The size does not depend on the depth if the projection is orthographic.
    return this.orthographic ? distance : p.z + distance;
  }

  private moved(): void {
    this.moves++;
    this.update();
    this.onChange();
  }

  /** Makes the matrices of the camera up to date. */
  update(): void {
    const { camera } = this;
    if (camera instanceof PerspectiveCamera) camera.aspect = this.aspect;
    else {
      const top = (HEIGHT * this.distance) / 2;
      const right = top * this.aspect;
      Object.assign(camera, { top, right, bottom: -top, left: -right, near: -FAR, far: FAR });
    }
    camera.updateProjectionMatrix();
    camera.updateMatrixWorld();
  }

  /** What is displayed has not caught up with the camera yet. */
  get isTurning(): boolean {
    return this.turning !== null && performance.now() - this.turning.start < TURN_TIME;
  }

  /** The rotation from where the camera is to where it is displayed. */
  private get lag(): Quaternion {
    if (!this.turning || !this.isTurning) return new Quaternion();
    const t = (performance.now() - this.turning.start) / TURN_TIME;
    return this.turning.from.clone().slerp(new Quaternion(), t * t * (3 - 2 * t));
  }

  /**
   * Draws a frame. If the view is turning, the camera is only on its way around the center while this is being done, so
   * everything else can rely on it being in its final position already.
   */
  display(draw: () => void): void {
    if (!this.isTurning) {
      this.turning = null;
      this.update();
      return draw();
    }
    const { lag, center } = this;
    const { position, quaternion } = this.camera;
    const [p, q] = [position.clone(), quaternion.clone()];
    position.sub(center).applyQuaternion(lag).add(center);
    quaternion.premultiply(lag);
    this.update();
    draw();
    position.copy(p);
    quaternion.copy(q);
    this.update();
    this.onChange();
  }

  /** Places the camera and the center of rotation, which gets to the middle of the view. */
  look(position: Vector3, center: Vector3): void {
    this.turning = null;
    this.camera.position.copy(position);
    this.camera.lookAt(center);
    this.retreat(center, position.distanceTo(center));
  }

  /** Same, but the camera is at the given distance and keeps its direction. */
  retreat(center: Vector3, distance: number): void {
    if (this.drag) this.drag.point = null; // It would bring the camera back.
    this.distance = distance;
    this.camera.position.copy(center).addScaledVector(this.direction, -distance);
    this.setCenter(center);
  }

  /**
   * Shows the right side, the front, or the top, or the opposite side, same as KiCad does. The center stays where it is in
   * the window. The view turns smoothly, see `display`.
   */
  align(axis: "x" | "y" | "z", opposite: boolean): void {
    // What is on the right, and what is at the top.
    const [right, up] = {
      x: [new Vector3(0, 1, 0), UP],
      // The front is on the negative side.
      y: [new Vector3(1, 0, 0), UP],
      z: [new Vector3(1, 0, 0), new Vector3(0, 1, 0)],
    }[axis] as [Vector3, Vector3];
    if (opposite) right.negate();
    const { position, quaternion } = this.camera;
    const target = new Quaternion().setFromRotationMatrix(new Matrix4().makeBasis(right, up, right.clone().cross(up)));
    // The previous turn may not be complete.
    this.turning = { from: this.lag.multiply(quaternion).multiply(target.clone().invert()), start: performance.now() };
    if (this.drag) this.drag.point = null;
    position.sub(this.center).applyQuaternion(quaternion.clone().invert()).applyQuaternion(target).add(this.center);
    quaternion.copy(target);
    this.setCenter(this.center.clone());
  }

  get state(): View {
    const { orthographic, distance } = this;
    const { position, quaternion } = this.camera;
    return { position: position.toArray(), rotation: quaternion.toArray(), center: this.center.toArray(), orthographic, distance };
  }

  set state({ position, rotation, center, orthographic, distance }: View) {
    this.turning = null;
    if (this.drag) this.drag.point = null;
    this.orthographic = orthographic;
    this.distance = distance;
    this.camera.position.fromArray(position);
    this.camera.quaternion.fromArray(rotation);
    this.setCenter(new Vector3(...center));
  }

  setCenter(point: Vector3): void {
    this.center.copy(point);
    this.focus = null; // The camera may have moved too.
    this.moved();
  }

  /** Ray through the given point of the window. */
  ray(x: number, y: number): Ray {
    const box = this.canvas.getBoundingClientRect();
    const right = ((x - box.x - box.width / 2) / box.height) * HEIGHT;
    const up = (0.5 - (y - box.y) / box.height) * HEIGHT;
    const { position, quaternion } = this.camera;
    if (!this.orthographic) {
      return { origin: position.clone(), direction: new Vector3(right, up, -1).applyQuaternion(quaternion).normalize() };
    }
    // It should not begin much farther than necessary because of the limited precision of the simulation.
    const shift = new Vector3(right * this.distance, up * this.distance, this.behind).applyQuaternion(quaternion);
    return { origin: shift.add(position), direction: this.direction };
  }

  /** How far behind the camera the rays of the orthographic projection begin. */
  get behind(): number {
    return Math.max(this.distance, this.depthBehind());
  }

  /** Moves the point farther from the camera such that it remains at the same place of the window. */
  push(p: Vector3, factor: number): Vector3 {
    // The opposite factors have to cancel each other.
    if (this.orthographic) return p.clone().addScaledVector(this.direction, this.distance * Math.log(factor));
    const { position } = this.camera;
    return p.clone().sub(position).multiplyScalar(factor).add(position);
  }

  /** How far along the ray whatever is at the distance of the center is. */
  private distanceToCenter({ origin, direction }: Ray): number {
    return this.orthographic ? this.center.clone().sub(origin).dot(direction) : origin.distanceTo(this.center);
  }

  /** Point of the ground at the given point of the window, if it is not too far away. */
  ground(x: number, y: number): Vector3 | null {
    const { origin, direction } = this.ray(x, y);
    // It is only visible from above.
    if (direction.z >= 0 || (origin.z < 1e-6 && !this.orthographic)) return null;
    const point = origin.addScaledVector(direction, -origin.z / direction.z);
    // In the orthographic projection, there is no horizon, so the ground may be visible above what is being looked at.
    const limit = this.orthographic ? 2 * HEIGHT * this.distance : MAX_DISTANCE;
    return Math.abs(this.depth(point) - (this.orthographic ? this.depth(this.center) : 0)) < limit ? point : null;
  }

  /** Intersection of the ray with the plane that passes through the point and faces the camera. */
  acrossView(x: number, y: number, through: Vector3): Vector3 | null {
    const { origin, direction } = this.ray(x, y);
    const normal = this.direction;
    const t = -new Plane().setFromNormalAndCoplanarPoint(normal, through).distanceToPoint(origin) / direction.dot(normal);
    return t > 0 || this.orthographic ? origin.addScaledVector(direction, t) : null;
  }

  /** Moves the camera horizontally, or across the view if this makes more sense; the units are fractions of the distance to the center. */
  move(right: number, forward: number): void {
    const x = new Vector3(1, 0, 0).applyQuaternion(this.camera.quaternion);
    // It would not be seen if it is along the view.
    const isFlat = this.orthographic || Math.abs(this.direction.z) > 0.99;
    const ahead = isFlat ? new Vector3(0, 1, 0).applyQuaternion(this.camera.quaternion) : UP.clone().cross(x).normalize();
    const step = ahead.multiplyScalar(forward).addScaledVector(x, right);
    step.multiplyScalar(this.orthographic ? this.distance : this.camera.position.distanceTo(this.center));
    this.camera.position.add(step);
    this.setCenter(this.center.clone().add(step));
  }

  /** What is under the cursor: a part, the ground, or just a point at the distance of the center. */
  private async locate(x: number, y: number): Promise<Vector3> {
    const { origin, direction } = this.ray(x, y);
    const ground = this.ground(x, y);
    const fallback = origin.clone().addScaledVector(direction, this.distanceToCenter({ origin, direction }));
    const candidates = [await this.probe(x, y), ground].filter((p) => p !== null);
    const along = (p: Vector3) => p.clone().sub(origin).dot(direction);
    candidates.sort((a, b) => along(a) - along(b));
    return candidates[0] ?? fallback;
  }

  /** Same without asking the simulation, which may be busy: the ground, or a point at the distance of the center. */
  private estimate({ x, y }: Vector2): Vector3 {
    const { origin, direction } = this.ray(x, y);
    const [ground, distance] = [this.ground(x, y), this.distanceToCenter({ origin, direction })];
    if (ground && ground.clone().sub(origin).dot(direction) < distance) return ground;
    return origin.addScaledVector(direction, distance);
  }

  /** Same, but nothing is returned if the camera has moved before the answer was found, so it is out of date. */
  private async locateNow(x: number, y: number): Promise<Vector3 | null> {
    const { camera } = this;
    const { position, quaternion } = camera;
    const [p, q] = [position.clone(), quaternion.clone()];
    const point = await this.locate(x, y);
    return camera === this.camera && p.equals(position) && q.equals(quaternion) ? point : null;
  }

  /** Something else is being dragged. */
  cancel(): void {
    this.drag = null;
  }

  private onDown(e: PointerEvent): void {
    if (this.drag) return;
    const at = new Vector2(e.clientX, e.clientY);
    const drag: Drag = { button: e.button, start: at, last: at.clone(), moved: false, point: null, moves: this.moves };
    this.drag = drag;
    this.canvas.setPointerCapture(e.pointerId);
    if (e.button === 0) return;
    void this.locate(at.x, at.y).then((point) => {
      // Something else may have moved the camera in the meantime. This drag may have ended already.
      if (drag.moves !== this.moves || (this.drag && this.drag !== drag)) return;
      drag.point = point;
      if (drag.moved) this.pan(drag, drag.last);
    });
  }

  private onMove(e: PointerEvent): void {
    const { drag } = this;
    if (!drag) return;
    const now = new Vector2(e.clientX, e.clientY);
    if (!drag.moved && now.distanceTo(drag.start) <= CLICK_TOLERANCE) return;
    drag.moved = true;
    if (drag.button === 0) this.orbit(now.clone().sub(drag.last));
    else this.pan(drag, now);
    drag.last = now;
  }

  private onUp(e: PointerEvent): void {
    const { drag } = this;
    // This is reported when all of the buttons are released, no matter which one was the first.
    this.drag = null;
    if (!drag || drag.moved) return;
    if (drag.button === 0) this.onClick(e.clientX, e.clientY, e.ctrlKey || e.metaKey);
    if (drag.button === 2) this.onMenu(e.clientX, e.clientY);
    if (drag.button === 1) void this.locateNow(e.clientX, e.clientY).then((p) => p && this.setCenter(p));
  }

  private orbit(shift: Vector2): void {
    const scale = (2 * Math.PI) / this.canvas.clientHeight;
    const { direction } = this;
    const right = new Vector3(1, 0, 0).applyQuaternion(this.camera.quaternion);
    const polar = direction.angleTo(UP);
    const tilt = Math.min(Math.max(polar + shift.y * scale, POLE), Math.PI - POLE) - polar;
    const turn = new Quaternion().setFromAxisAngle(UP, -shift.x * scale);
    turn.multiply(new Quaternion().setFromAxisAngle(right, -tilt));
    this.camera.position.sub(this.center).applyQuaternion(turn).add(this.center);
    this.camera.quaternion.premultiply(turn);
    // Do not let the rounding errors tilt the horizon.
    const target = this.camera.getWorldDirection(new Vector3()).add(this.camera.position);
    this.camera.quaternion.setFromRotationMatrix(new Matrix4().lookAt(this.camera.position, target, UP));
    this.focus = null;
    this.moved();
  }

  /** Keeps the dragged point under the cursor; it becomes the center of rotation. */
  private pan(drag: Drag, cursor: Vector2): void {
    const point = (drag.point ??= this.estimate(drag.last));
    const now = this.acrossView(cursor.x, cursor.y, point);
    if (!now) return;
    this.camera.position.add(point).sub(now);
    this.setCenter(point);
    drag.moves = this.moves;
  }

  private onWheel(e: WheelEvent): void {
    e.preventDefault();
    this.wheel += wheelRotation(e);
    if (!this.zooming) {
      this.zooming = true;
      void this.zoom(e.clientX, e.clientY).finally(() => (this.zooming = false));
    }
  }

  /** Moves the camera towards what is under the cursor, or away from it. */
  private async zoom(x: number, y: number): Promise<void> {
    // The point stays under the cursor, so there is no need to look for it at every step.
    let { focus } = this;
    if (!focus || focus.x !== x || focus.y !== y || performance.now() - focus.time > 400) {
      const point = await this.locateNow(x, y);
      if (!point) {
        this.wheel = 0;
        return;
      }
      focus = { x, y, time: 0, point };
    }
    this.focus = { ...focus, time: performance.now() };
    const offset = focus.point.clone().sub(this.camera.position);
    // The depth does not matter, and the point may be very far away.
    if (this.orthographic) offset.projectOnPlane(this.direction);
    const distance = this.orthographic ? this.distance : offset.length();
    if (distance < 1e-6) return void (this.wheel = 0);
    const wanted = distance * Math.exp(this.wheel * ZOOM_SPEED);
    this.wheel = 0;
    const next = Math.min(Math.max(wanted, Math.min(distance, MIN_DISTANCE)), Math.max(distance, MAX_DISTANCE));
    this.camera.position.addScaledVector(offset, (distance - next) / distance);
    this.distance = next;
    this.moved();
  }
}
