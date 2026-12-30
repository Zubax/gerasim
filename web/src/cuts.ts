// Planes that cut either everything or some of the parts. They stay where they are when the bodies move.

import { TransformControls } from "three/addons/controls/TransformControls.js";
import { Box3, BufferGeometry, Group, LineBasicMaterial, LineSegments, Matrix4, Object3D, Plane, Quaternion, Vector3 } from "three/webgpu";
import { alignDirection, alignPosition, findFaces } from "./alignment.ts";
import { type PartSet, type Piece, type Source, allParts, massOf, hideActive, partSet, physics, piecesOf, refresh, selection, setActive, setCutsOf, structureChanged, viewer } from "./app.ts";
import { checkpoint } from "./history.ts";
import type { CutPlane } from "./materials.ts";
import type { Vec3 } from "./model.ts";
import { MAX_CUTS } from "./protocol.ts";
import { activeTool, useTool } from "./tools.ts";
import { byId, el, iconButton, toast } from "./ui.ts";

interface Cut {
  name: string;
  cut: CutPlane;
  /** The same plane, but it leaves what the other one removes. */
  back: CutPlane;
  /** All of the parts, including the ones that are going to be added later, if not given. */
  parts: PartSet | null;
  enabled: boolean;
  /** Whether the edges of what is removed are still displayed. */
  outlined: boolean;
  row: HTMLLIElement;
  /** Where the handle is; its Z axis is the normal. */
  handle: Object3D;
}

const cuts: Cut[] = [];
/** The highest number that has been given to a cut. */
let numCuts = 0;
/** The one that can be moved in the view. */
let active: Cut | null = null;

/**
 * What is left is cut this much deeper than asked, mm. The planes are often placed at the faces of parts, and it would
 * depend on rounding errors otherwise, which side the faces are on.
 */
export const DEPTH = 1e-3;

const Z = new Vector3(0, 0, 1);
const AXES: readonly Vector3[] = [new Vector3(1, 0, 0), new Vector3(0, 1, 0), Z];

/** The axes of the body that is cut, of the heaviest one if there are several, or those of the world if everything is. */
function axesOf(parts: PartSet | null): readonly Vector3[] {
  const weigh = (p: Piece) => p.body.pieces.reduce((sum, p) => sum + massOf(p), 0);
  const [first] = parts ? piecesOf(parts).sort((a, b) => weigh(b) - weigh(a) || massOf(b) - massOf(a)) : [];
  if (!first) return AXES;
  const { quaternion } = viewer.pieces.get(first.id)!.group;
  return AXES.map((a) => a.clone().applyQuaternion(quaternion).normalize());
}

/** Orients the handle such that its rings are aligned with the axes too, if possible. */
function direct({ handle, parts }: Pick<Cut, "handle" | "parts">, normal: Vector3): void {
  // The one that is the farthest from the normal.
  const [side] = [...axesOf(parts)].sort((a, b) => Math.abs(a.dot(normal)) - Math.abs(b.dot(normal)));
  const x = side!.clone().projectOnPlane(normal).normalize();
  handle.quaternion.setFromRotationMatrix(new Matrix4().makeBasis(x, normal.clone().cross(x), normal));
}

setCutsOf((source, part) => {
  const planes: CutPlane[] = [];
  const outlined: Cut[] = [];
  let mask = 0;
  cuts.forEach((c, i) => {
    if (!c.enabled || (c.parts && !c.parts.get(source)?.has(part))) return;
    planes.push(c.cut);
    if (c.outlined) outlined.push(c);
    mask += 2 ** i;
  });
  // What several planes remove belongs to the first one of them.
  const outlines = outlined.map(({ back }, i) => {
    const others = outlined.slice(i).map((c) => c.cut);
    return [back, ...planes.filter((p) => !others.includes(p))];
  });
  return { planes, mask, outlines };
});

// ---------------------------------------------------------------------------------------------- handle

const frame = makeFrame();
/** What the plane that is being moved can be aligned with. */
let faces: ReturnType<typeof findFaces> = [];
/** The plane follows the pointer exactly. */
let isPrecise = false;
viewer.canvas.addEventListener("pointermove", (e) => (isPrecise = e.altKey), { capture: true });
const controls = (["translate", "rotate"] as const).map((mode) => {
  const c = new TransformControls(viewer.camera, viewer.canvas);
  c.setMode(mode);
  c.setSpace("local");
  if (mode === "translate") c.showX = c.showY = false;
  else c.showZ = false;
  c.setSize(mode === "translate" ? 0.9 : 0.6);
  c.addEventListener("change", () => viewer.invalidate());
  c.addEventListener("mouseDown", () => {
    faces = active ? findFaces(active.parts ?? allParts()) : [];
    const [cancel, cut, before] = [checkpoint("look", { lasting: true }), active, active?.cut.plane.clone()];
    const finish = () => {
      c.removeEventListener("mouseUp", finish);
      if (!cut || !before) return cancel();
      updateRange(cut);
      // It may have returned to where it was.
      const { normal, constant } = cut.cut.plane;
      if (normal.distanceTo(before.normal) < 1e-9 && Math.abs(constant - before.constant) < 1e-9) cancel();
    };
    c.addEventListener("mouseUp", finish);
  });
  c.addEventListener("objectChange", () => {
    if (!active) return;
    if (mode === "rotate") correctTurn(c);
    if (isPrecise) return moved(active);
    if (mode === "rotate") alignDirection(active.handle, axesOf(active.parts), faces);
    else alignPosition(active.handle, faces);
    moved(active);
  });
  viewer.add(c.getHelper());
  return c;
});

/** Cosine of the angle between the view and the axis of a ring that faces the viewer. */
const FACING = 0.8;

/** The library turns the rings that face the viewer in a wrong way; they have to follow the pointer around the center. */
function correctTurn(c: TransformControls): void {
  const { axis, object, eye, worldQuaternionStart, pointStart, pointEnd } = c as unknown as {
    axis: "X" | "Y";
    object: Object3D;
    /** The direction to the viewer. */
    eye: Vector3;
    /** The orientation at the beginning. */
    worldQuaternionStart: Quaternion;
    /** Where the pointer was and is relative to the center, in the plane that faces the viewer. */
    pointStart: Vector3;
    pointEnd: Vector3;
  };
  const own = new Vector3(+(axis === "X"), +(axis === "Y"), 0).applyQuaternion(worldQuaternionStart).normalize();
  const facing = own.dot(eye);
  if (Math.abs(facing) < FACING) return;
  // The points of the ring that are seen there.
  const [from, to] = [pointStart, pointEnd].map((p) => p.clone().addScaledVector(eye, -p.dot(own) / facing)) as [Vector3, Vector3];
  const angle = Math.atan2(from.clone().cross(to).dot(own), from.dot(to));
  object.quaternion.setFromAxisAngle(own, angle).multiply(worldQuaternionStart).normalize();
}

const [arrow, rings] = controls as [TransformControls, TransformControls];
// They overlap, but only one of them can be used at a time.
arrow.addEventListener("axis-changed", () => {
  rings.enabled = arrow.axis === null;
  rings.axis = null;
});
viewer.beforeRender.push(() => {
  if (active) for (const c of controls) c.camera = viewer.navigation.cameraFor(active.handle.position);
});
// The camera must not move together with the cut.
controls.forEach((c) => c.addEventListener("dragging-changed", () => viewer.navigation.cancel()));
rings.addEventListener("dragging-changed", () => (arrow.enabled = !rings.dragging));

function activate(cut: Cut | null): void {
  if (cut) {
    setActive({ hide: () => showHandle(null), remove: () => removeByUser(cut) });
    showHandle(cut);
  } else if (active) hideActive();
}

function showHandle(cut: Cut | null): void {
  active = cut;
  frame.removeFromParent();
  if (cut) updateRange(cut);
  if (cut?.enabled) {
    viewer.add(cut.handle);
    cut.handle.add(frame);
    // It has to be visible around the parts.
    const size = sizeOf(boxesOf(cut));
    frame.scale.setScalar(size * 0.4);
    controls.forEach((c) => c.attach(cut.handle));
  } else controls.forEach((c) => c.detach());
  cuts.forEach((c) => c.row.classList.toggle("selected", c === active));
  viewer.invalidate();
}

/** Something in front of the handle is being clicked. */
export function skipHandle(): void {
  const before = controls.map((c) => c.enabled);
  controls.forEach((c) => (c.enabled = false));
  window.addEventListener("pointerup", () => controls.forEach((c, i) => (c.enabled = before[i]!)), { once: true, capture: true });
}

/** The pieces that are cut, and their parts. */
function targetsOf({ parts }: Pick<Cut, "parts">): [piece: number, parts?: ReadonlySet<number>][] {
  if (!parts) return [...viewer.pieces.keys()].map((id) => [id]);
  return [...parts].flatMap(([source, set]) => {
    const ids = new Set([...set].flatMap((p) => source.owners[p]?.id ?? []));
    return [...ids].map((id): [number, ReadonlySet<number>] => [id, set]);
  });
}

const boxesOf = (cut: Pick<Cut, "parts">) => targetsOf(cut).flatMap((target) => viewer.boxes(...target));

function sizeOf(boxes: ReturnType<typeof boxesOf>): number {
  const all = boxes.reduce((union, b) => union.union(b), new Box3());
  return all.isEmpty() ? 100 : all.getSize(new Vector3()).length();
}

function setPlane({ cut: { plane }, back, handle }: Cut): void {
  plane.setFromNormalAndCoplanarPoint(Z.clone().applyQuaternion(handle.quaternion), handle.position);
  plane.constant -= DEPTH;
  back.plane.copy(plane).negate();
}

/** Applies the position of the handle to the plane. */
function moved(cut: Cut): void {
  setPlane(cut);
  cut.cut.version++;
  updateRow(cut);
  sendCuts();
  viewer.cutsMoved();
}

let sending = false;

function sendCuts(): void {
  if (sending) return;
  sending = true;
  requestAnimationFrame(() => {
    sending = false;
    const planes = cuts.flatMap(({ cut: { plane } }) => [...plane.normal.toArray(), plane.constant]);
    void physics.call.setCuts(new Float64Array(planes));
  });
}

// ------------------------------------------------------------------------------------------------ list

/** Cuts the selected parts if there are any, otherwise everything. */
export function addCut(): void {
  const parts = selection.size ? partSet(selection.values()) : null;
  if (cuts.length >= MAX_CUTS) return toast(`No more than ${MAX_CUTS} cuts are possible`, "info");
  const boxes = boxesOf({ parts });
  if (!boxes.length) return toast("Nothing to cut", "info");
  const center = boxes.reduce((union, b) => union.union(b), new Box3()).getCenter(new Vector3());
  // Remove the half that is in front.
  const view = viewer.camera.getWorldDirection(new Vector3());
  const axes = axesOf(parts);
  // The top is usually less interesting.
  const strength = axes.map((axis) => Math.abs(axis.dot(view)) * (Math.abs(axis.z) > 0.9 ? 0.7 : 1));
  const axis = axes[strength.indexOf(Math.max(...strength))]!;
  const normal = axis.clone().multiplyScalar(axis.dot(view) < 0 ? -1 : 1);
  useTool(null);
  checkpoint("look");
  activate(create(`Cut ${++numCuts}`, normal, center, parts));
}

function create(name: string, normal: Vector3, point: Vector3, parts: PartSet | null, enabled = true, outlined = false): Cut {
  const handle = new Object3D();
  handle.position.copy(point);
  direct({ handle, parts }, normal.clone().normalize());
  const row = el("li");
  const make = (): CutPlane => ({ plane: new Plane(), version: 0 });
  const cut: Cut = { name, cut: make(), back: make(), parts, enabled, outlined, row, handle };
  setPlane(cut);
  cuts.push(cut);
  byId("cuts").append(row);
  row.onclick = () => {
    useTool(null);
    activate(active === cut ? null : cut);
  };
  buildRow(cut);
  updateRange(cut);
  changed();
  return cut;
}

/** The set of the planes or what they cut has changed. */
function changed(): void {
  sendCuts();
  refresh();
  byId("cut-section").hidden = cuts.length === 0;
  viewer.cutsMoved();
}

function remove(cut: Cut): void {
  if (active === cut) activate(null);
  cut.handle.removeFromParent();
  cut.row.remove();
  cuts.splice(cuts.indexOf(cut), 1);
  changed();
}

function removeByUser(cut: Cut): void {
  checkpoint("look");
  remove(cut);
}

export function removeCuts(): void {
  [...cuts].forEach(remove);
}

function buildRow(cut: Cut): void {
  const { row, name } = cut;
  const edited = () => {
    moved(cut);
    updateRange(cut);
    if (!activeTool()) activate(cut);
  };
  const turnTo = (axis: Vector3) => {
    checkpoint("look");
    // Keep the same side; if there is no such one, remove what is in front.
    const along = cut.cut.plane.normal.dot(axis);
    const view = viewer.camera.getWorldDirection(new Vector3());
    const sign = (Math.abs(along) > 0.1 ? along : axis.dot(view)) < 0 ? -1 : 1;
    direct(cut, axis.clone().multiplyScalar(sign));
    edited();
  };
  const flip = () => {
    checkpoint("look");
    direct(cut, cut.cut.plane.normal.clone().negate());
    edited();
  };
  const toggle = iconButton("hide", "", "Turn on or off", () => {
    checkpoint("look");
    cut.enabled = !cut.enabled;
    toggle.ariaPressed = String(cut.enabled);
    changed();
    activate(cut.enabled && !activeTool() ? cut : null);
  });
  toggle.ariaPressed = String(cut.enabled);
  const outline = iconButton("outline", "", "Show the outline of what is cut away", () => {
    checkpoint("look");
    cut.outlined = !cut.outlined;
    outline.ariaPressed = String(cut.outlined);
    changed();
  });
  outline.ariaPressed = String(cut.outlined);
  const target = el("button", { type: "button", className: "target" });
  target.onclick = (e) => {
    e.stopPropagation();
    checkpoint("look");
    cut.parts = selection.size ? partSet(selection.values()) : null;
    // The axes may be different.
    direct(cut, cut.cut.plane.normal.clone());
    updateRow(cut);
    updateRange(cut);
    changed();
  };
  const moveTo = (value: number) => {
    const direction = signless(cut.cut.plane.normal);
    cut.handle.position.addScaledVector(direction, value - cut.handle.position.dot(direction));
    moved(cut);
    if (!activeTool() && active !== cut) activate(cut);
  };
  const position = el("input", { type: "number", step: "any" });
  position.onchange = () => {
    if (!Number.isFinite(position.valueAsNumber)) return updateRow(cut);
    checkpoint("look");
    moveTo(position.valueAsNumber);
  };
  // The handle cannot be pulled if the plane faces the camera.
  const slider = el("input", { type: "range", step: "any", title: "Position" });
  slider.onpointerdown = slider.onfocus = slider.onkeydown = () => updateRange(cut);
  slider.oninput = () => {
    checkpoint("look", { key: `position of ${name}` });
    moveTo(slider.valueAsNumber);
  };
  const axes = ["X", "Y", "Z"].map((label, k) => {
    const b = el("button", { type: "button", title: `Across the axis ${label}` }, label);
    b.onclick = (e) => {
      e.stopPropagation();
      turnTo(axesOf(cut.parts)[k]!);
    };
    return b;
  });
  const edit = el("div", { className: "edit" }, ...axes, iconButton("flip", "", "Flip", flip), position, " mm", slider);
  // Clicks here must not hide the handle.
  edit.onclick = (e) => e.stopPropagation();
  row.append(el("span", { className: "name" }, name), target, outline, toggle, iconButton("remove", "", "Remove", () => removeByUser(cut)), edit);
  updateRow(cut);
}

/** The direction along which the position is measured: that of the nearest axis. */
function signless(normal: Vector3): Vector3 {
  const a = normal.toArray();
  const k = a.map(Math.abs).indexOf(Math.max(...a.map(Math.abs)));
  return normal.clone().multiplyScalar(Math.sign(a[k]!));
}

function updateTarget({ row, parts }: Cut): void {
  const target = row.querySelector<HTMLElement>(".target")!;
  const count = parts ? [...parts].reduce((n, [, set]) => n + set.size, 0) : 0;
  target.textContent = parts ? `${count} part${count === 1 ? "" : "s"}` : "All";
  target.title = "Cut what is selected, or everything if nothing is";
}

function updateRow(cut: Cut): void {
  updateTarget(cut);
  const direction = signless(cut.cut.plane.normal);
  const value = cut.handle.position.dot(direction);
  cut.row.querySelector<HTMLInputElement>("input[type=number]")!.valueAsNumber = Number(value.toFixed(3));
  cut.row.querySelector<HTMLInputElement>("input[type=range]")!.valueAsNumber = value;
}

/** Lets the slider move the plane from one side of the parts to the other. */
function updateRange(cut: Cut): void {
  const direction = signless(cut.cut.plane.normal);
  const ends = targetsOf(cut).flatMap(([id, parts]) => viewer.extents(id, direction, parts)).flat();
  if (!ends.length) return;
  const slider = cut.row.querySelector<HTMLInputElement>("input[type=range]")!;
  const [min, max] = [ends.reduce((a, b) => Math.min(a, b)), ends.reduce((a, b) => Math.max(a, b))];
  Object.assign(slider, { min: String(min), max: String(max), valueAsNumber: cut.handle.position.dot(direction) });
}

structureChanged.connect(() => {
  // Forget the parts that have been removed.
  for (const cut of [...cuts]) {
    if (!cut.parts) continue;
    const left = [...cut.parts].map(([s, set]) => [s, new Set([...set].filter((p) => s.owners[p]))] as const);
    cut.parts = new Map(left.filter(([, set]) => set.size > 0));
    if (cut.parts.size) updateTarget(cut);
    else remove(cut);
  }
});

export function saveCuts(indexOf: (source: Source) => number) {
  return cuts.map(({ name, cut: { plane }, handle, parts, enabled, outlined }) => ({
    name,
    normal: plane.normal.toArray() as Vec3,
    point: handle.position.toArray() as Vec3,
    parts: parts && [...parts].map(([source, set]): [number, number[]] => [indexOf(source), [...set]]),
    enabled,
    outlined,
  }));
}

export type SavedCuts = ReturnType<typeof saveCuts>;

/** The handle stays at the same cut. */
export function replaceCuts(saved: SavedCuts, sources: Source[]): void {
  const name = active?.name;
  removeCuts();
  restoreCuts(saved, sources);
  activate(cuts.find((c) => c.name === name) ?? null);
}

export function restoreCuts(saved: SavedCuts, sources: Source[]): void {
  for (const { name, normal, point, parts, enabled, outlined } of saved) {
    const set = parts && new Map(parts.map(([i, list]) => [sources[i]!, new Set(list)]));
    create(name, new Vector3(...normal), new Vector3(...point), set, enabled, outlined);
    numCuts = Math.max(numCuts, Number(name.split(" ").at(-1)));
  }
}

/** A square of a unit size in the plane XY. */
function makeFrame(): Group {
  const group = new Group();
  const corners = [[-1, -1], [1, -1], [1, 1], [-1, 1]].map(([x, y]) => new Vector3(x, y, 0));
  const sides = corners.flatMap((p, i) => [p, corners[(i + 1) % 4]!]);
  const line = new LineSegments(new BufferGeometry().setFromPoints(sides), new LineBasicMaterial({ color: 0x2f6fed }));
  group.add(line);
  return group;
}
