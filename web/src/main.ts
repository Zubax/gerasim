// The application: connects the viewer, the physics, the importer, and the user.

import kernelUrl from "occt-wasm/dist/occt-wasm.wasm?url";
import { Matrix4, Vector3 } from "three/webgpu";
import { type ItemMesh, type Surface, type Vec3, faceOfTriangle, fitSurface } from "./model.ts";
import { PhysicsClient } from "./physics.ts";
import type { FeatureSpec, ImportEvent, ImportRequest, MateKind, PartRef, PickHit, RenderMesh } from "./protocol.ts";
import { EXTENSION, type Scene } from "./scene.ts";
import { type IconName, icon } from "./icons.ts";
import { byId, confirmDialog, el, formatMass, helpDialog, iconButton, importDialog, progressToast, prompt, toast } from "./ui.ts";
import { type Ray, wheelRotation } from "./navigation.ts";
import { Viewer } from "./viewer.ts";
import type { SceneReply, SceneRequest } from "./workers/scene.ts";

interface Body {
  id: number;
  name: string;
  parts: PartRef[];
  /** Meshes of the file that the body came from. */
  items: Map<number, ItemMesh>;
  /** What is displayed. */
  render: { mesh: RenderMesh; detail: boolean }[];
  /** Largest deviation of the meshes from the curved surfaces. */
  tolerance: number;
  /** Thickness of the layers that are displayed but do not collide. */
  detailThickness: number;
  origin: Vec3;
  mass: number;
  fixed: boolean;
  visible: boolean;
  row: HTMLLIElement;
}

type Pick = { body: Body; clear: () => void } & ({ usable: true; feature: FeatureSpec } | { usable: false });

/** What can be mated in which way. The names are also the identifiers of the buttons. */
const MATES: Record<MateKind, { name: string; accepts: Surface["kind"][]; hint: string }> = {
  coaxial: { name: "Coaxial", accepts: ["axis", "plane"], hint: "a round or flat face" },
  coplanar: { name: "Coplanar", accepts: ["plane"], hint: "a flat face" },
  parallel: { name: "Parallel", accepts: ["axis", "plane"], hint: "a round or flat face" },
  lock: { name: "Lock", accepts: ["axis", "plane", "other"], hint: "any face" },
};

/** Rotation speed of the held part, rad/s. */
const TURN_SPEED = 1.6;
/** Camera speed in the distances to the target per second. */
const MOVE_SPEED = 0.8;
const TURN_KEYS: Record<string, ["up" | "right" | "view", number]> = {
  KeyQ: ["up", 1],
  KeyE: ["up", -1],
  KeyR: ["right", -1],
  KeyF: ["right", 1],
  KeyZ: ["view", -1],
  KeyX: ["view", 1],
};
const MOVE_KEYS: Record<string, [number, number]> = {
  KeyW: [0, 1],
  KeyS: [0, -1],
  KeyA: [-1, 0],
  KeyD: [1, 0],
  ArrowUp: [0, 1],
  ArrowDown: [0, -1],
  ArrowLeft: [-1, 0],
  ArrowRight: [1, 0],
};

let kernel: Promise<WebAssembly.Module> | null = null;

/** The next call tries again after a failure. */
function getKernel(): Promise<WebAssembly.Module> {
  kernel ??= loadKernel().catch((error: unknown) => {
    kernel = null;
    throw error;
  });
  return kernel;
}

// The CAD kernel is large, so it is prepared in advance. Failures are reported when it is needed.
getKernel().catch(() => {});

// Without this, there is no shared memory and nothing would work.
if (!crossOriginIsolated) {
  const message = "Cannot start: HTTPS and cross-origin isolation are required";
  toast(message, "fatal");
  throw new Error(message);
}

async function loadKernel(): Promise<WebAssembly.Module> {
  const response = await fetch(kernelUrl);
  if (!response.ok) throw new Error(response.statusText);
  const type = response.headers.get("Content-Type") ?? "";
  // Some servers do not know this type of files.
  if (!type.startsWith("application/wasm")) return WebAssembly.compile(await response.arrayBuffer());
  return WebAssembly.compileStreaming(response);
}

const viewer = new Viewer(byId("view"));
const physics = new PhysicsClient();
const bodies = new Map<number, Body>();
const mates = new Map<number, { bodies: [number, number]; row: HTMLLIElement; conflicts: number }>();
const pressed = new Set<string>();
let selected: Body | null = null;
/** Incremented with every change of the selection. */
let selection = 0;
/** The held part and the target position of the point it is held by. */
let held: { body: Body; target: Vector3; firm: boolean } | null = null;
/** A part is being picked up; the replies of the simulation may take a while. */
let picking: {
  cancelled: boolean;
  /** Where the pointer has moved in the meantime. */
  pointer: [number, number] | null;
} | null = null;
let mating: {
  kind: MateKind;
  first: Pick | null;
  hover: (() => void) | null;
  busy: boolean;
  /** The clicks that are being processed. */
  clicks: Promise<void>;
  /** Where the pointer has moved while the previous position was being processed. */
  next: [number, number] | null;
} | null = null;
let paused = false;
let showContacts = false;
let numSlots = 0;

// ---------------------------------------------------------------------------------------- importing

/** Resolved when the user has answered all of the import dialogs. */
let dialogs = Promise.resolve();

/** Imports the files one after another; the dialogs are not supposed to pile up. */
function importFiles(files: File[], at: [number, number]): Promise<void> {
  if (sceneBusy) toast("Busy, try again later", "info");
  else {
    for (const file of files) {
      if (/\.(step|stp)$/i.test(file.name)) dialogs = dialogs.then(() => importFile(file, at)).catch(() => {});
      else toast(`${file.name}: not a STEP file`);
    }
  }
  return dialogs;
}

/** Imports that have been confirmed by the user and are not complete yet. */
const importing = new Set<Worker>();
/** Imports that are loading the thin layers, which can wait. */
const background = new Set<Worker>();
/** Resolved when the previous import does not need all of the processor cores anymore. */
let turn = Promise.resolve();

/** Resolves when the user has answered; the rest continues in the background. */
async function importFile(file: File, at: [number, number]): Promise<void> {
  const worker = new Worker(new URL("./workers/import.ts", import.meta.url), { type: "module" });
  const request = (message: ImportRequest) => worker.postMessage(message);
  const dialog = importDialog(file.name, (value) => request({ type: "classify", detailThickness: value }));
  const progress = el("div", { className: "toast info" }, `${file.name}: loading…`);
  const previous = turn;
  const { promise, resolve: pass } = Promise.withResolvers<void>();
  turn = promise;
  const finish = () => {
    background.delete(worker);
    importing.delete(worker);
    worker.terminate();
    progress.remove();
    void previous.then(pass); // It may have been cancelled before its turn.
  };
  let failed = false;
  const fail = (message: string) => {
    failed = true;
    finish();
    dialog.close();
    toast(`${file.name}: ${message}`);
  };

  const choice = dialog.choice;
  let ids: (number | undefined)[] = [];
  let ready = Promise.resolve();
  worker.onerror = (e) => fail(e.message || "import failure");
  worker.onmessage = ({ data }: MessageEvent<ImportEvent>) => {
    switch (data.type) {
      case "summary":
        dialog.setSummary(data.summary);
        break;
      case "progress": {
        const percent = Math.floor((100 * data.done) / data.total);
        progress.textContent = `${file.name}: ${data.details ? "thin layers" : "solids"}, ${percent}%`;
        break;
      }
      case "bodies":
        background.add(worker);
        pass();
        ready = (async () => {
          const { mass } = (await choice)!;
          const { items, extent, tolerance, detailThickness } = data;
          const plans = data.bodies.map(({ parts }) => ({ parts, mass }));
          const created = await physics.call.addBodies(items, plans, extent, tolerance, at);
          ids = created.map((c) => c?.id);
          created.forEach((c, i) => {
            const plan = data.bodies[i]!;
            const name = created.length > 1 ? plan.name : file.name.replace(/\.[^.]*$/, "");
            if (!c) return;
            const { parts } = plan;
            const render = plan.render.map((mesh) => ({ mesh, detail: false }));
            addBody({ ...c, name, parts, items, render, tolerance, detailThickness, fixed: false, visible: true });
          });
          // The solids that have no mesh are counted already.
          const failed = data.failed + data.bodies.filter((b, i) => b.parts.length && !created[i]).length;
          if (failed) toast(`${file.name}: ${failed} solids failed to import`);
          if (data.incomplete) toast(`${file.name}: ${data.incomplete} solids have missing faces`);
          // They may be being updated right now, in which case the next frame gets them.
          if (!updatePoses()) for (let k = 0; k < 2; k++) await new Promise(requestAnimationFrame);
          if (bodies.size === ids.filter((id) => id !== undefined).length) viewer.fit(undefined, !paused);
        })();
        ready.catch((e: Error) => fail(e.message));
        break;
      case "details":
        void ready.then(() => {
          const id = ids[data.body];
          const body = id === undefined ? undefined : bodies.get(id);
          for (const mesh of body ? data.render : []) {
            body!.render.push({ mesh, detail: true });
            viewer.addMesh(body!.id, mesh, true);
          }
        });
        break;
      case "done":
        void ready.then(finish);
        break;
      case "error":
        // The bodies may be on their way.
        void ready.catch(() => {}).then(() => fail(data.message));
    }
  };
  request({ type: "open", file });
  getKernel().then(
    (module) => request({ type: "kernel", module }),
    () => fail("cannot load the CAD kernel"),
  );
  void previous.then(() => {
    background.forEach((w) => w.postMessage({ type: "yield" } satisfies ImportRequest));
    request({ type: "start" });
  });

  const answer = await choice;
  if (!answer) {
    if (!failed) finish();
    return;
  }
  byId("toasts").append(progress);
  importing.add(worker);
  const { split, tolerance, detailThickness } = answer;
  request({ type: "build", split, tolerance, detailThickness });
}

// ------------------------------------------------------------------------------------- saved scenes

/** Name of the scene that has been opened or saved. */
let sceneName = "scene";
/** A scene is being opened or saved. */
let sceneBusy = false;

/** Whether the scene is complete, so it can be saved or replaced. */
function sceneReady(): boolean {
  if (importing.size > 0) toast("Import in progress", "info");
  else if (sceneBusy) toast("Busy, try again later", "info");
  return importing.size === 0 && !sceneBusy;
}

declare global {
  interface Window {
    /** Not available in all browsers. */
    showSaveFilePicker?(options: object): Promise<FileSystemFileHandle>;
  }
}

function processScene(request: SceneRequest): Promise<SceneReply> {
  const worker = new Worker(new URL("./workers/scene.ts", import.meta.url), { type: "module" });
  return new Promise<SceneReply>((resolve, reject) => {
    worker.onmessage = ({ data }: MessageEvent<SceneReply>) => {
      if ("error" in data) reject(new Error(data.error));
      else resolve(data);
    };
    worker.onerror = (e) => reject(new Error(e.message || "not enough memory"));
    worker.postMessage(request);
  }).finally(() => worker.terminate());
}

async function saveScene(): Promise<void> {
  // Apply the value that is being edited.
  if (document.activeElement instanceof HTMLElement) document.activeElement.blur();
  if (bodies.size === 0) return toast("Nothing to save", "info");
  if (!sceneReady()) return;
  // The location has to be requested right away, otherwise the browser does not permit it.
  let handle: FileSystemFileHandle | undefined;
  try {
    handle = await window.showSaveFilePicker?.({
      suggestedName: sceneName + EXTENSION,
      types: [{ description: "Scene", accept: { "application/x-gerasim": [EXTENSION] } }],
    });
  } catch {
    return; // Cancelled.
  }
  if (!sceneReady()) return;
  sceneBusy = true;
  const status = progressToast("Saving…");
  try {
    const reply = await processScene({ encode: await captureScene() });
    if (!("blob" in reply)) return;
    if (handle) {
      const stream = await handle.createWritable();
      await stream.write(reply.blob);
      await stream.close();
      sceneName = handle.name.replace(/\.[^.]*$/, "");
    } else {
      const link = el("a", { href: URL.createObjectURL(reply.blob), download: sceneName + EXTENSION });
      link.click();
      setTimeout(() => URL.revokeObjectURL(link.href), 60_000);
    }
    toast(`Saved, ${(reply.blob.size / 1e6).toFixed(1)} MB`, "info");
  } catch (error) {
    toast(`Cannot save: ${(error as Error).message}`);
  } finally {
    sceneBusy = false;
    status.remove();
  }
}

async function captureScene(): Promise<Scene> {
  // Everything has to be of the same moment, even if the user changes something in the meantime.
  const saved = [...bodies.values()].sort((a, b) => a.id - b.id).map((b) => ({ ...b, render: [...b.render] }));
  const [view, wasPaused] = [viewer.navigation.state, paused];
  const { bodies: states, mates: savedMates, contacts } = await physics.call.snapshot();
  const index = new Map(saved.map((b, i) => [b.id, i]));
  const files = [...new Set(saved.map((b) => b.items))];
  for (let i = 0; i < contacts.length; i += 3 + 7 * contacts[i + 2]!) {
    for (const k of [i, i + 1]) contacts[k] = index.get(contacts[k]!)!;
  }
  return {
    files: files.map((items) => {
      // Some of the parts may have been removed.
      const used = new Set(saved.filter((b) => b.items === items).flatMap((b) => b.parts.map((p) => p.item)));
      return { items: [...items].filter(([item]) => used.has(item)) };
    }),
    bodies: saved.map(({ id, items, name, parts, render, tolerance, detailThickness, fixed, visible }) => {
      const common = { name, parts, render, tolerance, detailThickness, fixed, visible };
      return { ...common, file: files.indexOf(items), ...states.get(id)! };
    }),
    mates: [...savedMates].map(([id, m]) => ({
      ...m,
      bodies: m.bodies.map((id) => index.get(id)!) as [number, number],
      // Some of these may have been removed.
      obstacles: m.obstacles!.map((id) => index.get(id)).filter((i) => i !== undefined),
      conflict: mates.get(id)?.row.classList.contains("conflict"),
    })),
    contacts,
    view,
    paused: wasPaused,
  };
}

/** Returns false if nothing has changed. */
async function openScene(file: File): Promise<boolean> {
  if (!sceneReady()) return false;
  sceneBusy = true;
  const status = progressToast("Opening…");
  let wasPaused: boolean | undefined;
  try {
    const reply = await processScene({ decode: file });
    if (!("scene" in reply)) return false;
    if (bodies.size > 0 && !(await confirmDialog("Replace the current scene?", "Replace"))) return false;
    release();
    stopMating();
    // It must not move until it is displayed.
    wasPaused = paused;
    setPaused(true);
    // Whatever the user does would affect the new scene instead of the one that is still visible.
    document.body.inert = true;
    await restoreScene(reply.scene);
    setPaused(reply.scene.paused);
    sceneName = file.name.replace(/\.[^.]*$/, "");
    return true;
  } catch (error) {
    if (wasPaused !== undefined) setPaused(wasPaused);
    toast(`${file.name}: ${(error as Error).message}`);
    return false;
  } finally {
    sceneBusy = document.body.inert = false;
    status.remove();
  }
}

async function restoreScene({ files, bodies: saved, mates: savedMates, contacts, view }: Scene): Promise<void> {
  // The simulation does not need what is only displayed.
  const slim = saved.map((b) => ({ ...b, render: [] }));
  const replaced = [...bodies.values()];
  const scene = { files, bodies: slim, mates: savedMates, contacts };
  const ids = await physics.call.restore(scene, replaced.map((b) => b.id));
  replaced.forEach(forgetBody);
  const items = files.map((f) => new Map(f.items));
  const added = saved.map(({ file, state: _, ...rest }, i) => {
    const body = addBody({ ...rest, ...ids.bodies[i]!, items: items[file]! });
    viewer.setVisible(body.id, body.visible);
    return body;
  });
  savedMates.forEach((m, i) => {
    const [a, b] = m.bodies.map((k) => added[k]!);
    addMate(ids.mates[i]!, m.kind, a!, b!, m.distance, m.conflict);
  });
  updatePoses();
  viewer.navigation.state = view;
}

// -------------------------------------------------------------------------------------------- parts

function addBody(data: Omit<Body, "row">): Body {
  const row = el("li");
  const body: Body = { ...data, row };
  bodies.set(body.id, body);
  numSlots = Math.max(numSlots, body.id + 1);
  viewer.addBody(body.id, body.origin);
  body.render.forEach(({ mesh, detail }) => viewer.addMesh(body.id, mesh, detail));
  byId("parts").append(row);
  row.onclick = () => select(body);
  row.ondblclick = () => viewer.fit([body.id]);
  updateRow(body);
  updatePanels();
  return body;
}

function updateRow(body: Body): void {
  const button = (name: IconName, label: string, title: string, active: boolean, action: () => void) =>
    Object.assign(iconButton(name, label, title, action), { ariaPressed: String(active) });
  const fix = button("pin", "Fix", "Fix", body.fixed, () => {
    // This also makes the simulation let it go, even if it has just been picked up.
    if (held?.body === body || picking) release();
    body.fixed = !body.fixed;
    void physics.call.setFixed(body.id, body.fixed);
    updateRow(body);
  });
  const hide = button("hide", "Hide", "Hide", !body.visible, () => {
    if (held?.body === body) release();
    body.visible = !body.visible;
    viewer.setVisible(body.id, body.visible);
    void physics.call.setPickable(body.id, body.visible);
    updateRow(body);
  });
  const remove = button("remove", "Remove", "Remove", false, () => removeBody(body));
  const name = el("span", { className: "name", title: body.name }, body.name);
  const mass = el("span", { className: "mass" }, formatMass(body.mass));
  body.row.replaceChildren(name, mass, el("span", { className: "actions" }, fix, hide, remove));
  body.row.classList.toggle("selected", body === selected);
  if (body === selected) {
    const input = el("input", { type: "number", min: "0", step: "any", valueAsNumber: Number(body.mass.toPrecision(4)) });
    input.onchange = async () => {
      if (!(input.valueAsNumber > 0)) return updateRow(body);
      body.mass = await physics.call.setMass(body.id, { value: input.valueAsNumber, total: true });
      // Do not replace the row, because it may be in use already.
      body.row.querySelector(".mass")!.textContent = formatMass(body.mass);
      const current = body.row.querySelector("input");
      if (current && current !== document.activeElement) current.valueAsNumber = Number(body.mass.toPrecision(4));
    };
    const label = el("label", { className: "edit" }, "Mass ", input, " g");
    // Selecting the row again would discard the input.
    label.onclick = label.ondblclick = (e) => e.stopPropagation();
    body.row.append(label);
  }
}

function updatePanels(): void {
  byId("side").hidden = bodies.size === 0;
  byId("empty").hidden = bodies.size > 0;
  byId("part-count").textContent = String(bodies.size);
  byId("mate-section").hidden = mates.size === 0;
}

function removeBody(body: Body): void {
  if (held?.body === body) release();
  if (mating?.first?.body === body) stopMating();
  void physics.call.removeBody(body.id);
  forgetBody(body);
}

/** Removes the body from the page after it has been removed from the simulation. */
function forgetBody(body: Body): void {
  if (selected === body) select(null);
  viewer.removeBody(body.id);
  body.row.remove();
  bodies.delete(body.id);
  for (const [id, mate] of mates) if (mate.bodies.includes(body.id)) forgetMate(id);
  updatePanels();
}

function select(body: Body | null): void {
  selection++;
  const previous = selected;
  selected = body;
  for (const b of new Set([previous, body])) {
    if (!b || !bodies.has(b.id)) continue;
    updateRow(b);
    updateHighlight(b);
  }
  body?.row.scrollIntoView({ block: "nearest" });
}

function updateHighlight(body: Body): void {
  viewer.setHighlight(body.id, body === held?.body ? 0.09 : body === selected ? 0.04 : 0);
}

// ----------------------------------------------------------------------------------- picking things up

function cast({ origin, direction }: Ray): Promise<PickHit | null> {
  return physics.call.raycast(origin.toArray(), direction.toArray());
}

async function pickUp(x: number, y: number): Promise<void> {
  if (picking) return;
  const attempt = { cancelled: false, pointer: null };
  picking = attempt;
  try {
    const ray = viewer.navigation.ray(x, y);
    const hit = await physics.call.pickUp(ray.origin.toArray(), ray.direction.toArray());
    if (!hit) return;
    // The part may have been removed or fixed in the meantime, in which case the grab is void.
    const body = bodies.get(hit.body);
    if (attempt.cancelled || !body?.visible) return void (hit.held && physics.call.release());
    if (!hit.held) return toast(`${body.name} is fixed`, "info");
    if (body.fixed) return;
    held = { body, target: ray.origin.addScaledVector(ray.direction, hit.distance), firm: false };
    select(body);
    updateHighlight(body);
    prompt("Shift+click: release · Wheel: distance · QE RF ZX: turn · G: grip");
    if (picking.pointer) dragHeld(...picking.pointer);
  } finally {
    picking = null;
  }
}

function release(): void {
  if (picking) picking.cancelled = true;
  if (!held) return;
  const { body } = held;
  held = null;
  void physics.call.release();
  updateHighlight(body);
  prompt(null);
}

/** Moves the held part to the given point of the window. */
function dragHeld(x: number, y: number): void {
  const target = held && viewer.navigation.acrossView(x, y, held.target);
  if (target) moveHeld(target);
}

function moveHeld(target: Vector3): void {
  if (!held) return;
  target.z = Math.max(target.z, 0);
  held.target = target;
  void physics.call.moveGrab(target.toArray());
}

function toggleGrip(): void {
  if (!held) return;
  held.firm = !held.firm;
  void physics.call.grip(held.firm);
}

function turnHeld(code: string, angle: number): void {
  if (held) held.firm = true;
  const [axis, sign] = TURN_KEYS[code]!;
  const view = viewer.camera.getWorldDirection(new Vector3());
  const right = view.clone().cross(new Vector3(0, 0, 1)).normalize();
  const vector = { up: new Vector3(0, 0, 1), right, view }[axis];
  // Exact turns are made about the nearest axis of the world, otherwise nothing would ever be aligned.
  if (Math.abs(angle) > 1) vector.copy(nearestAxis(vector));
  void physics.call.turnGrab(vector.multiplyScalar(angle * sign).toArray());
}

function nearestAxis(v: Vector3): Vector3 {
  const a = v.toArray().map(Math.abs);
  const k = a.indexOf(Math.max(...a));
  return new Vector3().setComponent(k, Math.sign(v.getComponent(k)));
}

// -------------------------------------------------------------------------------------------- mating

function startMating(kind: MateKind): void {
  const active = mating?.kind;
  stopMating();
  if (active === kind) return;
  release();
  mating = { kind, first: null, hover: null, busy: false, clicks: Promise.resolve(), next: null };
  byId(kind).ariaPressed = "true";
  prompt(`${MATES[kind].name}: click ${MATES[kind].hint} of the stationary part`);
}

function stopMating(): void {
  if (!mating) return;
  mating.hover?.();
  mating.first?.clear();
  byId(mating.kind).ariaPressed = "false";
  mating = null;
  prompt(null);
}

/** Finds the face under the cursor and highlights it if it is suitable for the mate. */
async function pickFace(ray: Ray, kind: MateKind, color: number): Promise<Pick | null> {
  const hit = await cast(ray);
  const body = hit && bodies.get(hit.body);
  if (!body) return null;
  const part = body.parts[hit.part]!;
  const mesh = body.items.get(part.item)!;
  const face = faceOfTriangle(mesh, hit.triangle);
  const surface = fitSurface(mesh, face);
  if (!MATES[kind].accepts.includes(surface.kind)) return { body, usable: false, clear: () => {} };
  const matrix = new Matrix4().makeTranslation(...body.origin).multiply(new Matrix4().fromArray(part.matrix));
  const position = new Vector3(...surface.point).applyMatrix4(matrix);
  const normal = new Vector3(...surface.direction).transformDirection(matrix);
  // The mark is above the thin layers that may cover the face.
  let lift = body.detailThickness;
  if (surface.kind === "axis") {
    // It must not get to the axis of a hole.
    const radius = new Vector3(...hit.point).sub(position).cross(normal).length();
    lift = Math.min(lift, radius / 4);
  }
  if (surface.kind === "plane" && part.surface) {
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
  const feature = { body: body.id, point, direction, facing: surface.kind === "plane" };
  const clear = [viewer.makeFaceOverlay(body.id, mesh, face, matrix, lift, color)];
  if (kind === "coaxial" || kind === "parallel") {
    // Show what is going to be aligned.
    const length = 6 * new Vector3(...hit.point).distanceTo(new Vector3(...point)) + viewer.pixelSize(viewer.toWorld(body.id, point)) * 80;
    clear.push(viewer.makeAxis(body.id, point, direction, length, color));
  }
  return { body, usable: true, feature, clear: () => clear.forEach((f) => f()) };
}

async function hoverFace(x: number, y: number): Promise<void> {
  if (!mating) return;
  if (mating.busy) return void (mating.next = [x, y]);
  const current = mating;
  current.busy = true;
  const pick = await pickFace(viewer.navigation.ray(x, y), current.kind, 0xe08600);
  current.hover?.();
  current.hover = pick?.clear ?? null;
  current.busy = false;
  if (mating !== current) return current.hover?.();
  const { next } = current;
  current.next = null;
  if (next) await hoverFace(...next);
}

/** The clicks are processed one after another. */
function clickFace(x: number, y: number): void {
  const current = mating;
  // The camera may move before it is processed.
  const ray = viewer.navigation.ray(x, y);
  if (current) current.clicks = current.clicks.then(() => chooseFace(current, ray));
}

async function chooseFace(current: NonNullable<typeof mating>, ray: Ray): Promise<void> {
  if (mating !== current) return;
  const { kind } = current;
  const pick = await pickFace(ray, kind, current.first ? 0x18a558 : 0x2f6fed);
  if (!pick || mating !== current) return pick?.clear();
  if (!pick.usable) return toast(`Click ${MATES[kind].hint}`, "info");
  const { first } = current;
  if (!first?.usable) {
    current.first = pick;
    prompt(`${MATES[kind].name}: click ${MATES[kind].hint} of the moving part`);
    return;
  }
  if (first.body === pick.body) {
    pick.clear();
    return toast("Click another part", "info");
  }
  stopMating();
  pick.clear();
  try {
    const id = await physics.call.addMate({ kind, a: first.feature, b: pick.feature });
    // The mate disappears together with any of the parts.
    if (bodies.has(first.body.id) && bodies.has(pick.body.id)) addMate(id, kind, first.body, pick.body);
  } catch (error) {
    toast(`Cannot mate: ${(error as Error).message}`);
  }
}

function addMate(id: number, kind: MateKind, a: Body, b: Body, offset = 0, conflict = false): void {
  const label = `${MATES[kind].name}: ${a.name}, ${b.name}`;
  const row = el("li", null, el("span", { className: "name", title: label }, label));
  if (kind === "coplanar") {
    const distance = el("input", { type: "number", step: "any", valueAsNumber: offset });
    distance.onchange = () => {
      if (!Number.isFinite(distance.valueAsNumber)) distance.valueAsNumber = 0;
      void physics.call.setMateDistance(id, distance.valueAsNumber);
    };
    row.append(el("label", { className: "edit" }, "Distance ", distance, " mm"));
  }
  if (kind !== "lock") {
    row.append(iconButton("flip", "Flip", "Flip", () => void physics.call.flipMate(id)));
  }
  row.append(
    iconButton("remove", "Remove", "Remove", () => {
      void physics.call.removeMate(id);
      forgetMate(id);
    }),
  );
  byId("mates").append(row);
  row.classList.toggle("conflict", conflict);
  mates.set(id, { bodies: [a.id, b.id], row, conflicts: conflict ? MAX_CONFLICTS + 1 : 0 });
  updatePanels();
}

/** How many times in a row a mate may be reported as not satisfied yet before it is marked. */
const MAX_CONFLICTS = 5;

/**
 * Marks the mates that have not been satisfied for a while, or when everything has come to rest. While paused, a mate
 * can only become satisfied.
 */
function showConflicts(ids: number[], idle: boolean): void {
  for (const [id, mate] of mates) {
    if (paused && ids.includes(id)) continue;
    mate.conflicts = ids.includes(id) ? mate.conflicts + 1 : 0;
    mate.row.classList.toggle("conflict", mate.conflicts > (idle ? 0 : MAX_CONFLICTS));
  }
}

function forgetMate(id: number): void {
  mates.get(id)?.row.remove();
  mates.delete(id);
  updatePanels();
}

// --------------------------------------------------------------------------------------------- input

function setPaused(value: boolean): void {
  paused = value;
  void physics.call.setPaused(paused);
  byId("pause").ariaPressed = String(paused);
  byId("pause").replaceChildren(icon(paused ? "play" : "pause"), paused ? "Resume" : "Pause");
}

function toggleContacts(): void {
  showContacts = !showContacts;
  byId("contacts").ariaPressed = String(showContacts);
  void physics.call.setShowContacts(showContacts);
  if (!showContacts) viewer.setContacts(new Float32Array());
}

// The list of parts covers a part of the view.
viewer.obscured = () => (byId("side").hidden ? 0 : innerWidth - byId("side").getBoundingClientRect().left);

const fit = () => viewer.fit(selected?.visible ? [selected.id] : undefined);

function setUpPointer(): void {
  const { canvas, navigation } = viewer;
  navigation.probe = async (x, y) => {
    const ray = navigation.ray(x, y);
    const hit = await cast(ray);
    return hit && ray.origin.addScaledVector(ray.direction, hit.distance);
  };
  navigation.onClick = async (x, y) => {
    if (held) return;
    if (mating) return clickFace(x, y);
    // It takes a while; nothing is selected until then, and the user may change it.
    select(null);
    const current = selection;
    const hit = await cast(navigation.ray(x, y));
    if (selection === current) select((hit && bodies.get(hit.body)) ?? null);
  };
  // The camera must not move when a part is being picked up.
  canvas.addEventListener("pointerdown", (e) => {
    if (e.button !== 0 || !(e.shiftKey || e.ctrlKey || e.metaKey)) return;
    e.stopImmediatePropagation();
    // Nothing can be picked up while mating.
    if (held || picking) release();
    else if (!mating) pickUp(e.clientX, e.clientY).catch((e: Error) => toast(e.message));
  }, { capture: true });
  canvas.addEventListener("pointermove", (e) => {
    if (picking) picking.pointer = [e.clientX, e.clientY];
    if (held && !e.buttons) dragHeld(e.clientX, e.clientY);
    if (mating && !e.buttons) void hoverFace(e.clientX, e.clientY);
  });
  canvas.addEventListener("wheel", (e) => {
    if (!held && !picking) return;
    e.preventDefault();
    e.stopImmediatePropagation();
    if (!held) return;
    const { position } = viewer.camera;
    const offset = held.target.clone().sub(position);
    moveHeld(offset.multiplyScalar(Math.exp(-wheelRotation(e) * 5e-4)).add(position));
  }, { capture: true, passive: false });
  canvas.addEventListener("contextmenu", (e) => e.preventDefault());
}

/** Letters are identified by what they type, unless it is not Latin, and everything else by the position. */
function keyOf(e: KeyboardEvent): string {
  return /^[a-z]$/i.test(e.key) ? `Key${e.key.toUpperCase()}` : e.code;
}

function setUpKeyboard(): void {
  const busy = (e: Event) =>
    (e.target instanceof Element && e.target.closest("input, select, textarea")) || document.querySelector(":modal, body[inert]");
  window.addEventListener("keydown", (e) => {
    const code = keyOf(e);
    if ((e.ctrlKey || e.metaKey) && (code === "KeyS" || code === "KeyO") && !document.querySelector(":modal")) {
      e.preventDefault();
      if (!e.repeat) byId(code === "KeyS" ? "save" : "open").click();
      return;
    }
    // Otherwise the field would keep receiving the keys.
    if ((code === "Enter" || code === "Escape") && e.target instanceof HTMLInputElement && !document.querySelector(":modal")) {
      return e.target.blur();
    }
    if (busy(e) || e.ctrlKey || e.metaKey || e.altKey) return;
    if (held && code in TURN_KEYS) {
      if (e.shiftKey && !e.repeat) turnHeld(code, Math.PI / 2);
      else if (!e.shiftKey) pressed.add(code);
      return;
    }
    if (code in MOVE_KEYS) {
      pressed.add(code);
      e.preventDefault();
      return;
    }
    if (e.repeat) return;
    const remove = () => selected && removeBody(selected);
    const actions: Record<string, () => void> = {
      Escape: () => (held || picking ? release() : mating ? stopMating() : select(null)),
      Space: () => setPaused(!paused),
      KeyG: toggleGrip,
      Digit1: () => startMating("coaxial"),
      Digit2: () => startMating("coplanar"),
      Digit3: () => startMating("parallel"),
      Digit4: () => startMating("lock"),
      KeyC: toggleContacts,
      KeyF: fit,
      Delete: remove,
      Backspace: remove, // This is what the key is called on laptops made by Apple.
      F1: helpDialog,
    };
    const action = e.key === "?" ? helpDialog : actions[code];
    if (action) {
      e.preventDefault();
      action();
    }
  });
  window.addEventListener("keyup", (e) => pressed.delete(keyOf(e)));
  window.addEventListener("blur", () => pressed.clear());
}

function setUpFiles(): void {
  const input = byId<HTMLInputElement>("files");
  byId("import").onclick = () => input.click();
  const sceneInput = byId<HTMLInputElement>("scene-file");
  byId("open").onclick = () => sceneInput.click();
  sceneInput.onchange = () => {
    void openScene(sceneInput.files![0]!);
    sceneInput.value = "";
  };
  const { navigation } = viewer;
  input.onchange = () => {
    const { x, y } = navigation.center;
    void importFiles([...input.files!], [x, y]);
    input.value = "";
  };
  const hint = byId("drop-hint");
  window.addEventListener("dragover", (e) => {
    e.preventDefault();
    hint.hidden = false;
  });
  window.addEventListener("dragleave", (e) => {
    if (!e.relatedTarget) hint.hidden = true;
  });
  window.addEventListener("drop", (e) => {
    e.preventDefault();
    hint.hidden = true;
    const files = [...(e.dataTransfer?.files ?? [])];
    // It is opened first, and the rest is added to it.
    const scene = files.find((f) => f.name.toLowerCase().endsWith(EXTENSION));
    const rest = files.filter((f) => f !== scene);
    void (scene ? openScene(scene) : Promise.resolve(true)).then((opened) => {
      if (!opened) return;
      // Do not lose it at the horizon.
      let point = navigation.ground(e.clientX, e.clientY);
      if (!point || point.distanceTo(navigation.center) > 2000) point = navigation.center;
      return importFiles(rest, [point.x, point.y]);
    });
  });
}

function setUpButtons(): void {
  for (const button of document.querySelectorAll<HTMLElement>("[data-icon]")) {
    button.prepend(icon(button.dataset["icon"] as IconName));
  }
  const actions = {
    save: () => void saveScene(),
    coaxial: () => startMating("coaxial"),
    coplanar: () => startMating("coplanar"),
    parallel: () => startMating("parallel"),
    lock: () => startMating("lock"),
    pause: () => setPaused(!paused),
    contacts: toggleContacts,
    fit,
    help: helpDialog,
  };
  for (const [id, action] of Object.entries(actions)) {
    const button = byId(id);
    button.onclick = () => {
      action();
      button.blur(); // Otherwise the space bar would press it again.
    };
  }
}

// --------------------------------------------------------------------------------------------- startup

/** Returns false if there is nothing new. */
function updatePoses(): boolean {
  const poses = physics.read(numSlots);
  if (poses) viewer.updatePoses(poses);
  return poses !== undefined;
}

viewer.onFrame = (dt) => {
  for (const code of pressed) {
    if (held && code in TURN_KEYS) turnHeld(code, TURN_SPEED * dt);
    const move = MOVE_KEYS[code];
    if (move) viewer.navigation.move(move[0] * MOVE_SPEED * dt, move[1] * MOVE_SPEED * dt);
  }
  updatePoses();
};

physics.onContacts = (contacts) => viewer.setContacts(showContacts ? contacts : new Float32Array());
physics.onStats = (stats) => {
  const state = paused ? "Paused" : stats.idle ? "At rest" : `Speed ${Math.round(stats.speed * 100)}%`;
  showConflicts(stats.conflicts, stats.idle);
  const share = stats.stepTime / stats.stepBudget;
  const details = stats.idle ? [] : [`CPU ${Math.round(100 * Math.min(share, 1))}%`, `${stats.contacts} contacts`];
  byId("status").textContent = [state, ...details, viewer.backend].join(" · ");
};
physics.onFailure = (message) => toast(`Simulation crashed, reload the page: ${message}`, "fatal");

async function start(): Promise<void> {
  await Promise.all([viewer.start(), physics.ready]);
  setUpPointer();
  setUpKeyboard();
  setUpFiles();
  setUpButtons();
  document.body.dataset["ready"] = "true";
}

start().catch((e: Error) => toast(`Cannot start: ${e.message}`, "fatal"));

// For experiments in the console of the browser, and for the tests.
Object.assign(window, { gerasim: { viewer, physics } });
