// The application: connects the input of the user to everything else.

import {
  canJoin,
  fit,
  invertSelection,
  isolate,
  joinSelected,
  openBodies,
  removeSelected,
  selectAll,
  showAll,
  splitLabel,
  splitSelected,
  toggleFixed,
  toggleTranslucent,
  toggleVisible,
} from "./actions.ts";
import {
  type Item,
  type PickedPart,
  bodies,
  hideActive,
  isSettled,
  isTinted,
  itemAt,
  itemsOf,
  numSelections,
  partSet,
  physics,
  pieceAt,
  removeActive,
  select,
  selection,
  sources,
  stateChanged,
  toggle,
  viewer,
} from "./app.ts";
import { addCut, skipHandle } from "./cuts.ts";
import { exportSelected } from "./exporting.ts";
import { cast } from "./faces.ts";
import { dragHeld, isBusy, isHolding, pickUp, pushHeld, release, toggleGrip, turnHeld } from "./holding.ts";
import { redo, undo } from "./history.ts";
import { describeSelection } from "./hints.ts";
import { type IconName, icon } from "./icons.ts";
import { importFiles } from "./importing.ts";
import { addMatesInPlace, showConflicts, toggleMating } from "./mating.ts";
import { clickDimension, isOverDimension, toggleMeasuring } from "./measuring.ts";
import { closeMenu, openMenu } from "./menu.ts";
import { type Ray, wheelRotation } from "./navigation.ts";
import { isPaused, setOrthographic, setPaused, setShowBodies, setShowEdges, setShowGrid, updatePoses } from "./playback.ts";
import { openScene, saveScene, sceneReady } from "./saving.ts";
import { EXTENSION } from "./scene.ts";
import { activeTool, useTool } from "./tools.ts";
import { componentAt, drill, reveal, setUpDivider } from "./tree.ts";
import { reportBug, showVersion } from "./report.ts";
import { byId, helpDialog, hint, toast } from "./ui.ts";

const IS_MAC = /Mac/.test(navigator.platform);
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

const pressed = new Set<string>();
let showContacts = false;

function togglePause(): void {
  setPaused(!isPaused());
}

function toggleContacts(): void {
  showContacts = !showContacts;
  byId("contacts").ariaPressed = String(showContacts);
  void physics.call.setShowContacts(showContacts);
  if (!showContacts) viewer.setContacts(new Float32Array());
}

/** The buttons of the toolbar; the tools let go of whatever is held. */
const COMMANDS = {
  save: () => void saveScene(),
  export: () => void exportSelected(),
  undo: () => sceneReady() && void undo(),
  redo: () => sceneReady() && void redo(),
  coaxial: () => startTool(() => toggleMating("coaxial")),
  coplanar: () => startTool(() => toggleMating("coplanar")),
  parallel: () => startTool(() => toggleMating("parallel")),
  glue: () => afterClicks(() => void joinSelected()),
  split: () => afterClicks(() => void splitSelected()),
  measure: () => startTool(toggleMeasuring),
  cut: () => afterClicks(addCut),
  pause: togglePause,
  contacts: toggleContacts,
  bodies: () => setShowBodies(!isTinted),
  edges: () => setShowEdges(!viewer.showEdges),
  grid: () => setShowGrid(!viewer.showGrid),
  ortho: () => setOrthographic(!viewer.navigation.orthographic),
  "show-all": showAll,
  fit: () => afterClicks(fit),
  bug: () => reportBug(viewer.graphics),
  help: helpDialog,
};

function startTool(start: () => void): void {
  release();
  // The handle of a cut would be in the way, and the marks of a dimension would look like what is being picked.
  hideActive();
  start();
}

/** Cancels whatever is going on, one thing at a time. */
function escape(): void {
  if (closeMenu()) return;
  if (isBusy()) release();
  else if (activeTool()) useTool(null);
  else if (!hideActive()) select([]);
}

/** Removes the cut that is being moved, the highlighted dimension, or what is selected. */
function remove(): void {
  if (!removeActive()) removeSelected();
}

/** The clicks are processed one after another, because the simulation answers later. */
let clicks = Promise.resolve();
/** How many times something has been selected by them, see `numSelections`. */
let numPicked = 0;
/** The value of `numSelections` after the last one of them. */
let lastPicked = 0;

/** Does something to what is selected; what has just been clicked may not be selected yet. */
function afterClicks(action: () => void): void {
  const others = numSelections - numPicked;
  clicks = clicks.then(() => {
    // This is not about what the user has selected in the meantime.
    if (others === numSelections - numPicked) action();
  });
}

let pointer: { x: number; y: number; isPressed: boolean } | null = null;
/** See `Navigation.moves`. */
let seenMoves = 0;

/** If the camera has moved, there may be something else under the pointer. */
function updateHover(): void {
  const { moves, isTurning } = viewer.navigation;
  if (moves === seenMoves || isTurning || !pointer || pointer.isPressed) return;
  seenMoves = moves;
  hover(pointer.x, pointer.y);
}

function hover(x: number, y: number): void {
  activeTool()?.hover(x, y);
  viewer.canvas.style.cursor = !isBusy() && !activeTool() && isOverDimension(x, y) ? "pointer" : "";
}

function setUpPointer(): void {
  const { canvas, navigation } = viewer;
  navigation.probe = async (x, y) => {
    const ray = navigation.ray(x, y);
    const hit = await cast(ray);
    return hit && ray.origin.addScaledVector(ray.direction, hit.distance);
  };
  /** Returns nothing if the user has already done something else, and null if there is nothing. */
  const pickPart = async (ray: Ray, others: number) => {
    const hit = await cast(ray);
    const found = hit && pieceAt(hit);
    if (others !== numSelections - numPicked) return undefined;
    return found ?? null;
  };
  /** The items include the part that has been picked, if any. */
  const choose = (change: (items: Item[]) => void, items: Item[], picked: PickedPart | null) => {
    numPicked++;
    change(items);
    lastPicked = numSelections;
    if (picked) reveal(items.length > 1 ? itemAt(picked.piece.source, picked.part) : items[0]!);
  };
  const enqueue = (x: number, y: number, process: (ray: Ray, others: number) => Promise<void>) => {
    const [ray, others] = [navigation.ray(x, y), numSelections - numPicked];
    clicks = clicks.then(() => process(ray, others)).catch(() => {});
  };
  navigation.onClick = (x, y, add) => {
    if (isHolding()) return;
    const tool = activeTool();
    if (tool) return tool.click(x, y);
    if (clickDimension(x, y)) return;
    enqueue(x, y, async (ray, others) => {
      const picked = await pickPart(ray, others);
      if (picked === undefined) return;
      if (!add) return choose(select, picked ? drill(picked) : [], picked);
      if (picked) choose(toggle, openBodies().includes(picked.piece.body) ? [componentAt(picked)] : itemsOf(picked.piece.body), picked);
    });
  };
  navigation.onMenu = (x, y) => {
    if (isBusy() || activeTool()) return;
    enqueue(x, y, async (ray, others) => {
      const picked = await pickPart(ray, others);
      if (picked === undefined) return;
      // The menu is for what is selected if this is where it has been opened.
      const isSelected = picked && partSet(selection.values()).get(picked.piece.source)?.has(picked.part);
      if (!isSelected) choose(select, picked ? itemsOf(picked.piece.body) : [], picked);
      openMenu(x, y);
    });
  };
  canvas.addEventListener("pointerdown", (e) => {
    if (e.button === 0 && !activeTool() && isOverDimension(e.clientX, e.clientY)) skipHandle();
    if (e.button !== 0 || !e.shiftKey) return;
    // The camera must not move.
    e.stopImmediatePropagation();
    // Nothing can be picked up while a tool is in use.
    if (isBusy()) release();
    else if (!activeTool()) pickUp(e.clientX, e.clientY).catch((e: Error) => toast(e.message));
  }, { capture: true });
  canvas.addEventListener("pointermove", (e) => {
    if (e.buttons) return;
    dragHeld(e.clientX, e.clientY);
    hover(e.clientX, e.clientY);
  });
  for (const type of ["pointermove", "pointerdown", "pointerup"] as const) {
    canvas.addEventListener(type, ({ clientX: x, clientY: y, buttons }) => (pointer = { x, y, isPressed: buttons > 0 }), { capture: true });
  }
  canvas.addEventListener("pointerleave", () => (pointer = null));
  canvas.addEventListener("wheel", (e) => {
    if (!isBusy()) return;
    e.preventDefault();
    e.stopImmediatePropagation();
    pushHeld(Math.exp(-wheelRotation(e) * 5e-4));
  }, { capture: true, passive: false });
  canvas.addEventListener("contextmenu", (e) => e.preventDefault());
}

/** Letters are identified by what they type, unless it is not Latin, and everything else by the position. */
function keyOf(e: KeyboardEvent): string {
  return /^[a-z]$/i.test(e.key) ? `Key${e.key.toUpperCase()}` : e.code;
}

/** The keys that do something to what is selected. */
const ON_SELECTION = new Set(["KeyH", "KeyI", "KeyL", "KeyT", "Delete", "Backspace"]);

function setUpKeyboard(): void {
  const isTyping = (e: Event) =>
    e.target instanceof Element && e.target.closest("input:not([type=range]), select, textarea") !== null;
  const isBlocked = () => document.querySelector(":modal, body[inert]") !== null;
  window.addEventListener("keydown", (e) => {
    const code = keyOf(e);
    if ((e.ctrlKey || e.metaKey) && (code === "KeyS" || code === "KeyO") && !document.querySelector(":modal")) {
      e.preventDefault();
      if (!e.repeat) byId(code === "KeyS" ? "save" : "open").click();
      return;
    }
    // The previous step may be in progress, which blocks everything else.
    if ((e.ctrlKey || e.metaKey) && (code === "KeyZ" || code === "KeyY") && !isTyping(e) && !document.querySelector(":modal")) {
      e.preventDefault();
      closeMenu();
      afterClicks(code === "KeyY" || e.shiftKey ? COMMANDS.redo : COMMANDS.undo);
      return;
    }
    if ((e.ctrlKey || e.metaKey) && !e.shiftKey && (code === "KeyA" || code === "KeyI") && !isTyping(e) && !isBlocked()) {
      e.preventDefault();
      closeMenu();
      if (e.repeat) return;
      afterClicks(() => {
        numPicked++;
        if (code === "KeyA") selectAll();
        else invertSelection();
      });
      return;
    }
    // Otherwise the field would keep receiving the keys.
    if ((code === "Enter" || code === "Escape") && isTyping(e) && !isBlocked()) {
      return (e.target as HTMLElement).blur();
    }
    if (isTyping(e) || isBlocked() || e.ctrlKey || e.metaKey || e.altKey) return;
    // The arrows move the slider that has the focus.
    if (code.startsWith("Arrow") && e.target instanceof HTMLInputElement) return;
    if (isHolding() && code in TURN_KEYS) {
      const [axis, sign] = TURN_KEYS[code]!;
      if (e.shiftKey && !e.repeat) turnHeld(axis, (sign * Math.PI) / 2);
      else if (!e.shiftKey) pressed.add(code);
      return;
    }
    if (code in MOVE_KEYS) {
      pressed.add(code);
      e.preventDefault();
      return;
    }
    if (e.repeat) return;
    // Some of these keys turn the part that is held.
    const align = (axis: "x" | "y" | "z") => () => isBusy() || viewer.navigation.align(axis, e.shiftKey);
    const actions: Record<string, () => void> = {
      Escape: escape,
      Space: togglePause,
      KeyM: COMMANDS.measure,
      KeyC: COMMANDS.cut,
      KeyN: toggleContacts,
      KeyO: COMMANDS.ortho,
      KeyG: e.shiftKey ? COMMANDS.glue : isHolding() ? toggleGrip : COMMANDS.grid,
      KeyB: COMMANDS.bodies,
      KeyE: COMMANDS.edges,
      KeyF: COMMANDS.fit,
      KeyX: align("x"),
      KeyY: align("y"),
      KeyZ: align("z"),
      KeyH: () => (e.shiftKey ? showAll() : toggleVisible()),
      KeyI: () => selection.size && isolate(),
      KeyL: () => toggleFixed(),
      KeyP: COMMANDS.split,
      KeyT: () => toggleTranslucent(),
      Delete: remove,
      // This is what the key is called on laptops made by Apple. Elsewhere it is only for correcting numbers.
      ...(IS_MAC && { Backspace: remove }),
      F1: helpDialog,
    };
    const mates: typeof actions = {
      KeyC: COMMANDS.coaxial,
      KeyO: COMMANDS.coplanar,
      KeyP: COMMANDS.parallel,
    };
    const mate = e.shiftKey ? mates[code] : undefined;
    const action = e.key === "?" ? helpDialog : (mate ?? actions[code]);
    if (action) {
      e.preventDefault();
      if (code === "Escape") return action();
      closeMenu();
      if (!mate && ON_SELECTION.has(code)) afterClicks(action);
      else action();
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
  for (const [id, action] of Object.entries(COMMANDS)) {
    const button = byId(id);
    button.onclick = () => {
      action();
      button.blur(); // Otherwise the space bar would press it again.
    };
  }
}

viewer.onFrame = (dt) => {
  for (const code of pressed) {
    const [axis, sign] = TURN_KEYS[code] ?? [];
    if (isHolding() && axis) turnHeld(axis, sign! * TURN_SPEED * dt);
    const move = MOVE_KEYS[code];
    if (move) viewer.navigation.move(move[0] * MOVE_SPEED * dt, move[1] * MOVE_SPEED * dt);
  }
  updatePoses();
};
// After the dimensions have been moved.
viewer.beforeRender.push(updateHover);

physics.onContacts = (contacts) => viewer.setContacts(showContacts ? contacts : new Float32Array());
physics.onStats = (stats) => {
  showConflicts(stats.conflicts, stats.idle, isPaused());
  const share = stats.stepTime / stats.stepBudget;
  const [speed, load] = [stats.speed, Math.min(share, 1)].map((x) => `${Math.round(100 * x)}%`);
  const status = byId("status");
  status.textContent = isPaused() ? "Paused" : `Speed ${speed} · CPU ${load} · ${stats.contacts} contacts`;
  // There is nothing to tell if everything is at rest.
  status.hidden = stats.idle && !isPaused();
};
physics.onFailure = (message) => toast(`The simulation has crashed. Reload the page (${message})`, "fatal");
viewer.onLost = () => toast("The connection to the graphics card is lost. Save the scene and reload the page", "fatal");
viewer.onError = (message) => toast(`The graphics card does not cope, the view may be wrong: ${message}`);

// Nothing is saved automatically.
window.addEventListener("beforeunload", (e) => bodies.size > 0 && e.preventDefault());

stateChanged.connect(() => {
  byId<HTMLButtonElement>("export").disabled = !selection.size;
  byId<HTMLButtonElement>("glue").disabled = !canJoin();
  byId<HTMLButtonElement>("split").disabled = !splitLabel();
  hint(describeSelection(lastPicked === numSelections));
});

export async function start(): Promise<void> {
  await Promise.all([viewer.start(), physics.ready]);
  setUpPointer();
  setUpKeyboard();
  setUpFiles();
  setUpButtons();
  setUpDivider();
  showVersion();
  byId("empty").firstElementChild!.textContent = "Drop STEP, STL, or 3MF files here";
  byId("toolbar").inert = false;
  document.body.dataset["ready"] = "true";
}

// For experiments in the console of the browser, and for the tests.
Object.assign(window, { gerasim: { viewer, physics, isSettled, sources, addMatesInPlace } });
