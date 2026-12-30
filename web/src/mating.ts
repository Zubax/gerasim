// The tools that make mates, and the list of the mates.

import {
  type Piece,
  type Source,
  bodies,
  hideActive,
  inOrder,
  itemAt,
  nameOf,
  opacityAt,
  physics,
  select,
  setActive,
  setMateEnds,
  stateChanged,
  structureChanged,
  toBody,
  viewer,
} from "./app.ts";
import { type FacePick, pickFace, placeFace, showFace } from "./faces.ts";
import { checkpoint } from "./history.ts";
import type { Surface } from "./model.ts";
import type { FeatureSpec, MateKind } from "./protocol.ts";
import { type Ray } from "./navigation.ts";
import { type Tool, activeTool, isActive, latest, useTool } from "./tools.ts";
import { byId, el, iconButton, prompt, toast } from "./ui.ts";
import { Vector3 } from "three/webgpu";

/** What can be mated in which way. The names are also the identifiers of the buttons. */
const MATES: Record<MateKind, { name: string; accepts: Surface["kind"][]; hint: string }> = {
  coaxial: { name: "Coaxial", accepts: ["axis", "plane"], hint: "a round or flat face" },
  coplanar: { name: "Coplanar", accepts: ["plane"], hint: "a flat face" },
  parallel: { name: "Parallel", accepts: ["axis", "plane"], hint: "a round or flat face" },
};

/** The parts whose faces are mated. The bodies that they belong to may change. */
export interface MatedPart {
  source: Source;
  part: number;
  face: number;
}

interface Mate {
  kind: MateKind;
  parts: [MatedPart, MatedPart];
  row: HTMLLIElement;
  conflicts: number;
}

export const mates = new Map<number, Mate>();

const pieceOf = ({ source, part }: MatedPart): Piece | undefined => source.owners[part];

setMateEnds((body) =>
  [...mates].flatMap(([mate, { parts }]) => parts.flatMap((p, end) => (pieceOf(p)?.body === body ? { mate, end, source: p.source, part: p.part } : []))),
);

export function toggleMating(kind: MateKind): void {
  useTool(activeTool()?.button === kind ? null : makeTool(kind));
}

const HOVER = 0xe08600;
const [FIRST, SECOND] = [0x2f6fed, 0x18a558];

function makeTool(kind: MateKind): Tool {
  const { name, accepts, hint } = MATES[kind];
  let hovered: (() => void) | null = null;
  let first: { pick: FacePick; clear: () => void } | null = null;
  /** The clicks are processed one after another. */
  let clicks = Promise.resolve();
  const show = (pick: FacePick, color: number): (() => void) => {
    const { piece, part, face, lift, point, direction, at } = pick;
    const clear = [showFace(piece, part, face, color, { lift })];
    if (kind === "coaxial" || kind === "parallel") {
      // Show what is going to be aligned.
      const off = new Vector3(...at).distanceTo(new Vector3(...point));
      const length = 6 * off + viewer.pixelSize(viewer.toWorld(piece.id, point)) * 80;
      clear.push(viewer.makeAxis(piece.id, point, direction, length, color));
    }
    return () => clear.forEach((f) => f());
  };
  const ask = () => prompt(`${name}: click ${hint} of the ${first ? "moving" : "stationary"} part`);
  const choose = async (ray: Ray) => {
    if (!isActive(self)) return;
    const pick = await pickFace(ray);
    if (!pick || !isActive(self) || !pick.piece.source.owners[pick.part] || !opacityAt(pick.piece.source, pick.part)) return;
    if (!accepts.includes(pick.surface)) return toast(`Click ${hint}`, "info");
    if (!first) {
      first = { pick, clear: show(pick, FIRST) };
      return ask();
    }
    const before = first.pick;
    if (before.piece.body === pick.piece.body) {
      return toast(before.piece === pick.piece && before.part === pick.part ? "Click another part" : "These are parts of one body, split it first", "info");
    }
    show(pick, SECOND)();
    useTool(null);
    try {
      await inOrder(async () => {
        // They may have been divided.
        if (![before, pick].every(({ piece: { body } }) => bodies.get(body.id) === body)) return;
        const cancel = checkpoint("world", { inTask: true });
        const id = await physics.call.addMate({ kind, a: feature(before), b: feature(pick) }).catch((error) => {
          cancel();
          throw error;
        });
        const parts = [before, pick].map(({ piece, part, face }) => ({ source: piece.source, part, face })) as Mate["parts"];
        // The mate disappears together with any of the parts.
        if (parts.every(pieceOf)) addMate(id, kind, parts);
      });
    } catch (error) {
      toast(`Cannot mate: ${(error as Error).message}`);
    }
  };
  const self: Tool = {
    button: kind,
    hover: latest(async (x, y) => {
      const pick = await pickFace(viewer.navigation.ray(x, y));
      hovered?.();
      hovered = pick && isActive(self) && accepts.includes(pick.surface) ? show(pick, HOVER) : null;
    }),
    click(x, y) {
      // The camera may move before it is processed.
      const ray = viewer.navigation.ray(x, y);
      clicks = clicks.then(() => choose(ray));
    },
    check() {
      // The mark appears again when the pointer moves.
      hovered?.();
      hovered = null;
      if (!first) return;
      const { piece, part } = first.pick;
      if (opacityAt(piece.source, part) === 0 || piece.source.owners[part] !== piece) useTool(null);
    },
    back() {
      if (!first) return false;
      first.clear();
      first = null;
      ask();
      return true;
    },
    stop() {
      hovered?.();
      first?.clear();
      hovered = first = null;
    },
  };
  // The button is not pressed until the tool is in use.
  queueMicrotask(() => isActive(self) && ask());
  return self;
}

function feature({ piece, point, direction, surface }: FacePick): FeatureSpec {
  const matrix = toBody(piece);
  return {
    body: piece.body.id,
    point: new Vector3(...point).applyMatrix4(matrix).toArray(),
    direction: new Vector3(...direction).transformDirection(matrix).toArray(),
    facing: surface === "plane",
  };
}

export function addMate(id: number, kind: MateKind, parts: Mate["parts"], offset = 0, conflict = false): void {
  const row = el("li", null, el("span", { className: "name" }));
  row.onclick = () => {
    useTool(null);
    if (active?.id === id) hideActive();
    else activate(id);
  };
  row.append(
    iconButton("flip", "", "Flip", () => {
      checkpoint("world");
      void physics.call.flipMate(id);
    }),
    iconButton("remove", "", "Remove", () => removeByUser(id)),
  );
  if (kind === "coplanar") {
    const distance = el("input", { type: "number", step: "any", valueAsNumber: offset });
    distance.onchange = () => {
      if (!Number.isFinite(distance.valueAsNumber)) distance.valueAsNumber = 0;
      checkpoint("world");
      void physics.call.setMateDistance(id, distance.valueAsNumber);
    };
    const edit = el("label", { className: "edit" }, "Distance ", distance, " mm");
    edit.onclick = (e) => e.stopPropagation();
    row.append(edit);
  }
  byId("mates").append(row);
  row.classList.toggle("conflict", conflict);
  mates.set(id, { kind, parts, row, conflicts: conflict ? MAX_CONFLICTS + 1 : 0 });
  updateMates();
}

/** The one whose faces are highlighted, and what is highlighted. */
let active: { id: number; ends: string; clear: () => void } | null = null;

/** The ends of the mate that can be seen now. Whatever is hidden is not highlighted. */
function endsOf(id: number): { piece: Piece; end: MatedPart; color: number }[] {
  return mates.get(id)!.parts.flatMap((end, i) => {
    const piece = pieceOf(end);
    return piece && opacityAt(end.source, end.part) ? { piece, end, color: i ? SECOND : FIRST } : [];
  });
}

function activate(id: number): void {
  // Otherwise it would look like the keys are about the selected parts.
  select([]);
  setActive({ hide: () => deactivate(), remove: () => removeByUser(id) });
  mates.get(id)!.row.classList.add("selected");
  highlight(id);
}

function deactivate(): void {
  if (!active) return;
  active.clear();
  mates.get(active.id)?.row.classList.remove("selected");
  active = null;
}

function highlight(id: number): void {
  const { kind } = mates.get(id)!;
  const ends = endsOf(id);
  const marks = ends.flatMap(({ piece, end: { source, part, face }, color }) => {
    // They usually touch each other.
    const mark = showFace(piece, part, face, color, { through: true });
    const { point, direction } = placeFace(source, part, face);
    const length = viewer.pixelSize(viewer.toWorld(piece.id, point)) * 160;
    const hasAxis = kind === "coaxial" || kind === "parallel";
    return hasAxis ? [mark, viewer.makeAxis(piece.id, point, direction, length, color)] : [mark];
  });
  active = { id, ends: keyOf(ends), clear: () => marks.forEach((f) => f()) };
}

const keyOf = (ends: ReturnType<typeof endsOf>) => ends.map(({ piece, color }) => `${piece.id} ${color}`).join();

/** The parts may have been hidden, or they may belong to other bodies now, which have no marks yet. */
function updateHighlight(): void {
  if (!active || keyOf(endsOf(active.id)) === active.ends) return;
  active.clear();
  highlight(active.id);
}

stateChanged.connect(updateHighlight);

function removeByUser(id: number): void {
  checkpoint("world");
  void physics.call.removeMate(id);
  forgetMate(id);
}

/** The mates disappear along with the bodies. If both ends are in the same body, they are waiting for it to be split. */
function updateMates(): void {
  for (const [id, { kind, parts, row }] of mates) {
    const [a, b] = parts.map((p) => pieceOf(p)?.body);
    if (!a || !b) {
      forgetMate(id);
      continue;
    }
    const name = row.querySelector<HTMLElement>(".name")!;
    name.textContent = name.title = `${MATES[kind].name}: ${parts.map((p) => nameOf(itemAt(p.source, p.part))).join(", ")}`;
    row.classList.toggle("inner", a === b);
    row.title = a === b ? "It has no effect while the parts are glued together" : "";
  }
  byId("mate-section").hidden = mates.size === 0;
}

structureChanged.connect(updateMates);

function forgetMate(id: number): void {
  if (active?.id === id) hideActive();
  mates.get(id)?.row.remove();
  mates.delete(id);
  byId("mate-section").hidden = mates.size === 0;
}

/** Their bodies are going to be replaced. */
export function forgetMates(): void {
  [...mates.keys()].forEach(forgetMate);
}

/** How many times in a row a mate may be reported as not satisfied yet before it is marked. */
const MAX_CONFLICTS = 5;

/**
 * Marks the mates that have not been satisfied for a while, or when everything has come to rest. While paused, a mate
 * can only become satisfied.
 */
export function showConflicts(ids: number[], idle: boolean, paused: boolean): void {
  for (const [id, mate] of mates) {
    if (paused && ids.includes(id)) continue;
    mate.conflicts = ids.includes(id) ? mate.conflicts + 1 : 0;
    mate.row.classList.toggle("conflict", mate.conflicts > (idle ? 0 : MAX_CONFLICTS));
  }
}
