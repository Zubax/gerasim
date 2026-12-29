// The tools that make mates, and the list of the mates.

import {
  type Body,
  type Source,
  bodies,
  hideActive,
  inOrder,
  opacityAt,
  physics,
  select,
  setActive,
  setMateOwners,
  structureChanged,
  viewer,
} from "./app.ts";
import { type FacePick, pickFace, placeFace, showFace } from "./faces.ts";
import { checkpoint } from "./history.ts";
import type { Surface, Vec3 } from "./model.ts";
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
  lock: { name: "Lock", accepts: ["axis", "plane", "other"], hint: "any face" },
};

/** The parts whose faces are mated. The bodies that they belong to may change. */
export interface MatedPart {
  source: Source;
  part: number;
  /** Missing in the scenes that have been saved by the previous versions. */
  face: number | undefined;
}

interface Mate {
  kind: MateKind;
  parts: [MatedPart, MatedPart];
  row: HTMLLIElement;
  conflicts: number;
}

export const mates = new Map<number, Mate>();

const bodyOf = ({ source, part }: MatedPart): Body | undefined => source.owners[part];

setMateOwners((body) =>
  [...mates].flatMap(([id, { parts }]) => parts.filter((p) => bodyOf(p) === body).map((p): [number, number] => [id, p.part])),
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
    const { body, part, face, lift, point, direction, hit } = pick;
    const clear = [showFace(body, part, face, color, { lift })];
    if (kind === "coaxial" || kind === "parallel") {
      // Show what is going to be aligned.
      const off = new Vector3(...hit.point).distanceTo(new Vector3(...point));
      const length = 6 * off + viewer.pixelSize(viewer.toWorld(body.id, point)) * 80;
      clear.push(viewer.makeAxis(body.id, point, direction, length, color));
    }
    return () => clear.forEach((f) => f());
  };
  const ask = () => prompt(`${name}: click ${hint} of the ${first ? "moving" : "stationary"} part`);
  const choose = async (ray: Ray) => {
    if (!isActive(self)) return;
    const pick = await pickFace(ray);
    if (!pick || !isActive(self) || !pick.body.source.owners[pick.part] || !opacityAt(pick.body.source, pick.part)) return;
    if (!accepts.includes(pick.surface)) return toast(`Click ${hint}`, "info");
    if (!first) {
      first = { pick, clear: show(pick, FIRST) };
      return ask();
    }
    const before = first.pick;
    if (before.body === pick.body) {
      return toast(before.part === pick.part ? "Click another part" : "These are parts of one body, split it first", "info");
    }
    show(pick, SECOND)();
    useTool(null);
    try {
      await inOrder(async () => {
        // They may have been divided.
        if (![before, pick].every(({ body }) => bodies.has(body.id))) return;
        const cancel = checkpoint("world", { inTask: true });
        const id = await physics.call.addMate({ kind, a: feature(before), b: feature(pick) }).catch((error) => {
          cancel();
          throw error;
        });
        const parts = [before, pick].map(({ body, part, face }) => ({ source: body.source, part, face })) as Mate["parts"];
        // The mate disappears together with any of the parts.
        if (parts.every(bodyOf)) addMate(id, kind, parts);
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
      const { body, part } = first.pick;
      if (opacityAt(body.source, part) === 0 || body.source.owners[part] !== body) useTool(null);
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

function feature({ body, point, direction, surface }: FacePick): FeatureSpec {
  return { body: body.id, point: point as Vec3, direction, facing: surface === "plane" };
}

export function addMate(id: number, kind: MateKind, parts: Mate["parts"], offset = 0, conflict = false): void {
  const row = el("li", null, el("span", { className: "name" }));
  row.onclick = () => {
    useTool(null);
    if (active?.id === id) hideActive();
    else activate(id);
  };
  if (kind !== "lock") {
    row.append(iconButton("flip", "", "Flip", () => {
      checkpoint("world");
      void physics.call.flipMate(id);
    }));
  }
  row.append(iconButton("remove", "", "Remove", () => removeByUser(id)));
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

/** The one whose faces are highlighted. */
let active: { id: number; owners: (Body | undefined)[]; clear: () => void } | null = null;

function activate(id: number): void {
  // Otherwise it would look like the keys are about the selected parts.
  select([]);
  setActive({ hide: () => active?.clear(), remove: () => removeByUser(id) });
  const { kind, parts, row } = mates.get(id)!;
  const owners = parts.map(bodyOf);
  const marks = parts.flatMap(({ part, face }, i) => {
    if (face === undefined) return [];
    const [body, color] = [owners[i]!, i ? SECOND : FIRST];
    // They usually touch each other.
    const mark = showFace(body, part, face, color, { through: true });
    const { point, direction } = placeFace(body, part, face);
    const length = viewer.pixelSize(viewer.toWorld(body.id, point)) * 160;
    const hasAxis = kind === "coaxial" || kind === "parallel";
    return hasAxis ? [mark, viewer.makeAxis(body.id, point, direction, length, color)] : [mark];
  });
  row.classList.add("selected");
  const clear = () => {
    marks.forEach((f) => f());
    row.classList.remove("selected");
    active = null;
  };
  active = { id, owners, clear };
}

function removeByUser(id: number): void {
  checkpoint("world");
  void physics.call.removeMate(id);
  forgetMate(id);
}

/** The mates disappear along with the bodies, and the bodies may be divided. */
function updateMates(): void {
  for (const [id, { kind, parts, row }] of mates) {
    if (!parts.every(bodyOf)) {
      forgetMate(id);
      continue;
    }
    const name = row.querySelector<HTMLElement>(".name")!;
    name.textContent = name.title = `${MATES[kind].name}: ${parts.map((p) => bodyOf(p)!.name).join(", ")}`;
  }
  byId("mate-section").hidden = mates.size === 0;
  // The marks have disappeared along with the bodies that they were on.
  if (active && mates.get(active.id)!.parts.some((p, i) => bodyOf(p) !== active!.owners[i])) hideActive();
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
