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
import { icon } from "./icons.ts";
import type { Surface, Vec3 } from "./model.ts";
import type { FaceMateKind, FeatureSpec, MateKind, PathRow, PathSpec, PlacedSpec } from "./protocol.ts";
import { type Ray } from "./navigation.ts";
import { type Tool, activeTool, isActive, latest, useTool } from "./tools.ts";
import { byId, el, iconButton, prompt, toast } from "./ui.ts";
import { Vector3 } from "three/webgpu";

const NAMES: Record<MateKind, string> = {
  coaxial: "Coaxial",
  coplanar: "Coplanar",
  parallel: "Parallel",
  ball: "Ball",
  gear: "Gear",
  belt: "Belt",
  rack: "Rack",
  path: "Path",
};

/** What can be mated by hand in which way. The names are also the identifiers of the buttons. */
const TOOLS: Record<FaceMateKind, { accepts: Surface["kind"][]; hint: string }> = {
  coaxial: { accepts: ["axis", "plane"], hint: "a round or flat face" },
  coplanar: { accepts: ["plane"], hint: "a flat face" },
  parallel: { accepts: ["axis", "plane"], hint: "a round or flat face" },
};

/** The parts whose faces are mated. The bodies that they belong to may change. */
export interface MatedPart {
  source: Source;
  part: number;
  /** Missing if the mate is not about a certain one. */
  face?: number | undefined;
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

export function toggleMating(kind: FaceMateKind): void {
  useTool(activeTool()?.button === kind ? null : makeTool(kind));
}

const HOVER = 0xe08600;
const [FIRST, SECOND] = [0x2f6fed, 0x18a558];

function makeTool(kind: FaceMateKind): Tool {
  const { accepts, hint } = TOOLS[kind];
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
  const ask = () => prompt(`${NAMES[kind]}: click ${hint} of the ${first ? "moving" : "stationary"} part`);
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

function feature({ piece, point, direction, surface }: Pick<FacePick, "piece" | "point" | "direction"> & { surface?: Surface["kind"] }): FeatureSpec {
  const matrix = toBody(piece);
  return {
    body: piece.body.id,
    point: new Vector3(...point).applyMatrix4(matrix).toArray(),
    direction: new Vector3(...direction).transformDirection(matrix).toArray(),
    facing: surface === "plane",
  };
}

/**
 * A mate of two parts where they are, see `PlacedSpec` and `PathSpec`. The points and the axes are given in the coordinates of
 * the files that the parts are from, and the paths in those of the first one.
 */
export type PlacedMate = { parts: Mate["parts"] } & (
  | { kind: "path"; paths: PathRow[][] }
  | { kind: PlacedSpec["kind"]; points: [Vec3, Vec3]; axes: [Vec3, Vec3]; ratio?: number }
);

/** Returns nothing if one of the parts is not there anymore. */
function specOf(mate: PlacedMate): PlacedSpec | PathSpec | null {
  const [a, b] = mate.parts.map(pieceOf);
  if (!a || !b) return null;
  if (mate.kind === "path") return { kind: mate.kind, bodies: [a.body.id, b.body.id], place: toBody(a).toArray(), paths: mate.paths };
  const { kind, points, axes, ratio = 0 } = mate;
  const [first, second] = [a, b].map((piece, i) => feature({ piece, point: points[i]!, direction: axes[i]! }));
  return { kind, a: first!, b: second!, ratio };
}

/** The caller may change its own objects at any time. What the parts are from is still the same. */
function copyOf({ parts, ...rest }: PlacedMate): PlacedMate {
  return { ...structuredClone(rest), parts: parts.map((end) => ({ ...end })) } as PlacedMate;
}

/**
 * Adds the mates that hold already. Returns what is wrong with each of the others. A path begins wherever the parts are now, so
 * it is not noticed if they have been moved since the file was opened.
 */
export function addMatesInPlace(mates: PlacedMate[]): Promise<(string | null)[]> {
  const placed = mates.map(copyOf);
  return inOrder(async () => {
    const known = placed.flatMap((mate) => {
      const spec = specOf(mate);
      return spec ? [{ mate, spec }] : [];
    });
    const cancel = checkpoint("world", { inTask: true });
    const ids = await physics.call.addMatesInPlace(known.map(({ spec }) => spec)).catch((error) => {
      cancel();
      throw error;
    });
    if (ids.every((id) => typeof id === "string")) cancel();
    const results = new Map(known.map(({ mate }, i) => [mate, ids[i]!]));
    return placed.map((mate) => {
      const id = results.get(mate) ?? "no such part";
      if (typeof id === "string") return id;
      if (mate.parts.every(pieceOf)) addMate(id, mate.kind, mate.parts);
      return null;
    });
  });
}

const isByHand = (kind: MateKind): kind is FaceMateKind => kind in TOOLS;

export function addMate(id: number, kind: MateKind, parts: Mate["parts"], offset = 0, conflict = false): void {
  const row = el("li", null, icon(kind), el("span", { className: "name" }));
  row.onclick = () => {
    useTool(null);
    if (active?.id === id) hideActive();
    else activate(id);
  };
  if (isByHand(kind)) {
    const flip = iconButton("flip", "", "Flip", () => {
      checkpoint("world");
      void physics.call.flipMate(id);
    });
    row.append(flip);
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

/** The one whose faces or parts are highlighted, and what is highlighted. */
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
    if (face === undefined || !["coaxial", "parallel"].includes(kind)) return [mark];
    const { point, direction } = placeFace(source, part, face);
    const length = viewer.pixelSize(viewer.toWorld(piece.id, point)) * 160;
    return [mark, viewer.makeAxis(piece.id, point, direction, length, color)];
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
    name.textContent = name.title = `${NAMES[kind]}: ${parts.map((p) => nameOf(itemAt(p.source, p.part))).join(", ")}`;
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
