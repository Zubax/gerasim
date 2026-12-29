// Undo and redo. Whatever the user is about to change is remembered in advance.

import { type Source, addDetail, bodies, detailsAdded, inOrder, isSettled, refresh, sources } from "./app.ts";
import { type SavedCuts, replaceCuts, saveCuts } from "./cuts.ts";
import { release } from "./holding.ts";
import { type SavedMeasurements, removeMeasurements, restoreMeasurements, saveMeasurements } from "./measuring.ts";
import { activeTool } from "./tools.ts";
import { byId, toast } from "./ui.ts";
import { type Moment, bringBack, capture } from "./world.ts";

/** What does not affect the simulation. */
interface Look {
  files: { source: Source; opacity: number[]; hidden: boolean[] }[];
  cuts: SavedCuts;
  measurements: SavedMeasurements;
}

interface Step {
  look: Look;
  /** Missing if only the look has been changed; everything keeps moving in this case. */
  world: Moment | null;
  /** Consecutive changes of the same thing are undone together. */
  key: string | undefined;
  time: number;
}

const MAX_STEPS = 100;
/** Changes that are made within this time of each other are consecutive, ms. */
const PAUSE = 1000;

const past: Step[] = [];
const future: Step[] = [];

export function captureLook(): Look {
  const files = [...sources].map((source) => ({ source, opacity: [...source.opacity], hidden: [...source.hidden] }));
  const indexOf = (source: Source) => files.findIndex((f) => f.source === source);
  return { files, cuts: saveCuts(indexOf), measurements: saveMeasurements(indexOf) };
}

const textOf = ({ files, ...rest }: Look) => JSON.stringify([files.map(({ source, ...look }) => [source.id, look]), rest]);

/**
 * To be called right before the user changes something: either only the `look`, or the bodies and the mates as well.
 * `inTask` tells that this is called by a task of `inOrder`. Returns a function that cancels this if nothing has changed.
 * This happens on its own if the look is still the same after the caller returns, unless the change is `lasting`.
 */
export function checkpoint(
  what: "look" | "world",
  { key, inTask = false, lasting = false }: { key?: string; inTask?: boolean; lasting?: boolean } = {},
): () => void {
  const last = past.at(-1);
  const time = performance.now();
  const undone = future.splice(0);
  if (key && last?.key === key && time - last.time < PAUSE) {
    last.time = time;
    update();
    return () => {};
  }
  // The bodies are being changed by something else, which is going to be undone along with this.
  if (!inTask && !isSettled()) {
    update();
    return () => {};
  }
  const step: Step = { look: captureLook(), world: what === "world" ? capture() : null, key, time };
  // It is reported when it is needed.
  step.world?.snapshot.catch(() => {});
  past.push(step);
  if (past.length > MAX_STEPS) past.shift();
  update();
  const cancel = () => {
    if (past.at(-1) !== step) return;
    past.pop();
    future.push(...undone);
    update();
  };
  if (what === "look" && !lasting) queueMicrotask(() => textOf(captureLook()) === textOf(step.look) && cancel());
  return cancel;
}

/** The change belongs to the last step, but whatever has been undone since then cannot be done again. */
export function continueStep(): void {
  future.length = 0;
  update();
}

export function clearHistory(): void {
  past.length = future.length = 0;
  update();
}

export const undo = () => (activeTool()?.back() ? Promise.resolve() : travel(past, future));
export const redo = () => travel(future, past);

function travel(from: Step[], to: Step[]): Promise<void> {
  release();
  return inOrder(async () => {
    const now = textOf(captureLook());
    let step = from.pop();
    // Something may have been changed back.
    while (step && !step.world && textOf(step.look) === now) step = from.pop();
    if (step) {
      to.push({ look: captureLook(), world: step.world && capture(), key: undefined, time: 0 });
      // Whatever the user does would affect the bodies that are being replaced.
      document.body.inert = step.world !== null;
      try {
        if (step.world) await bringBack(step.world);
        restoreLook(step.look);
      } catch (error) {
        from.push(step);
        to.pop();
        toast(`Cannot undo: ${(error as Error).message}`);
      } finally {
        document.body.inert = false;
      }
    }
    update();
  });
}

function restoreLook({ files, cuts, measurements }: Look): void {
  const present = captureLook();
  const isSame = (a: unknown, b: unknown) => JSON.stringify(a) === JSON.stringify(b);
  const list = files.map((f) => f.source);
  const isSameList = present.files.length === files.length && present.files.every(({ source }, i) => source === list[i]);
  for (const { source, opacity, hidden } of files) Object.assign(source, { opacity: [...opacity], hidden: [...hidden] });
  if (!isSameList || !isSame(present.cuts, cuts)) {
    replaceCuts(cuts, list);
  }
  if (!isSameList || !isSame(present.measurements, measurements)) {
    removeMeasurements();
    restoreMeasurements(measurements, list);
  }
  refresh();
}

// The bodies that have been removed or replaced get them too, because they may be brought back.
detailsAdded.connect((source, mesh) => {
  const known = [...past, ...future].flatMap((step) => step.world?.bodies.flatMap(({ body }) => body.pieces) ?? []);
  const gone = [...new Set(known)].filter((piece) => piece.source === source && bodies.get(piece.body.id) !== piece.body);
  gone.forEach((piece) => addDetail(piece, mesh));
});

function update(): void {
  byId<HTMLButtonElement>("undo").disabled = !past.length;
  byId<HTMLButtonElement>("redo").disabled = !future.length;
}
