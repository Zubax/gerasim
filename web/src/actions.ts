// What the user can do with the selected parts, no matter whether from the menu, the panel, or the keyboard.

import {
  type Body,
  type PartSet,
  allParts,
  bodiesOf,
  bodyDisturbed,
  divide,
  divisionOf,
  itemOf,
  keyOf,
  opacityOf,
  partSet,
  physics,
  refresh,
  removeBody,
  select,
  selection,
  setOpacity,
  viewer,
} from "./app.ts";
import { addCut } from "./cuts.ts";
import { toast } from "./ui.ts";

/** Opacity of the parts that are shown but not in the way. */
export const TRANSLUCENT = 0.3;

const current = (): PartSet => partSet(selection.values());

/** The selected bodies, except for those that are selected in part. */
export function wholeBodies(parts = current()): Body[] {
  return bodiesOf(parts).filter(({ source, parts: own }) => own.every((p) => parts.get(source)!.has(p)));
}

export function toggleVisible(parts = current()): void {
  setOpacity(parts, opacityOf(parts) > 0 ? 0 : 1);
}

export function toggleTranslucent(parts = current()): void {
  setOpacity(parts, opacityOf(parts) === 1 ? TRANSLUCENT : 1);
}

/** The translucent parts stay so. */
export function showAll(): void {
  const hidden = [...allParts()].map(([s, set]) => [s, new Set([...set].filter((p) => s.opacity[p] === 0))] as const);
  setOpacity(new Map(hidden), 1);
}

/** Hides everything else. */
export function isolate(parts = current()): void {
  const others = [...allParts()].map(([s, set]) => [s, new Set([...set].filter((p) => !parts.get(s)?.has(p)))] as const);
  if (opacityOf(parts) === 0) setOpacity(parts, 1);
  setOpacity(new Map(others), 0);
}

export function fit(): void {
  const parts = current();
  const boxes = bodiesOf(parts).flatMap((body) => viewer.boxes(body.id, parts.get(body.source)));
  viewer.fit(boxes.length ? boxes : undefined);
}

export function toggleFixed(bodies = wholeBodies()): void {
  const fixed = !bodies.every((b) => b.fixed);
  for (const body of bodies) {
    // This also makes the simulation let it go.
    bodyDisturbed.emit(body);
    body.fixed = fixed;
    void physics.call.setFixed(body.id, fixed);
  }
  refresh();
}

export function removeSelected(): void {
  wholeBodies().forEach(removeBody);
}

export function canDivide(body: Body): boolean {
  return divisionOf(body).length > 1;
}

/** Bodies that are being divided. */
const dividing = new Set<Body>();

/** Replaces the selected bodies with their components. */
export async function divideSelected(): Promise<void> {
  const chosen = wholeBodies().filter((b) => canDivide(b) && !dividing.has(b));
  if (!chosen.length) return;
  chosen.forEach((b) => dividing.add(b));
  try {
    const added = await Promise.all(chosen.map(divide));
    // The user may have selected something else in the meantime.
    chosen.forEach((body, i) => {
      if (selection.delete(keyOf(itemOf(body)))) select(added[i]!.map(itemOf), true);
    });
  } catch (error) {
    toast(`Cannot split: ${(error as Error).message}`);
  } finally {
    chosen.forEach((b) => dividing.delete(b));
  }
}

export function cutSelected(): void {
  addCut();
}
