// What the user can do with the selected parts, no matter whether from the menu, the panel, or the keyboard.

import {
  type Body,
  type PartSet,
  allParts,
  bodies,
  bodiesOf,
  bodyDisturbed,
  divide,
  divisionOf,
  inOrder,
  hide,
  itemOf,
  keyOf,
  opacityOf,
  partSet,
  physics,
  refresh,
  removeBodies,
  select,
  selection,
  setOpacity,
  show,
  stateChanged,
  viewer,
} from "./app.ts";
import { checkpoint } from "./history.ts";
import type { MassSpec } from "./protocol.ts";
import { toast } from "./ui.ts";

/** Opacity of the parts that one can see through. */
const TRANSLUCENT = 0.3;
const BARELY_VISIBLE = 0.25;

const current = (): PartSet => partSet(selection.values());

/** The selected bodies, except for those that are selected in part. */
export function wholeBodies(parts = current()): Body[] {
  return bodiesOf(parts).filter(({ source, parts: own }) => own.every((p) => parts.get(source)!.has(p)));
}

/** The same, but tells the user if there are none. */
function chosenBodies(): Body[] {
  const bodies = wholeBodies();
  if (!bodies.length && selection.size) toast("Only for whole bodies: split it, or select all of it", "info");
  return bodies;
}

/** No body is selected in part, so it is possible to edit what is selected. */
export function areAllWhole(parts = current()): boolean {
  const whole = wholeBodies(parts);
  return whole.length > 0 && whole.length === bodiesOf(parts).length;
}

/** Including the hidden ones. */
export function selectAll(): void {
  select([...bodies.values()].map(itemOf));
}

/** Selects the bodies that are not selected, not even in part. */
export function invertSelection(): void {
  const chosen = new Set(bodiesOf(current()));
  select([...bodies.values()].filter((b) => !chosen.has(b)).map(itemOf));
}

export function toggleVisible(parts = current()): void {
  checkpoint("look");
  if (opacityOf(parts) > 0) hide(parts);
  else show(parts);
}

export function toggleTranslucent(parts = current()): void {
  checkpoint("look");
  setOpacity(parts, opacityOf(parts) === 1 ? TRANSLUCENT : 1);
}

/** Including the parts that can hardly be seen. */
export function showAll(): void {
  checkpoint("look");
  const parts = allParts();
  for (const [source, set] of parts) {
    for (const part of set) if (source.opacity[part]! < BARELY_VISIBLE) source.opacity[part] = 1;
  }
  show(parts);
}

/** Hides everything else. */
export function isolate(): void {
  checkpoint("look");
  const parts = current();
  const others = [...allParts()].map(([s, set]) => [s, new Set([...set].filter((p) => !parts.get(s)?.has(p)))] as const);
  for (const item of selection.values()) {
    const own = partSet([item]);
    if (opacityOf(own) === 0) show(own);
  }
  hide(new Map(others));
}

export function fit(parts = current()): void {
  const boxes = bodiesOf(parts).flatMap((body) => viewer.boxes(body.id, parts.get(body.source)));
  viewer.fit(boxes.length ? boxes : undefined);
}

export function toggleFixed(): void {
  const bodies = chosenBodies();
  if (bodies.length) checkpoint("world");
  const fixed = !bodies.every((b) => b.fixed);
  for (const body of bodies) {
    // This also makes the simulation let it go.
    bodyDisturbed.emit(body);
    body.fixed = fixed;
    void physics.call.setFixed(body.id, fixed);
  }
  refresh();
}

/** Sets the density, kg/m³, or the total mass, g. In the latter case, the bodies keep their proportions. */
export async function setMass(bodies: Body[], { value, total }: MassSpec): Promise<void> {
  await inOrder(async () => {
    // They may have been divided in the meantime.
    const owners = bodies.flatMap(({ source, parts }) => parts.map((p) => source.owners[p]));
    const present = [...new Set(owners.filter((b) => b !== undefined))];
    const sum = totalMass(present);
    const isSame = (b: Body) => Math.abs((total ? sum : densityOf(b)) / value - 1) < 1e-6;
    if (present.every(isSame)) return;
    // The arrow keys change it step by step.
    checkpoint("world", { inTask: true, key: `${total ? "mass" : "density"} ${present.map((b) => b.id)}` });
    const masses = await physics.call.setMasses(present.map((b) => [b.id, { value: total ? (b.mass / sum) * value : value, total }]));
    present.forEach((body, i) => (body.mass = masses[i]!));
  });
  stateChanged.emit();
}

export const totalMass = (bodies: Body[]) => bodies.reduce((sum, b) => sum + b.mass, 0);

/** kg/m³ */
const densityOf = (body: Body) => (body.mass / body.volume) * 1e6;

/** kg/m³, unless they are different. */
export function commonDensity(bodies: Body[]): number | undefined {
  const [first, ...others] = bodies.map(densityOf);
  return others.every((d) => Math.abs(d / first! - 1) < 1e-4) ? first : undefined;
}

export function removeSelected(): void {
  const chosen = chosenBodies();
  if (!chosen.length) return;
  checkpoint("world");
  removeBodies(chosen);
}

export function canDivide(body: Body): boolean {
  return divisionOf(body).length > 1;
}

/** Bodies that are being divided. */
const dividing = new Set<Body>();

/** Replaces the selected bodies with their components. */
export async function divideSelected(): Promise<void> {
  const chosen = chosenBodies().filter((b) => canDivide(b) && !dividing.has(b));
  if (!chosen.length) return;
  const cancel = checkpoint("world");
  chosen.forEach((b) => dividing.add(b));
  try {
    const added = await Promise.all(chosen.map(divide));
    // The user may have selected something else in the meantime.
    chosen.forEach((body, i) => {
      if (!selection.delete(keyOf(itemOf(body)))) return;
      for (const item of added[i]!.map(itemOf)) selection.set(keyOf(item), item);
    });
    refresh();
  } catch (error) {
    cancel();
    toast(`Cannot split: ${(error as Error).message}`);
  } finally {
    chosen.forEach((b) => dividing.delete(b));
  }
}
