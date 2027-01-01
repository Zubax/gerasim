// What the user can do with the selected parts, no matter whether from the menu, the panel, or the keyboard.

import {
  type Body,
  type Item,
  type PartSet,
  type Piece,
  allParts,
  bodies,
  bodiesOf,
  bodyDisturbed,
  canDivide,
  divide,
  hide,
  inOrder,
  isOpen,
  isWhole,
  itemsOf,
  join,
  keyOf,
  massOf,
  opacityOf,
  partSet,
  partsIn,
  physics,
  piecesOf,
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
export const wholeBodies = (parts = current()) => bodiesOf(parts).filter((b) => isWhole(b, parts));

/** Only some parts of these are selected. */
const partialBodies = (parts: PartSet) => bodiesOf(parts).filter((b) => !isWhole(b, parts));

/** The user is choosing the parts of these, even if all of them are selected already. */
export const openBodies = (parts = current()) => bodiesOf(parts).filter((b) => isOpen(b, parts));

/** The whole bodies that are selected, but tells the user if there are others. */
function chosenBodies(): Body[] {
  if (partialBodies(current()).length) toast("Only for whole bodies: split the parts off first", "info");
  return wholeBodies();
}

/** No body is selected in part, so it is possible to edit what is selected. */
export function areAllWhole(parts = current()): boolean {
  return parts.size > 0 && !partialBodies(parts).length;
}

/** Including the hidden ones. */
export function selectAll(): void {
  select([...bodies.values()].flatMap(itemsOf));
}

/** Selects the bodies that are not selected, not even in part. */
export function invertSelection(): void {
  const chosen = new Set(bodiesOf(current()));
  select([...bodies.values()].filter((b) => !chosen.has(b)).flatMap(itemsOf));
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
  const boxes = piecesOf(parts).flatMap(({ id, source }) => viewer.boxes(id, parts.get(source)));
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

/** Sets the density, kg/m³, or the total mass, g. In the latter case, everything keeps its proportions. */
export async function setMass(bodies: Body[], { value, total }: MassSpec): Promise<void> {
  await inOrder(async () => {
    // They may have been divided or joined in the meantime.
    const owners = bodies.flatMap(partsIn).map(({ piece, part }) => piece.source.owners[part]);
    const pieces = [...new Set(owners)].filter((p) => p !== undefined);
    const present = [...new Set(pieces.map((p) => p.body))];
    const sum = pieces.reduce((sum, p) => sum + massOf(p), 0);
    const isSame = (p: Piece) => Math.abs((total ? sum : p.density) / value - 1) < 1e-6;
    if (pieces.every(isSame)) return;
    // The arrow keys change it step by step.
    checkpoint("world", { inTask: true, key: `${total ? "mass" : "density"} ${present.map((b) => b.id)}` });
    for (const piece of pieces) piece.density = total ? (piece.density / sum) * value : value;
    await physics.call.setDensities(present.map((b) => [b.id, partsIn(b).map(({ piece }) => piece.density)]));
  });
  stateChanged.emit();
}

export const totalMass = (bodies: Body[]) => bodies.flatMap((b) => b.pieces).reduce((sum, p) => sum + massOf(p), 0);

/** kg/m³, unless there are different ones. */
export function commonDensity(bodies: Body[]): number | undefined {
  const [first, ...others] = bodies.flatMap((b) => b.pieces).map((p) => p.density);
  return others.every((d) => Math.abs(d / first! - 1) < 1e-4) ? first : undefined;
}

export function removeSelected(): void {
  const chosen = chosenBodies();
  if (!chosen.length) return;
  void removeBodies(chosen, () => checkpoint("world", { inTask: true }));
}

/** Bodies that are being joined or divided. */
const changing = new Set<Body>();

/** If some of the bodies are only selected in part, the others stay the way they are. */
function planSplit(parts: PartSet) {
  const partial = partialBodies(parts);
  if (partial.length) return { label: "Split off", divided: partial } as const;
  return { label: "Split", divided: wholeBodies(parts).filter(canDivide) } as const;
}

/** What can be done to the selection; nothing if there is nothing to split. */
export function splitLabel(parts = current()) {
  const { label, divided } = planSplit(parts);
  return divided.length ? label : null;
}

/** Replaces the selected bodies with what they consist of, or makes other bodies of the parts if only some of them are selected. */
export async function splitSelected(): Promise<void> {
  const parts = current();
  const chosen = planSplit(parts).divided.filter((b) => !changing.has(b));
  if (!chosen.length) return;
  const cancel = checkpoint("world");
  let isChanged = false;
  await change("split", chosen, () => isChanged || cancel(), async () => {
    const results = await Promise.allSettled(chosen.map((b) => divide(b, parts)));
    isChanged = results.some((r) => r.status === "fulfilled");
    const failure = results.find((r) => r.status === "rejected");
    if (failure) throw failure.reason;
    return results.map((r) => (r as PromiseFulfilledResult<Body[]>).value);
  });
}

export const canJoin = (parts = current()) => bodiesOf(parts).length > 1;

/** Whether the selected parts go to the only body that is selected as a whole, and the rest of their bodies stays. */
export const isMove = (parts = current()) => canJoin(parts) && wholeBodies(parts).length === 1;

/** Makes one body of the selected ones, or of the selected parts of them. */
export async function joinSelected(): Promise<void> {
  const parts = current();
  const chosen = bodiesOf(parts);
  if (chosen.some((b) => changing.has(b))) return;
  if (!canJoin()) return void (selection.size && toast("Select several bodies to glue: Ctrl+click", "info"));
  let cancel = () => {};
  const prepare = () => (cancel = checkpoint("world", { inTask: true }));
  // Some of the parts may have been taken out already.
  const isSame = () => chosen.every((b) => bodies.get(b.id) === b);
  await change("glue", chosen, () => isSame() && cancel(), async () => [await join(parts, prepare)]);
}

/** Replaces the bodies in the selection too. */
async function change(name: string, chosen: Body[], cancel: () => void, replace: () => Promise<Body[][]>): Promise<void> {
  chosen.forEach((b) => changing.add(b));
  try {
    // What is selected in these bodies.
    const isIn = (item: Item) => bodiesOf(partSet([item])).every((b) => chosen.includes(b));
    const own = [...selection].filter(([, item]) => isIn(item));
    const added = (await replace()).flat();
    // The user may have selected something else in the meantime. Some of the nodes may not stand for anything anymore.
    if (own.every(([key, item]) => selection.has(key) || !partSet([item]).size)) {
      own.forEach(([key]) => selection.delete(key));
      for (const item of added.flatMap(itemsOf)) selection.set(keyOf(item), item);
    }
    refresh();
  } catch (error) {
    cancel();
    toast(`Cannot ${name}: ${(error as Error).message}`);
  } finally {
    chosen.forEach((b) => changing.delete(b));
  }
}
