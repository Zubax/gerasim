// What the application is working with: the view, the simulation, and the imported files that are divided into bodies.
// The tools and the panels are built on top of this and get notified about the changes.

import type { CutPlane, Look } from "./materials.ts";
import { PhysicsClient } from "./physics.ts";
import { type BodyInfo, HIDDEN, OPEN, type RenderMesh, type SourceData } from "./protocol.ts";
import { extractParts, rangesOf } from "./render.ts";
import { byId } from "./ui.ts";
import { type Solid, Viewer } from "./viewer.ts";
import { Matrix4 } from "three/webgpu";

/** An imported file. */
export interface Source extends SourceData {
  id: number;
  /** Children of every node of the tree. */
  children: number[][];
  /** The body that every part belongs to, if it has not been removed. */
  owners: (Body | undefined)[];
  /** Of every part; see `opacityAt`. */
  opacity: number[];
  hidden: boolean[];
}

/** Several parts that move as a whole. */
export interface Body extends BodyInfo {
  source: Source;
  /** The node of the tree that this body consists of. */
  node: number;
  name: string;
  parts: number[];
  render: { mesh: RenderMesh; detail: boolean }[];
  fixed: boolean;
}

/** A node of the tree of an imported file. */
export interface Item {
  source: Source;
  node: number;
}

/** Parts of several files. */
export type PartSet = ReadonlyMap<Source, ReadonlySet<number>>;

export const viewer = new Viewer(byId("view"));
export const physics = new PhysicsClient();
export const bodies = new Map<number, Body>();
export const sources = new Set<Source>();

type Listener<T extends unknown[]> = (...args: T) => void;

/** A list of functions to be called when something happens. */
class Signal<T extends unknown[] = []> {
  private readonly listeners: Listener<T>[] = [];

  connect(listener: Listener<T>): void {
    this.listeners.push(listener);
  }

  emit(...args: T): void {
    this.listeners.forEach((f) => f(...args));
  }
}

/** Bodies have been added, removed, or divided. */
export const structureChanged = new Signal();
/** The look, the selection, or the properties of something have changed. */
export const stateChanged = new Signal();
/** Something to be displayed has been added to the parts of the file. */
export const detailsAdded = new Signal<[Source, RenderMesh]>();
/** The body is about to disappear, or to be fixed or hidden. */
export const bodyDisturbed = new Signal<[Body]>();

// ------------------------------------------------------------------------------------------- structure

let queue: Promise<unknown> = Promise.resolve();
let numTasks = 0;

/** Whether none of the tasks given to `inOrder` is in progress. */
export const isSettled = () => numTasks === 0;

/**
 * Runs the tasks that change the set of the bodies or the mates, or depend on it, one after another. The simulation takes
 * a while to reply, and the bodies known to the page are not the same as the actual ones in the meantime.
 */
export function inOrder<T>(task: () => Promise<T>): Promise<T> {
  numTasks++;
  const result = queue.then(task).finally(() => numTasks--);
  queue = result.catch(() => {});
  return result;
}

let numSources = 0;

export function addSource(data: SourceData, look: Partial<Pick<Source, "opacity" | "hidden">> = {}): Source {
  const children: number[][] = data.tree.map(() => []);
  data.tree.forEach(({ parent }, i) => parent !== null && children[parent]!.push(i));
  const source = { ...data, id: numSources++, children, owners: [], opacity: data.parts.map(() => 1), hidden: data.parts.map(() => false), ...look };
  sources.add(source);
  return source;
}

/** The parts of a node, including the removed ones. */
export function partsOf({ source, node }: Item): number[] {
  const { part } = source.tree[node]!;
  if (part !== null) return [part];
  return source.children[node]!.flatMap((child) => partsOf({ source, node: child }));
}

/** The nodes from the root to the given part. */
export function pathTo(source: Source, part: number): number[] {
  const path: number[] = [];
  for (let node: number | null = source.tree.findIndex((n) => n.part === part); node !== null; node = source.tree[node]!.parent) {
    path.unshift(node);
  }
  return path;
}

/** The lowest node that contains all of the parts. */
function commonNode(source: Source, parts: number[]): number {
  const paths = [parts[0]!, parts.at(-1)!].map((part) => pathTo(source, part));
  return paths[0]!.filter((node, i) => paths[1]![i] === node).at(-1)!;
}

/** The mask is what the simulation knows about the body, see `PhysicsApi.setMasks`. */
export function addBody(data: Omit<Body, "node" | "name">, mask = new Uint32Array(data.parts.length)): Body {
  const { source, parts } = data;
  const node = commonNode(source, parts);
  const body: Body = { ...data, node, name: source.tree[node]!.name };
  registerBody(body, mask);
  return body;
}

export function registerBody(body: Body, mask = new Uint32Array(body.parts.length)): void {
  const { source, parts } = body;
  bodies.set(body.id, body);
  masks.set(body, mask.join());
  for (const part of parts) source.owners[part] = body;
  const solids = parts.flatMap((part): [number, Solid][] => {
    const { item, matrix, surface } = source.parts[part]!;
    return surface ? [] : [[part, { mesh: source.items.get(item)!, matrix: new Matrix4().fromArray(matrix) }]];
  });
  viewer.addBody(body.id, body.origin, new Map(solids));
  body.render.forEach(({ mesh, detail }) => viewer.addMesh(body.id, mesh, detail));
  restyle(body);
}

/** Adds something to be displayed to the bodies that have these parts now. */
export function addDetails(source: Source, mesh: RenderMesh): void {
  const owners = new Set(rangesOf(mesh).map(({ part }) => source.owners[part]));
  for (const body of owners) {
    const own = body && addDetail(body, mesh);
    if (own) viewer.addMesh(body.id, own, true);
  }
  detailsAdded.emit(source, mesh);
}

/** Leaves only what belongs to the body; returns nothing if there is nothing. */
export function addDetail(body: Body, mesh: RenderMesh): RenderMesh | null {
  const own = extractParts(mesh, new Set(body.parts));
  if (own) body.render.push({ mesh: own, detail: true });
  return own;
}

export function removeBodies(removed: Body[]): void {
  for (const body of removed) {
    bodyDisturbed.emit(body);
    void physics.call.removeBody(body.id);
    forgetBody(body);
  }
  structureChanged.emit();
}

/** Removes the body from the page after it has been removed from the simulation. */
export function forgetBody(body: Body): void {
  const { source, parts, id } = body;
  viewer.removeBody(id);
  bodies.delete(id);
  for (const part of parts) if (source.owners[part] === body) source.owners[part] = undefined;
  if (![...bodies.values()].some((b) => b.source === source)) sources.delete(source);
}

/** How the body can be divided: the components that it consists of. */
export function divisionOf({ source, node }: Body): Item[] {
  return source.children[node]!.map((child) => ({ source, node: child }));
}

/** The mates have to stay with the parts that they are attached to. */
export let mateOwners: (body: Body) => [mate: number, part: number][] = () => [];
export function setMateOwners(f: typeof mateOwners): void {
  mateOwners = f;
}

/** Replaces a body with its components, which continue its motion. */
export function divide(body: Body): Promise<Body[]> {
  return inOrder(() => (bodies.has(body.id) ? replace(body) : Promise.resolve([])));
}

async function replace(body: Body): Promise<Body[]> {
  const { source, fixed: wasFixed } = body;
  const groups = divisionOf(body).map((item) => partsOf(item).filter((p) => source.owners[p] === body)).filter((g) => g.length);
  if (groups.length < 2) return [body];
  bodyDisturbed.emit(body);
  const used = new Set(body.parts.map((p) => source.parts[p]!.item));
  const items = new Map([...source.items].filter(([item]) => used.has(item)));
  const mates = mateOwners(body).map(([mate, part]): [number, number] => [mate, groups.findIndex((g) => g.includes(part))]);
  const known = groups.map((group) => maskOf(source, group));
  const refs = groups.map((group) => group.map((p) => source.parts[p]!));
  const created = await physics.call.splitBody(body.id, items, refs, source.tolerance, mates, known);
  if (!bodies.has(body.id)) {
    // It has been removed in the meantime.
    created.forEach(({ id }) => void physics.call.removeBody(id));
    return [];
  }
  const { render, fixed } = body;
  // It might have been switched in the meantime.
  if (fixed !== wasFixed) created.forEach(({ id }) => void physics.call.setFixed(id, fixed));
  const added = created.map((c, i) => {
    const parts = groups[i]!;
    const set = new Set(parts);
    const own = render.map(({ mesh, detail }) => ({ mesh: extractParts(mesh, set), detail }));
    return addBody({ ...c, source, parts, fixed, render: own.filter((r) => r.mesh !== null) as Body["render"] }, known[i]);
  });
  forgetBody(body);
  structureChanged.emit();
  return added;
}

// ------------------------------------------------------------------------------------------- selection

/** What the user has selected; the identifiers are made by `keyOf`. */
export const selection = new Map<string, Item>();
/** The body that is in the hand. */
let heldBody: Body | null = null;

export function keyOf({ source, node }: Item): string {
  return `${source.id}/${node}`;
}

export function itemOf({ source, node }: Body): Item {
  return { source, node };
}

/** All of the nodes below the given one. */
export function descendants({ source, node }: Item): number[] {
  return source.children[node]!.flatMap((child) => [child, ...descendants({ source, node: child })]);
}

/** The nodes from the selected one down to the given one; nothing if it is not selected on its own or within a group. */
export function selectedAncestors({ source, node }: Item): number[] {
  const path: number[] = [];
  for (let i: number | null = node; i !== null; i = source.tree[i]!.parent) path.unshift(i);
  const first = path.findIndex((i) => selection.has(keyOf({ source, node: i })));
  return first < 0 ? [] : path.slice(first);
}

/** A cut or a dimension that the keys apply to instead of the selected parts. */
interface Active {
  hide(): void;
  /** On behalf of the user. */
  remove(): void;
}
let active: Active | null = null;

/** Activates it instead of the present one. */
export function setActive(item: Active | null): void {
  const previous = active;
  active = item;
  previous?.hide();
}

/** Returns false if nothing is active. */
export function hideActive(): boolean {
  const found = active !== null;
  setActive(null);
  return found;
}

/** Returns false if nothing is active. */
export function removeActive(): boolean {
  if (!active) return false;
  active.remove();
  return true;
}

/** Incremented by every selection. */
export let numSelections = 0;

/**
 * Selects the items instead of everything that has been selected, or along with it. If a node is selected, the ones below
 * it are not selected on their own.
 */
export function select(items: Item[], add = false): void {
  numSelections++;
  setActive(null);
  if (!add) selection.clear();
  for (const item of items) {
    if (selectedAncestors(item).length) continue;
    for (const node of descendants(item)) selection.delete(keyOf({ source: item.source, node }));
    selection.set(keyOf(item), item);
  }
  refresh();
}

/** Selects the item too, or removes it from the selection. Its neighbors in a group that is selected stay so. */
export function toggle(item: Item): void {
  const { source } = item;
  const selected = selectedAncestors(item);
  if (!selected.length) return select([item], true);
  for (const node of selected) {
    selection.delete(keyOf({ source, node }));
    if (node !== item.node) for (const child of source.children[node]!) selection.set(keyOf({ source, node: child }), { source, node: child });
  }
  select([], true);
}

/** The parts of the items that have not been removed. */
export function partSet(items: Iterable<Item>): PartSet {
  const out = new Map<Source, Set<number>>();
  for (const item of items) {
    const { source } = item;
    const set = out.get(source) ?? new Set();
    for (const part of partsOf(item)) if (source.owners[part]) set.add(part);
    if (set.size) out.set(source, set);
  }
  return out;
}

/** The bodies that any of the parts belong to. */
export function bodiesOf(parts: PartSet): Body[] {
  return [...new Set([...parts].flatMap(([source, set]) => [...set].map((p) => source.owners[p]!)))].filter(Boolean);
}

export function setHeld(body: Body | null): void {
  heldBody = body;
  viewer.held = body?.id ?? null;
  refresh();
}

// ------------------------------------------------------------------------------------------------- look

/** Zero if the part is not visible. */
export function opacityAt({ opacity, hidden }: Source, part: number): number {
  return hidden[part] ? 0 : opacity[part]!;
}

export function opacityOf(parts: PartSet): number {
  return Math.max(0, ...[...parts].flatMap(([source, set]) => [...set].map((p) => opacityAt(source, p))));
}

/** Zero makes the parts invisible. The ones that are hidden stay so, unless all of them are. */
export function setOpacity(parts: PartSet, opacity: number): void {
  const all = [...parts].every(([source, set]) => [...set].every((p) => source.hidden[p]));
  for (const [source, set] of parts) {
    for (const part of set) {
      if (all) source.hidden[part] = false;
      if (!source.hidden[part]) source.opacity[part] = opacity;
    }
  }
  lookChanged(parts);
}

/** The user cannot pick these. */
export function hide(parts: PartSet): void {
  for (const [source, set] of parts) for (const part of set) source.hidden[part] = true;
  lookChanged(parts);
}

/** Shows the hidden parts the way they were before. */
export function show(parts: PartSet): void {
  for (const [source, set] of parts) {
    for (const part of set) {
      source.hidden[part] = false;
      source.opacity[part] ||= 1;
    }
  }
  lookChanged(parts);
}

function lookChanged(parts: PartSet): void {
  for (const body of bodiesOf(parts)) if (!isVisible(body)) bodyDisturbed.emit(body);
  refresh();
}

export function isVisible({ source, parts }: Body): boolean {
  return parts.some((p) => opacityAt(source, p) > 0);
}

export function allParts(): PartSet {
  return new Map([...sources].map((s) => [s, new Set(s.parts.keys().filter((p) => s.owners[p]))]));
}

/** The planes that cut the part; the bits are their indices in the list given to the simulation. */
export let cutsOf: (source: Source, part: number) => { planes: CutPlane[]; mask: number } = () => ({ planes: [], mask: 0 });
export function setCutsOf(f: typeof cutsOf): void {
  cutsOf = f;
}

/** What the simulation knows. */
const masks = new WeakMap<Body, string>();

/** See `PhysicsApi.setMasks`. */
function maskOf(source: Source, parts: number[]): Uint32Array<ArrayBuffer> {
  return Uint32Array.from(parts, (part) => {
    if (opacityAt(source, part) === 0) return HIDDEN;
    const { mask } = cutsOf(source, part);
    return source.parts[part]!.surface ? mask + OPEN : mask;
  });
}

/** Updates the look of a body. */
function restyle(body: Body, selected = partSet(selection.values())): void {
  const { source, parts, id } = body;
  const own = selected.get(source);
  const styles = new Map<number, Look>();
  const mask = maskOf(source, parts);
  parts.forEach((part) => {
    const opacity = opacityAt(source, part);
    const { planes } = cutsOf(source, part);
    const highlight = body === heldBody ? 0.09 : own?.has(part) ? 0.05 : 0;
    styles.set(part, { opacity, highlight, cuts: planes });
  });
  viewer.setStyles(id, styles);
  const key = mask.join();
  if (key === masks.get(body)) return;
  masks.set(body, key);
  void physics.call.setMasks(id, mask);
}

let scheduled = false;

/** Updates everything after a change of the look or the selection. */
export function refresh(): void {
  if (scheduled) return;
  scheduled = true;
  queueMicrotask(() => {
    scheduled = false;
    for (const [key, item] of selection) if (!partSet([item]).size) selection.delete(key);
    const selected = partSet(selection.values());
    bodies.forEach((body) => restyle(body, selected));
    stateChanged.emit();
  });
}

structureChanged.connect(refresh);
