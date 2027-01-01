// What the application is working with: the view, the simulation, and the imported files that are divided into bodies.
// The tools and the panels are built on top of this and get notified about the changes.

import { type Look, tintOf } from "./materials.ts";
import type { Vec3 } from "./model.ts";
import { PhysicsClient } from "./physics.ts";
import { HIDDEN, OPEN, type PickHit, type RenderMesh, type SourceData } from "./protocol.ts";
import { extractParts, rangesOf } from "./render.ts";
import type { Glue } from "./scene.ts";
import { byId } from "./ui.ts";
import { type Solid, Viewer } from "./viewer.ts";
import { Matrix4, type Plane } from "three/webgpu";

/** An imported file. */
export interface Source extends SourceData {
  id: number;
  /** Children of every node of the tree. */
  children: number[][];
  /** The piece that every part belongs to, if it has not been removed. */
  owners: (Piece | undefined)[];
  /** Of every part, mm³. */
  volumes: number[];
  /** Of every part; see `opacityAt`. */
  opacity: number[];
  hidden: boolean[];
  /** The STEP file, if it has been imported since the page was loaded; the user may have changed or deleted it. */
  original: File | null;
}

/** Some parts of a file that move as a whole. */
export interface Piece {
  /** It has nothing to do with the identifier of the body. */
  id: number;
  body: Body;
  source: Source;
  /** The lowest node of the tree that contains all of it; the rest of this node may belong to others, see `itemsOf`. */
  node: number;
  parts: number[];
  render: { mesh: RenderMesh; detail: boolean }[];
  /** Column-major matrix from the model of the file to that of the body. */
  place: number[];
  /** kg/m³ */
  density: number;
}

/** A body is a piece of a file, or several ones that have been glued together. */
export interface Body {
  id: number;
  pieces: Piece[];
  /** How it can be divided again; nothing if it is a single piece. */
  glue: Glue | null;
  /** Position of the origin of the model in the frame of the body. */
  origin: Vec3;
  fixed: boolean;
  /** Number of its color, see `setTinted`. */
  tint: number;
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

export function addSource(data: SourceData, rest: Partial<Pick<Source, "opacity" | "hidden" | "original">> = {}): Source {
  const children: number[][] = data.tree.map(() => []);
  data.tree.forEach(({ parent }, i) => parent !== null && children[parent]!.push(i));
  const [opacity, hidden] = [data.parts.map(() => 1), data.parts.map(() => false)];
  const source: Source = { ...data, id: numSources++, children, owners: [], volumes: [], opacity, hidden, original: null, ...rest };
  sources.add(source);
  return source;
}

/** The parts of a node, including the removed ones. */
export function partsOf({ source, node }: Item): number[] {
  const { part } = source.tree[node]!;
  if (part !== null) return [part];
  return source.children[node]!.flatMap((child) => partsOf({ source, node: child }));
}

/** The nodes from the root to the given one. */
export function pathTo({ source, node }: Item): number[] {
  const path = [node];
  for (let i = source.tree[node]!.parent; i !== null; i = source.tree[i]!.parent) path.unshift(i);
  return path;
}

/** The same for a part. */
export function pathToPart(source: Source, part: number): number[] {
  return pathTo({ source, node: source.tree.findIndex((n) => n.part === part) });
}

/** The lowest node that contains all of the parts. */
function commonNode(source: Source, parts: number[]): number {
  const paths = [parts[0]!, parts.at(-1)!].map((part) => pathToPart(source, part));
  return paths[0]!.filter((node, i) => paths[1]![i] === node).at(-1)!;
}

type NewPiece = Omit<Piece, "id" | "body" | "node">;

/** The mask is what the simulation knows about the body, see `PhysicsApi.setMasks`. */
export function addBody(
  { pieces, volumes, ...data }: Omit<Body, "pieces"> & { pieces: NewPiece[]; volumes: Float64Array },
  mask?: Uint32Array<ArrayBuffer>,
): Body {
  const body: Body = { ...data, pieces: [] };
  body.pieces = pieces.map((piece) => ({ ...piece, id: numPieces++, body, node: commonNode(piece.source, piece.parts) }));
  partsIn(body).forEach(({ piece, part }, i) => (piece.source.volumes[part] = volumes[i]!));
  registerBody(body, mask);
  return body;
}

let numPieces = 0;

const sum = (numbers: Iterable<number>) => [...numbers].reduce((a, b) => a + b, 0);

/**
 * Colors for new bodies consisting of parts with these volumes. The largest ones come first, because only the first colors
 * are not repeated.
 */
export function newTints(volumes: Iterable<number>[], inherited?: number): number[] {
  const used = new Set([...bodies.values()].map((b) => b.tint));
  const sizes = volumes.map(sum);
  const order = [...sizes.keys()].sort((a, b) => sizes[b]! - sizes[a]!);
  const free = inherited === undefined ? [] : [inherited];
  for (let tint = 0; free.length < sizes.length; tint++) if (!used.has(tint)) free.push(tint);
  return sizes.map((_, i) => free[order.indexOf(i)]!);
}

/** g; the parts that have been removed do not count. */
export function massOf({ source, parts }: Pick<Piece, "source" | "parts">): number {
  const present = parts.filter((p) => source.owners[p]);
  return present.reduce((sum, p) => sum + source.owners[p]!.density * source.volumes[p]! * 1e-6, 0);
}

/** The parts of a body in the order that is known to the simulation. */
export function partsIn({ pieces }: Body): PickedPart[] {
  return pieces.flatMap((piece) => piece.parts.map((part) => ({ piece, part })));
}

export interface PickedPart {
  piece: Piece;
  part: number;
}

/** What the ray has hit; nothing if the body has been replaced in the meantime. */
export function pieceAt(hit: PickHit): PickedPart | undefined {
  const body = bodies.get(hit.body);
  return body && partsIn(body)[hit.part];
}

/** From the coordinates of the file to the frame of the body. */
export function toBody({ body, place }: Piece): Matrix4 {
  return new Matrix4().makeTranslation(...body.origin).multiply(new Matrix4().fromArray(place));
}

export function registerBody(body: Body, mask = new Uint32Array(partsIn(body).length)): void {
  bodies.set(body.id, body);
  masks.set(body, mask.join());
  for (const piece of body.pieces) {
    const { id, source, parts, render } = piece;
    for (const part of parts) source.owners[part] = piece;
    const solids = parts.flatMap((part): [number, Solid][] => {
      const { item, matrix, surface } = source.parts[part]!;
      return surface ? [] : [[part, { mesh: source.items.get(item)!, matrix: new Matrix4().fromArray(matrix) }]];
    });
    viewer.addPiece(id, body.id, toBody(piece), new Map(solids));
    render.forEach(({ mesh, detail }) => viewer.addMesh(id, mesh, detail));
  }
  restyle(body);
}

/** Adds something to be displayed to the pieces that have these parts now. */
export function addDetails(source: Source, mesh: RenderMesh): void {
  const owners = new Set(rangesOf(mesh).map(({ part }) => source.owners[part]));
  for (const piece of owners) {
    const own = piece && addDetail(piece, mesh);
    if (own) viewer.addMesh(piece.id, own, true);
  }
  detailsAdded.emit(source, mesh);
}

/** Leaves only what belongs to the piece; returns nothing if there is nothing. */
export function addDetail(piece: Piece, mesh: RenderMesh): RenderMesh | null {
  const own = extractParts(mesh, new Set(piece.parts));
  if (own) piece.render.push({ mesh: own, detail: true });
  return own;
}

/** They may be being replaced right now, in which case nothing happens to them. `prepare` is called right before that. */
export function removeBodies(removed: Body[], prepare: () => void): Promise<void> {
  return inOrder(async () => {
    const present = removed.filter((b) => bodies.get(b.id) === b);
    if (!present.length) return;
    prepare();
    for (const body of present) {
      bodyDisturbed.emit(body);
      void physics.call.removeBody(body.id);
      forgetBody(body);
    }
    structureChanged.emit();
  });
}

/** Removes the body from the page after it has been removed from the simulation. */
export function forgetBody(body: Body): void {
  bodies.delete(body.id);
  for (const piece of body.pieces) {
    const { id, source, parts } = piece;
    viewer.removePiece(id);
    for (const part of parts) if (source.owners[part] === piece) source.owners[part] = undefined;
    if (!source.owners.some(Boolean)) sources.delete(source);
  }
}

export function canDivide({ pieces, glue }: Body): boolean {
  const [{ source, node }] = pieces as [Piece];
  return glue !== null || source.children[node]!.length > 1;
}

/** The mates have to stay with the parts that they are attached to. */
export let mateEnds: (body: Body) => { mate: number; end: number; source: Source; part: number }[] = () => [];
export function setMateEnds(f: typeof mateEnds): void {
  mateEnds = f;
}

/** A body that is going to be made of some of the present pieces, or of parts of them. */
type Group = Pick<Body, "glue" | "fixed"> & { pieces: { piece: Piece; parts: number[] }[] };

/** Which of the bodies remain fixed if this one is divided. If the user has fixed all of them together, they stay so. */
function fixedIn(glue: Glue, fixed: boolean): boolean[] {
  const isInherited = glue.some((g) => g.fixed);
  return glue.map((g) => fixed && (g.fixed || !isInherited));
}

/** What the body consists of: the bodies that it has been glued of, or the components of its only piece. */
function divisionOf({ pieces, glue, fixed }: Body): Group[] {
  if (glue) {
    const own = fixedIn(glue, fixed);
    let end = 0;
    return glue.map((g, i) => ({
      pieces: pieces.slice(end, (end += g.pieces)).map((piece) => ({ piece, parts: piece.parts })),
      glue: g.glue,
      fixed: own[i]!,
    }));
  }
  const [piece] = pieces as [Piece];
  const { source, node } = piece;
  const components = source.children[node]!.map((child) => partsOf({ source, node: child }).filter((p) => source.owners[p] === piece));
  return components.filter((parts) => parts.length).map((parts) => ({ pieces: [{ piece, parts }], glue: null, fixed }));
}

/** Some of the parts of a body; what is left of the bodies that it has been glued of can still be divided. */
function sectionOf(body: Body, isIn: (source: Source, part: number) => boolean): Group {
  const pieces = body.pieces.map((piece) => ({ piece, parts: piece.parts.filter((part) => isIn(piece.source, part)) }));
  let end = 0;
  const trim = (glue: Glue | null, fixed: boolean): Glue[number] => {
    if (!glue) return { pieces: pieces[end++]!.parts.length ? 1 : 0, fixed, glue: null };
    const own = fixedIn(glue, fixed);
    const left = glue.map((g, i) => trim(g.glue, own[i]!)).filter((g) => g.pieces);
    if (left.length < 2) return left[0] ?? { pieces: 0, fixed, glue: null };
    return { pieces: left.reduce((sum, g) => sum + g.pieces, 0), fixed: left.some((g) => g.fixed), glue: left };
  };
  const { fixed, glue } = trim(body.glue, body.fixed);
  return { pieces: pieces.filter(({ parts }) => parts.length), glue, fixed };
}

/**
 * Replaces a body with what it consists of, which continues its motion. If only some of its parts are given, they become
 * another body, which is returned.
 */
export function divide(body: Body, parts: PartSet): Promise<Body[]> {
  return inOrder(async () => {
    if (!bodies.has(body.id)) return [];
    const isIn = (source: Source, part: number) => parts.get(source)?.has(part) ?? false;
    const rest = sectionOf(body, (...at) => !isIn(...at));
    if (rest.pieces.length) return (await replace([body], [rest, sectionOf(body, isIn)])).slice(1);
    const groups = divisionOf(body);
    return groups.length < 2 ? [body] : replace([body], groups);
  });
}

/** Makes one body of several ones, which stay where they are. `prepare` is called right before that. */
export function join(parts: Body[], prepare: () => void): Promise<Body[]> {
  return inOrder(async () => {
    const present = parts.filter((b) => bodies.get(b.id) === b);
    if (present.length < 2) return present;
    prepare();
    const pieces = present.flatMap((b) => b.pieces).map((piece) => ({ piece, parts: piece.parts }));
    const glue = present.map((b) => ({ pieces: b.pieces.length, fixed: b.fixed, glue: b.glue }));
    return replace(present, [{ pieces, glue, fixed: present.some((b) => b.fixed) }]);
  });
}

async function replace(replaced: Body[], groups: Group[]): Promise<Body[]> {
  replaced.forEach((b) => bodyDisturbed.emit(b));
  const used = [...new Set(replaced.flatMap((b) => b.pieces.map((p) => p.source)))];
  const solids = used.map(({ items, parts, tolerance, owners }) => {
    const needed = new Set(parts.flatMap(({ item }, i) => (owners[i] && replaced.includes(owners[i].body) ? [item] : [])));
    return { items: new Map([...items].filter(([item]) => needed.has(item))), parts, tolerance };
  });
  const isIn = (source: Source, part: number) => (g: Group) => g.pieces.some((p) => p.piece.source === source && p.parts.includes(part));
  const mates = replaced.flatMap(mateEnds).map(({ mate, end, source, part }): [number, number, number] => [mate, end, groups.findIndex(isIn(source, part))]);
  const known = groups.map((g) => maskOf(g.pieces.flatMap(({ piece, parts }) => parts.map((part) => ({ source: piece.source, part })))));
  const specs = groups.map(({ pieces, fixed }) => ({
    pieces: pieces.map(({ piece: { body, source, place, density }, parts }) => ({ from: body.id, source: used.indexOf(source), parts, place, density })),
    fixed,
  }));
  const fixed = replaced.map((b) => b.fixed);
  const made = await physics.call.regroup(solids, specs, mates, known);
  // They might have been switched in the meantime.
  const isSwitched = replaced.some((b, i) => b.fixed !== fixed[i]);
  // The largest one keeps its color.
  const size = (body: Body) => sum(partsIn(body).map(({ piece, part }) => piece.source.volumes[part]!));
  const { tint } = replaced.reduce((a, b) => (size(b) > size(a) ? b : a));
  const tints = newTints(made.map((m) => m.volumes), tint);
  const added = made.map(({ id, origin, places, volumes }, i) => {
    const { pieces, glue: parents, fixed: wanted } = groups[i]!;
    const isJoint = replaced.length > 1;
    const glue = isJoint ? parents!.map((g, k) => ({ ...g, fixed: replaced[k]!.fixed })) : parents;
    const isFixed = isSwitched ? replaced.some((b) => b.fixed) : wanted;
    if (isFixed !== wanted) void physics.call.setFixed(id, isFixed);
    const own = pieces.map(({ piece: { source, density, render }, parts }, k): NewPiece => {
      const set = new Set(parts);
      const meshes = render.map(({ mesh, detail }) => ({ mesh: extractParts(mesh, set), detail }));
      const shown = meshes.filter((r) => r.mesh !== null) as Piece["render"];
      return { source, parts, density, place: places[k]!, render: [...shown] };
    });
    return addBody({ id, origin, volumes, glue, fixed: isFixed, tint: tints[i]!, pieces: own }, known[i]);
  });
  replaced.forEach(forgetBody);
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

/** What the body consists of: the highest nodes of the trees that do not contain anything else. */
export function itemsOf({ pieces }: Body): Item[] {
  return pieces.flatMap((piece) => {
    const { source } = piece;
    const find = (node: number): Item[] => {
      const owners = new Set(partsOf({ source, node }).flatMap((p) => source.owners[p] ?? []));
      if (!owners.has(piece)) return [];
      return owners.size === 1 ? [{ source, node }] : source.children[node]!.flatMap(find);
    };
    return find(piece.node);
  });
}

/** The one of the above that contains the part, which has not been removed. */
export function itemAt(source: Source, part: number): Item {
  const path = pathToPart(source, part);
  return itemsOf(source.owners[part]!.body).find((item) => item.source === source && path.includes(item.node))!;
}

export const nameOf = ({ source, node }: Item) => source.tree[node]!.name;

/** All of the nodes below the given one. */
export function descendants({ source, node }: Item): number[] {
  return source.children[node]!.flatMap((child) => [child, ...descendants({ source, node: child })]);
}

/** The nodes from the selected one down to the given one; nothing if it is not selected on its own or within a group. */
export function selectedAncestors({ source, node }: Item): number[] {
  const path = pathTo({ source, node });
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

/** The bodies whose parts are being selected one by one, even if there are none left. */
const opened = new Set<Body>();

export const isWhole = (body: Body, parts: PartSet) => partsIn(body).every(({ piece, part }) => parts.get(piece.source)?.has(part));

/** Whether the user is choosing the parts of the body rather than the body itself. */
export const isOpen = (body: Body, parts: PartSet) => opened.has(body) || !isWhole(body, parts);

/** Incremented by every selection. */
export let numSelections = 0;

/**
 * Selects the items instead of everything that has been selected, or along with it. If a node is selected, the ones below
 * it are not selected on their own.
 */
export function select(items: Item[], add = false): void {
  numSelections++;
  setActive(null);
  if (!add) {
    selection.clear();
    opened.clear();
  }
  const keys = new Set(items.map(keyOf));
  const isGiven = ({ source, node }: Item) => pathTo({ source, node }).some((i) => keys.has(keyOf({ source, node: i })));
  for (const body of bodiesOf(partSet(items))) {
    if (itemsOf(body).every(isGiven)) opened.delete(body);
    else opened.add(body);
  }
  for (const item of items) {
    if (selectedAncestors(item).length) continue;
    for (const node of descendants(item)) selection.delete(keyOf({ source: item.source, node }));
    selection.set(keyOf(item), item);
  }
  refresh();
}

/**
 * Selects the items too, or removes them from the selection if all of them are there. Their neighbors in a group that is
 * selected stay so.
 */
export function toggle(items: Item[]): void {
  const selected = partSet(selection.values());
  // Everything that is inside of it may be selected instead.
  const isSelected = (item: Item) => partsOf(item).every((p) => !item.source.owners[p] || selected.get(item.source)?.has(p));
  if (!items.every(isSelected)) return select(items, true);
  for (const item of items) {
    const { source } = item;
    for (const node of descendants(item)) selection.delete(keyOf({ source, node }));
    for (const node of selectedAncestors(item)) {
      selection.delete(keyOf({ source, node }));
      if (node !== item.node) for (const child of source.children[node]!) selection.set(keyOf({ source, node: child }), { source, node: child });
    }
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

/** The pieces that any of the parts belong to. */
export function piecesOf(parts: PartSet): Piece[] {
  return [...new Set([...parts].flatMap(([source, set]) => [...set].flatMap((p) => source.owners[p] ?? [])))];
}

export function bodiesOf(parts: PartSet): Body[] {
  return [...new Set(piecesOf(parts).map((p) => p.body))];
}

export function setHeld(body: Body | null): void {
  heldBody = body;
  viewer.held = body?.id ?? null;
  refresh();
}

// ------------------------------------------------------------------------------------------------- look

/** Whether all parts of a body have the same color instead of their own ones, and the bodies have different ones. */
export let isTinted = false;

export function setTinted(value: boolean): void {
  isTinted = value;
  refresh();
}

export function tintOfBody({ tint }: Body): number | null {
  return isTinted ? tintOf(tint) : null;
}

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

export function isVisible(body: Body): boolean {
  return partsIn(body).some(({ piece, part }) => opacityAt(piece.source, part) > 0);
}

export function allParts(): PartSet {
  return new Map([...sources].map((s) => [s, new Set(s.parts.keys().filter((p) => s.owners[p]))]));
}

/** The planes that cut the part; the bits are their indices in the list given to the simulation. */
interface Cuts extends Pick<Look, "outlines"> {
  planes: Plane[];
  mask: number;
}
export let cutsOf: (source: Source, part: number) => Cuts = () => ({ planes: [], mask: 0, outlines: [] });
export function setCutsOf(f: typeof cutsOf): void {
  cutsOf = f;
}

/** What the simulation knows. */
const masks = new WeakMap<Body, string>();

/** See `PhysicsApi.setMasks`. */
function maskOf(parts: { source: Source; part: number }[]): Uint32Array<ArrayBuffer> {
  return Uint32Array.from(parts, ({ source, part }) => {
    if (opacityAt(source, part) === 0) return HIDDEN;
    const { mask } = cutsOf(source, part);
    return source.parts[part]!.surface ? mask + OPEN : mask;
  });
}

/** Updates the look of a body. */
function restyle(body: Body, selected = partSet(selection.values())): void {
  for (const { id, source, parts } of body.pieces) {
    const own = selected.get(source);
    const look = (part: number): Look => {
      const highlight = body === heldBody ? 0.09 : own?.has(part) ? 0.05 : 0;
      const { planes, outlines } = cutsOf(source, part);
      return { opacity: opacityAt(source, part), highlight, tint: tintOfBody(body), cuts: planes, outlines };
    };
    viewer.setStyles(id, new Map(parts.map((part) => [part, look(part)])));
  }
  const mask = maskOf(partsIn(body).map(({ piece: { source }, part }) => ({ source, part })));
  const key = mask.join();
  if (key === masks.get(body)) return;
  masks.set(body, key);
  void physics.call.setMasks(body.id, mask);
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
