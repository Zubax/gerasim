// What the application is working with: the view, the simulation, and the imported files that are divided into bodies.
// The tools and the panels are built on top of this and get notified about the changes.

import { type Look, tintOf } from "./materials.ts";
import type { Vec3 } from "./model.ts";
import { PhysicsClient } from "./physics.ts";
import { HIDDEN, type MovedEnd, OPEN, type PickHit, type RenderMesh, type SourceData } from "./protocol.ts";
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
  /** The node of the tree that it stands for, even if some of the parts of this node belong to others, see `homeOf`. */
  node: number;
  /** The lowest node that contains this one and all of the parts. */
  top: number;
  /** It has been moved to its body from another one that the component around it belongs to. */
  isGuest: boolean;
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
  /**
   * How it can be divided again; nothing if it has not been glued of several ones. The pieces that come after these, or after
   * the first one, have been moved here from other bodies; the guests among them stay with their neighbors if it is divided.
   */
  glue: Glue | null;
  /** Position of the origin of the model in the frame of the body. */
  origin: Vec3;
  fixed: boolean;
  /** Number of its color, see `setTinted`. */
  tint: number;
}

/** A node of the tree of an imported file. What it stands for depends on the bodies, see `ownParts`. */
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

/** The parts of every node, as far as they have been needed. */
const partsBelow = new WeakMap<Source, number[][]>();

/** The parts of a node, including the removed ones. */
export function partsOf({ source, node }: Item): readonly number[] {
  const known = partsBelow.get(source) ?? [];
  partsBelow.set(source, known);
  const { part } = source.tree[node]!;
  return (known[node] ??= part !== null ? [part] : source.children[node]!.flatMap((child) => partsOf({ source, node: child })));
}

/** What is known about the nodes until the parts get other owners. */
interface Known {
  owners: ReadonlySet<Piece>[];
  /** See `homeOf`. */
  homes: Map<number, Piece | null>;
  /** See `piecesAt`. */
  pieces: ReadonlySet<Piece>[];
}
const knownAbout = new WeakMap<Source, Known>();

function knownOf(source: Source): Known {
  const known = knownAbout.get(source) ?? { owners: [], homes: new Map(), pieces: [] };
  knownAbout.set(source, known);
  return known;
}

/** The pieces that the parts of a node belong to. */
function ownersOf(item: Item): ReadonlySet<Piece> {
  const { source, node } = item;
  return (knownOf(source).owners[node] ??= new Set(partsOf(item).flatMap((p) => source.owners[p] ?? [])));
}

/**
 * The piece that a node stands for: the only one that there is, or the one that stands for it or for the closest node above
 * it, although some of the parts belong to others. Nothing if the node is a group of them.
 */
export function homeOf(item: Item): Piece | null {
  const { homes } = knownOf(item.source);
  const find = () => {
    const all = [...ownersOf(item)];
    if (all.length < 2) return all[0] ?? null;
    for (const node of pathTo(item).reverse()) {
      const own = all.filter((piece) => piece.node === node);
      if (own.length) return own.reduce((a, b) => (b.parts.length > a.parts.length ? b : a));
    }
    return null;
  };
  const known = homes.get(item.node);
  if (known !== undefined) return known;
  const home = find();
  homes.set(item.node, home);
  return home;
}

/** Whether the piece has been moved to a body that is not there where it is from: nothing of it is below the node. */
function isGone(piece: Piece, { source, node }: Item): boolean {
  const [first] = piece.body.pieces as [Piece];
  return piece.isGuest && !(first.source === source && pathTo({ source, node: first.top }).includes(node));
}

/**
 * The pieces that a node stands for: only its own one, see `homeOf`, or all of them except for the guests of bodies that are
 * elsewhere, unless there is nothing else.
 */
function piecesAt(item: Item): ReadonlySet<Piece> {
  const find = () => {
    const [home, all] = [homeOf(item), ownersOf(item)];
    if (home) return new Set([home]);
    const present = new Set([...all].filter((piece) => !isGone(piece, item)));
    return present.size ? present : all;
  };
  return (knownOf(item.source).pieces[item.node] ??= find());
}

/** What a node stands for, see above. The removed parts are left out. */
export function ownParts(item: Item): number[] {
  const { owners } = item.source;
  const pieces = piecesAt(item);
  return partsOf(item).filter((p) => owners[p] && pieces.has(owners[p]));
}

/** The highest nodes that stand for the parts below the given one that satisfy the condition, and for nothing else. */
function itemsFor(item: Item, isWanted: (part: number) => boolean): Item[] {
  const { source, node } = item;
  const wanted = partsOf(item).filter((p) => source.owners[p] && isWanted(p));
  if (!wanted.length) return [];
  const own = ownParts(item);
  const isOwn = own.every(isWanted);
  if (isOwn && own.length === wanted.length) return [item];
  const rest = new Set(wanted);
  if (isOwn) own.forEach((p) => rest.delete(p));
  return [...(isOwn ? [item] : []), ...source.children[node]!.flatMap((child) => itemsFor({ source, node: child }, (p) => rest.has(p)))];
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
function commonNode(source: Source, parts: readonly number[]): number {
  const paths = [parts[0]!, parts.at(-1)!].map((part) => pathToPart(source, part));
  return paths[0]!.filter((node, i) => paths[1]![i] === node).at(-1)!;
}

/** By default, it stands for the lowest node that contains all of it. */
type NewPiece = Omit<Piece, "id" | "body" | "node" | "top" | "isGuest"> & Partial<Pick<Piece, "node" | "isGuest">>;

/** The mask is what the simulation knows about the body, see `PhysicsApi.setMasks`. */
export function addBody(
  { pieces, volumes, ...data }: Omit<Body, "pieces"> & { pieces: NewPiece[]; volumes: Float64Array },
  mask?: Uint32Array<ArrayBuffer>,
): Body {
  const body: Body = { ...data, pieces: [] };
  body.pieces = pieces.map((piece) => {
    const { source, parts } = piece;
    const common = commonNode(source, parts);
    const { node = common, isGuest = false } = piece;
    return { ...piece, id: numPieces++, body, isGuest, node, top: pathTo({ source, node: common }).includes(node) ? node : common };
  });
  partsIn(body).forEach(({ piece, part }, i) => (piece.source.volumes[part] = volumes[i]!));
  registerBody(body, mask);
  return body;
}

/** What the pieces of older scenes stand for, which do not tell. None of them has anything below a node of another one. */
export function findNodes(source: Source, pieces: number[][]): number[] {
  const found = pieces.map((parts, i) => ({ i, parts, node: commonNode(source, parts) }));
  const depth = (node: number) => pathTo({ source, node }).length;
  found.sort((a, b) => depth(a.node) - depth(b.node) || b.parts.length - a.parts.length);
  found.forEach((piece, k) => {
    const below = new Set(partsOf({ source, node: piece.node }));
    const isTaken = found.slice(0, k).some((other) => other.parts.some((p) => below.has(p)));
    if (isTaken) piece.node = commonNode(source, [piece.parts[0]!]);
  });
  return found.sort((a, b) => a.i - b.i).map(({ node }) => node);
}

let numPieces = 0;

const sum = (numbers: Iterable<number>) => [...numbers].reduce((a, b) => a + b, 0);

/**
 * Colors for new bodies consisting of parts with these volumes, except for those that inherit one. The largest ones come
 * first, because only the first colors are not repeated.
 */
export function newTints(volumes: Iterable<number>[], inherited: (number | undefined)[] = []): number[] {
  const used = new Set([...bodies.values()].map((b) => b.tint));
  const sizes = volumes.map(sum);
  const order = [...sizes.keys()].filter((i) => inherited[i] === undefined).sort((a, b) => sizes[b]! - sizes[a]!);
  const free: number[] = [];
  for (let tint = 0; free.length < order.length; tint++) if (!used.has(tint)) free.push(tint);
  return sizes.map((_, i) => inherited[i] ?? free[order.indexOf(i)]!);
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
    knownAbout.delete(source);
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
    // The nodes may stand for something else after this.
    for (const [key, item] of [...selection]) {
      if (bodiesOf(partSet([item])).every((b) => present.includes(b))) selection.delete(key);
    }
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
    knownAbout.delete(source);
    if (!source.owners.some(Boolean)) sources.delete(source);
  }
}

export function canDivide({ pieces, glue }: Body): boolean {
  return glue !== null || pieces.length > 1 || pieces[0]!.parts.length > 1;
}

/** The mates have to stay with the parts that they are attached to. */
export let mateEnds: (body: Body) => { mate: number; end: number; source: Source; part: number }[] = () => [];
export function setMateEnds(f: typeof mateEnds): void {
  mateEnds = f;
}

/** Some of the parts of a piece that is going to be replaced. */
type Share = Pick<Piece, "parts" | "node" | "isGuest"> & { piece: Piece };

const allOf = (piece: Piece): Share => ({ piece, parts: piece.parts, node: piece.node, isGuest: piece.isGuest });

/** Whether the component around it belongs to something else than this piece. */
function isStranger({ piece: { source }, node }: Share, main: Piece): boolean {
  for (const above of pathTo({ source, node }).slice(0, -1).reverse()) {
    const owner = [...ownersOf({ source, node: above })].find((piece) => piece.node === above);
    if (owner) return owner !== main;
  }
  return true;
}

/** What is smaller than this may have no volume at all after it has been moved, because of the rounding, mm³. */
const TINY = 1e-6;

/** A body that is going to be made of some of the present pieces, or of parts of them. */
interface Group extends Pick<Body, "glue" | "fixed"> {
  pieces: Share[];
  /** The bodies that it is fixed along with, if these are not all of those that the pieces are from. */
  hosts?: Body[];
}

/** Which of the bodies remain fixed if this one is divided. If the user has fixed all of them together, they stay so. */
function fixedIn(glue: Glue, fixed: boolean): boolean[] {
  const isInherited = glue.some((g) => g.fixed);
  return glue.map((g) => fixed && (g.fixed || !isInherited));
}

/** The components that some pieces of the same file consist of. The first one stands for more than it has. */
function componentsOf(pieces: [Piece, ...Piece[]]): Share[][] {
  const [{ source }] = pieces;
  const all = pieces.flatMap((piece) => piece.parts).sort((a, b) => a - b);
  if (all.length < 2) return [[{ ...allOf(pieces[0]), node: commonNode(source, all) }]];
  const components = source.children[commonNode(source, all)]!.map((child) => partsOf({ source, node: child }));
  return components.flatMap((component) => {
    const shares = pieces.flatMap((piece, i): Share[] => {
      const parts = component.filter((p) => source.owners[p] === piece);
      if (!parts.length) return [];
      const node = commonNode(source, component);
      // The first one stands for all of the component, even if it does not have all of it.
      const isMain = i === 0 && pathTo({ source, node }).includes(piece.node);
      return isMain ? [{ ...allOf(piece), parts, node }] : takeOut(piece, (p) => parts.includes(p));
    });
    return shares.length ? [shares] : [];
  });
}

/** Some of the parts of a piece, such that each share stands for something that there is nothing else of in the piece. */
function takeOut(piece: Piece, isWanted: (part: number) => boolean): Share[] {
  const { source } = piece;
  if (piece.parts.every(isWanted)) return [allOf(piece)];
  const items = itemsFor({ source, node: piece.top }, (p) => source.owners[p] === piece && isWanted(p));
  return items.map(ownParts).map((parts) => ({ piece, parts, node: commonNode(source, parts), isGuest: piece.isGuest }));
}

/**
 * What the body consists of: the bodies that it has been glued of, or the components of its first piece. What has been moved
 * to it stays with what it is next to.
 */
async function divisionOf(body: Body): Promise<Group[]> {
  const { pieces, glue } = body;
  const [first] = pieces as [Piece];
  const count = glue ? sum(glue.map((g) => g.pieces)) : 1;
  const moved = pieces.slice(count);
  const guests = glue ? moved : moved.filter((piece) => piece.isGuest);
  const division: [Share[], Glue | null][] = [];
  let end = 0;
  if (glue) for (const g of glue) division.push([pieces.slice(end, (end += g.pieces)).map(allOf), g.glue]);
  // What has been moved away and back again is a component like the others.
  else for (const shares of componentsOf([first, ...moved.filter((piece) => !piece.isGuest)])) division.push([shares, null]);
  // There is nothing that they could stay with.
  if (division.length < 2) for (const piece of guests.splice(0)) division.push([[allOf(piece)], null]);
  const parts = partsIn(body);
  const indices = parts.flatMap(({ piece }, i) => (guests.includes(piece) ? [i] : []));
  const clusters = indices.length ? await physics.call.closestParts(body.id, indices) : [];
  // It might have been switched in the meantime.
  const { fixed } = body;
  const own = fixedIn(glue ?? [], fixed);
  const groups = division.map(([pieces, glue], i): Group => ({ pieces, glue, fixed: own[i] ?? fixed }));
  const owners = new Map(groups.flatMap((group) => group.pieces.flatMap((share) => share.parts.map((part) => [`${share.piece.id} ${part}`, group]))));
  const placeOf = new Map<number, Group>();
  for (const cluster of clusters) {
    const size = ({ piece, part }: PickedPart) => piece.source.volumes[part]!;
    // If there are several of them, the smallest one is the most specific.
    const [closest] = cluster.closest.map((k) => parts[k]!).sort((a, b) => size(a) - size(b));
    const group = (closest && owners.get(`${closest.piece.id} ${closest.part}`)) ?? groups[0]!;
    cluster.parts.forEach((k) => placeOf.set(k, group));
  }
  const indexOf = new Map(parts.map(({ piece, part }, i) => [`${piece.id} ${part}`, i]));
  for (const guest of guests) {
    for (const group of groups) {
      const shares = takeOut(guest, (p) => placeOf.get(indexOf.get(`${guest.id} ${p}`)!) === group);
      const { piece } = group.pieces[0]!;
      group.pieces.push(...shares.map((share) => ({ ...share, isGuest: isStranger(share, piece) })));
    }
  }
  return groups;
}

/**
 * Some of the parts of a body: the ones that are taken out of it, or the rest. The rest still stands for its components, and
 * what is taken out of them is as if it had been glued together. What is left of the bodies that this one has been glued of
 * can still be divided.
 */
function sectionOf(body: Body, isIn: (source: Source, part: number) => boolean, isRest: boolean): Group {
  const shares = body.pieces.map((piece): Share[] => {
    const { source } = piece;
    const isWanted = (part: number) => isIn(source, part) !== isRest;
    const parts = piece.parts.filter(isWanted);
    if (!parts.length) return [];
    return isRest ? [{ ...allOf(piece), parts }] : takeOut(piece, isWanted);
  });
  let end = 0;
  const separate = (pieces: number, fixed: boolean): Glue[number] => {
    const glue = Array.from({ length: pieces }, () => ({ pieces: 1, fixed, glue: null }));
    return { pieces, fixed, glue: pieces > 1 ? glue : null };
  };
  const trim = ({ pieces: count, glue, fixed }: Glue[number]): Glue[number] => {
    const last = end + count;
    const own = fixedIn(glue ?? [], fixed);
    const left = (glue ?? []).map((g, i) => trim({ ...g, fixed: own[i]! })).filter((g) => g.pieces);
    const isSame = !glue && shares[end]!.length === 1;
    const others = shares.slice(end, last).flat().length;
    end = last;
    if (isSame) return { pieces: others, fixed, glue: null };
    if (!left.length) return separate(others, fixed);
    if (left.length === 1) return { ...left[0]!, pieces: left[0]!.pieces + others };
    return { pieces: left.reduce((sum, g) => sum + g.pieces, others), fixed: left.some((g) => g.fixed), glue: left };
  };
  const { fixed, glue } = trim({ pieces: shares.length, glue: body.glue, fixed: body.fixed });
  return { pieces: shares.flat(), glue, fixed };
}

/**
 * Replaces a body with what it consists of, which continues its motion. If only some of its parts are given, they become
 * another body, which is returned.
 */
export function divide(body: Body, parts: PartSet): Promise<Body[]> {
  return inOrder(async () => {
    if (!bodies.has(body.id)) return [];
    const isIn = (source: Source, part: number) => parts.get(source)?.has(part) ?? false;
    const rest = sectionOf(body, isIn, true);
    if (rest.pieces.length) return (await replace([body], [rest, sectionOf(body, isIn, false)])).slice(1);
    const groups = await divisionOf(body);
    return groups.length < 2 ? [body] : replace([body], groups);
  });
}

/**
 * Makes one body of several ones, which stay where they are. If there are only some of the parts of a body, the rest of it is
 * left alone. If there is only one whole body, the parts become guests in it. `prepare` is called right before that.
 */
export function join(parts: PartSet, prepare: () => void): Promise<Body[]> {
  return inOrder(async () => {
    const all = bodiesOf(parts);
    if (all.length < 2) return all;
    const isIn = (source: Source, part: number) => parts.get(source)?.has(part) ?? false;
    const whole = all.filter((b) => isWhole(b, parts));
    const divided = all.filter((b) => !whole.includes(b));
    const taken = divided.map((body) => sectionOf(body, isIn, false));
    const left = divided.map((body) => sectionOf(body, isIn, true));
    // The simulation cannot go back after one of the bodies has been divided.
    const volumeOf = ({ pieces }: Group) => sum(pieces.flatMap(({ piece, parts }) => parts.map((p) => piece.source.volumes[p]!)));
    if ([...taken, ...left].some((group) => volumeOf(group) < TINY)) throw new Error("some of the parts have no volume");
    prepare();
    // What is moved to another body does not fix it.
    if (whole.length) for (const group of taken) group.fixed = false;
    if (whole.length === 1) for (const share of taken.flatMap((group) => group.pieces)) share.isGuest = isStranger(share, whole[0]!.pieces[0]!);
    const members = [...whole.map(({ pieces, glue, fixed }): Group => ({ pieces: pieces.map(allOf), glue, fixed })), ...taken];
    const glue = members.map((m) => ({ pieces: m.pieces.length, fixed: m.fixed, glue: m.glue }));
    const joint: Group = {
      pieces: members.flatMap((m) => m.pieces),
      glue: whole.length === 1 ? whole[0]!.glue : glue,
      fixed: members.some((m) => m.fixed),
      ...(whole.length && { hosts: whole }),
    };
    const [made] = (await replace(all, [joint, ...left])) as [Body];
    // They might have been switched in the meantime.
    whole.forEach((body, i) => (glue[i]!.fixed = body.fixed));
    return [made];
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
  const mates = replaced.flatMap((body) =>
    mateEnds(body).map(({ mate, end, source, part }): MovedEnd => [mate, end, groups.findIndex(isIn(source, part)), body.id]),
  );
  const known = groups.map((g) => maskOf(g.pieces.flatMap(({ piece, parts }) => parts.map((part) => ({ source: piece.source, part })))));
  const specs = groups.map(({ pieces, fixed }) => ({
    pieces: pieces.map(({ piece: { body, source, place, density }, parts }) => ({ from: body.id, source: used.indexOf(source), parts, place, density })),
    fixed,
  }));
  const wasFixed = new Map(replaced.map((b) => [b, b.fixed]));
  const made = await physics.call.regroup(solids, specs, mates, known);
  // The largest part of every body keeps its color.
  const sizeIn = (body: Body, { pieces }: Group) =>
    sum(pieces.filter(({ piece }) => piece.body === body).flatMap(({ piece, parts }) => parts.map((p) => piece.source.volumes[p]!)));
  const heirs = replaced.map((body) => {
    const sizes = groups.map((group) => sizeIn(body, group));
    const size = Math.max(...sizes);
    return { group: sizes.indexOf(size), size, tint: body.tint };
  });
  const inherited: (number | undefined)[] = groups.map(() => undefined);
  for (const { group, tint } of heirs.sort((a, b) => b.size - a.size)) inherited[group] ??= tint;
  const tints = newTints(made.map((m) => m.volumes), inherited);
  const added = made.map(({ id, origin, places, volumes }, i) => {
    const { pieces, glue, fixed: wanted, hosts = [...new Set(pieces.map(({ piece }) => piece.body))] } = groups[i]!;
    // They might have been switched in the meantime.
    const isSwitched = hosts.some((b) => b.fixed !== wasFixed.get(b));
    const isFixed = isSwitched ? hosts.some((b) => b.fixed) : wanted;
    if (isFixed !== wanted) void physics.call.setFixed(id, isFixed);
    const count = glue ? sum(glue.map((g) => g.pieces)) : 1;
    const main = pieces[0]!;
    const own = pieces.map(({ piece: { source, density, render }, ...rest }, k): NewPiece => {
      const { parts, node } = rest;
      // It may have been at home in a component that is not in this body anymore.
      const isAtHome = source === main.piece.source && pathTo({ source, node }).includes(main.node);
      const isGuest = k >= count && (rest.isGuest || !isAtHome);
      const set = new Set(parts);
      const meshes = render.map(({ mesh, detail }) => ({ mesh: extractParts(mesh, set), detail }));
      const shown = meshes.filter((r) => r.mesh !== null) as Piece["render"];
      return { ...rest, isGuest, source, density, place: places[k]!, render: [...shown] };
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

/** What the body consists of: the highest nodes of the trees that do not stand for anything else. */
export function itemsOf({ pieces }: Body): Item[] {
  return pieces.flatMap((piece) => itemsFor({ source: piece.source, node: piece.top }, (p) => piece.source.owners[p] === piece));
}

/** The one of the above that contains the part, which has not been removed. */
export function itemAt(source: Source, part: number): Item {
  return itemsOf(source.owners[part]!.body).find((item) => item.source === source && ownParts(item).includes(part))!;
}

export const nameOf = ({ source, node }: Item) => source.tree[node]!.name;

/** All of the nodes below the given one. */
export function descendants({ source, node }: Item): number[] {
  return source.children[node]!.flatMap((child) => [child, ...descendants({ source, node: child })]);
}

/** Whether all that a node stands for is also what one of those with these keys stands for. */
export function isWithin(item: Item, keys: { has(key: string): boolean }): boolean {
  const { source } = item;
  const isCommon = (node: number) => node === item.node || piecesAt(item).isSubsetOf(piecesAt({ source, node }));
  return pathTo(item).some((node) => keys.has(keyOf({ source, node })) && isCommon(node));
}

/** Whether the node is selected on its own or within a group. */
export const isSelected = (item: Item) => isWithin(item, selection);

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
  for (const body of bodiesOf(partSet(items))) {
    if (itemsOf(body).every((item) => isWithin(item, keys))) opened.delete(body);
    else opened.add(body);
  }
  for (const item of items) {
    if (isSelected(item)) continue;
    const key = keyOf(item);
    for (const node of descendants(item)) {
      const inner = { source: item.source, node };
      if (selection.has(keyOf(inner)) && isWithin(inner, new Set([key]))) selection.delete(keyOf(inner));
    }
    selection.set(key, item);
  }
  refresh();
}

/**
 * Selects the items too, or removes them from the selection if all of them are there. Their neighbors in a group that is
 * selected stay so.
 */
export function toggle(items: Item[]): void {
  const [selected, removed] = [partSet(selection.values()), partSet(items)];
  // Everything that is inside of it may be selected instead.
  if (![...removed].every(([source, set]) => selected.get(source)?.isSupersetOf(set))) return select(items, true);
  for (const [key, item] of [...selection]) {
    const [own, others] = [new Set(ownParts(item)), removed.get(item.source) ?? new Set()];
    if (own.isDisjointFrom(others)) continue;
    selection.delete(key);
    for (const left of itemsFor(item, (p) => own.has(p) && !others.has(p))) selection.set(keyOf(left), left);
  }
  select([], true);
}

/** What the items stand for. */
export function partSet(items: Iterable<Item>): PartSet {
  const out = new Map<Source, Set<number>>();
  for (const item of items) {
    const { source } = item;
    const set = out.get(source) ?? new Set();
    for (const part of ownParts(item)) set.add(part);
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
