// Imports one file: reads its structure, distributes the tessellation over the kernel workers unless there are only
// triangles in it already, and assembles the results into bodies.

import { borders } from "../features.ts";
import { explain, loadModule, workerError } from "../loading.ts";
import type { MeshOptions } from "../kernel.ts";
import { type Color, type ItemInfo, type ItemMesh, type ModelInfo, type NodeInfo, type Vec3, determinant, transform } from "../model.ts";
import type { BodyPlan, Extent, ImportEvent, ImportRequest, PartRef, RenderMesh, Split, TreeNode } from "../protocol.ts";
import { RANGE_SIZE } from "../render.ts";
import init, { MeshFile, StepFile } from "../wasm/gerasim_wasm.js";
import moduleUrl from "../wasm/gerasim_wasm_bg.wasm?url";
import type { KernelInit, KernelJob, KernelReply } from "./kernel.ts";

const DEFAULT_COLOR: Color = [0.72, 0.74, 0.77, 1];
/** Typical number of triangles per face, which is used until the faces are known. */
const TRIANGLES_PER_FACE = 20;
/** The details are sent to the viewer in portions of this many triangles. */
const DETAIL_PORTION = 400_000;

const { promise: kernelModule, resolve: setKernel } = Promise.withResolvers<WebAssembly.Module>();
/** One of these is defined. */
let file: StepFile;
let triangles: MeshFile | undefined;
/** Millimeters in a unit of the file if it does not tell what they are. */
let scale: number | undefined;
/** Name of the file without the extension. */
let fileName: string;
let model: ModelInfo;
/** Number of solids that the file lists once more beside the machine that they belong to, and whether to import them. */
let [copies, withCopies] = [0, false];
let isTruncated = false;
/** The largest scale of the instances of every item. */
let scales: number[];
let run: Run | undefined;
/** Several files must not be tessellated at once, because every kernel takes a lot of memory. */
const { promise: permission, resolve: permit } = Promise.withResolvers<void>();
/** Number of kernels that may be running. */
let maxWorkers = Math.min(Math.max(navigator.hardwareConcurrency - 3, 1), 14);
const MAX_WORKERS_YIELDING = 2;

function send(event: ImportEvent, transfer: Transferable[] = []): void {
  postMessage(event, { transfer });
}

function fail(error: unknown): void {
  send({ type: "error", message: isTruncated ? `${explain(error)}, the end of the file is missing` : explain(error) });
}

addEventListener("message", ({ data }: MessageEvent<ImportRequest>) => {
  if (data.type === "start") permit();
  else if (data.type === "kernel") setKernel(data.module);
  else if (data.type === "yield") maxWorkers = Math.min(maxWorkers, MAX_WORKERS_YIELDING);
  else if (data.type === "classify") classify(data.detailThickness);
  else if (data.type === "scale") rescale(data.scale);
  else if (data.type === "copies") includeCopies(data.included);
  else (data.type === "open" ? open(data) : build(data)).catch(fail);
});

async function open(request: ImportRequest & { type: "open" }): Promise<void> {
  fileName = request.file.name.replace(/\.[^.]*$/, "");
  const [text] = await Promise.all([request.file.arrayBuffer(), loadModule(moduleUrl).then((module) => init({ module_or_path: module }))]);
  if (request.format !== "step") {
    triangles = new MeshFile(new Uint8Array(text), request.format === "stl");
    isTruncated = triangles.is_truncated();
    scale = triangles.suggested_scale();
    model = readModel();
    summarize();
    return;
  }
  // It is the last line of the file.
  const isStep = new TextDecoder("latin1").decode(text.slice(0, 1000)).includes("ISO-10303-21");
  const end = new TextDecoder("latin1").decode(text.slice(-1000));
  isTruncated = isStep && !end.includes("END-ISO-10303-21");
  file = new StepFile(new Uint8Array(text));
  model = readModel();
  scales = findScales();
  summarize();
  // The user is probably going to accept the suggested accuracy, so there is no need to wait.
  await permission;
  run ??= new Run(model.tolerance);
}

function summarize(): void {
  const items = model.nodes.flatMap((node) => node.items.map((i) => model.items[i]!));
  const assembly = readAssembly(() => true);
  send({
    type: "summary",
    summary: {
      components: groups(assembly, "components").length,
      solids: groups(assembly, "solids").length,
      faces: triangles ? triangles.num_triangles() / TRIANGLES_PER_FACE : items.reduce((n, item) => n + (item.detail ? 0 : item.faces), 0),
      scale,
      single: items.length < 2,
      tolerance: model.tolerance,
      detailThickness: model.detailThickness,
      copies,
      size: model.hi.map((h, k) => h - model.lo[k]!) as Vec3,
    },
  });
}

/** Changes the number of millimeters in a unit of a file that does not define it. */
function rescale(value: number): void {
  scale = value;
  triangles!.rescale(scale);
  model = readModel();
  summarize();
}

/** Changes the thickness of the layers that do not collide. */
function classify(detailThickness: number): void {
  if (model.detailThickness === detailThickness) return;
  file.classify(detailThickness);
  model = readModel();
  summarize();
  if (run) {
    run.stop();
    run = new Run(model.tolerance);
  }
}

function includeCopies(value: boolean): void {
  withCopies = value;
  model = readModel();
  summarize();
}

function readModel(): ModelInfo {
  const info: ModelInfo = JSON.parse((triangles ?? file).info());
  const isCounted = (item: number) => !info.items[item]!.detail;
  copies = info.nodes.reduce((n, node) => n + (node.copy ? node.items.filter(isCounted).length : 0), 0);
  const nodes = info.nodes.map((node) => (node.copy && !withCopies ? { ...node, items: [] } : node));
  // The user is going to see this many digits.
  return { ...info, nodes, tolerance: Number(info.tolerance.toPrecision(2)) };
}

/** Tessellates everything that collides. */
async function tessellate(tolerance: number, detailThickness: number): Promise<Run> {
  classify(detailThickness);
  if (!run || run.tolerance !== tolerance) {
    run?.stop();
    run = new Run(tolerance);
  }
  await run.primary;
  await promoteDetached(run);
  return run;
}

function readMeshes(file: MeshFile): Map<number, ItemMesh> {
  file.recognize();
  model = readModel();
  return new Map(
    model.items.map(({ faces }, i) => {
      const mesh = file.mesh(i);
      const { positions, normals, indices, faceStarts, irregular, deviation } = mesh;
      mesh.free();
      const faceIds = Uint32Array.from({ length: faces }, (_, k) => k);
      return [i, { positions, normals, indices, faceStarts, faceIds, irregular, deviation }];
    }),
  );
}

async function build(request: ImportRequest & { type: "build" }): Promise<void> {
  await permission;
  const run = triangles ? null : await tessellate(request.tolerance, request.detailThickness);
  const meshes = run?.meshes ?? readMeshes(triangles!);
  const assembly = readAssembly((item) => meshes.has(item));
  const { members } = assembly;
  const render = (parts: number[]) => merge(parts.map((part) => ({ ...members[part]!, part })), meshes, true);
  const bodies: BodyPlan[] = groups(assembly, request.split).map((parts) => ({ parts, render: render(parts) }));
  const parts = members.map(({ item, node }): PartRef => ({
    item,
    surface: !model.items[item]!.solid,
    matrix: model.nodes[node]!.placement,
  }));
  const used = model.items.keys().filter((i) => !model.items[i]!.detail && meshes.has(i));
  const items = new Map([...used].map((i) => [i, meshes.get(i)!]));
  const failed = model.items.filter((i) => !i.detail).length - items.size;
  const incomplete = [...items].filter(([i, mesh]) => mesh.faceIds.length < model.items[i]!.faces).length;
  if (items.size === 0) throw new Error("no solids could be imported");
  const buffers = bodies.flatMap((b) => transferables(b.render));
  const { tolerance, detailThickness } = triangles ? model : request;
  const source = { name: fileName, items, parts, tree: assembly.tree, tolerance, detailThickness };
  // The surfaces in the other files are probably there on purpose.
  const open = triangles ? model.items.filter((i) => !i.solid).length : 0;
  const negative = triangles?.num_negative() ?? 0;
  send({ type: "bodies", source, bodies, extent: extent(bodies), failed, incomplete, open, negative, isTruncated }, buffers);

  if (run) {
    await sendDetails(run, bodies, members);
    run.stop();
  }
  send({ type: "done" });
}

/**
 * The details are found by comparing bounding boxes, which may be deceptive. The ones that do not lie on or
 * inside of the solids that they are attributed to become ordinary items.
 */
async function promoteDetached(run: Run): Promise<void> {
  const hosts = new Map(model.hosts.map(([, , node, item]) => [`${node} ${item}`, { node, item }]));
  const detached = new Set<number>();
  const spanning = new Map<{ node: number; item: number }, Uint32Array>();
  const examine = (host: { node: number; item: number }): boolean => {
    const mesh = run.meshes.get(host.item);
    if (mesh) file.set_host(host.node, host.item, mesh.positions, mesh.indices);
    return mesh !== undefined;
  };
  for (const host of hosts.values()) {
    if (!examine(host)) continue;
    file.detached().forEach((i) => detached.add(i));
    const suspects = file.spanning().filter((i) => !detached.has(i));
    if (suspects.length) spanning.set(host, suspects);
  }
  // The shapes of these are needed to tell a ring around an opening from a cover.
  await run.process(new Set([...spanning.values()].flatMap((items) => [...items])));
  for (const [host, items] of spanning) {
    examine(host);
    for (const i of items) {
      const mesh = run.meshes.get(i);
      if (mesh && !file.is_supported(i, mesh.positions, mesh.indices)) detached.add(i);
    }
  }
  if (detached.size === 0) return;
  for (const item of detached) model.items[item]!.detail = false;
  model.hosts = model.hosts.filter(([, item]) => !detached.has(item));
  await run.process(detached);
}

/** Shows the details as they become available. */
async function sendDetails(run: Run, bodies: BodyPlan[], members: Occurrence[]): Promise<void> {
  const key = (node: number, item: number) => `${node} ${item}`;
  const partOf = new Map(members.map((m, part) => [key(m.node, m.item), part]));
  const bodyOf = new Map(bodies.flatMap(({ parts }, body) => parts.map((part) => [part, body])));
  const occurrences = Map.groupBy(
    // The host may be missing if it could not be imported.
    model.hosts.flatMap(([node, item, ...host]) => {
      const part = partOf.get(key(...host));
      return part === undefined ? [] : { node, item, part };
    }),
    (o) => o.item,
  );

  let pending = new Map<number, Member[]>();
  let triangles = 0;
  const flush = () => {
    for (const members of pending.values()) {
      const render = merge(members, run.meshes, false);
      if (render.length) send({ type: "details", render }, transferables(render));
    }
    pending = new Map();
    triangles = 0;
  };
  for await (const items of run.details()) {
    for (const item of items) {
      for (const member of occurrences.get(item) ?? []) {
        const body = bodyOf.get(member.part)!;
        const list = pending.get(body) ?? [];
        list.push(member);
        pending.set(body, list);
        triangles += (run.meshes.get(item)?.indices.length ?? 0) / 3;
      }
    }
    if (triangles > DETAIL_PORTION) flush();
  }
  flush();
}

/** A solid at its place. */
interface Occurrence {
  node: number;
  item: number;
}

/** Something to be displayed, and the part that it belongs to. */
interface Member extends Occurrence {
  part: number;
}

interface Assembly {
  tree: TreeNode[];
  /** The parts. */
  members: Occurrence[];
}

/** Finds the structure that the user is going to see, without the levels that have nothing to divide. */
function readAssembly(isPresent: (item: number) => boolean): Assembly {
  interface Draft {
    name: string;
    children: Draft[];
    member: Occurrence | null;
    own: boolean;
  }
  const drafts = model.nodes.map(({ name }): Draft => ({ name, children: [], member: null, own: false }));
  const roots: Draft[] = [];
  model.nodes.forEach(({ parent }, i) => (parent === null ? roots : drafts[parent]!.children).push(drafts[i]!));
  // The parents come first, so go backwards.
  for (let i = drafts.length - 1; i >= 0; i--) {
    const draft = drafts[i]!;
    // The components without solids that collide, such as sketches, do not count.
    const components = draft.children.filter((c) => c.member || c.children.length);
    const items = model.nodes[i]!.items.filter((item) => !model.items[item]!.detail && isPresent(item));
    const solids = items.map((item, k): Draft => {
      const name = model.items[item]!.name || (items.length > 1 ? `Solid ${k + 1}` : components.length ? "Solid" : "");
      return { name, children: [], member: { node: i, item }, own: true };
    });
    const several = components.length > 0 && solids.length > 1;
    draft.children = several ? [{ name: "Solids", children: solids, member: null, own: false }, ...components] : [...solids, ...components];
    if (draft.children.length === 1) {
      const [child] = draft.children as [Draft];
      if (!child.own && child.name !== draft.name) draft.name += ` · ${child.name}`;
      [draft.children, draft.member] = [child.children, child.member];
    }
  }
  const filled = roots.filter((r) => r.member || r.children.length);
  const root = filled.length === 1 ? filled[0]! : { name: "", children: filled, member: null, own: false };
  root.name = fileName;
  const assembly: Assembly = { tree: [], members: [] };
  const add = ({ name, children, member, own }: Draft, parent: number | null) => {
    const part = member && assembly.members.push(member) - 1;
    const index = assembly.tree.push({ name, parent, part, own }) - 1;
    children.forEach((c) => add(c, index));
  };
  add(root, null);
  return assembly;
}

/** Divides the parts into bodies. */
function groups({ tree, members }: Assembly, split: Split): number[][] {
  if (split === "whole") return [[...members.keys()]];
  if (split === "solids") return [...members.keys()].map((i) => [i]);
  const top = tree.keys().filter((i) => tree[i]!.parent === 0).toArray();
  // This is a component made of several solids.
  if (top.every((i) => tree[i]!.own)) return [[...members.keys()]];
  const owner: number[] = [];
  const parts = new Map(top.map((i): [number, number[]] => [i, []]));
  tree.forEach(({ parent, part }, i) => {
    owner[i] = parent ? owner[parent]! : i;
    if (part !== null) parts.get(owner[i]!)!.push(part);
  });
  return [...parts.values()];
}

function extent(bodies: BodyPlan[]): Extent {
  const lo: Vec3 = [Infinity, Infinity, Infinity];
  const hi: Vec3 = [-Infinity, -Infinity, -Infinity];
  for (const { positions } of bodies.flatMap((b) => b.render)) {
    for (let i = 0; i < positions.length; i++) {
      const [k, x] = [i % 3, positions[i]!];
      if (x < lo[k]!) lo[k] = x;
      if (x > hi[k]!) hi[k] = x;
    }
  }
  return { lo, hi };
}

function findScales(): number[] {
  const scales = model.items.map(() => 0);
  for (const { placement, items } of model.nodes) {
    const scale = Math.cbrt(Math.abs(determinant(placement)));
    for (const i of items) scales[i] = Math.max(scales[i]!, scale);
  }
  return scales;
}

/** Combines the items into as few meshes as possible to reduce the number of draw calls. */
function merge(members: Member[], meshes: Map<number, ItemMesh>, withEdges: boolean): RenderMesh[] {
  const out: RenderMesh[] = [];
  /** The ones whose edges are drawn already. */
  const outlined = new Set<Member>();
  const available = members.filter(({ item }) => meshes.has(item));
  for (const [transparent, surface] of [[false, false], [false, true], [true, false], [true, true]] as const) {
    const chosen = available
      .filter(({ item }) => !model.items[item]!.solid === surface)
      .map((member) => {
        const { node, item, part } = member;
        const mesh = meshes.get(item)!;
        const colors = faceColors(model.items[item]!, mesh, item, model.nodes[node]!);
        const faces = [...colors.keys()].filter((f) => colors[f]![3] < 0.99 === transparent);
        const size = (f: number) => (mesh.faceStarts[f + 1]! - mesh.faceStarts[f]!) * 3;
        return { member, node, part, mesh, colors, faces, indices: faces.reduce((n, f) => n + size(f), 0) };
      })
      .filter((c) => c.faces.length > 0);
    if (chosen.length === 0) continue;
    const vertices = chosen.reduce((n, c) => n + c.mesh.positions.length / 3, 0);
    const positions = new Float32Array(vertices * 3);
    const normals = new Int8Array(vertices * 4);
    const colors = new Uint16Array(vertices * 4);
    const indices = new Uint32Array(chosen.reduce((n, c) => n + c.indices, 0));
    const outlines = chosen.map(({ member }) => {
      if (!withEdges || outlined.has(member)) return new Uint32Array();
      outlined.add(member);
      return outline(member.item, meshes.get(member.item)!);
    });
    const edges = new Uint32Array(outlines.reduce((n, o) => n + o.length, 0));
    const ranges = new Uint32Array(chosen.length * RANGE_SIZE);
    let [v, t, e] = [0, 0, 0];
    for (const [k, c] of chosen.entries()) {
      const start = [v, t, e];
      const matrix = model.nodes[c.node]!.placement;
      const mirrored = determinant(matrix) < 0;
      const { positions: p, normals: n } = c.mesh;
      const count = p.length / 3;
      for (let i = 0; i < count; i++) {
        const k = i * 3;
        positions.set(transform(matrix, p[k]!, p[k + 1]!, p[k + 2]!, 1), (v + i) * 3);
        const direction = transform(matrix, n[k]!, n[k + 1]!, n[k + 2]!, 0);
        const length = Math.hypot(...direction) || 1;
        normals.set(direction.map((x) => Math.round((x / length) * 127)), (v + i) * 4);
      }
      // The kernel does not share vertices between the faces.
      for (const face of c.faces) {
        const color = linear(c.colors[face]!);
        const start = t;
        for (let i = c.mesh.faceStarts[face]! * 3; i < c.mesh.faceStarts[face + 1]! * 3; i++) {
          const vertex = v + c.mesh.indices[i]!;
          indices[t++] = vertex;
          colors.set(color, vertex * 4);
        }
        // The outer side is defined by the order of the vertices.
        if (mirrored) for (let i = start; i < t; i += 3) indices.subarray(i, i + 3).reverse();
      }
      for (const i of outlines[k]!) edges[e++] = v + i;
      v += count;
      ranges.set([c.part, start[0]!, v, start[1]!, t, start[2]!, e], k * RANGE_SIZE);
    }
    out.push({ positions, normals, colors, indices, edges, ranges, transparent, surface });
  }
  return out;
}

/** The items may occur many times. */
const outlineCache = new Map<number, { mesh: ItemMesh; edges: Uint32Array<ArrayBuffer> }>();

function outline(item: number, mesh: ItemMesh): Uint32Array<ArrayBuffer> {
  let entry = outlineCache.get(item);
  if (entry?.mesh !== mesh) outlineCache.set(item, (entry = { mesh, edges: borders(mesh) }));
  return entry.edges;
}

/** Colors of the faces of an occurrence of the item in the order of the mesh. */
function faceColors(item: ItemInfo, mesh: ItemMesh, index: number, node: NodeInfo): Color[] {
  // If the kernel has dropped or divided some of the faces, it is not known which of them is which.
  const exact = mesh.faceIds.at(-1)! + 1 === item.faces;
  const own = node.colors.find(([i]) => i === index)?.[1];
  const ownFaces = node.faceColors.filter(([i]) => i === index).map(([, face, color]) => [face, color] as const);
  const special = new Map(exact ? [...item.faceColors, ...ownFaces] : []);
  const common = own ?? item.color ?? (exact ? undefined : item.faceColors[0]?.[1]) ?? DEFAULT_COLOR;
  return [...mesh.faceIds].map((id) => special.get(id) ?? common);
}

/** Converts sRGB to the normalized linear representation. */
function linear(c: Color): number[] {
  const f = (x: number) => (x <= 0.04045 ? x / 12.92 : ((x + 0.055) / 1.055) ** 2.4);
  return [f(c[0]), f(c[1]), f(c[2]), c[3]].map((x) => Math.round(Math.min(Math.max(x, 0), 1) * 65535));
}

function transferables(meshes: RenderMesh[]): Transferable[] {
  return meshes.flatMap((m) => [m.positions, m.normals, m.colors, m.indices, m.edges, m.ranges].map((a) => a.buffer));
}

/** Tessellation of the whole model with the given accuracy. */
class Run {
  readonly meshes = new Map<number, ItemMesh>();
  /** Resolved when everything except the details is ready. */
  readonly primary: Promise<void>;
  private readonly workers: Worker[] = [];
  private readonly queue: number[][];
  private readonly ready: number[][] = [];
  private readonly numDetails: number;
  private detailsDone = 0;
  private notify: () => void = () => {};
  private error: unknown;
  private stopped = false;
  private active = 0;

  constructor(readonly tolerance: number) {
    this.queue = [...model.chunks];
    const details = new Set(this.queue.filter((chunk) => model.items[chunk[0]!]!.detail));
    const isDetail = (chunk: number[]) => details.has(chunk);
    this.numDetails = details.size;
    const total = this.queue.length - this.numDetails;
    let done = 0;
    this.primary = new Promise((resolve, reject) => {
      const onChunk = (chunk: number[]) => {
        if (isDetail(chunk)) {
          this.detailsDone++;
          this.ready.push(chunk);
          send({ type: "progress", done: this.detailsDone, total: this.numDetails, details: true });
        } else {
          done++;
          send({ type: "progress", done, total, details: false });
          if (done === total) resolve();
        }
        this.notify();
      };
      const onError = (error: unknown) => {
        this.error = error;
        reject(error instanceof Error ? error : new Error("CAD kernel failure"));
        this.notify();
      };
      // A few cores are left for the simulation and the rendering.
      const count = Math.min(maxWorkers, this.queue.length);
      for (let i = 0; i < count; i++) this.work(onChunk).catch(onError);
    });
    this.primary.catch(() => {}); // Reported when awaited.
  }

  /** Tessellates the items out of turn, as something that collides. */
  async process(items: Set<number>): Promise<void> {
    // Items of different kinds must not be mixed.
    const queue = model.chunks.map((chunk) => chunk.filter((i) => items.has(i))).filter((chunk) => chunk.length);
    const work = async () => {
      const worker = await this.startWorker();
      for (let chunk = queue.shift(); chunk; chunk = queue.shift()) await this.mesh(worker, chunk, true);
      worker.terminate();
    };
    await Promise.all(Array.from({ length: Math.min(queue.length, 4) }, work));
  }

  /** Yields the detail items as they become ready. */
  async *details(): AsyncGenerator<number[]> {
    for (let i = 0; i < this.numDetails; i++) {
      while (this.ready.length === 0) {
        if (this.error) throw this.error;
        await new Promise<void>((resolve) => (this.notify = resolve));
      }
      yield this.ready.shift()!;
    }
  }

  stop(): void {
    this.stopped = true;
    this.workers.forEach((w) => w.terminate());
  }

  private async work(onChunk: (chunk: number[]) => void): Promise<void> {
    this.active++;
    const worker = await this.startWorker();
    while (!this.stopped && this.active <= maxWorkers) {
      const chunk = this.queue.shift();
      if (!chunk) break;
      // Some of them may have been processed out of turn.
      const rest = chunk.filter((i) => !this.meshes.has(i));
      if (rest.length) await this.mesh(worker, rest);
      onChunk(chunk);
    }
    this.active--;
    worker.terminate();
  }

  private async startWorker(): Promise<Worker> {
    const module = await kernelModule;
    const worker = new Worker(new URL("./kernel.ts", import.meta.url), { type: "module" });
    if (this.stopped) worker.terminate();
    this.workers.push(worker);
    worker.postMessage({ module } satisfies KernelInit);
    return worker;
  }

  /** Tessellates items of the same kind. What has been processed out of turn takes precedence. */
  private async mesh(worker: Worker, chunk: number[], replace = false): Promise<void> {
    const detail = model.items[chunk[0]!]!.detail;
    // The instances may be scaled.
    const scale = Math.max(...chunk.map((i) => scales[i]!));
    const options: MeshOptions = {
      linearDeflection: (detail ? Math.max(this.tolerance * 3, 0.05) : this.tolerance) / scale,
      angularDeflection: detail ? 0.9 : 0.5,
    };
    const step = file.extract(new Uint32Array(chunk));
    const items = chunk.map((i) => model.items[i]!);
    const meshes = await this.request(worker, { step, items, options }, chunk);
    chunk.forEach((item, k) => {
      if (meshes[k] && (replace || !this.meshes.has(item))) this.meshes.set(item, meshes[k]);
    });
  }

  private request(worker: Worker, job: KernelJob, chunk: number[]): Promise<(ItemMesh | null)[]> {
    return new Promise((resolve, reject) => {
      worker.onmessage = ({ data }: MessageEvent<KernelReply>) => {
        if ("error" in data) reject(new Error(`CAD kernel failure: ${data.error}`));
        else if ("retry" in data) worker.postMessage(file.extract(new Uint32Array([chunk[data.retry]!])));
        else resolve(data.meshes);
      };
      worker.onerror = (e) => reject(new Error(workerError(e, "the CAD kernel")));
      worker.postMessage(job, [job.step.buffer]);
    });
  }
}
