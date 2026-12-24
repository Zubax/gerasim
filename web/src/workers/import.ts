// Imports one STEP file: reads its structure, distributes the tessellation over the kernel workers, and
// assembles the results into bodies.

import type { MeshOptions } from "../kernel.ts";
import { type Color, type ItemInfo, type ItemMesh, type ModelInfo, type NodeInfo, type Vec3 } from "../model.ts";
import type { BodyPlan, Extent, ImportEvent, ImportRequest, RenderMesh, Split } from "../protocol.ts";
import init, { StepFile } from "../wasm/gerasim_wasm.js";
import type { KernelInit, KernelJob, KernelReply } from "./kernel.ts";

const DEFAULT_COLOR: Color = [0.72, 0.74, 0.77, 1];
/** The details are sent to the viewer in portions of this many triangles. */
const DETAIL_PORTION = 400_000;

const { promise: kernelModule, resolve: setKernel } = Promise.withResolvers<WebAssembly.Module>();
let file: StepFile;
let model: ModelInfo;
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
  send({ type: "error", message: error instanceof Error ? error.message : String(error) });
}

addEventListener("message", ({ data }: MessageEvent<ImportRequest>) => {
  if (data.type === "start") permit();
  else if (data.type === "kernel") setKernel(data.module);
  else if (data.type === "yield") maxWorkers = Math.min(maxWorkers, MAX_WORKERS_YIELDING);
  else if (data.type === "classify") classify(data.detailThickness);
  else (data.type === "open" ? open(data) : build(data)).catch(fail);
});

async function open(request: ImportRequest & { type: "open" }): Promise<void> {
  const [text] = await Promise.all([request.file.arrayBuffer(), init()]);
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
  send({
    type: "summary",
    summary: {
      components: groups("components").length,
      solids: groups("solids").length,
      faces: items.reduce((n, item) => n + (item.detail ? 0 : item.faces), 0),
      single: items.length < 2,
      tolerance: model.tolerance,
      detailThickness: model.detailThickness,
      size: model.hi.map((h, k) => h - model.lo[k]!) as Vec3,
    },
  });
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

function readModel(): ModelInfo {
  const info: ModelInfo = JSON.parse(file.info());
  // The user is going to see this many digits.
  return { ...info, tolerance: Number(info.tolerance.toPrecision(2)) };
}

async function build({ split, tolerance, detailThickness }: ImportRequest & { type: "build" }): Promise<void> {
  await permission;
  classify(detailThickness);
  if (!run || run.tolerance !== tolerance) {
    run?.stop();
    run = new Run(tolerance);
  }
  await run.primary;
  await promoteDetached(run);
  const plan = groups(split);
  const meshes = run.meshes;
  const bodies: BodyPlan[] = plan.map(({ name, members }) => ({
    name,
    parts: members
      .filter((m) => meshes.has(m.item))
      .map(({ item, node }) => ({
        item,
        surface: !model.items[item]!.solid,
        matrix: model.nodes[node]!.placement,
      })),
    render: merge(members, meshes),
  }));
  const used = model.items.keys().filter((i) => !model.items[i]!.detail && meshes.has(i));
  const items = new Map([...used].map((i) => [i, meshes.get(i)!]));
  const failed = model.items.filter((i) => !i.detail).length - items.size;
  const incomplete = [...items].filter(([i, mesh]) => mesh.faceIds.length < model.items[i]!.faces).length;
  if (items.size === 0) throw new Error("no solids could be imported");
  const buffers = bodies.flatMap((b) => transferables(b.render));
  send({ type: "bodies", bodies, items, extent: extent(bodies), tolerance, detailThickness, failed, incomplete }, buffers);

  await sendDetails(run, plan);
  run.stop();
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
async function sendDetails(run: Run, plan: Group[]): Promise<void> {
  const key = (node: number, item: number) => `${node} ${item}`;
  const owners = new Map(plan.flatMap((g, i) => g.members.map((m) => [key(m.node, m.item), i])));
  const occurrences = Map.groupBy(
    model.hosts.map(([node, item, ...host]) => ({ node, item, body: owners.get(key(...host)) ?? 0 })),
    (o) => o.item,
  );

  let pending = new Map<number, Member[]>();
  let triangles = 0;
  const flush = () => {
    for (const [body, members] of pending) {
      const render = merge(members, run.meshes);
      if (render.length) send({ type: "details", body, render }, transferables(render));
    }
    pending = new Map();
    triangles = 0;
  };
  for await (const items of run.details()) {
    for (const item of items) {
      for (const { body, ...member } of occurrences.get(item) ?? []) {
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

interface Member {
  node: number;
  item: number;
}

interface Group {
  name: string;
  members: Member[];
}

/** Divides the model into bodies. */
function groups(split: Split): Group[] {
  const members = (node: number): Member[] =>
    model.nodes[node]!.items.filter((i) => !model.items[i]!.detail).map((item) => ({ node, item }));
  const all = model.nodes.keys().toArray();
  if (split === "whole") {
    return [{ name: model.nodes[0]!.name, members: all.flatMap(members) }];
  }
  if (split === "solids") {
    return all.flatMap((n) => members(n).map((m) => ({ name: model.nodes[n]!.name, members: [m] })));
  }
  const children = new Map<number | null, number[]>();
  // The parents come first. The components without solids that collide, such as sketches, do not count.
  const filled = all.map((node) => members(node).length > 0);
  for (let i = filled.length - 1; i > 0; i--) {
    const { parent } = model.nodes[i]!;
    if (filled[i] && parent !== null) filled[parent] = true;
  }
  model.nodes.forEach((node, i) => {
    if (!filled[i]) return;
    const list = children.get(node.parent) ?? [];
    list.push(i);
    children.set(node.parent, list);
  });
  // Skip the levels that have nothing to divide. An assembly may have solids of its own next to the components.
  let level = children.get(null)!;
  let own: number[] = [];
  while (level.length === 1 && !own.length && children.has(level[0]!)) {
    if (members(level[0]!).length) own = level;
    level = children.get(level[0]!)!;
  }
  const collect = (node: number): Member[] => [
    ...members(node),
    ...(children.get(node) ?? []).flatMap(collect),
  ];
  const group = (node: number, members: Member[]): Group => ({ name: model.nodes[node]!.name, members });
  return [...own.map((n) => group(n, members(n))), ...level.map((n) => group(n, collect(n)))].filter(
    (g) => g.members.length > 0,
  );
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

function transform(m: number[], x: number, y: number, z: number, w: number): Vec3 {
  return [
    m[0]! * x + m[4]! * y + m[8]! * z + m[12]! * w,
    m[1]! * x + m[5]! * y + m[9]! * z + m[13]! * w,
    m[2]! * x + m[6]! * y + m[10]! * z + m[14]! * w,
  ];
}

function findScales(): number[] {
  const scales = model.items.map(() => 0);
  for (const { placement, items } of model.nodes) {
    const scale = Math.cbrt(Math.abs(determinant(placement)));
    for (const i of items) scales[i] = Math.max(scales[i]!, scale);
  }
  return scales;
}

function determinant([a, b, c, , d, e, f, , g, h, i]: number[]): number {
  return a! * (e! * i! - f! * h!) - d! * (b! * i! - c! * h!) + g! * (b! * f! - c! * e!);
}

/** Combines the items into as few meshes as possible to reduce the number of draw calls. */
function merge(members: Member[], meshes: Map<number, ItemMesh>): RenderMesh[] {
  const out: RenderMesh[] = [];
  const available = members.filter(({ item }) => meshes.has(item));
  for (const [transparent, surface] of [[false, false], [false, true], [true, false], [true, true]] as const) {
    const chosen = available
      .filter(({ item }) => !model.items[item]!.solid === surface)
      .map(({ node, item }) => {
        const mesh = meshes.get(item)!;
        const colors = faceColors(model.items[item]!, mesh, item, model.nodes[node]!);
        const faces = [...colors.keys()].filter((f) => colors[f]![3] < 0.99 === transparent);
        const size = (f: number) => (mesh.faceStarts[f + 1]! - mesh.faceStarts[f]!) * 3;
        return { node, mesh, colors, faces, indices: faces.reduce((n, f) => n + size(f), 0) };
      })
      .filter((c) => c.faces.length > 0);
    if (chosen.length === 0) continue;
    const vertices = chosen.reduce((n, c) => n + c.mesh.positions.length / 3, 0);
    const positions = new Float32Array(vertices * 3);
    const normals = new Int8Array(vertices * 4);
    const colors = new Uint16Array(vertices * 4);
    const indices = new Uint32Array(chosen.reduce((n, c) => n + c.indices, 0));
    let [v, t] = [0, 0];
    for (const c of chosen) {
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
      v += count;
    }
    out.push({ positions, normals, colors, indices, transparent, surface });
  }
  return out;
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
  return meshes.flatMap((m) => [m.positions, m.normals, m.colors, m.indices].map((a) => a.buffer));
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
      worker.onerror = (e) => reject(new Error(e.message || "CAD kernel failure"));
      worker.postMessage(job, [job.step.buffer]);
    });
  }
}
