// Saves the selected parts for 3D printing.

import { Matrix4 } from "three/webgpu";
import { openBodies } from "./actions.ts";
import { type Body, type Item, type Source, bodiesOf, itemsOf, nameOf, partSet, partsIn, selection } from "./app.ts";
import { type Target, chooseTarget, store } from "./files.ts";
import { getKernel } from "./importing.ts";
import { workerError } from "./loading.ts";
import { IDENTITY } from "./model.ts";
import { progressToast, toast } from "./ui.ts";
import type { ExportReply, ExportRequest, Model } from "./workers/export.ts";

let isBusy = false;

/** Every selected body is a file, and so is everything that is selected inside of a body. */
export async function exportSelected(): Promise<void> {
  if (isBusy) return void toast("Busy, try again later", "info");
  const sources: Source[] = [];
  const models = uniqueNames(listModels(sources));
  if (!models.length) return void toast(selection.size ? "What is selected has no volume" : "Select what to export", "info");
  const [first] = models as [Model];
  const request = { models, sources: sources.map((s, i) => describe(s, models, i)) };
  const target = await (models.length === 1
    ? chooseTarget(first.name, ".3mf", "3D printing", "model/3mf")
    : chooseTarget(sources.length === 1 ? `${sources[0]!.name} parts` : "parts", ".zip", "Archive", "application/zip"));
  if (!target || isBusy) return;
  isBusy = true;
  const progress = progressToast("Exporting…");
  try {
    await run(request, target, progress);
  } catch (error) {
    toast(`Cannot export: ${(error as Error).message}`);
  } finally {
    isBusy = false;
    progress.remove();
  }
}

/** Adds the files that they come from to the list. */
function listModels(sources: Source[]): Model[] {
  const open = new Set(openBodies());
  const contents = bodiesOf(partSet(selection.values())).flatMap((body) => {
    if (open.has(body)) return [...selection.values()].map((item) => ({ body, items: [item] }));
    return [{ body, items: itemsOf(body) }];
  });
  return contents.map(({ body, items }) => makeModel(body, items, sources)).filter((m) => m.parts.length);
}

function makeModel(body: Body, items: Item[], sources: Source[]): Model {
  const parts = partSet(items);
  const chosen = partsIn(body).filter(({ piece: { source }, part }) => parts.get(source)?.has(part) && !source.parts[part]!.surface);
  // The first one is oriented the same way as in its file, no matter how it lies now.
  const origin = new Matrix4().fromArray(chosen[0]?.piece.place ?? IDENTITY).invert();
  const own = chosen.map(({ piece: { source, place }, part }) => {
    const { item, matrix } = source.parts[part]!;
    if (!sources.includes(source)) sources.push(source);
    const name = source.tree.find((n) => n.part === part)!.name;
    const placed = origin.clone().multiply(new Matrix4().fromArray(place)).multiply(new Matrix4().fromArray(matrix));
    return { name, source: sources.indexOf(source), item, matrix: placed.toArray() };
  });
  const [first, ...others] = items as [Item, ...Item[]];
  const name = others.length ? `${nameOf(first)} and ${others.length} more` : nameOf(first);
  return { name: name.replace(/[\\/:*?"<>|\0-\x1f]/g, "_") || "part", parts: own };
}

function uniqueNames(models: Model[]): Model[] {
  const used = new Set<string>();
  return models.map((model) => {
    let { name } = model;
    for (let k = 2; used.has(name.toLowerCase()); k++) name = `${model.name} (${k})`;
    used.add(name.toLowerCase());
    return { ...model, name };
  });
}

function describe({ original, items, tolerance }: Source, models: Model[], index: number): ExportRequest["sources"][number] {
  const needed = new Set(models.flatMap(({ parts }) => parts.filter((p) => p.source === index).map((p) => p.item)));
  return { file: original, items: new Map([...items].filter(([item]) => needed.has(item))), tolerance };
}

async function run(request: Omit<ExportRequest, "kernel">, target: Target, progress: HTMLElement): Promise<void> {
  const kernel = request.sources.some((s) => s.file) ? await getKernel() : null;
  const worker = new Worker(new URL("./workers/export.ts", import.meta.url), { type: "module" });
  try {
    const { blob, failed } = await new Promise<Extract<ExportReply, { blob: Blob }>>((resolve, reject) => {
      worker.onerror = (e) => reject(new Error(workerError(e, "a part of the application")));
      worker.onmessage = ({ data }: MessageEvent<ExportReply>) => {
        if ("error" in data) reject(new Error(data.error));
        else if ("blob" in data) resolve(data);
        else progress.textContent = `Exporting… ${Math.floor((100 * data.done) / data.total)}%`;
      };
      worker.postMessage({ ...request, kernel } satisfies ExportRequest);
    });
    await store(blob, target);
    // The triangles that come from a mesh are as good as they can be.
    const isCoarse = ({ file, items }: ExportRequest["sources"][number]) => !file && [...items.values()].some((m) => m.deviation === undefined);
    const coarse = request.sources.filter((s) => (s.file ? failed > 0 : isCoarse(s)));
    if (coarse.length) {
      const deviation = Math.max(...coarse.map((s) => s.tolerance));
      toast(`Curved surfaces are only accurate to ${deviation} mm, because the original file is not available. Import it again to do better`, "info");
    }
  } finally {
    worker.terminate();
  }
}
