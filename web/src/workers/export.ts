// Makes files for 3D printing. If the original STEP file is available, the parts are meshed again, because the meshes
// that are used in the simulation are rather coarse.

import { type MeshOptions, tessellate } from "../kernel.ts";
import { explain, loadModule } from "../loading.ts";
import type { ItemMesh, ModelInfo } from "../model.ts";
import { type PrintedPart, write3mf } from "../threemf.ts";
import init, { StepFile } from "../wasm/gerasim_wasm.js";
import moduleUrl from "../wasm/gerasim_wasm_bg.wasm?url";
import { zip } from "../zip.ts";
import { startKernel } from "./occt.ts";

/** What becomes a file. */
export interface Model {
  name: string;
  parts: (Omit<PrintedPart, "mesh"> & { source: number; item: number })[];
}

export interface ExportRequest {
  /** If there are several of them, the result is an archive. */
  models: Model[];
  sources: {
    /** The STEP file, if it is known. */
    file: File | null;
    /** The ones that are needed, and their deviation from the original, mm. */
    items: Map<number, ItemMesh>;
    tolerance: number;
  }[];
  kernel: WebAssembly.Module | null;
}

export type ExportReply =
  | { done: number; total: number }
  | {
      blob: Blob;
      /** Indices of the sources whose files could not be read. */
      unread: number[];
      /** How many items of the others could not be meshed again. */
      failed: number;
    }
  | { error: string };

/** This is finer than what the printers are capable of. */
const FINE: MeshOptions = { linearDeflection: 0.01, angularDeflection: 0.2 };

const send = (reply: ExportReply) => postMessage(reply);

addEventListener("message", ({ data }: MessageEvent<ExportRequest>) => {
  process(data).catch((e: unknown) => send({ error: explain(e) }));
});

async function process({ models, sources, kernel: module }: ExportRequest): Promise<void> {
  const total = sources.reduce((n, { file, items }) => n + (file ? items.size : 0), 0);
  const unread: number[] = [];
  let [done, failed] = [0, 0];
  if (total) {
    let [kernel] = await Promise.all([startKernel(module!), loadModule(moduleUrl).then((module) => init({ module_or_path: module }))]);
    for (const [index, { file, items, tolerance }] of sources.entries()) {
      if (!file || !items.size) continue;
      const text = await file.arrayBuffer().catch(() => null);
      // It has been changed or deleted since then.
      if (!text) {
        unread.push(index);
        done += items.size;
        continue;
      }
      const step = new StepFile(new Uint8Array(text));
      const info: ModelInfo = JSON.parse(step.info());
      const options = { ...FINE, linearDeflection: Math.min(FINE.linearDeflection, tolerance) };
      for (const [i, coarse] of items) {
        const extract = async () => step.extract(new Uint32Array([i]));
        const [mesh] = await tessellate(kernel, await extract(), [info.items[i]!], options, extract).catch(async () => {
          // It is out of memory, and cannot be used anymore.
          kernel = await startKernel(module!);
          return [];
        });
        if (mesh && mesh.faceIds.length >= coarse.faceIds.length) items.set(i, mesh);
        else failed++;
        send({ done: ++done, total });
      }
      step.free();
    }
  }
  const files: [string, Blob][] = [];
  for (const { name, parts } of models) {
    const own = parts.map((p) => ({ ...p, mesh: sources[p.source]!.items.get(p.item)! }));
    files.push([name, await write3mf(name, own)]);
  }
  if (files.length === 1) return send({ blob: files[0]![1], unread, failed });
  const contents = files.map(async ([name, blob]): Promise<[string, Uint8Array<ArrayBuffer>]> => [`${name}.3mf`, new Uint8Array(await blob.arrayBuffer())]);
  send({ blob: await zip(await Promise.all(contents), "application/zip"), unread, failed });
}
