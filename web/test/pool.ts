// Runs the import pipeline of a STEP file in Node with a pool of worker threads.

import { readFileSync } from "node:fs";
import { Worker } from "node:worker_threads";
import type { ItemMesh, ModelInfo } from "../src/model.ts";
import { StepFile, initSync } from "../src/wasm/gerasim_wasm.js";

export function initCore(): void {
  initSync({ module: readFileSync("src/wasm/gerasim_wasm_bg.wasm") });
}

export async function importStep(path: string, details: boolean, workers = 10) {
  initCore();
  const t0 = performance.now();
  const file = new StepFile(readFileSync(path));
  const info: ModelInfo = JSON.parse(file.info());
  const parsed = performance.now() - t0;
  const chunks = info.chunks.filter((c) => details || !info.items[c[0]!]!.detail);
  const meshes: (ItemMesh | null)[] = new Array(info.items.length).fill(null);
  let next = 0;
  let retries = 0;
  await Promise.all(
    Array.from({ length: Math.min(workers, chunks.length) }, async () => {
      const worker = new Worker(new URL("./kernel-worker.js", import.meta.url));
      while (next < chunks.length) {
        const chunk = chunks[next++]!;
        const tolerance = info.tolerance;
        worker.postMessage({
          step: file.extract(new Uint32Array(chunk)),
          items: chunk.map((i) => info.items[i]),
          options: { linearDeflection: tolerance, angularDeflection: 0.5 },
        });
        const reply = await new Promise<(ItemMesh | null)[]>((ok, fail) => {
          worker.once("error", fail);
          const receive = (reply: { retry: number } | { meshes: (ItemMesh | null)[] }) => {
            if ("retry" in reply) {
              retries++;
              worker.postMessage(file.extract(new Uint32Array([chunk[reply.retry]!])));
              return;
            }
            worker.off("error", fail);
            worker.off("message", receive);
            ok(reply.meshes);
          };
          worker.on("message", receive);
        });
        chunk.forEach((item, k) => (meshes[item] = reply[k]!));
      }
      await worker.terminate();
    }),
  );
  return { file, info, meshes, parsed, retries, total: performance.now() - t0 };
}
