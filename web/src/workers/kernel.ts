// Runs the CAD kernel. There are many of these working in parallel.

import { explain } from "../loading.ts";
import type { OcctKernel } from "occt-wasm";
import { type MeshOptions, tessellate } from "../kernel.ts";
import type { ItemInfo, ItemMesh } from "../model.ts";
import { startKernel } from "./occt.ts";

export interface KernelInit {
  module: WebAssembly.Module;
}

export interface KernelJob {
  step: Uint8Array;
  items: ItemInfo[];
  options: MeshOptions;
}

export type KernelReply = { meshes: (ItemMesh | null)[] } | { retry: number } | { error: string };

let kernel: Promise<OcctKernel>;
/** Replies to the requests for the STEP files of individual items. */
let individual: ((step: Uint8Array) => void) | undefined;

addEventListener("message", ({ data }: MessageEvent<KernelInit | KernelJob | Uint8Array>) => {
  if (data instanceof Uint8Array) {
    individual?.(data);
  } else if ("module" in data) {
    kernel = startKernel(data.module);
    kernel.catch(() => {}); // Reported when it is used.
  } else {
    // The parent is not notified about the rejected promises.
    process(data).catch((e: unknown) => postMessage({ error: explain(e) } satisfies KernelReply));
  }
});

async function process({ step, items, options }: KernelJob): Promise<void> {
  const meshes = await tessellate(await kernel, step, items, options, (index) => {
    const reply = new Promise<Uint8Array>((resolve) => (individual = resolve));
    postMessage({ retry: index } satisfies KernelReply);
    return reply;
  });
  const buffers = meshes.flatMap((m) =>
    m ? [m.positions, m.normals, m.indices, m.faceStarts, m.faceIds].map((a) => a.buffer) : [],
  );
  postMessage({ meshes } satisfies KernelReply, { transfer: [...new Set(buffers)] as Transferable[] });
}
