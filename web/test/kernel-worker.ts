import { parentPort } from "node:worker_threads";
import { OcctKernel } from "occt-wasm";
import { tessellate } from "../src/kernel.ts";

const kernel = OcctKernel.init();
let individual: ((step: Uint8Array) => void) | undefined;
parentPort!.on("message", async (data) => {
  if (data instanceof Uint8Array) return individual?.(data);
  const meshes = await tessellate(await kernel, data.step, data.items, data.options, (index) => {
    const reply = new Promise<Uint8Array>((resolve) => (individual = resolve));
    parentPort!.postMessage({ retry: index });
    return reply;
  });
  parentPort!.postMessage({ meshes });
});
