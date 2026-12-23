import { parentPort } from "node:worker_threads";
import { OcctKernel } from "occt-wasm";
import { tessellate } from "../src/kernel.ts";

const kernel = OcctKernel.init();
parentPort!.on("message", async ({ step, items, options }) => {
  const fail = () => Promise.reject(new Error("individual processing is not supported"));
  parentPort!.postMessage(await tessellate(await kernel, step, items, options, fail));
});
