// Executes parts of the computations of the physics worker.

import type { PhysicsModule } from "../protocol.ts";
import init, { help } from "../wasm/gerasim_wasm.js";

addEventListener("message", async ({ data }: MessageEvent<PhysicsModule>) => {
  await init({ module_or_path: data.module, memory: data.memory });
  // The page is not told about the errors of asynchronous functions.
  setTimeout(help);
});
