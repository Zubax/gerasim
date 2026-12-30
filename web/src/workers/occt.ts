// Starts the CAD kernel in a worker.

import { OcctKernel } from "occt-wasm";
import createModule from "occt-wasm/dist/occt-wasm.js";

/** The compiled code is shared between the workers. */
export function startKernel(module: WebAssembly.Module): Promise<OcctKernel> {
  return new Promise((resolve, reject) => {
    const instantiateWasm = (imports: WebAssembly.Imports, done: (i: WebAssembly.Instance) => void) => {
      WebAssembly.instantiate(module, imports).then(done).catch(reject);
      return {};
    };
    const factory = (options: object) => createModule({ ...options, instantiateWasm });
    OcctKernel.init({ createModule: factory as never, wasm: new Uint8Array() }).then(resolve, reject);
  });
}
