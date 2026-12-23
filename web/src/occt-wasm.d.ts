declare module "occt-wasm/dist/occt-wasm.js" {
  /** Emscripten module factory. */
  export default function createModule(options: object): Promise<unknown>;
}
