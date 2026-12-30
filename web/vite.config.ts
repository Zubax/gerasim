import { defineConfig } from "vite";

// Shared memory requires the page to be cross-origin isolated.
const headers = {
  "Cross-Origin-Opener-Policy": "same-origin",
  "Cross-Origin-Embedder-Policy": "require-corp",
};

/** Only the official builds have it. */
const version = process.env["GITHUB_SHA"] ?? "";

export default defineConfig({
  server: { headers },
  preview: { headers },
  define: { VERSION: JSON.stringify(version), BUILD_TIME: version ? Date.now() : 0 },
  worker: { format: "es" },
  build: { target: "esnext", chunkSizeWarningLimit: 2000 },
  optimizeDeps: { exclude: ["occt-wasm"] },
});
