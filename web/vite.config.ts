import { defineConfig } from "vite";

// Shared memory requires the page to be cross-origin isolated.
const headers = {
  "Cross-Origin-Opener-Policy": "same-origin",
  "Cross-Origin-Embedder-Policy": "require-corp",
};

export default defineConfig({
  server: { headers },
  preview: { headers },
  define: { VERSION: JSON.stringify(process.env["GITHUB_SHA"] ?? "") },
  worker: { format: "es" },
  build: { target: "esnext", chunkSizeWarningLimit: 2000 },
  optimizeDeps: { exclude: ["occt-wasm"] },
});
