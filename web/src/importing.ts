// Turns STEP files into bodies.

import kernelUrl from "occt-wasm/dist/occt-wasm.wasm?url";
import { type Source, addBody, addDetails, addSource, bodies, inOrder, physics, structureChanged, viewer } from "./app.ts";
import { checkpoint } from "./history.ts";
import { isPaused, updatePoses } from "./playback.ts";
import type { ImportEvent, ImportRequest } from "./protocol.ts";
import { isSceneBusy } from "./saving.ts";
import { byId, el, importDialog, toast } from "./ui.ts";

let kernel: Promise<WebAssembly.Module> | null = null;

/** The next call tries again after a failure. */
function getKernel(): Promise<WebAssembly.Module> {
  kernel ??= loadKernel().catch((error: unknown) => {
    kernel = null;
    throw error;
  });
  return kernel;
}

// The CAD kernel is large, so it is prepared in advance. Failures are reported when it is needed.
getKernel().catch(() => {});

async function loadKernel(): Promise<WebAssembly.Module> {
  const response = await fetch(kernelUrl);
  if (!response.ok) throw new Error(response.statusText);
  const type = response.headers.get("Content-Type") ?? "";
  // Some servers do not know this type of files.
  if (!type.startsWith("application/wasm")) return WebAssembly.compile(await response.arrayBuffer());
  return WebAssembly.compileStreaming(response);
}

/** Resolved when the user has answered all of the import dialogs. */
let dialogs = Promise.resolve();

/** Imports the files one after another; the dialogs are not supposed to pile up. */
export function importFiles(files: File[], at: [number, number]): Promise<void> {
  if (isSceneBusy()) toast("Busy, try again later", "info");
  else {
    for (const file of files) {
      if (/\.(step|stp)$/i.test(file.name)) dialogs = dialogs.then(() => importFile(file, at)).catch(() => {});
      else toast(`${file.name}: not a STEP file`);
    }
  }
  return dialogs;
}

/** Imports that have been confirmed by the user and are not complete yet. */
export const importing = new Set<Worker>();
/** Imports that are loading the thin layers, which can wait. */
const background = new Set<Worker>();
/** Resolved when the previous import does not need all of the processor cores anymore. */
let turn = Promise.resolve();

/** Resolves when the user has answered; the rest continues in the background. */
async function importFile(file: File, at: [number, number]): Promise<void> {
  const worker = new Worker(new URL("./workers/import.ts", import.meta.url), { type: "module" });
  const request = (message: ImportRequest) => worker.postMessage(message);
  const dialog = importDialog(file.name, (value) => request({ type: "classify", detailThickness: value }));
  const progress = el("div", { className: "toast info" }, `${file.name}: loading…`);
  const previous = turn;
  const { promise, resolve: pass } = Promise.withResolvers<void>();
  turn = promise;
  const finish = () => {
    background.delete(worker);
    importing.delete(worker);
    worker.terminate();
    progress.remove();
    void previous.then(pass); // It may have been cancelled before its turn.
  };
  let failed = false;
  const fail = (message: string) => {
    failed = true;
    finish();
    dialog.close();
    toast(`${file.name}: ${message}`);
  };

  const choice = dialog.choice;
  let source: Source | undefined;
  let ready = Promise.resolve();
  worker.onerror = (e) => fail(e.message || "import failure");
  worker.onmessage = ({ data }: MessageEvent<ImportEvent>) => {
    switch (data.type) {
      case "summary":
        dialog.setSummary(data.summary);
        break;
      case "progress": {
        const percent = Math.floor((100 * data.done) / data.total);
        progress.textContent = `${file.name}: ${data.details ? "thin layers" : "solids"}, ${percent}%`;
        break;
      }
      case "bodies":
        background.add(worker);
        pass();
        ready = (async () => {
          const { mass } = (await choice)!;
          const { extent } = data;
          const { items, parts, tolerance } = data.source;
          const plans = data.bodies.map((b) => ({ parts: b.parts.map((p) => parts[p]!), mass }));
          const isFirst = bodies.size === 0;
          const created = await inOrder(async () => {
            const cancel = checkpoint("world", { inTask: true });
            const created = await physics.call.addBodies(items, plans, extent, tolerance, at).catch((error) => {
              cancel();
              throw error;
            });
            source = addSource(data.source);
            created.forEach((c, i) => {
              const plan = data.bodies[i]!;
              const render = plan.render.map((mesh) => ({ mesh, detail: false }));
              if (c) addBody({ ...c, source: source!, parts: plan.parts, render, fixed: false });
            });
            structureChanged.emit();
            return created;
          });
          // The solids that have no mesh are counted already.
          const failed = data.failed + data.bodies.filter((b, i) => b.parts.length && !created[i]).length;
          if (failed) toast(`${file.name}: ${failed} solids failed to import`);
          if (data.incomplete) toast(`${file.name}: ${data.incomplete} solids have missing faces`);
          // They may be being updated right now, in which case the next frame gets them.
          if (!updatePoses()) for (let k = 0; k < 2; k++) await new Promise(requestAnimationFrame);
          if (isFirst) viewer.fit(undefined, !isPaused());
        })();
        ready.catch((e: Error) => fail(e.message));
        break;
      case "details":
        void ready.then(() => data.render.forEach((mesh) => source && addDetails(source, mesh)));
        break;
      case "done":
        void ready.then(finish);
        break;
      case "error":
        // The bodies may be on their way.
        void ready.catch(() => {}).then(() => fail(data.message));
    }
  };
  request({ type: "open", file });
  getKernel().then(
    (module) => request({ type: "kernel", module }),
    () => fail("cannot load the CAD kernel"),
  );
  void previous.then(() => {
    background.forEach((w) => w.postMessage({ type: "yield" } satisfies ImportRequest));
    request({ type: "start" });
  });

  const answer = await choice;
  if (!answer) {
    if (!failed) finish();
    return;
  }
  byId("toasts").append(progress);
  importing.add(worker);
  const { split, tolerance, detailThickness } = answer;
  request({ type: "build", split, tolerance, detailThickness });
}
