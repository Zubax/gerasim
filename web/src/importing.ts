// Turns files with models into bodies.

import kernelUrl from "occt-wasm/dist/occt-wasm.wasm?url";
import { type Source, addBody, addDetails, addSource, bodies, inOrder, newTints, physics, structureChanged, viewer } from "./app.ts";
import { importDialog } from "./dialog.ts";
import { checkpoint } from "./history.ts";
import { loadModule, workerError } from "./loading.ts";
import { isPaused, updatePoses } from "./playback.ts";
import { IDENTITY } from "./model.ts";
import type { Format, ImportEvent, ImportRequest } from "./protocol.ts";
import { isSceneBusy } from "./saving.ts";
import { byId, el, toast } from "./ui.ts";

const solids = (n: number) => `${n} solid${n === 1 ? "" : "s"}`;

const openMessage = (n: number) =>
  n === 1 ? "the surface of a part has large holes, so it has become a thin sheet" : `the surfaces of ${n} parts have large holes, so they have become thin sheets`;

const negativeMessage = (n: number) => (n === 1 ? "a negative volume is not subtracted" : `${n} negative volumes are not subtracted`);

let kernel: Promise<WebAssembly.Module> | null = null;

/** The next call tries again after a failure. */
export function getKernel(): Promise<WebAssembly.Module> {
  kernel ??= loadModule(kernelUrl).catch((error: unknown) => {
    kernel = null;
    throw error;
  });
  return kernel;
}

// The CAD kernel is large, so it is prepared in advance. Failures are reported when it is needed.
getKernel().catch(() => {});

function formatOf(name: string): Format | null {
  const extension = /\.(step|stp|stl|3mf)$/i.exec(name)?.[1]!.toLowerCase();
  return extension === "stp" ? "step" : ((extension as Format | undefined) ?? null);
}

/** Resolved when the user has answered all of the import dialogs. */
let dialogs = Promise.resolve();

/** Imports the files one after another; the dialogs are not supposed to pile up. */
export function importFiles(files: File[], at: [number, number]): Promise<void> {
  if (isSceneBusy()) toast("Busy, try again later", "info");
  else {
    for (const file of files) {
      const format = formatOf(file.name);
      if (format) dialogs = dialogs.then(() => importFile(file, format, at)).catch(() => {});
      else toast(`${file.name}: not a STEP, STL, or 3MF file`);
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
async function importFile(file: File, format: Format, at: [number, number]): Promise<void> {
  const worker = new Worker(new URL("./workers/import.ts", import.meta.url), { type: "module" });
  const request = (message: ImportRequest) => worker.postMessage(message);
  const dialog = importDialog(file.name, format, {
    classify: (detailThickness) => request({ type: "classify", detailThickness }),
    rescale: (scale) => request({ type: "scale", scale }),
    includeCopies: (included) => request({ type: "copies", included }),
  });
  const progress = el("div", { className: "toast info" }, `${file.name}: loading…`);
  const previous = turn;
  const { promise, resolve: pass } = Promise.withResolvers<void>();
  turn = promise;
  let finished = false;
  const finish = () => {
    finished = true;
    background.delete(worker);
    importing.delete(worker);
    worker.terminate();
    progress.remove();
    void previous.then(pass); // It may have been cancelled before its turn.
  };
  let failed = false;
  const fail = (message: string) => {
    if (finished) return; // Or cancelled by the user.
    failed = true;
    finish();
    dialog.close();
    toast(`${file.name}: ${message}`);
  };

  const choice = dialog.choice;
  let source: Source | undefined;
  let ready = Promise.resolve();
  worker.onerror = (e) => fail(workerError(e, "the importer"));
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
            source = addSource(data.source, { original: format === "step" ? file : null });
            const tints = newTints(created.map((c) => c?.volumes ?? []));
            created.forEach((c, i) => {
              const plan = data.bodies[i]!;
              const render = plan.render.map((mesh) => ({ mesh, detail: false }));
              if (!c) return;
              const { id, origin, volumes, mass } = c;
              const density = (mass / volumes.reduce((sum, v) => sum + v)) * 1e6;
              const piece = { source: source!, parts: plan.parts, render, place: [...IDENTITY], density };
              addBody({ id, origin, volumes, pieces: [piece], glue: null, fixed: false, tint: tints[i]! });
            });
            structureChanged.emit();
            return created;
          });
          // The solids that have no mesh are counted already.
          const failed = data.failed + data.bodies.filter((b, i) => b.parts.length && !created[i]).length;
          if (failed) toast(`${file.name}: ${solids(failed)} failed to import`);
          if (data.isTruncated) toast(`${file.name}: the end of the file is missing, so some of the parts may be missing too`);
          if (data.open) toast(`${file.name}: ${openMessage(data.open)}`);
          if (data.negative) toast(`${file.name}: ${negativeMessage(data.negative)}`);
          if (data.incomplete) toast(`${file.name}: missing faces in ${solids(data.incomplete)}`);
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
  request({ type: "open", file, format });
  if (format === "step") {
    getKernel().then(
      (module) => request({ type: "kernel", module }),
      (error: Error) => fail(`cannot load the CAD kernel: ${error.message}`),
    );
  }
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
