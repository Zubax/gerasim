// Saves scenes and opens them again.

import { addBody, addSource, bodies, findNodes, forgetBody, hideActive, inOrder, newTints, physics, structureChanged, viewer } from "./app.ts";
import { removeCuts, restoreCuts } from "./cuts.ts";
import { chooseTarget, store } from "./files.ts";
import { release } from "./holding.ts";
import { importing } from "./importing.ts";
import { workerError } from "./loading.ts";
import { captureLook, clearHistory } from "./history.ts";
import { removeMeasurements, restoreMeasurements } from "./measuring.ts";
import { isPaused, setOrthographic, setPaused, setShowEdges, setShowGrid, updatePoses } from "./playback.ts";
import { EXTENSION, type SavedPiece, type Scene } from "./scene.ts";
import { useTool } from "./tools.ts";
import { confirmDialog, progressToast, toast } from "./ui.ts";
import type { SceneReply, SceneRequest } from "./workers/scene.ts";
import { capture, describe, listMates } from "./world.ts";

/** Name of the scene that has been opened or saved. */
let sceneName = "scene";
/** A scene is being opened or saved. */
let sceneBusy = false;

/** Whether the scene is complete, so it can be saved or replaced. */
export const isSceneBusy = () => sceneBusy;

export function sceneReady(): boolean {
  if (importing.size > 0) toast("Import in progress", "info");
  else if (sceneBusy) toast("Busy, try again later", "info");
  return importing.size === 0 && !sceneBusy;
}

/**
 * It is started in advance and kept, because the connection to the server may be lost by the time when the user wants to
 * save the work. It is only replaced after an error.
 */
let worker: Worker | null = startWorker();

function startWorker(): Worker {
  const started = new Worker(new URL("./workers/scene.ts", import.meta.url), { type: "module" });
  started.onerror = () => (worker = null);
  return started;
}

/** There may only be one request at a time, see `sceneBusy`. */
function processScene(request: SceneRequest): Promise<SceneReply> {
  const current = (worker ??= startWorker());
  return new Promise<SceneReply>((resolve, reject) => {
    current.onmessage = ({ data }: MessageEvent<SceneReply>) => {
      if ("error" in data) reject(new Error(data.error));
      else resolve(data);
    };
    current.onerror = (e) => {
      current.terminate();
      worker = null;
      reject(new Error(workerError(e, "a part of the application")));
    };
    current.postMessage(request);
  });
}

export async function saveScene(): Promise<void> {
  // Apply the value that is being edited.
  if (document.activeElement instanceof HTMLElement) document.activeElement.blur();
  if (bodies.size === 0) return toast("Nothing to save", "info");
  if (!sceneReady()) return;
  // The browser clears the file as soon as it is chosen.
  if (physics.hasCrashed) return toast("Cannot save: the simulation has crashed");
  const target = await chooseTarget(sceneName, EXTENSION, "Scene", "application/x-gerasim");
  if (!target) return;
  if (!sceneReady()) return;
  sceneBusy = true;
  const status = progressToast("Saving…");
  try {
    const reply = await processScene({ encode: await inOrder(captureScene) });
    if (!("blob" in reply)) return;
    await store(reply.blob, target);
    if (target.handle) sceneName = target.name.replace(/\.[^.]*$/, "");
  } catch (error) {
    toast(`Cannot save: ${(error as Error).message}`);
  } finally {
    sceneBusy = false;
    status.remove();
  }
}

async function captureScene(): Promise<Scene> {
  // Everything has to be of the same moment, even if the user changes something in the meantime.
  const moment = capture();
  const { files, cuts, measurements } = captureLook();
  const [view, paused, showEdges, showGrid] = [viewer.navigation.state, isPaused(), viewer.showEdges, viewer.showGrid];
  const world = await describe(moment, (source) => files.findIndex((f) => f.source === source));
  return {
    sources: files.map(({ source, ...look }) => {
      const { name, items, parts, tree, tolerance, detailThickness } = source;
      // Some of the parts may have been removed.
      const own = moment.bodies.flatMap(({ body }) => body.pieces).filter((p) => p.source === source);
      const used = new Set(own.flatMap((piece) => piece.parts.map((p) => parts[p]!.item)));
      return { name, items: [...items].filter(([item]) => used.has(item)), parts, tree, tolerance, detailThickness, ...look };
    }),
    ...world,
    cuts,
    measurements,
    view,
    paused,
    showEdges,
    showGrid,
  };
}

/** Returns false if nothing has changed. */
export async function openScene(file: File): Promise<boolean> {
  if (!sceneReady()) return false;
  sceneBusy = true;
  const status = progressToast("Opening…");
  let wasPaused: boolean | undefined;
  try {
    const reply = await processScene({ decode: file });
    if (!("scene" in reply)) return false;
    if (bodies.size > 0 && !(await confirmDialog("Replace the current scene?", "Replace"))) return false;
    release();
    useTool(null);
    hideActive();
    // It must not move until it is displayed.
    wasPaused = isPaused();
    setPaused(true);
    // Whatever the user does would affect the new scene instead of the one that is still visible.
    document.body.inert = true;
    await inOrder(() => restoreScene(reply.scene));
    setPaused(reply.scene.paused);
    setShowEdges(reply.scene.showEdges);
    setShowGrid(reply.scene.showGrid);
    sceneName = file.name.replace(/\.[^.]*$/, "");
    return true;
  } catch (error) {
    if (wasPaused !== undefined) setPaused(wasPaused);
    toast(`${file.name}: ${(error as Error).message}`);
    return false;
  } finally {
    sceneBusy = document.body.inert = false;
    status.remove();
  }
}

async function restoreScene(scene: Scene): Promise<void> {
  const replaced = [...bodies.values()];
  // The simulation does not need what is only displayed.
  const strip = (pieces: SavedPiece[]) => pieces.map((p) => ({ ...p, render: [] }));
  const slim = { ...scene, bodies: scene.bodies.map((b) => ({ ...b, pieces: strip(b.pieces) })) };
  const ids = await physics.call.restore(slim, replaced.map((b) => b.id));
  removeCuts();
  removeMeasurements();
  replaced.forEach(forgetBody);
  const files = scene.sources.map(({ opacity, hidden, items, ...data }) =>
    addSource({ ...data, items: new Map(items) }, { opacity, hidden }),
  );
  const tints = newTints(ids.bodies.map((b) => b.volumes));
  // Older files do not tell what the pieces stand for.
  const all = scene.bodies.flatMap((b) => b.pieces);
  const nodes = new Map(
    files.flatMap((file, i) => {
      const own = all.filter((p) => p.source === i && p.node === undefined);
      const found = findNodes(file, own.map((p) => p.parts));
      return own.map((p, k) => [p, found[k]!] as const);
    }),
  );
  scene.bodies.forEach(({ pieces, glue, fixed }, i) => {
    const { id, origin, volumes } = ids.bodies[i]!;
    const own = pieces.map((p) => ({ ...p, source: files[p.source]!, node: p.node ?? nodes.get(p)! }));
    addBody({ id, origin, volumes, glue, fixed, tint: tints[i]!, pieces: own });
  });
  structureChanged.emit();
  listMates(scene, ids.mates, files);
  updatePoses();
  clearHistory();
  restoreCuts(scene.cuts, files);
  restoreMeasurements(scene.measurements, files);
  viewer.navigation.state = scene.view;
  setOrthographic(scene.view.orthographic);
}
