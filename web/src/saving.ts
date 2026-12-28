// Saves scenes and opens them again.

import { type Source, addBody, addSource, bodies, forgetBody, inOrder, physics, sources, structureChanged, viewer } from "./app.ts";
import { deactivateCut, removeCuts, restoreCuts, saveCuts } from "./cuts.ts";
import { release } from "./holding.ts";
import { importing } from "./importing.ts";
import { type MatedPart, addMate, mates } from "./mating.ts";
import { removeMeasurements, restoreMeasurements, saveMeasurements } from "./measuring.ts";
import { isPaused, setOrthographic, setPaused, setShowEdges, setShowGrid, updatePoses } from "./playback.ts";
import { EXTENSION, type Scene } from "./scene.ts";
import { useTool } from "./tools.ts";
import { confirmDialog, el, progressToast, toast } from "./ui.ts";
import type { SceneReply, SceneRequest } from "./workers/scene.ts";

/** Name of the scene that has been opened or saved. */
let sceneName = "scene";
/** A scene is being opened or saved. */
let sceneBusy = false;

/** Whether the scene is complete, so it can be saved or replaced. */
export const isSceneBusy = () => sceneBusy;

function sceneReady(): boolean {
  if (importing.size > 0) toast("Import in progress", "info");
  else if (sceneBusy) toast("Busy, try again later", "info");
  return importing.size === 0 && !sceneBusy;
}

declare global {
  interface Window {
    /** Not available in all browsers. */
    showSaveFilePicker?(options: object): Promise<FileSystemFileHandle>;
  }
}

function processScene(request: SceneRequest): Promise<SceneReply> {
  const worker = new Worker(new URL("./workers/scene.ts", import.meta.url), { type: "module" });
  return new Promise<SceneReply>((resolve, reject) => {
    worker.onmessage = ({ data }: MessageEvent<SceneReply>) => {
      if ("error" in data) reject(new Error(data.error));
      else resolve(data);
    };
    worker.onerror = (e) => reject(new Error(e.message || "not enough memory"));
    worker.postMessage(request);
  }).finally(() => worker.terminate());
}

export async function saveScene(): Promise<void> {
  // Apply the value that is being edited.
  if (document.activeElement instanceof HTMLElement) document.activeElement.blur();
  if (bodies.size === 0) return toast("Nothing to save", "info");
  if (!sceneReady()) return;
  // The location has to be requested right away, otherwise the browser does not permit it.
  let handle: FileSystemFileHandle | undefined;
  try {
    handle = await window.showSaveFilePicker?.({
      suggestedName: sceneName + EXTENSION,
      types: [{ description: "Scene", accept: { "application/x-gerasim": [EXTENSION] } }],
    });
  } catch {
    return; // Cancelled.
  }
  if (!sceneReady()) return;
  sceneBusy = true;
  const status = progressToast("Saving…");
  try {
    const reply = await processScene({ encode: await inOrder(captureScene) });
    if (!("blob" in reply)) return;
    if (handle) {
      const stream = await handle.createWritable();
      await stream.write(reply.blob);
      await stream.close();
      sceneName = handle.name.replace(/\.[^.]*$/, "");
    } else {
      const link = el("a", { href: URL.createObjectURL(reply.blob), download: sceneName + EXTENSION });
      link.click();
      setTimeout(() => URL.revokeObjectURL(link.href), 60_000);
    }
    toast(`Saved, ${(reply.blob.size / 1e6).toFixed(1)} MB`, "info");
  } catch (error) {
    toast(`Cannot save: ${(error as Error).message}`);
  } finally {
    sceneBusy = false;
    status.remove();
  }
}

async function captureScene(): Promise<Scene> {
  // Everything has to be of the same moment, even if the user changes something in the meantime.
  const saved = [...bodies.values()].sort((a, b) => a.id - b.id).map((b) => ({ ...b, render: [...b.render] }));
  const files = [...sources].map((source) => ({ source, opacity: [...source.opacity], hidden: [...source.hidden] }));
  const indexOf = (source: Source) => files.findIndex((f) => f.source === source);
  const [view, paused, cuts, measurements] = [viewer.navigation.state, isPaused(), saveCuts(indexOf), saveMeasurements(indexOf)];
  const kept = new Map([...mates].map(([id, { parts, row }]) => [id, { parts, conflict: row.classList.contains("conflict") }]));
  const { bodies: states, mates: savedMates, contacts } = await physics.call.snapshot();
  const index = new Map(saved.map((b, i) => [b.id, i]));
  for (let i = 0; i < contacts.length; i += 3 + 7 * contacts[i + 2]!) {
    for (const k of [i, i + 1]) contacts[k] = index.get(contacts[k]!)!;
  }
  return {
    sources: files.map(({ source, ...look }) => {
      const { name, items, parts, tree, tolerance, detailThickness } = source;
      // Some of the parts may have been removed.
      const used = new Set(saved.filter((b) => b.source === source).flatMap((b) => b.parts.map((p) => parts[p]!.item)));
      return { name, items: [...items].filter(([item]) => used.has(item)), parts, tree, tolerance, detailThickness, ...look };
    }),
    bodies: saved.map(({ id, source, parts, render, fixed }) => {
      return { source: indexOf(source), parts, render, fixed, ...states.get(id)! };
    }),
    mates: [...savedMates].flatMap(([id, m]) => {
      const mate = kept.get(id);
      if (!mate) return [];
      return {
        ...m,
        bodies: m.bodies.map((b) => index.get(b)!) as [number, number],
        parts: mate.parts.map((p) => p.part) as [number, number],
        // Some of these may have been removed.
        obstacles: m.obstacles.map((b) => index.get(b)).filter((i) => i !== undefined),
        conflict: mate.conflict,
      };
    }),
    contacts,
    cuts,
    measurements,
    view,
    paused,
    showEdges: viewer.showEdges,
    showGrid: viewer.showGrid,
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
    deactivateCut();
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
  const slim = { ...scene, bodies: scene.bodies.map((b) => ({ ...b, render: [] })) };
  const ids = await physics.call.restore(slim, replaced.map((b) => b.id));
  removeCuts();
  removeMeasurements();
  replaced.forEach(forgetBody);
  const files = scene.sources.map(({ opacity, hidden, items, ...data }) =>
    addSource({ ...data, items: new Map(items) }, { opacity, hidden }),
  );
  scene.bodies.forEach(({ source, parts, render, fixed, mass }, i) => {
    addBody({ ...ids.bodies[i]!, source: files[source]!, parts, render, fixed, mass });
  });
  structureChanged.emit();
  scene.mates.forEach((m, i) => {
    const parts = m.parts.map((part, k) => ({ source: files[scene.bodies[m.bodies[k]!]!.source]!, part }));
    addMate(ids.mates[i]!, m.kind, parts as [MatedPart, MatedPart], m.distance, m.conflict);
  });
  updatePoses();
  restoreCuts(scene.cuts, files);
  restoreMeasurements(scene.measurements, files);
  viewer.navigation.state = scene.view;
  setOrthographic(scene.view.orthographic);
}
