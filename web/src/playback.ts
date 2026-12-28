// Pausing the simulation and taking the results from it.

import { bodies, physics, viewer } from "./app.ts";
import { icon } from "./icons.ts";
import { byId } from "./ui.ts";

let paused = false;

export const isPaused = () => paused;

export function setPaused(value: boolean): void {
  paused = value;
  void physics.call.setPaused(paused);
  byId("pause").ariaPressed = String(paused);
  byId("pause").replaceChildren(icon(paused ? "play" : "pause"), paused ? "Resume" : "Pause");
}

/** Returns false if there is nothing new. */
export function updatePoses(): boolean {
  const poses = physics.read(Math.max(0, ...[...bodies.keys()].map((id) => id + 1)));
  if (poses) viewer.updatePoses(poses);
  return poses !== undefined;
}
