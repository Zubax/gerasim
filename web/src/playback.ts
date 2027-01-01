// The switches of the toolbar that are saved along with the scene, and the results of the simulation.

import { bodies, physics, setTinted, viewer } from "./app.ts";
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

export function setShowEdges(value: boolean): void {
  viewer.showEdges = value;
  byId("edges").ariaPressed = String(value);
}

export function setOrthographic(value: boolean): void {
  viewer.navigation.orthographic = value;
  byId("ortho").ariaPressed = String(value);
}

export function setShowGrid(value: boolean): void {
  viewer.showGrid = value;
  byId("grid").ariaPressed = String(value);
}

/** It is not saved, since it only helps to see what belongs together. */
export function setShowBodies(value: boolean): void {
  setTinted(value);
  byId("bodies").ariaPressed = String(value);
}

/** Returns false if there is nothing new. */
export function updatePoses(): boolean {
  const poses = physics.read(Math.max(0, ...[...bodies.keys()].map((id) => id + 1)));
  if (poses) viewer.updatePoses(poses);
  return poses !== undefined;
}
