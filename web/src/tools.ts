// The tools that take over the clicks. There is only one at a time.

import { stateChanged } from "./app.ts";
import { byId, prompt } from "./ui.ts";

export interface Tool {
  /** The identifier of its button. */
  button: string;
  hover(x: number, y: number): void;
  click(x: number, y: number): void;
  /** The parts may have been hidden, removed, or become other bodies. */
  check(): void;
  /** Removes whatever it shows. */
  stop(): void;
  /** Cancels the last click unless it has changed something already; returns false if there is nothing to cancel. */
  back(): boolean;
}

let current: Tool | null = null;
stateChanged.connect(() => current?.check());

export function activeTool(): Tool | null {
  return current;
}

/** Whether the tool is still in use; the replies of the simulation may take a while. */
export function isActive(tool: Tool): boolean {
  return current === tool;
}

/** Starts the tool instead of the active one, if any. */
export function useTool(tool: Tool | null): void {
  if (current) {
    current.stop();
    byId(current.button).ariaPressed = "false";
    prompt(null);
  }
  current = tool;
  if (tool) byId(tool.button).ariaPressed = "true";
}

/** Processes the positions of the pointer one after another, skipping those that are out of date. */
export function latest(process: (x: number, y: number) => Promise<void>): (x: number, y: number) => void {
  let busy = false;
  let next: [number, number] | null = null;
  return async (x, y) => {
    next = [x, y];
    if (busy) return;
    busy = true;
    while (next) {
      const at: [number, number] = next;
      next = null;
      await process(...at).catch(() => {});
    }
    busy = false;
  };
}
