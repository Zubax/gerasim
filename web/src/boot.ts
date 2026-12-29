// The first thing that is executed. It tells the user if the application cannot work here, and loads it otherwise.

import { el, toast } from "./ui.ts";

declare global {
  interface Navigator {
    /** Not available in all browsers. */
    userAgentData?: { mobile: boolean };
  }
}

/** Tablets are not phones, and neither are narrow windows. */
const isPhone = navigator.userAgentData?.mobile ?? /iPhone|Android.*Mobile/.test(navigator.userAgent);

/** Some of the newest features that are used; there is no need to list all of them. */
const isCurrent = "withResolvers" in Promise && "showPopover" in HTMLElement.prototype && "Iterator" in window;

async function hasGraphics(): Promise<boolean> {
  return !!(await navigator.gpu?.requestAdapter()) || !!document.createElement("canvas").getContext("webgl2");
}

async function boot(): Promise<void> {
  if (isPhone) {
    const text = el("p", null, "Zubax Gerasim does not work on phones. Open it on a computer.");
    const dialog = el("dialog", { className: "confirm" }, text);
    dialog.oncancel = (e) => e.preventDefault();
    document.body.replaceChildren(dialog);
    return dialog.showModal();
  }
  if (!isCurrent) throw new Error("this browser is too old, update it");
  // Otherwise, there is no shared memory.
  if (!crossOriginIsolated) throw new Error("HTTPS and cross-origin isolation are required");
  if (!(await hasGraphics())) {
    throw new Error("3D graphics are off. Turn on graphics acceleration in the browser settings and restart the browser");
  }
  const { start } = await import("./main.ts").catch((error: unknown) => {
    // The browsers tell this in different ways.
    const isDownload = error instanceof TypeError && /fetch|import/i.test(error.message);
    throw isDownload ? new Error("the application cannot be downloaded, reload the page") : error;
  });
  await start();
}

boot().catch((e: Error) => toast(`Cannot start: ${e.message}`, "fatal"));
