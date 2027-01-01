// Small helpers for building the user interface, and the dialogs.

import { type IconName, icon } from "./icons.ts";

export function byId<T extends HTMLElement = HTMLElement>(id: string): T {
  return document.getElementById(id) as T;
}

type Child = Node | string | false | undefined;

/** Creates an element; the properties are assigned as is. */
export function el<K extends keyof HTMLElementTagNameMap>(
  tag: K,
  props: Partial<HTMLElementTagNameMap[K]> | null = null,
  ...children: Child[]
): HTMLElementTagNameMap[K] {
  const node = Object.assign(document.createElement(tag), props);
  node.append(...children.filter((c) => c !== false && c !== undefined));
  return node;
}

/** Fatal messages stay forever. */
export function toast(message: string, kind: "fatal" | "error" | "info" = "error"): void {
  const list = byId("toasts");
  if ([...list.children].some((c) => c.textContent === message)) return;
  const node = el("div", { className: `toast ${kind}` }, message);
  list.append(node);
  if (kind === "fatal") return;
  node.onclick = () => node.remove();
  setTimeout(() => node.remove(), kind === "error" ? 12000 : 5000);
}

/** A message that stays until it is removed by the caller. */
export function progressToast(message: string): HTMLElement {
  const node = el("div", { className: "toast info" }, message);
  byId("toasts").append(node);
  return node;
}

/** A button with an icon, which does not affect whatever contains it. */
export function iconButton(name: IconName, label: string, title: string, action: () => void): HTMLButtonElement {
  const node = el("button", { type: "button", title }, icon(name), label);
  if (!label) node.ariaLabel = title;
  node.onclick = (e) => {
    e.stopPropagation();
    action();
  };
  return node;
}

let [asked, hinted] = ["", ""];

/** Text at the bottom of the view that tells the user what to do next; nothing if it is empty. */
export function prompt(message: string): void {
  asked = message;
  showPrompt();
}

/** The same about what is selected, which is only shown if nothing is going on. */
export function hint(message: string): void {
  hinted = message;
  showPrompt();
}

function showPrompt(): void {
  const node = byId("prompt");
  const text = asked || hinted;
  if (node.textContent !== text) node.textContent = text;
  node.hidden = !text;
  node.classList.toggle("hint", !asked);
}

export function formatMass(grams: number): string {
  if (grams >= 1000) return `${Number((grams / 1000).toPrecision(3))} kg`;
  if (grams >= 0.1) return `${Number(grams.toPrecision(3))} g`;
  return `${Number((grams * 1000).toPrecision(3))} mg`;
}

/** Asks a question; the default answer is the safe one. */
export function confirmDialog(question: string, action: string): Promise<boolean> {
  const cancel = el("button", { type: "submit", value: "", autofocus: true }, "Cancel");
  const accept = el("button", { type: "submit", value: "yes", className: "primary" }, action);
  const form = el("form", { method: "dialog" }, el("p", null, question), el("menu", null, cancel, accept));
  const dialog = el("dialog", { className: "confirm" }, form);
  document.body.append(dialog);
  dialog.showModal();
  return new Promise((resolve) => {
    dialog.onclose = () => {
      dialog.remove();
      resolve(dialog.returnValue === "yes");
    };
  });
}

/** The obvious ones are left out. */
const CONTROLS: Record<string, [keys: string, action: string][]> = {
  View: [
    ["X Y Z", "Right, front, top"],
    ["Shift + X Y Z", "Left, back, bottom"],
    ["O", "Orthographic"],
    ["F", "Fit"],
    ["B", "Color the bodies"],
    ["E G", "Edges, grid"],
    ["W A S D", "Move"],
  ],
  Parts: [
    ["Click\u00a0again", "Select one level deeper"],
    ["Ctrl + Click", "Select several"],
    ["Ctrl + A", "Select all"],
    ["Ctrl + I", "Invert the selection"],
    ["H", "Hide or show"],
    ["Shift + H", "Show all"],
    ["I T", "Isolate, translucent"],
    ["Shift + G", "Glue, move to another body"],
    ["P", "Split, split off a part"],
    ["L", "Fix"],
  ],
  Simulation: [
    ["Space", "Pause"],
    ["N", "Contacts"],
  ],
  Moving: [
    ["Shift + Click", "Pick up, release"],
    ["Wheel", "Closer, farther"],
    ["Q E R F Z X", "Turn; with Shift, by 90°"],
    ["G", "Grip or hang"],
  ],
  Tools: [
    ["M", "Measure"],
    ["C", "Cut"],
    ["Alt", "Move a cut without snapping"],
    ["Shift + C O P", "Coaxial, coplanar, parallel"],
  ],
};

export function helpDialog(): void {
  const groups = Object.entries(CONTROLS).map(([title, rows]) => {
    const keys = (text: string) => text.split(/ +/).flatMap((k) => [k === "+" ? k : el("kbd", null, k), " "]);
    const list = rows.map(([k, v]) => el("tr", null, el("th", null, ...keys(k)), el("td", null, v)));
    return el("section", null, el("h3", null, title), el("table", null, ...list));
  });
  const close = el("button", { type: "submit", className: "primary" }, "Close");
  const dialog = el(
    "dialog",
    { className: "help" },
    el("form", { method: "dialog" }, el("h2", null, "Controls"), el("div", { className: "groups" }, ...groups), el("menu", null, close)),
  );
  dialog.onclose = () => dialog.remove();
  document.body.append(dialog);
  dialog.showModal();
}
