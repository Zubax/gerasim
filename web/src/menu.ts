// The context menu of the parts.

import {
  areAllWhole,
  canJoin,
  fit,
  isolate,
  joinSelected,
  removeSelected,
  showAll,
  splitLabel,
  splitSelected,
  toggleFixed,
  toggleTranslucent,
  toggleVisible,
  wholeBodies,
} from "./actions.ts";
import { numSelections, opacityOf, partSet, selection, setOpacity, stateChanged } from "./app.ts";
import { checkpoint } from "./history.ts";
import { addCut } from "./cuts.ts";
import { exportSelected } from "./exporting.ts";
import { el } from "./ui.ts";

let menu: HTMLElement | null = null;
let update = () => {};
stateChanged.connect(() => menu && update());

/** Returns false if it was not open. */
export function closeMenu(): boolean {
  menu?.remove();
  const wasOpen = menu !== null;
  menu = null;
  // Do not keep the parts, which may be removed.
  update = () => {};
  return wasOpen;
}

/** A slider for the opacity of the selected parts. */
export function opacitySlider(): HTMLElement {
  const input = el("input", { type: "range", min: "0", max: "100", step: "5" });
  input.valueAsNumber = 100 * opacityOf(partSet(selection.values()));
  const value = el("span", { className: "unit" }, `${input.value}%`);
  input.oninput = () => {
    value.textContent = `${input.value}%`;
    checkpoint("look", { key: `opacity ${numSelections}` });
    setOpacity(partSet(selection.values()), input.valueAsNumber / 100);
  };
  return el("label", { className: "opacity" }, el("span", null, "Opacity"), input, value);
}

/** Opens the menu for the selected parts. */
export function openMenu(x: number, y: number): void {
  closeMenu();
  const parts = partSet(selection.values());
  const whole = wholeBodies();
  const item = (label: string, key: string, action: () => void) => {
    const button = el("button", { type: "button", role: "menuitem" }, el("span", null, label), el("kbd", null, key));
    button.onclick = () => {
      closeMenu();
      action();
    };
    return button;
  };
  const line = () => el("hr");
  menu = el("div", { id: "menu", role: "menu" });
  if (parts.size) {
    const visibility = item("", "H", () => toggleVisible(parts));
    const translucency = item("", "T", () => toggleTranslucent(parts));
    // The opacity may be changed while the menu is open.
    update = () => {
      const opacity = opacityOf(parts);
      visibility.firstElementChild!.textContent = opacity > 0 ? "Hide" : "Show";
      translucency.firstElementChild!.textContent = opacity === 1 ? "Translucent" : "Opaque";
    };
    update();
    menu.append(opacitySlider(), visibility, translucency, item("Isolate", "I", () => isolate()));
  }
  menu.append(item("Show all", "Shift+H", showAll), line());
  if (parts.size) menu.append(item("Cut", "C", addCut));
  menu.append(item("Fit", "F", () => fit()));
  if (parts.size) {
    menu.append(line());
    if (canJoin()) menu.append(item("Glue", "Shift+G", () => void joinSelected()));
    const split = splitLabel(parts);
    if (split) menu.append(item(split, "P", () => void splitSelected()));
    menu.append(item("Export…", "", () => void exportSelected()));
  }
  if (whole.length) {
    if (areAllWhole(parts)) menu.append(item("Material…", "", () => document.querySelector<HTMLElement>("#properties .material input")?.focus()));
    menu.append(item(whole.every((b) => b.fixed) ? "Unfix" : "Fix", "L", () => toggleFixed()), item("Remove", "Del", removeSelected));
  }
  document.body.append(menu);
  const { width, height } = menu.getBoundingClientRect();
  menu.style.left = `${Math.min(x, innerWidth - width - 4)}px`;
  menu.style.top = `${Math.min(y, innerHeight - height - 4)}px`;
}

window.addEventListener("pointerdown", (e) => !(e.target instanceof Node && menu?.contains(e.target)) && closeMenu(), true);
window.addEventListener("blur", closeMenu);
window.addEventListener("wheel", (e) => !(e.target instanceof Node && menu?.contains(e.target)) && closeMenu(), { passive: true, capture: true });
