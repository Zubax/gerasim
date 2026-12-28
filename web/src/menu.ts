// The context menu of the parts.

import {
  TRANSLUCENT,
  canDivide,
  divideSelected,
  fit,
  isolate,
  removeSelected,
  showAll,
  toggleFixed,
  wholeBodies,
} from "./actions.ts";
import { hide, opacityOf, partSet, selection, setOpacity, show } from "./app.ts";
import { addCut } from "./cuts.ts";
import { el } from "./ui.ts";

let menu: HTMLElement | null = null;

/** Returns false if it was not open. */
export function closeMenu(): boolean {
  menu?.remove();
  const wasOpen = menu !== null;
  menu = null;
  return wasOpen;
}

/** A slider for the opacity of the selected parts. */
export function opacitySlider(): HTMLElement {
  const input = el("input", { type: "range", min: "0", max: "100", step: "5" });
  input.valueAsNumber = 100 * opacityOf(partSet(selection.values()));
  const value = el("span", { className: "unit" }, `${input.value}%`);
  input.oninput = () => {
    value.textContent = `${input.value}%`;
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
  const opacity = opacityOf(parts);
  menu = el("div", { id: "menu", role: "menu" });
  if (parts.size) {
    menu.append(
      opacitySlider(),
      // The opacity may be changed while the menu is open.
      item(opacity > 0 ? "Hide" : "Show", "H", () => (opacity > 0 ? hide(parts) : show(parts))),
      item(opacity === 1 ? "Translucent" : "Opaque", "T", () => setOpacity(parts, opacity === 1 ? TRANSLUCENT : 1)),
      item("Isolate", "I", () => isolate()),
    );
  }
  menu.append(item("Show all", "Shift+H", showAll), line());
  if (parts.size) menu.append(item("Cut", "6", addCut));
  menu.append(item("Fit", "F", () => fit()));
  if (whole.length) {
    menu.append(line());
    if (whole.some(canDivide)) menu.append(item("Split", "P", () => void divideSelected()));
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
