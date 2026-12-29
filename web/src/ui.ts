// Small helpers for building the user interface, and the dialogs.

import { type IconName, icon } from "./icons.ts";
import { DENSITIES, findMaterials, materialOf } from "./densities.ts";
import type { MassSpec, Split, Summary } from "./protocol.ts";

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

/** Text at the bottom of the view that tells the user what to do next. */
export function prompt(message: string | null): void {
  const node = byId("prompt");
  node.hidden = message === null;
  node.textContent = message;
}

export function formatMass(grams: number): string {
  if (grams >= 1000) return `${Number((grams / 1000).toPrecision(3))} kg`;
  if (grams >= 0.1) return `${Number(grams.toPrecision(3))} g`;
  return `${Number((grams * 1000).toPrecision(3))} mg`;
}

/** A field with the name of the material of the given density. The user may search for another one. */
export function materialField(onChoice: (density: number, confirmed: boolean) => void) {
  const input = el("input", { type: "text", placeholder: "Search…", autocomplete: "off", spellcheck: false, role: "combobox" });
  const list = el("ul", { className: "choices", role: "listbox", popover: "manual", tabIndex: -1 });
  // The focus stays where it is, also when the list is being scrolled.
  list.onpointerdown = (e) => e.preventDefault();
  let name = "";
  let found: { name: string; density: number; row: HTMLElement }[] = [];
  let active: (typeof found)[number] | undefined;
  /** What the user has typed, if it is unambiguous, or moved to; there is no need to confirm it. */
  let typed: typeof active;

  const activate = (item: typeof active) => {
    active?.row.classList.remove("active");
    active = item;
    active?.row.classList.add("active");
    active?.row.scrollIntoView({ block: "nearest" });
  };
  const leave = (chosen?: typeof active, confirmed = true) => {
    typed = undefined;
    if (chosen) name = chosen.name;
    input.value = name;
    input.blur();
    if (chosen) onChoice(chosen.density, confirmed);
  };
  const search = (text: string) => {
    const { groups, likely, exact } = findMaterials(text);
    found = [];
    const rows = groups.flatMap(({ title, names }) => {
      const options = names.map((name) => {
        const density = DENSITIES[title]![name]!;
        const row = el("li", { role: "option" }, el("span", null, name), el("span", { className: "unit" }, String(density)));
        const item = { name, density, row };
        row.onclick = () => leave(item);
        found.push(item);
        return row;
      });
      return [el("li", { className: "group", role: "presentation" }, title), ...options];
    });
    list.replaceChildren(...(rows.length ? rows : [el("li", { className: "group" }, "Nothing found")]));
    const { left, top, bottom, width } = input.getBoundingClientRect();
    const isBelow = innerHeight - bottom > top;
    Object.assign(list.style, {
      left: `${left}px`,
      width: `${Math.max(width, 240)}px`,
      top: isBelow ? `${bottom + 2}px` : "auto",
      bottom: isBelow ? "auto" : `${innerHeight - top + 2}px`,
      maxHeight: `${Math.min(320, (isBelow ? innerHeight - bottom : top) - 10)}px`,
    });
    list.showPopover();
    list.scrollTop = 0;
    activate(found.find((f) => f.name === likely));
    typed = exact ? active : undefined;
  };

  input.onfocus = () => {
    input.select();
    search("");
  };
  input.oninput = () => search(input.value);
  input.onblur = () => {
    list.hidePopover();
    leave(typed, false);
  };
  input.onkeydown = (e) => {
    const step = { ArrowDown: 1, ArrowUp: -1 }[e.key];
    const index = active ? found.indexOf(active) : step === 1 ? -1 : 0;
    if (step) {
      activate(found.at((index + step) % found.length));
      typed = active;
    } else if (e.key === "Enter") active && leave(active);
    else if (e.key === "Escape") leave();
    else return;
    // This must not close the dialog or affect anything else.
    e.preventDefault();
    e.stopPropagation();
  };
  return {
    field: el("span", { className: "material" }, input, list),
    input,
    show(density: number | undefined) {
      name = materialOf(density);
      if (input !== document.activeElement) input.value = input.title = name;
    },
  };
}

/** The simulation is not going to keep up with the real time if a model is divided and there are more of these. */
const [MANY_BODIES, MANY_FACES] = [300, 5000];

export interface ImportChoice {
  mass: MassSpec;
  split: Split;
  tolerance: number;
  detailThickness: number;
}

/**
 * Asks how to import a file. The summary may arrive later than the dialog is shown, and it is updated when
 * the thickness of the details is changed.
 */
export function importDialog(name: string, onThickness: (value: number) => void) {
  const radio = (group: string, value: string, label: string, checked = false) => {
    const input = el("input", { type: "radio", name: group, value, checked });
    return { input, label: el("label", { className: "option" }, input, el("span", null, label)) };
  };
  const number = (value: number, unit: string) => {
    const input = el("input", { type: "number", min: "0", step: "any", required: true, valueAsNumber: value });
    return { input, field: el("span", { className: "field" }, input, el("span", { className: "unit" }, unit)) };
  };

  const byDensity = radio("mass", "density", "Density", true);
  const byMass = radio("mass", "total", "Total mass");
  const density = number(1000, "kg/m³");
  const mass = number(100, "g");
  const material = materialField((value, confirmed) => {
    density.input.valueAsNumber = value;
    // The next press of Enter accepts everything.
    if (confirmed) density.input.focus();
  });
  density.input.oninput = () => material.show(density.input.valueAsNumber);
  const whole = radio("split", "whole", "Single", true);
  const components = radio("split", "components", "Per component");
  const solids = radio("split", "solids", "Per solid");
  const tolerance = number(0.01, "mm");
  const thickness = number(0.1, "mm");
  const facts = el("p", { className: "facts" }, "Loading…");
  const accept = el("button", { type: "submit", className: "primary", disabled: true }, "Import");
  const cancel = el("button", { type: "button" }, "Cancel");
  const form = el(
    "form",
    { method: "dialog" },
    el("h2", null, name),
    facts,
    el(
      "fieldset",
      null,
      el("legend", null, "Mass"),
      el("div", { className: "row" }, byDensity.label, density.field),
      el("div", { className: "row" }, el("span", { className: "indented" }, "Material"), material.field),
      el("div", { className: "row" }, byMass.label, mass.field),
    ),
    el("fieldset", null, el("legend", null, "Bodies"), whole.label, components.label, solids.label),
    el(
      "fieldset",
      null,
      el("legend", null, "Accuracy"),
      el(
        "label",
        { className: "row", title: "Maximum deviation of the mesh from the surface" },
        el("span", null, "Tolerance"),
        tolerance.field,
      ),
      el(
        "label",
        {
          className: "row",
          title: "Thinner solids on larger ones are shown but have no collisions or mass. 0: off",
        },
        el("span", null, "Ignore layers thinner than"),
        thickness.field,
      ),
    ),
    el("menu", null, cancel, accept),
  );
  const dialog = el("dialog", { className: "import" }, form);
  const sync = () => {
    density.input.disabled = material.input.disabled = !byDensity.input.checked;
    mass.input.disabled = !byMass.input.checked;
    const separate = !whole.input.checked;
    byMass.label.querySelector("span")!.textContent = separate ? "Mass per body" : "Total mass";
  };
  form.onchange = sync;
  thickness.input.addEventListener("change", () => {
    if (thickness.input.valueAsNumber >= 0) onThickness(thickness.input.valueAsNumber);
  });
  // The suggested values are not known yet.
  tolerance.input.disabled = thickness.input.disabled = true;
  let toleranceEdited = false;
  tolerance.input.addEventListener("input", () => (toleranceEdited = true));
  sync();
  document.body.append(dialog);
  dialog.showModal();

  const choice = new Promise<ImportChoice | null>((resolve) => {
    dialog.addEventListener("close", () => {
      dialog.remove();
      resolve(null); // Has no effect if accepted.
    });
    cancel.onclick = () => dialog.close();
    form.onsubmit = (event) => {
      event.preventDefault();
      const total = byMass.input.checked;
      const value = (total ? mass : density).input.valueAsNumber;
      const deviation = tolerance.input.valueAsNumber;
      if (!(value > 0 && deviation > 0 && thickness.input.valueAsNumber >= 0)) {
        toast("Mass and tolerance must be positive");
        return;
      }
      const split = solids.input.checked ? "solids" : components.input.checked ? "components" : "whole";
      resolve({
        mass: { value, total },
        split,
        tolerance: deviation,
        detailThickness: thickness.input.valueAsNumber,
      });
      dialog.close();
    };
  });

  return {
    choice,
    setSummary(s: Summary) {
      const size = s.size.map((x) => (x >= 100 ? x.toFixed(0) : x.toFixed(1))).join(" × ");
      facts.textContent = `${size} mm, ${s.solids} solid${s.solids === 1 ? "" : "s"}`;
      const isSlow = (n: number) => n > MANY_BODIES || (n > 1 && s.faces > MANY_FACES);
      const slow = (n: number) => (isSlow(n) ? `${n}, slow` : String(n));
      components.label.querySelector("span")!.textContent = `Per component (${slow(s.components)})`;
      solids.label.querySelector("span")!.textContent = `Per solid (${slow(s.solids)})`;
      // The numbers may change when the shapes are examined closer, so do not rely on them.
      components.input.disabled = solids.input.disabled = s.single;
      if (!toleranceEdited) tolerance.input.valueAsNumber = s.tolerance;
      if (!accept.disabled) return; // This is an update.
      thickness.input.valueAsNumber = s.detailThickness;
      tolerance.input.disabled = thickness.input.disabled = false;
      accept.disabled = false;
      // The user may be typing already.
      if (!document.activeElement?.matches("input:not([type=radio])")) accept.focus();
    },
    close: () => dialog.close(),
  };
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
    ["E G", "Edges, grid"],
    ["W A S D", "Move"],
  ],
  Parts: [
    ["Click\u00a0again", "Select what is inside"],
    ["H", "Hide or show"],
    ["Shift + H", "Show all"],
    ["I T", "Isolate, translucent"],
    ["P", "Split"],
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
    ["Shift + C O P L", "Coaxial, coplanar, parallel, lock"],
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
