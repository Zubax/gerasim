// The dialog that asks how to import a file.

import { materialField } from "./picker.ts";
import type { MassSpec, Split, Summary } from "./protocol.ts";
import { el, toast } from "./ui.ts";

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
    if (!confirmed) return;
    density.input.focus();
    density.input.select();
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
