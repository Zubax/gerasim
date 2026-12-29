// Densities of common materials, and the field that lets the user find one of them.

import { el } from "./ui.ts";

/**
 * Typical values, kg/m³. All of them are different, so the material is known from the density and does not have to be
 * remembered.
 */
export const DENSITIES: Record<string, Record<string, number>> = {
  Metals: {
    "Aluminum (6061)": 2700,
    "Aluminum (7075)": 2810,
    Brass: 8500,
    Bronze: 8800,
    "Cast iron": 7200,
    Copper: 8960,
    Gold: 19320,
    Lead: 11340,
    Magnesium: 1740,
    Nickel: 8900,
    Silver: 10490,
    "Solder (SAC305)": 7400,
    Steel: 7850,
    "Steel, electrical": 7650,
    "Steel, stainless (304, 316)": 8000,
    Tin: 7290,
    Titanium: 4510,
    "Titanium (Ti-6Al-4V)": 4430,
    Tungsten: 19250,
    Zinc: 7140,
    "Zinc alloy (Zamak)": 6600,
  },
  Plastics: {
    ABS: 1040,
    "Acetal, Delrin (POM)": 1410,
    "Acrylic (PMMA)": 1180,
    ASA: 1070,
    Epoxy: 1150,
    "Nylon (PA12)": 1010,
    "Nylon (PA6)": 1140,
    PEEK: 1310,
    PET: 1380,
    PETG: 1270,
    PLA: 1240,
    "Polycarbonate (PC)": 1200,
    "Polyethylene (HDPE)": 955,
    "Polyethylene (LDPE)": 920,
    "Polypropylene (PP)": 905,
    "Polystyrene (PS)": 1050,
    "Polystyrene foam (EPS)": 20,
    "Polystyrene foam (XPS)": 35,
    PVC: 1400,
    "Rubber, natural": 930,
    "Rubber, silicone": 1120,
    "Teflon (PTFE)": 2200,
    TPU: 1210,
  },
  Other: {
    Alumina: 3950,
    "Carbon fiber (CFRP)": 1600,
    Concrete: 2400,
    "Ferrite magnet": 4900,
    "Fiberglass (GFRP)": 1900,
    Glass: 2500,
    Granite: 2650,
    "Neodymium magnet": 7500,
    "PCB (FR-4)": 1850,
    Silicon: 2330,
    Zirconia: 6050,
  },
  Wood: {
    Balsa: 160,
    Beech: 720,
    Cork: 240,
    MDF: 750,
    Oak: 760,
    Pine: 510,
    "Plywood, birch": 680,
    Spruce: 450,
  },
};

function materialOf(density: number | undefined): string {
  const all = Object.values(DENSITIES).flatMap((group) => Object.entries(group));
  return all.find(([, d]) => density !== undefined && Math.abs(density / d - 1) < 1e-4)?.[0] ?? "";
}

/** A field with the name of the material of the given density. The user may search for another one. */
export function materialField(onChoice: (density: number) => void) {
  const input = el("input", { type: "text", placeholder: "Search…", autocomplete: "off", spellcheck: false, role: "combobox" });
  const list = el("ul", { className: "choices", role: "listbox", popover: "manual" });
  let name = "";
  let [found, active]: [HTMLLIElement[], number] = [[], -1];

  const activate = (index: number) => {
    found[active]?.classList.remove("active");
    active = index;
    found[active]?.classList.add("active");
    found[active]?.scrollIntoView({ block: "nearest" });
  };
  const choose = (chosen: string, density: number) => {
    input.value = name = chosen;
    input.blur();
    onChoice(density);
  };
  const cancel = () => {
    input.value = name;
    input.blur();
  };
  /** Shows the materials whose names contain all of the words. */
  const search = (text: string) => {
    const words = text.toLowerCase().split(/\s+/);
    found = [];
    const groups = Object.entries(DENSITIES).flatMap(([title, group]) => {
      const matching = Object.entries(group).filter(([material]) => words.every((w) => material.toLowerCase().includes(w)));
      const rows = matching.map(([material, density]) => {
        const row = el("li", { role: "option" }, el("span", null, material), el("span", { className: "unit" }, String(density)));
        // The focus stays where it is.
        row.onpointerdown = (e) => e.preventDefault();
        row.onclick = () => choose(material, density);
        return row;
      });
      found.push(...rows);
      return rows.length ? [el("li", { className: "group", role: "presentation" }, title), ...rows] : [];
    });
    list.replaceChildren(...(groups.length ? groups : [el("li", { className: "group" }, "Nothing found")]));
    list.scrollTop = 0;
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
    activate(text && found.length ? 0 : -1);
  };

  input.onfocus = () => {
    input.select();
    search("");
  };
  input.oninput = () => search(input.value);
  input.onblur = () => {
    list.hidePopover();
    const isExact = found[0]?.firstChild!.textContent!.toLowerCase() === input.value.trim().toLowerCase();
    // There is no need to confirm what is unambiguous.
    if (input.value !== name && (found.length === 1 || isExact)) found[0]!.click();
    input.value = name;
  };
  input.onkeydown = (e) => {
    const step = { ArrowDown: 1, ArrowUp: -1 }[e.key];
    if (step && found.length) activate((Math.max(active, step > 0 ? -1 : 0) + step + found.length) % found.length);
    else if (e.key === "Enter") found[active]?.click();
    else if (e.key === "Escape") cancel();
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
