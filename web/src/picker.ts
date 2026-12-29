// The field that lets the user find a material.

import { type Material, findMaterials, materialOf } from "./densities.ts";
import { el } from "./ui.ts";

/**
 * A field with the name of the material of the given density. The user may search for another one; whatever is highlighted
 * gets chosen. `confirmed` tells that this has not happened because the user has moved on to something else.
 */
export function materialField(onChoice: (density: number, confirmed: boolean) => void) {
  const input = el("input", { type: "text", placeholder: "Search…", autocomplete: "off", spellcheck: false, role: "combobox" });
  const list = el("ul", { className: "choices", role: "listbox", popover: "manual", tabIndex: -1 });
  // The focus stays where it is, also when the list is being scrolled.
  list.onpointerdown = (e) => e.preventDefault();
  let current: Material | undefined;
  let found: { material: Material; row: HTMLElement }[] = [];
  let active: (typeof found)[number] | undefined;

  const activate = (item: typeof active) => {
    active?.row.classList.remove("active");
    active = item;
    active?.row.classList.add("active");
    active?.row.scrollIntoView({ block: "nearest" });
  };
  const display = () => (input.value = input.title = current?.name ?? "");
  const leave = (chosen: Material | undefined, confirmed: boolean) => {
    active = undefined;
    current = chosen ?? current;
    display();
    input.blur();
    if (chosen) onChoice(chosen.density, confirmed);
  };
  const search = (text: string) => {
    const { found: materials, likely } = findMaterials(text);
    found = materials.map((material) => {
      const density = el("span", { className: "unit" }, String(material.density));
      const row = el("li", { role: "option" }, el("span", null, material.name), density);
      row.onclick = () => leave(material, true);
      return { material, row };
    });
    const title = (text: string) => el("li", { className: "group", role: "presentation" }, text);
    const rows = found.flatMap(({ material: { group }, row }, i) => (group === materials[i - 1]?.group ? [row] : [title(group), row]));
    list.replaceChildren(...(rows.length ? rows : [title("Nothing found")]));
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
    activate(found.find((f) => f.material === likely));
  };

  input.onfocus = () => {
    input.select();
    search("");
  };
  input.oninput = () => search(input.value);
  input.onblur = () => {
    list.hidePopover();
    leave(active?.material, false);
  };
  input.onkeydown = (e) => {
    const step = { ArrowDown: 1, ArrowUp: -1 }[e.key];
    const index = active ? found.indexOf(active) : step === 1 ? -1 : 0;
    if (step) activate(found.at((index + step) % found.length));
    else if (e.key === "Enter") active && leave(active.material, true);
    else if (e.key === "Escape") leave(undefined, false);
    else return;
    // This must not close the dialog or affect anything else.
    e.preventDefault();
    e.stopPropagation();
  };
  return {
    field: el("span", { className: "material" }, input, list),
    input,
    show(density: number | undefined) {
      current = materialOf(density);
      if (input !== document.activeElement) display();
    },
  };
}
