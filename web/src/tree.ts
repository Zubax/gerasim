// The panel on the left: the tree of the parts and the properties of what is selected.

import {
  areAllWhole,
  canJoin,
  commonDensity,
  divideSelected,
  fit,
  joinSelected,
  removeSelected,
  setMass,
  toggleFixed,
  toggleVisible,
  totalMass,
  wholeBodies,
} from "./actions.ts";
import {
  type Body,
  type Item,
  type Piece,
  canDivide,
  descendants,
  selectedAncestors,
  bodies,
  itemsOf,
  keyOf,
  massOf,
  opacityOf,
  partSet,
  pathTo,
  piecesOf,
  select,
  selection,
  sources,
  stateChanged,
  structureChanged,
  toggle,
} from "./app.ts";
import { icon } from "./icons.ts";
import { opacitySlider, openMenu } from "./menu.ts";
import { materialField } from "./picker.ts";
import { byId, el, formatMass, iconButton } from "./ui.ts";

interface Row {
  item: Item;
  node: HTMLLIElement;
  /** Unless this is a group of them or a part of one. */
  piece: Piece | undefined;
  mass: HTMLElement | undefined;
  eye: HTMLButtonElement;
}

/** The nodes whose children are shown. */
const expanded = new Set<string>();
/** The visible rows from the top to the bottom. */
let rows = new Map<string, Row>();
/** The other end of the range that is selected with the shift key. */
let anchor: string | null = null;

const list = byId("parts");

/** How many of the pieces that something is glued to are listed. */
const MAX_NAMES = 5;

/** Makes the rows anew. */
function build(): void {
  rows = new Map();
  const nodes: HTMLElement[] = [];
  const glued = [...bodies.values()].filter((b) => b.pieces.length > 1);
  const homes = new Map([...bodies.values()].flatMap((b) => b.pieces).map((p) => [keyOf(p), p]));
  const visit = (item: Item, level: number, inside: boolean) => {
    const { source, node } = item;
    if (!partSet([item]).size) return;
    const key = keyOf(item);
    const piece = homes.get(key);
    const children = source.children[node]!;
    const twisty = el("button", { type: "button", className: "twisty", ariaLabel: "Expand", hidden: !children.length });
    twisty.ariaExpanded = String(expanded.has(key));
    twisty.onclick = (e) => {
      e.stopPropagation();
      if (!expanded.delete(key)) expanded.add(key);
      build();
    };
    const eye = iconButton("hide", "", "Hide or show (H)", () => toggleVisible(partSet([item])));
    eye.className = "eye";
    const kind = piece ? "body" : inside ? "inner" : "group";
    const { name } = source.tree[node]!;
    const mass = piece && el("span", { className: "mass" });
    const others = piece?.body.pieces.slice(0, MAX_NAMES + 1).filter((p) => p !== piece).map((p) => p.name) ?? [];
    if (piece && piece.body.pieces.length > MAX_NAMES + 1) others.push("…");
    // They are numbered if there are several of them.
    const number = piece && glued.length > 1 ? String(glued.indexOf(piece.body) + 1) : "";
    const glue = others.length > 0 && el("span", { className: "glue", title: `Glued to ${others.join(", ")}` }, icon("glue"), number);
    const pin = piece && el("span", { className: "pin", title: "Fixed" }, icon("pin"));
    const row = el(
      "li",
      { className: kind },
      twisty,
      icon(piece ? "body" : children.length ? "assembly" : "solid"),
      el("span", { className: "name", title: name }, name),
      glue,
      pin,
      mass,
      eye,
    );
    row.style.setProperty("--level", String(level));
    row.onclick = (e) => click(key, e);
    row.ondblclick = (e) => {
      if (!(e.target as Element).closest("button")) fit(partSet([item]));
    };
    row.oncontextmenu = (e) => {
      e.preventDefault();
      if (!selection.has(key)) select(wholeOf(item, piece));
      openMenu(e.clientX, e.clientY);
    };
    rows.set(key, { item, node: row, piece, mass, eye });
    nodes.push(row);
    if (expanded.has(key)) for (const child of children) visit({ source, node: child }, level + 1, inside || piece !== undefined);
  };
  for (const source of sources) visit({ source, node: 0 }, 0, false);
  list.replaceChildren(...nodes);
  byId("part-count").textContent = bodies.size ? String(bodies.size) : "";
  byId("empty").hidden = bodies.size > 0;
  update();
}

/** Along with the rest of the bodies whose pieces are among these. */
function complete(items: Item[]): Item[] {
  const parts = partSet(items);
  const pieces = piecesOf(parts).filter((p) => p.parts.every((part) => parts.get(p.source)!.has(part)));
  const glued = new Set(pieces.map((p) => p.body).filter((b) => b.pieces.length > 1));
  return [...items, ...[...glued].flatMap(itemsOf)];
}

/** Clicking a piece of a body that has been glued together selects all of it, and then only this one. */
function wholeOf(item: Item, piece: Piece | undefined): Item[] {
  const all = complete([item]);
  return piece && all.every((i) => selection.has(keyOf(i))) ? [item] : all;
}

function click(key: string, e: MouseEvent): void {
  const { item, piece } = rows.get(key)!;
  if (e.shiftKey && anchor !== null && rows.has(anchor)) {
    const keys = [...rows.keys()];
    const [from, to] = [keys.indexOf(anchor), keys.indexOf(key)].sort((a, b) => a - b) as [number, number];
    const range = new Set(keys.slice(from, to + 1));
    // The range may end inside of a group, and then the group as a whole is not selected.
    const isWhole = (item: Item): boolean => {
      const inside = descendants(item).map((node) => keyOf({ source: item.source, node })).filter((k) => rows.has(k));
      return inside.every((k) => range.has(k)) || !inside.some((k) => range.has(k));
    };
    const items = [...range].map((k) => rows.get(k)!.item);
    return select(complete(items.filter(isWhole)), e.ctrlKey || e.metaKey);
  }
  anchor = key;
  if (e.ctrlKey || e.metaKey) toggle(complete([item]));
  else select(wholeOf(item, piece));
}

/** Updates the rows without replacing them. */
function update(): void {
  for (const [key, { item, node, piece, mass, eye }] of rows) {
    const opacity = opacityOf(partSet([item]));
    const isSelected = selection.has(key);
    node.classList.toggle("selected", isSelected);
    node.classList.toggle("within", !isSelected && selectedAncestors(item).length > 0);
    node.classList.toggle("off", opacity === 0);
    node.classList.toggle("fixed", piece?.body.fixed ?? false);
    eye.ariaPressed = String(opacity === 0);
    if (mass) mass.textContent = formatMass(massOf(piece!));
  }
  updateProperties();
}

/** Expands the tree such that the item becomes visible. */
export function reveal({ source, node }: Item): void {
  let changed = false;
  for (let i = source.tree[node]!.parent; i !== null; i = source.tree[i]!.parent) {
    const key = keyOf({ source, node: i });
    if (!expanded.has(key)) changed = true;
    expanded.add(key);
  }
  if (changed) build();
  anchor = keyOf({ source, node });
  // The properties are going to take some of the space.
  requestAnimationFrame(() => rows.get(keyOf({ source, node }))?.node.scrollIntoView({ block: "nearest" }));
}

/**
 * What to select when the user clicks a part in the view: its body, and then what is inside of it, one level at a time.
 */
export function drill(piece: Piece, part: number): Item[] {
  const { source } = piece;
  const all = itemsOf(piece.body);
  const path = pathTo(source, part);
  const from = path.indexOf(piece.node);
  const [only] = selection.values();
  const selected = selection.size === 1 && only!.source === source ? path.indexOf(only!.node) : -1;
  const isAll = selection.size === all.length && all.every((item) => selection.has(keyOf(item)));
  if (all.length > 1 && isAll) return [{ source, node: piece.node }];
  if (selected >= from && selected + 1 < path.length) return [{ source, node: path[selected + 1]! }];
  return all;
}

// ------------------------------------------------------------------------------------------ properties

/** What the properties are shown for. */
let shown = "";
let massFields: ReturnType<typeof makeMassFields> | null = null;

function updateProperties(): void {
  const box = byId("properties");
  const parts = partSet(selection.values());
  const whole = wholeBodies(parts);
  const key = [...selection.keys(), "", ...whole.map((b) => `${b.id} ${b.fixed}`)].join();
  box.hidden = selection.size === 0;
  if (key !== shown) {
    shown = key;
    massFields = null;
    const [first] = selection.values();
    const isOne = whole.length === 1 && whole[0]!.pieces.length === selection.size;
    const names = isOne ? whole[0]!.pieces.map((p) => p.name).join(" + ") : `${selection.size} selected`;
    const title = selection.size === 1 ? first!.source.tree[first!.node]!.name : names;
    const content: HTMLElement[] = [el("h2", { title }, title)];
    if (areAllWhole(parts)) {
      massFields = makeMassFields(whole);
      content.push(...massFields.fields);
    }
    content.push(opacitySlider());
    if (whole.length) {
      const fix = iconButton("pin", "Fix", "Fix (L)", toggleFixed);
      fix.ariaPressed = String(whole.every((b) => b.fixed));
      const glue = canJoin(whole) && iconButton("glue", "Glue", "Make one body of the selected ones (Shift+G)", () => void joinSelected());
      const split = whole.some(canDivide) && iconButton("split", "Split", "Split what is glued, or into components (P)", () => void divideSelected());
      content.push(el("div", { className: "actions" }, fix, glue, split, iconButton("remove", "Remove", "Remove (Del)", removeSelected)));
    }
    box.replaceChildren(...content);
    return;
  }
  // The opacity may have been changed elsewhere.
  const slider = box.querySelector<HTMLInputElement>("input[type=range]");
  if (slider) {
    slider.valueAsNumber = Math.round(100 * opacityOf(parts));
    slider.nextElementSibling!.textContent = `${slider.value}%`;
  }
  massFields?.update();
}

/** The density and the mass depend on each other. */
function makeMassFields(chosen: Body[]) {
  /** The field that the user is typing into. */
  let edited: HTMLInputElement | null = null;
  const material = materialField((value) => void setMass(chosen, { value, total: false }));
  const field = (name: string, unit: string, className: string, total: boolean) => {
    const input = el("input", { type: "number", min: "0", step: "any" });
    input.oninput = () => (edited = input);
    input.onblur = () => (edited = null);
    input.onkeydown = (e) => {
      // There is nothing to begin with if the densities are different.
      if (e.key.startsWith("Arrow") && !input.value) e.preventDefault();
      if (e.key !== "Escape") return;
      edited = null;
      update();
    };
    input.onchange = () => {
      edited = null;
      if (input.valueAsNumber > 0) void setMass(chosen, { value: input.valueAsNumber, total });
      else update();
    };
    const label = el("label", { className: `property ${className}` }, el("span", null, name), input, el("span", { className: "unit" }, unit));
    return { input, label };
  };
  const density = field("Density", "kg/m³", "density-field", false);
  const mass = field("Mass", "g", "mass-field", true);
  const update = () => {
    const common = commonDensity(chosen);
    material.show(common);
    density.input.placeholder = common === undefined ? "Various" : "";
    for (const [{ input }, value] of [[density, common], [mass, totalMass(chosen)]] as const) {
      if (input === edited) continue;
      input.value = value === undefined ? "" : String(Number(value.toPrecision(6)));
      // Whatever the user is about to type replaces this.
      if (input === document.activeElement) input.select();
    }
  };
  update();
  const materialRow = el("div", { className: "property" }, el("span", null, "Material"), material.field);
  return { fields: [materialRow, density.label, mass.label], update };
}

structureChanged.connect(() => {
  // Show what the divided bodies consist of.
  for (const [key, { piece }] of rows) {
    const isGone = piece && bodies.get(piece.body.id) !== piece.body;
    const owners = new Set(isGone ? piece.parts.flatMap((p) => piece.source.owners[p] ?? []) : []);
    if ([...owners].some((o) => o.node !== piece!.node)) expanded.add(key);
  }
  // Show what the new files consist of.
  for (const source of sources) {
    const key = keyOf({ source, node: 0 });
    if (!seen.has(source)) expanded.add(key);
    seen.add(source);
  }
  build();
});
stateChanged.connect(update);

const seen = new WeakSet();

/** Lets the user change the width of the panel. */
export function setUpDivider(): void {
  const divider = byId("divider");
  divider.onpointerdown = (e) => {
    e.preventDefault();
    divider.setPointerCapture(e.pointerId);
  };
  divider.onpointermove = (e) => {
    if (!divider.hasPointerCapture(e.pointerId)) return;
    const width = Math.min(Math.max(e.clientX, 180), innerWidth / 2);
    document.documentElement.style.setProperty("--side", `${width}px`);
  };
}
