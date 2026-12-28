// The panel on the left: the tree of the parts and the properties of what is selected.

import { canDivide, divideSelected, fit, removeSelected, toggleFixed, toggleVisible, wholeBodies } from "./actions.ts";
import {
  type Body,
  type Item,
  bodies,
  inOrder,
  keyOf,
  opacityOf,
  partSet,
  pathTo,
  physics,
  select,
  selection,
  sources,
  stateChanged,
  structureChanged,
  bodiesOf,
} from "./app.ts";
import { icon } from "./icons.ts";
import { opacitySlider, openMenu } from "./menu.ts";
import { byId, el, formatMass, iconButton } from "./ui.ts";

interface Row {
  item: Item;
  node: HTMLLIElement;
  /** The body, unless this is a group of them or a part of one. */
  body: Body | undefined;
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

/** Makes the rows anew. */
function build(): void {
  rows = new Map();
  const nodes: HTMLElement[] = [];
  const homes = new Map([...bodies.values()].map((b) => [keyOf({ source: b.source, node: b.node }), b]));
  const visit = (item: Item, level: number, inside: boolean) => {
    const { source, node } = item;
    if (!partSet([item]).size) return;
    const key = keyOf(item);
    const body = homes.get(key);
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
    const kind = body ? "body" : inside ? "inner" : "group";
    const { name } = source.tree[node]!;
    const mass = body && el("span", { className: "mass" });
    const pin = body && el("span", { className: "pin", title: "Fixed" }, icon("pin"));
    const row = el(
      "li",
      { className: kind },
      twisty,
      icon(body ? "body" : children.length ? "assembly" : "solid"),
      el("span", { className: "name", title: name }, name),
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
      if (!selection.has(key)) select([item]);
      openMenu(e.clientX, e.clientY);
    };
    rows.set(key, { item, node: row, body, mass, eye });
    nodes.push(row);
    if (expanded.has(key)) for (const child of children) visit({ source, node: child }, level + 1, inside || body !== undefined);
  };
  for (const source of sources) visit({ source, node: 0 }, 0, false);
  list.replaceChildren(...nodes);
  byId("part-count").textContent = bodies.size ? String(bodies.size) : "";
  byId("empty").hidden = bodies.size > 0;
  update();
}

function click(key: string, e: MouseEvent): void {
  const { item } = rows.get(key)!;
  if (e.shiftKey && anchor !== null && rows.has(anchor)) {
    const keys = [...rows.keys()];
    const [from, to] = [keys.indexOf(anchor), keys.indexOf(key)].sort((a, b) => a - b) as [number, number];
    const range = new Set(keys.slice(from, to + 1));
    // A group is not selected unless all of its rows are.
    const isWhole = ({ source, node }: Item): boolean =>
      source.children[node]!.every((child) => {
        const row = rows.get(keyOf({ source, node: child }));
        return !row || (range.has(keyOf(row.item)) && isWhole(row.item));
      });
    const items = [...range].map((k) => rows.get(k)!.item);
    return select(items.filter(isWhole), e.ctrlKey || e.metaKey);
  }
  anchor = key;
  if (!(e.ctrlKey || e.metaKey)) return select([item]);
  const selected = selectedAncestors(item);
  if (!selected.length) return select([item], true);
  for (const node of descendants(item)) selection.delete(keyOf({ source: item.source, node }));
  // Its neighbors in the group stay selected.
  for (const node of selected) {
    selection.delete(keyOf({ source: item.source, node }));
    if (node !== item.node) {
      for (const child of item.source.children[node]!) selection.set(keyOf({ source: item.source, node: child }), { source: item.source, node: child });
    }
  }
  select([], true);
}

function descendants({ source, node }: Item): number[] {
  return source.children[node]!.flatMap((child) => [child, ...descendants({ source, node: child })]);
}

/** The nodes from the selected one down to the given one; nothing if it is not selected on its own or within a group. */
function selectedAncestors({ source, node }: Item): number[] {
  const path: number[] = [];
  for (let i: number | null = node; i !== null; i = source.tree[i]!.parent) path.unshift(i);
  const first = path.findIndex((i) => selection.has(keyOf({ source, node: i })));
  return first < 0 ? [] : path.slice(first);
}

/** Updates the rows without replacing them. */
function update(): void {
  for (const [key, { item, node, body, mass, eye }] of rows) {
    const opacity = opacityOf(partSet([item]));
    const isSelected = selection.has(key);
    node.classList.toggle("selected", isSelected);
    node.classList.toggle("within", !isSelected && selectedAncestors(item).length > 0);
    node.classList.toggle("off", opacity === 0);
    node.classList.toggle("fixed", body?.fixed ?? false);
    eye.ariaPressed = String(opacity === 0);
    if (mass) mass.textContent = formatMass(body!.mass);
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
 * What to select when the user clicks a part in the view: its body, and then the components inside of it, one level at a
 * time.
 */
export function drill(body: Body, part: number): Item {
  const { source } = body;
  const path = pathTo(source, part);
  const from = path.indexOf(body.node);
  const [only] = selection.values();
  const selected = selection.size === 1 && only!.source === source ? path.indexOf(only!.node) : -1;
  const next = selected >= from && selected + 1 < path.length ? selected + 1 : from;
  return { source, node: path[next]! };
}

// ------------------------------------------------------------------------------------------ properties

/** What the properties are shown for. */
let shown = "";
let massInput: HTMLInputElement | null = null;

function updateProperties(): void {
  const box = byId("properties");
  const parts = partSet(selection.values());
  const whole = wholeBodies(parts);
  const key = [...selection.keys(), "", ...whole.map((b) => `${b.id} ${b.fixed}`)].join();
  box.hidden = selection.size === 0;
  if (key !== shown) {
    shown = key;
    massInput = null;
    const [first] = selection.values();
    const title = selection.size === 1 ? first!.source.tree[first!.node]!.name : `${selection.size} selected`;
    const content: HTMLElement[] = [el("h2", { title }, title)];
    if (whole.length === 1 && bodiesOf(parts).length === 1) content.push(massField(whole[0]!));
    content.push(opacitySlider());
    if (whole.length) {
      const fix = iconButton("pin", "Fix", "Fix (L)", toggleFixed);
      fix.ariaPressed = String(whole.every((b) => b.fixed));
      const split = whole.some(canDivide) && iconButton("split", "Split", "Split into components (P)", () => void divideSelected());
      content.push(el("div", { className: "actions" }, fix, split, iconButton("remove", "Remove", "Remove (Del)", removeSelected)));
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
  const mass = whole[0]?.mass;
  if (massInput && mass !== undefined && massInput !== document.activeElement) massInput.valueAsNumber = Number(mass.toPrecision(4));
}

function massField(body: Body): HTMLElement {
  const input = el("input", { type: "number", min: "0", step: "any", valueAsNumber: Number(body.mass.toPrecision(4)) });
  massInput = input;
  input.onchange = async () => {
    if (!(input.valueAsNumber > 0)) return void (input.valueAsNumber = Number(body.mass.toPrecision(4)));
    const value = input.valueAsNumber;
    await inOrder(async () => {
      // It may have been divided in the meantime; its components keep their proportions.
      const parts = new Set(body.parts.map((p) => body.source.owners[p]).filter((b) => b !== undefined));
      const total = [...parts].reduce((sum, b) => sum + b.mass, 0);
      for (const b of parts) b.mass = await physics.call.setMass(b.id, { value: (b.mass / total) * value, total: true });
    });
    stateChanged.emit();
  };
  return el("label", { className: "mass-field" }, el("span", null, "Mass"), input, el("span", { className: "unit" }, "g"));
}

structureChanged.connect(() => {
  // Show what the divided bodies consist of.
  for (const [key, { body }] of rows) if (body && !bodies.has(body.id)) expanded.add(key);
  // Show what the only file consists of.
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
