// The panel on the left: the tree of the parts and the properties of what is selected.

import {
  areAllWhole,
  canJoin,
  commonDensity,
  fit,
  isMove,
  joinSelected,
  openBodies,
  removeSelected,
  setMass,
  splitLabel,
  splitSelected,
  toggleFixed,
  toggleVisible,
  totalMass,
  wholeBodies,
} from "./actions.ts";
import {
  type Body,
  type Item,
  type PickedPart,
  bodiesOf,
  type Piece,
  descendants,
  homeOf,
  bodies,
  isSelected,
  isTinted,
  isWithin,
  itemAt,
  itemsOf,
  keyOf,
  massOf,
  nameOf,
  opacityOf,
  ownParts,
  partSet,
  pathTo,
  pathToPart,
  select,
  selection,
  sources,
  stateChanged,
  structureChanged,
  tintOfBody,
  toggle,
} from "./app.ts";
import { icon } from "./icons.ts";
import { opacitySlider, openMenu } from "./menu.ts";
import { materialField } from "./picker.ts";
import { byId, el, formatMass, iconButton } from "./ui.ts";

interface Row {
  item: Item;
  node: HTMLLIElement;
  /** Unless this is a group of them or a part of one, see `itemsOf`. */
  body: Body | undefined;
  /** The same for a part of one. */
  owner: Body | undefined;
  mass: HTMLElement | undefined;
  eye: HTMLButtonElement;
}

/** The nodes whose children are shown. */
const expanded = new Set<string>();
/** The visible rows from the top to the bottom. */
let rows = new Map<string, Row>();
/** The other end of the range that is selected with the shift key. */
let anchor: string | null = null;

/** How many of the things that a body consists of are listed. */
const MAX_NAMES = 5;

function namesOf(items: Item[]): string[] {
  const names = items.slice(0, MAX_NAMES).map(nameOf);
  return items.length > MAX_NAMES ? [...names, "…"] : names;
}

/** Where the guests of a body are listed: under the first thing that it consists of, by their keys. */
let hosts = new Map<string, Item>();

/** Whether an item of a body is a guest in it, or below a node that stands for another body. */
const isAway = (item: Item) => {
  const piece = homeOf(item);
  if (piece?.isGuest && piece !== piece.body.pieces[0]) return true;
  const bodyAt = (node: number) => homeOf({ source: item.source, node })?.body;
  return pathTo(item).some((node) => ![undefined, bodyAt(item.node)].includes(bodyAt(node)));
};

/** Whether an item is listed somewhere below the one with the key. */
const isBelow = ({ source, node }: Item, key: string): boolean =>
  pathTo({ source, node }).some((i) => {
    const above = keyOf({ source, node: i });
    const host = hosts.get(above);
    return above === key || (host !== undefined && isBelow(host, key));
  });

/** Makes the rows anew. */
function build(): void {
  rows = new Map();
  hosts = new Map();
  const nodes: HTMLElement[] = [];
  const contents = [...bodies.values()].map((body) => {
    const items = itemsOf(body);
    const host = items.find((item) => !isAway(item));
    // What the host itself is listed under stays where it is.
    const guests = host ? items.filter((item) => isAway(item) && !isBelow(host, keyOf(item))) : [];
    guests.forEach((item) => hosts.set(keyOf(item), host!));
    return { body, items, host, guests };
  });
  const glued = contents.filter(({ items }) => items.length > 1);
  const places = new Map(contents.flatMap((c) => c.items.map((item) => [keyOf(item), c])));
  /** The nodes with something below them that is not listed elsewhere. */
  const occupied = new Set<string>();
  for (const item of contents.flatMap((c) => c.items).filter((item) => !hosts.has(keyOf(item)))) {
    for (const node of pathTo(item)) occupied.add(keyOf({ source: item.source, node }));
  }
  const makeRow = (item: Item, level: number, outer: Body | undefined, isGuest: boolean) => {
    const { source, node } = item;
    const key = keyOf(item);
    const { body, items = [], host, guests = [] } = places.get(key) ?? {};
    const children = source.children[node]!;
    const own = host && keyOf(host) === key ? guests : [];
    const twisty = el("button", { type: "button", className: "twisty", ariaLabel: "Expand", hidden: !children.length && !own.length });
    twisty.ariaExpanded = String(expanded.has(key));
    twisty.onclick = (e) => {
      e.stopPropagation();
      if (!expanded.delete(key)) expanded.add(key);
      build();
    };
    const eye = iconButton("hide", "", "Hide or show (H)", () => toggleVisible(partSet([item])));
    eye.className = "eye";
    const kind = body ? "body" : outer ? "inner" : "group";
    const name = nameOf(item);
    const mass = body && el("span", { className: "mass" });
    const others = namesOf(items.slice(0, MAX_NAMES + 2).filter((i) => keyOf(i) !== key));
    // They are numbered if there are several of them.
    const number = glued.length > 1 ? String(glued.findIndex((c) => c.body === body) + 1) : "";
    const glue = others.length > 0 && el("span", { className: "glue", title: `Glued to ${others.join(", ")}` }, icon("glue"), number);
    const pin = body && el("span", { className: "pin", title: "Fixed" }, icon("pin"));
    const { parent } = source.tree[node]!;
    const from = isGuest && parent !== null && nameOf({ source, node: parent });
    const row = el(
      "li",
      { className: isGuest ? `${kind} guest` : kind },
      twisty,
      icon(body ? "body" : children.length ? "assembly" : "solid"),
      el("span", { className: "name", title: from ? `${name}, from ${from}` : name }, name),
      from && el("span", { className: "from" }, `from ${from}`),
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
      if (!selection.has(key)) select(wholeOf(item, body));
      openMenu(e.clientX, e.clientY);
    };
    rows.set(key, { item, node: row, body, owner: body ?? outer, mass, eye });
    nodes.push(row);
    return own;
  };
  /**
   * Lists an item and what is below it. `outer` is what the row above stands for, if it is or belongs to a body. If this row
   * is not expanded, only other bodies are listed.
   */
  const visit = (item: Item, level: number, outer: Piece | null, isShown: boolean) => {
    const { source, node } = item;
    if (!ownParts(item).length) return;
    const home = homeOf(item);
    if (!home && !occupied.has(keyOf(item))) return;
    const isInner = outer !== null && home === outer;
    const below = (level: number, outer: Piece | null, isShown: boolean) =>
      source.children[node]!.forEach((child) => visit({ source, node: child }, level, outer, isShown));
    if (outer && (isInner ? !isShown : !places.has(keyOf(item)))) return below(level, outer, isShown);
    if (hosts.has(keyOf(item))) return;
    list(item, level, isInner ? outer : null);
  };
  const list = (item: Item, level: number, outer: Piece | null, isGuest = false) => {
    const guests = makeRow(item, level, outer?.body, isGuest);
    const [home, isExpanded] = [homeOf(item), expanded.has(keyOf(item))];
    const visitBelow = ({ source, node }: Item, home: Piece | null, isShown: boolean) =>
      source.children[node]!.forEach((child) => visit({ source, node: child }, level + 1, home, isShown));
    // Other bodies are never concealed by the one that they have been split off from.
    for (const guest of guests) {
      if (isExpanded) list(guest, level + 1, null, true);
      else visitBelow(guest, homeOf(guest), false);
    }
    if (isExpanded || home) visitBelow(item, home, isExpanded);
  };
  for (const source of sources) visit({ source, node: 0 }, 0, null, true);
  byId("parts").replaceChildren(...nodes);
  byId("part-count").textContent = bodies.size ? String(bodies.size) : "";
  byId("empty").hidden = bodies.size > 0;
  update();
}

/** Along with everything else that the bodies consist of if the items contain at least something of it as a whole. */
function complete(items: Item[], except: Body[] = []): Item[] {
  const parts = partSet(items);
  const isIn = (item: Item) => ownParts(item).every((p) => parts.get(item.source)?.has(p));
  const contents = bodiesOf(parts).filter((b) => !except.includes(b)).map(itemsOf);
  return [...items, ...contents.filter((own) => own.some(isIn)).flat()];
}

/** Clicking something that is glued to something else selects all of it, and then only this one. */
function wholeOf(item: Item, body: Body | undefined): Item[] {
  const all = complete([item]);
  return body && all.every((i) => selection.has(keyOf(i))) ? [item] : all;
}

function click(key: string, e: MouseEvent): void {
  const { item, body } = rows.get(key)!;
  // If the user is choosing parts of a body, the others do not follow.
  const extend = (items: Item[]) => complete(items, openBodies());
  if (e.shiftKey && anchor !== null && rows.has(anchor)) {
    const keys = [...rows.keys()];
    const [from, to] = [keys.indexOf(anchor), keys.indexOf(key)].sort((a, b) => a - b) as [number, number];
    const range = new Set(keys.slice(from, to + 1));
    // The range may end inside of a group, and then the group as a whole is not selected.
    const isWhole = (item: Item): boolean => {
      const below = descendants(item).map((node) => ({ source: item.source, node })).filter((i) => rows.has(keyOf(i)));
      const inside = below.filter((i) => isWithin(i, new Set([keyOf(item)]))).map(keyOf);
      return inside.every((k) => range.has(k)) || !inside.some((k) => range.has(k));
    };
    const items = [...range].map((k) => rows.get(k)!.item);
    return select(extend(items.filter(isWhole)), e.ctrlKey || e.metaKey);
  }
  anchor = key;
  if (e.ctrlKey || e.metaKey) toggle(extend([item]));
  else select(wholeOf(item, body));
}

/** Updates the rows without replacing them. */
function update(): void {
  byId("parts").classList.toggle("tinted", isTinted);
  for (const [key, { item, node, body, owner, mass, eye }] of rows) {
    const opacity = opacityOf(partSet([item]));
    const isChosen = selection.has(key);
    node.classList.toggle("selected", isChosen);
    node.classList.toggle("within", !isChosen && isSelected(item));
    node.classList.toggle("off", opacity === 0);
    node.classList.toggle("fixed", body?.fixed ?? false);
    eye.ariaPressed = String(opacity === 0);
    const tint = owner && tintOfBody(owner);
    if (tint != null) node.style.setProperty("--tint", `#${tint.toString(16).padStart(6, "0")}`);
    if (mass) mass.textContent = formatMass(massOf({ source: item.source, parts: ownParts(item) }));
  }
  updateProperties();
}

/** Expands the tree such that the item becomes visible. */
export function reveal({ source, node }: Item): void {
  const count = expanded.size;
  const expand = (item: Item) => {
    for (const i of pathTo(item)) {
      const above = { source: item.source, node: i };
      const host = hosts.get(keyOf(above));
      if (host) {
        expand(host);
        expanded.add(keyOf(host));
      }
      // Other bodies are listed even if the one that they have been split off from is not expanded.
      if (i !== item.node && [null, homeOf(item)].includes(homeOf(above))) expanded.add(keyOf(above));
    }
  };
  expand({ source, node });
  if (expanded.size > count) build();
  anchor = keyOf({ source, node });
  // The properties are going to take some of the space.
  requestAnimationFrame(() => rows.get(keyOf({ source, node }))?.node.scrollIntoView({ block: "nearest" }));
}

/**
 * What to select when the user clicks a part in the view: its body, and then what is inside of it, one level at a time.
 */
export function drill({ piece: { source, body }, part }: PickedPart): Item[] {
  const all = itemsOf(body);
  const own = itemAt(source, part);
  const path = pathToPart(source, part);
  const [only] = selection.values();
  const selected = selection.size === 1 && only!.source === source ? path.indexOf(only!.node) : -1;
  const isAll = selection.size === all.length && all.every((item) => selection.has(keyOf(item)));
  if (all.length > 1 && isAll) return [own];
  if (selected >= path.indexOf(own.node) && selected + 1 < path.length) return [{ source, node: path[selected + 1]! }];
  return all;
}

/**
 * What to add to the selected parts of a body, or to remove from them, when the user clicks a part in the view: the
 * component that it belongs to, or the solid if there is a solid of the same component among them.
 */
export function componentAt({ piece: { source }, part }: PickedPart): Item {
  const path = pathToPart(source, part);
  let level = path.length - 1;
  while (level > 0 && source.tree[path[level]!]!.own) level--;
  for (const item of selection.values()) {
    if (item.source !== source) continue;
    const other = pathTo(item);
    const shared = other.findIndex((node, i) => node !== path[i]);
    level = Math.max(level, shared < 0 ? other.length - 1 : shared);
  }
  return { source, node: path[Math.max(level, path.indexOf(itemAt(source, part).node))]! };
}

// ------------------------------------------------------------------------------------------ properties

/** What the properties are shown for. */
let shown = "";
let massFields: ReturnType<typeof makeMassFields> | null = null;

function updateProperties(): void {
  const box = byId("properties");
  const parts = partSet(selection.values());
  const whole = wholeBodies(parts);
  const key = [...selection.keys(), "", ...bodiesOf(parts).map((b) => `${b.id} ${b.fixed}`)].join();
  box.hidden = selection.size === 0;
  if (key !== shown) {
    shown = key;
    massFields = null;
    const [first] = selection.values();
    const isOne = whole.length === 1 && bodiesOf(parts).length === 1;
    const names = isOne ? namesOf(itemsOf(whole[0]!)).join(" + ") : `${selection.size} selected`;
    const title = selection.size === 1 ? nameOf(first!) : names;
    const content: HTMLElement[] = [el("h2", { title }, title)];
    if (areAllWhole(parts)) {
      massFields = makeMassFields(whole);
      content.push(...massFields.fields);
    }
    content.push(opacitySlider());
    const fix = whole.length > 0 && iconButton("pin", "Fix", "Fix (L)", toggleFixed);
    if (fix) fix.ariaPressed = String(whole.every((b) => b.fixed));
    const what = isMove(parts) ? "Move the selected parts to the other body" : "Make one body of what is selected";
    const glue = canJoin(parts) && iconButton("glue", "Glue", `${what} (Shift+G)`, () => void joinSelected());
    const label = splitLabel(parts);
    const about = { Split: "Split what is glued, or into components (P)", "Split off": "Make another body of the selected parts (P)" };
    const split = label !== null && iconButton("split", label, about[label], () => void splitSelected());
    const remove = whole.length > 0 && iconButton("remove", "Remove", "Remove (Del)", removeSelected);
    content.push(el("div", { className: "actions" }, fix, glue, split, remove));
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
  const items = [...bodies.values()].flatMap(itemsOf);
  const present = new Set(items.map(keyOf));
  const isGone = (key: string) => !present.has(key) && rows.get(key)?.body !== undefined;
  for (const item of items) {
    const above = pathTo(item).slice(0, -1).map((node) => keyOf({ source: item.source, node }));
    const first = above.findIndex(isGone);
    if (first >= 0) above.slice(first).forEach((key) => expanded.add(key));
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
