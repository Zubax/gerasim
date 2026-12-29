// The tool that measures distances and angles, and the list of what has been measured.

import { Vector3 } from "three/webgpu";
import { type Body, type Source, numSelections, opacityAt, refresh, select, stateChanged, structureChanged, viewer } from "./app.ts";
import { showFace } from "./faces.ts";
import { checkpoint, continueStep } from "./history.ts";
import { type Mark, makeMark } from "./marks.ts";
import { type Measurement, formatMeasurement, measure, measureOne } from "./measure.ts";
import { type Vec3, subtract } from "./model.ts";
import { type Anchor, moveShape, snap, sourceMatrix } from "./snapping.ts";
import { isActive, latest, useTool } from "./tools.ts";
import { byId, el, iconButton, prompt, toast } from "./ui.ts";
import { angleBetween } from "./features.ts";

interface Entry {
  /** The second one is missing if this is the size of a feature. */
  anchors: [Anchor] | [Anchor, Anchor];
  mark: Mark;
  /** The text in the view. */
  label: HTMLElement;
  row: HTMLLIElement;
  /** Where the text is, in the world. */
  at: Vector3;
  /** To find out if anything has moved. */
  state: string;
}

const entries = new Set<Entry>();
/** The one whose features are highlighted. */
let active: { entry: Entry; clear: () => void } | null = null;
/** See `numSelections`; the last thing that the user has selected is either a measurement or some parts. */
let activeSince = 0;
const HOVER = 0xe08600;
const PICKED = 0x2f6fed;
const COLOR = 0x7a1fa2;
/** Points on the arc that shows an angle. */
const ARC_POINTS = 24;

const isPresent = ({ source, part }: Anchor) => source.owners[part] !== undefined;
const isShown = (a: Anchor) => isPresent(a) && opacityAt(a.source, a.part) > 0;

/** Shows the feature on its body. */
function showAnchor(anchor: Anchor, color: number): () => void {
  const { source, part, shape, lines, face } = anchor;
  const body = source.owners[part]!;
  const mark = makeMark(color);
  // The body may be moving.
  mark.object.position.set(...body.origin);
  viewer.bodies.get(body.id)!.group.add(mark.object);
  const dots = shape.kind === "point" ? [shape.point] : shape.kind === "circle" ? [shape.point] : [];
  mark.set(lines, dots);
  const clear = [() => mark.dispose()];
  if (face !== undefined) {
    // The mark is above the thin layers, but it must not get to the axis of a hole.
    const limit = shape.kind === "line" && shape.radius !== undefined ? shape.radius / 4 : Infinity;
    const lift = source.parts[part]!.surface ? 0 : Math.min(source.detailThickness, limit);
    clear.push(showFace(body, part, face, color, lift));
  }
  viewer.invalidate();
  return () => {
    clear.forEach((f) => f());
    viewer.invalidate();
  };
}

function compute([a, b]: Entry["anchors"]): Measurement | null {
  const [first, second] = [a, b].map((x) => x && moveShape(x.shape, sourceMatrix(x.source.owners[x.part]!)));
  return second ? measure(first!, second) : measureOne(first!);
}

/** Starts or stops the tool. */
export function toggleMeasuring(): void {
  if (tool && isActive(tool)) return useTool(null);
  tool = makeTool();
  useTool(tool);
  prompt(HINT);
}

const HINT = "Click a corner, an edge, an axis, or a flat face";
let tool: ReturnType<typeof makeTool> | null = null;

function makeTool() {
  interface Picked {
    anchor: Anchor;
    body: Body;
    clear: () => void;
  }
  const pick = (anchor: Anchor, color: number): Picked => {
    return { anchor, body: anchor.source.owners[anchor.part]!, clear: showAnchor(anchor, color) };
  };
  /** Its own size is displayed until something else is picked, or for good if nothing is. */
  let first: (Picked & { size: Entry | null }) | null = null;
  let hovered: Picked | null = null;
  /** Its size may have been removed from the list, or the parts may have become other bodies. */
  const isLost = ({ anchor, body }: Picked) => !isShown(anchor) || anchor.source.owners[anchor.part] !== body;
  const isFirstLost = () => first !== null && (isLost(first) || (first.size !== null && !entries.has(first.size)));
  const leave = () => {
    hovered?.clear();
    hovered = null;
  };
  const describe = (anchor: Anchor): string => {
    const own = compute([anchor]);
    const size = own && `${isRound(anchor) ? "⌀ " : ""}${formatMeasurement(own)}`;
    return [anchor.name, size].filter(Boolean).join(" ");
  };
  const show = (anchor: Anchor | null) => {
    if (!first) return prompt(anchor ? describe(anchor) : HINT);
    if (!isPresent(first.anchor)) return;
    if (!anchor || isSame(first.anchor, anchor)) {
      return prompt(`${describe(first.anchor)} · click another feature for the distance${first.size ? ", or the same one to keep its size" : ""}`);
    }
    const result = compute([first.anchor, anchor]);
    prompt([`${describe(first.anchor)} – ${describe(anchor)}`, result && formatMeasurement(result)].filter(Boolean).join(": "));
  };
  const self = {
    button: "measure",
    hover: latest(async (x, y) => {
      const anchor = await snap(x, y);
      leave();
      if (!isActive(self) || (anchor && !isShown(anchor))) return;
      if (anchor) hovered = pick(anchor, HOVER);
      show(anchor);
    }),
    async click(x: number, y: number) {
      const isSecond = first !== null;
      const anchor = await snap(x, y);
      if (!anchor || !isShown(anchor)) return;
      if (!isActive(self)) {
        // The size remains when the tool is stopped, even if this happens before the feature is found.
        if (isSecond || !compute([anchor])) return;
        checkpoint("look");
        addMeasurement([anchor]);
        return;
      }
      if (!first || isFirstLost()) {
        first?.clear();
        checkpoint("look");
        first = { ...pick(anchor, PICKED), size: compute([anchor]) && addMeasurement([anchor]) };
        return show(null);
      }
      if (!isSame(first.anchor, anchor)) {
        // Both clicks are undone together.
        if (first.size) {
          remove(first.size);
          continueStep();
        } else checkpoint("look");
        addMeasurement([first.anchor, anchor]);
      } else if (!first.size) toast(`${anchor.name} has no size`, "info");
      first.clear();
      first = null;
      show(null);
    },
    back() {
      if (!first || first.size) return false;
      self.stop();
      show(null);
      return true;
    },
    stop() {
      leave();
      first?.clear();
      first = null;
    },
    check() {
      const wasHovered = hovered !== null;
      if (hovered && isLost(hovered)) leave();
      if (isFirstLost()) self.stop();
      else if (hovered || !wasHovered) return;
      show(null);
    },
  };
  return self;
}

function isSame(a: Anchor, b: Anchor): boolean {
  return a.source === b.source && a.part === b.part && JSON.stringify(a.shape) === JSON.stringify(b.shape);
}

export function addMeasurement(anchors: Entry["anchors"]): Entry {
  const mark = makeMark(COLOR, 2);
  viewer.add(mark.object);
  const label = el("div", { className: "label" });
  byId("labels").append(label);
  const row = el("li");
  byId("measurements").append(row);
  const entry: Entry = { anchors, mark, label, row, at: new Vector3(), state: "" };
  entries.add(entry);
  row.append(
    el("span", { className: "name" }),
    iconButton("remove", "", "Remove", () => {
      checkpoint("look");
      remove(entry);
      // The tool may be about to use it.
      refresh();
    }),
    el("span", { className: "notes" }),
  );
  row.onclick = () => {
    activate(entry);
    viewer.fit(anchors.flatMap(({ source, part }) => viewer.boxes(source.owners[part]!.id, new Set([part]))));
  };
  update(entry);
  updateSection();
  return entry;
}

/** Highlights the features that the dimension is about. */
function activate(entry: Entry | null): void {
  active?.clear();
  active = null;
  entries.forEach(({ row, label }) => [row, label].forEach((e) => e.classList.remove("selected")));
  if (!entry) return;
  // Otherwise it would look like the keys are about the selected parts.
  select([]);
  activeSince = numSelections;
  highlight(entry);
}

function highlight(entry: Entry): void {
  const marks = entry.anchors.map((anchor, i) => showAnchor(anchor, i ? HOVER : PICKED));
  active = { entry, clear: () => marks.forEach((clear) => clear()) };
  [entry.row, entry.label].forEach((e) => e.classList.add("selected"));
}

/** Returns false if none is highlighted. */
export function deactivateMeasurement(): boolean {
  if (!active) return false;
  activate(null);
  return true;
}

/** Returns false if none is highlighted. */
export function removeActiveMeasurement(): boolean {
  if (!active) return false;
  checkpoint("look");
  remove(active.entry);
  refresh();
  return true;
}

/** The dimension displayed at the given point of the window. */
function dimensionAt(x: number, y: number): Entry | undefined {
  // From the top to the bottom.
  const order = [...(active ? [active.entry] : []), ...[...entries].reverse()];
  return order.find(({ label }) => {
    if (label.hidden || label.style.visibility === "hidden") return false;
    const { left, right, top, bottom } = label.getBoundingClientRect();
    return x >= left && x <= right && y >= top && y <= bottom;
  });
}

export const isOverDimension = (x: number, y: number) => dimensionAt(x, y) !== undefined;

/** Highlights the dimension or stops doing that; returns false if there is none. The labels do not get in the way of the mouse. */
export function clickDimension(x: number, y: number): boolean {
  const entry = dimensionAt(x, y);
  if (entry) activate(active?.entry === entry ? null : entry);
  return entry !== undefined;
}

stateChanged.connect(() => {
  if (active && (activeSince !== numSelections || !active.entry.anchors.every(isShown))) activate(null);
});

function remove(entry: Entry): void {
  if (active?.entry === entry) activate(null);
  entry.mark.dispose();
  entry.label.remove();
  entry.row.remove();
  entries.delete(entry);
  viewer.invalidate();
  updateSection();
}

export function removeMeasurements(): void {
  entries.forEach(remove);
}

function updateSection(): void {
  byId("measurement-section").hidden = entries.size === 0;
}

/** The bodies may have moved. */
function update(entry: Entry): void {
  const { anchors, mark, label, row, at } = entry;
  const shown = anchors.every(isShown);
  mark.object.visible = shown;
  label.hidden = !shown;
  if (!anchors.every(isPresent)) return;
  const state = anchors.map((a) => sourceMatrix(a.source.owners[a.part]!).elements.join()).join();
  if (state === entry.state) return;
  entry.state = state;
  const result = compute(anchors)!;
  const text = `${anchors.length === 1 && isRound(anchors[0]) ? "⌀ " : ""}${formatMeasurement(result)}`;
  label.textContent = row.querySelector(".name")!.textContent = text;
  row.querySelector(".notes")!.textContent = [anchors.map((a) => a.name).join(" – "), ...result.notes].join(" · ");
  const [span, corner] = [result.span, result.corner];
  const arc = corner ? arcOf(corner) : [];
  mark.set([...(span ? [span] : []), ...(corner ? [[corner[1], corner[0], corner[2]], arc] : [])], span ?? []);
  const middle = arc[arc.length >> 1] ?? (span && span[0].map((x, k) => (x + span[1][k]!) / 2)) ?? pointOf(anchors[0]);
  at.set(...(middle as Vec3));
}

const isRound = (a: Anchor) => a.shape.kind === "circle" || (a.shape.kind === "line" && a.shape.radius !== undefined);

function pointOf(a: Anchor): Vec3 {
  return moveShape(a.shape, sourceMatrix(a.source.owners[a.part]!)).point;
}

/** An arc between the sides of the angle, half as far from the vertex as their ends. */
function arcOf([vertex, from, to]: [Vec3, Vec3, Vec3]): Vec3[] {
  const [u, v] = [subtract(from, vertex), subtract(to, vertex)];
  const angle = angleBetween(u, v);
  return Array.from({ length: ARC_POINTS + 1 }, (_, i) => {
    const t = i / ARC_POINTS;
    const [a, b] = [Math.sin((1 - t) * angle) / Math.sin(angle), Math.sin(t * angle) / Math.sin(angle)];
    return vertex.map((c, k) => c + 0.5 * (u[k]! * a + v[k]! * b)) as Vec3;
  });
}

/** Moves the texts along with what they are about. */
viewer.beforeRender.push(() => {
  const { width, height } = viewer.canvas.getBoundingClientRect();
  for (const entry of entries) {
    update(entry);
    if (entry.label.hidden) continue;
    const p = entry.at.clone().project(viewer.camera);
    // Otherwise it would be displayed at the opposite side.
    const isInFront = viewer.navigation.depth(entry.at) > viewer.camera.near;
    entry.label.style.visibility = isInFront ? "" : "hidden";
    entry.label.style.translate = `calc(${((p.x + 1) / 2) * width}px - 50%) calc(${((1 - p.y) / 2) * height}px - 50%)`;
  }
});

structureChanged.connect(() => {
  for (const entry of entries) if (!entry.anchors.every(isPresent)) remove(entry);
  if (!active) return;
  // The parts may belong to other bodies now.
  active.clear();
  highlight(active.entry);
});

export function saveMeasurements(indexOf: (source: Source) => number) {
  return [...entries].map(({ anchors }) => anchors.map(({ source, ...rest }) => ({ ...rest, source: indexOf(source) })));
}

export type SavedMeasurements = ReturnType<typeof saveMeasurements>;

export function restoreMeasurements(saved: SavedMeasurements, sources: Source[]): void {
  for (const anchors of saved) {
    addMeasurement(anchors.map((a) => ({ ...a, source: sources[a.source]! })) as Entry["anchors"]);
  }
}
