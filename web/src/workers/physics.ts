// Runs the simulation in real time and publishes the poses through shared memory.

import { explain, loadModule } from "../loading.ts";
import { IDENTITY, type Vec3, multiply } from "../model.ts";
import {
  type FeatureSpec,
  type MassSpec,
  MAX_BODIES,
  type PhysicsApi,
  type PhysicsModule,
  type PhysicsStats,
  type PathSpec,
  type PieceSpec,
  type PlacedSpec,
  POSE_SIZE,
  type SolidData,
  sharedPoses,
} from "../protocol.ts";
import type { MateState } from "../scene.ts";
import init, { World } from "../wasm/gerasim_wasm.js";
import moduleUrl from "../wasm/gerasim_wasm_bg.wasm?url";

/** Longest uninterrupted work, ms; the simulation slows down if it takes more than that. */
const TIME_SLICE = 14;
const STATS_PERIOD = 300;
const CONTACTS_PERIOD = 30;

let world: World;
let stepTime: number;
let shared: ReturnType<typeof sharedPoses>;
/** Including the removed ones. */
let numBodies = 0;
let paused = false;
let showContacts = false;
/** The next `tick` is going to be called by the timer or by the message channel. */
let scheduled = false;
let timer: ReturnType<typeof setTimeout> | undefined;
/** Real time up to which the world has been simulated. */
let clock = 0;
let stats = { since: 0, steps: 0, busy: 0 };
let lastContacts = 0;

/** Timers have a delay of several milliseconds, which cannot be afforded if the simulation is late. */
const immediate = new MessageChannel();
immediate.port1.onmessage = tick;

function schedule(late: boolean): void {
  scheduled = true;
  if (late) immediate.port2.postMessage(null);
  else timer = setTimeout(tick, 1);
}

function publish(): void {
  Atomics.add(shared.sequence, 0, 1);
  world.write_poses(shared.poses.subarray(0, numBodies * POSE_SIZE));
  Atomics.add(shared.sequence, 0, 1);
}

function wake(): void {
  if (paused) report(true, performance.now());
  else if (!scheduled) {
    clock = performance.now();
    stats = { since: clock, steps: 0, busy: 0 };
    schedule(true);
    report(false, clock);
  }
}

function tick(): void {
  if (!scheduled) return;
  scheduled = false;
  const start = performance.now();
  let now = start;
  while (clock + stepTime <= now && now - start < TIME_SLICE && !world.idle) {
    world.step();
    clock += stepTime;
    stats.steps++;
    now = performance.now();
  }
  stats.busy += now - start;
  if (now - clock > 2 * TIME_SLICE) clock = now; // Give up on catching up.
  publish();
  const { idle } = world;
  if (showContacts && (idle || now - lastContacts > CONTACTS_PERIOD)) {
    lastContacts = now;
    postMessage({ contacts: world.contacts() });
  }
  if (idle || now - stats.since > STATS_PERIOD) report(idle, now);
  if (!idle) schedule(clock + stepTime <= performance.now());
}

function report(idle: boolean, now: number): void {
  const elapsed = now - stats.since;
  const message: PhysicsStats = {
    speed: elapsed > 50 ? (stats.steps * stepTime) / elapsed : 1,
    stepTime: stats.steps ? stats.busy / stats.steps : 0,
    stepBudget: stepTime,
    contacts: world.num_contacts,
    idle,
    conflicts: [...world.unsatisfied_mates()],
  };
  postMessage({ stats: message });
  stats = { since: now, steps: 0, busy: 0 };
}

function reserve(count: number): void {
  if (numBodies + count > MAX_BODIES) throw new Error("too many bodies, reload the page");
}

function addPart({ items, parts, tolerance }: SolidData, part: number, place: ArrayLike<number> = IDENTITY): void {
  const { item, matrix, surface } = parts[part]!;
  const { positions, indices, faceStarts, deviation = tolerance } = items.get(item)!;
  world.add_part(positions, indices, faceStarts, new Float64Array(multiply(place, matrix)), deviation, surface);
}

/** Makes a body out of the parts that have been added. */
function addBody({ value, total }: MassSpec, offset: Float64Array): number | null {
  const id = world.add_body(value, total, offset);
  if (id === undefined) return null;
  numBodies = id + 1;
  return id;
}

/** Of every part. */
const densitiesOf = (pieces: PieceSpec[]) => new Float64Array(pieces.flatMap(({ parts, density }) => parts.map(() => density)));

const shiftBy = ([x, y, z]: Vec3) => [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, x, y, z, 1];

const originOf = (id: number) => [...world.origin(id)] as Vec3;

const featureOf = (f: FeatureSpec) => new Float32Array([...f.point, ...f.direction]);

function addInPlace(mate: PlacedSpec | PathSpec): number {
  if (mate.kind === "path") {
    const [rows, lengths] = [mate.paths.flat(2), mate.paths.map((p) => p.length)];
    return world.add_path(...mate.bodies, new Float64Array(mate.place), new Float64Array(rows), new Uint32Array(lengths));
  }
  const { kind, a, b, ratio = 0 } = mate;
  return world.add_mate_in_place(kind, a.body, featureOf(a), a.facing, b.body, featureOf(b), b.facing, ratio);
}

type NewGroup = Parameters<PhysicsApi["regroup"]>[1][number];

/** Every new body is made either of several bodies as a whole or of a part of one of them. */
function replace(sources: SolidData[], groups: NewGroup[], mates: number[][]): { id: number; places: number[][] }[] {
  if (!groups.length) return [];
  const places = groups.map(({ pieces, fixed }) => {
    const from = new Set(pieces.map((p) => p.from));
    const [first] = from;
    // They are given in the frame of the first body, whose origin is near them, unlike that of its model.
    const moved = pieces.map((p) => multiply(world.relation(first!, p.from), multiply(shiftBy(originOf(p.from)), p.place)));
    pieces.forEach(({ source, parts }, i) => parts.forEach((part) => addPart(sources[source]!, part, moved[i])));
    world.end_group(new Uint32Array(from), densitiesOf(pieces), fixed);
    return moved;
  });
  const ids = [...world.regroup(new Uint32Array(mates.flat()))];
  numBodies = Math.max(...ids) + 1;
  return ids.map((id, i) => ({ id, places: places[i]! }));
}

const api: PhysicsApi = {
  addBodies(items, bodies, extent, tolerance, at) {
    reserve(bodies.length);
    // Drop it from a small height, such that it is seen to fall.
    const size = Math.hypot(...extent.lo.map((lo, k) => extent.hi[k]! - lo));
    const [lo, hi] = [new Float64Array(extent.lo), new Float64Array(extent.hi)];
    const offset = world.place(lo, hi, at[0], at[1], 10 + 0.1 * size);
    return bodies.map(({ parts, mass }) => {
      parts.forEach((_, part) => addPart({ items, parts, tolerance }, part));
      const id = addBody(mass, offset);
      if (id === null) return null;
      return { id, origin: originOf(id), volumes: world.volumes(id), mass: world.mass(id) };
    });
  },
  removeBody: (id) => world.remove_body(id),
  regroup(sources, groups, mates, masks) {
    const bodiesIn = ({ pieces }: NewGroup) => [...new Set(pieces.map((p) => p.from))];
    const isUsed = (id: number) => groups.filter((g) => bodiesIn(g).includes(id)).length > 1;
    // If only a part of a body goes to one that is made of several ones, it is divided before that. Nothing moves in between.
    const mixed = groups.filter((g) => bodiesIn(g).length > 1);
    const divided = new Set(mixed.flatMap(bodiesIn).filter(isUsed));
    const shares = groups.flatMap((g, group) => bodiesIn(g).filter((id) => divided.has(id)).map((from) => ({ g, group, from })));
    reserve(shares.length + groups.length);
    const made: ReturnType<typeof replace> = [];
    // One after another, because contacts between bodies that are replaced at the same time are forgotten.
    for (const id of divided) {
      const own = shares.filter((s) => s.from === id);
      const ends = mates.filter((m) => m[3] === id).map(([mate, end, group]) => [mate, end, own.findIndex((s) => s.group === group)]);
      const isWhole = (g: NewGroup) => !mixed.includes(g);
      const parts = own.map(({ g }) => ({ pieces: g.pieces.filter((p) => p.from === id), fixed: g.fixed && isWhole(g) }));
      replace(sources, parts, ends).forEach((m, i) => (made[shares.indexOf(own[i]!)] = m));
    }
    const places = new Map(shares.flatMap(({ g, from }, i) => g.pieces.filter((p) => p.from === from).map((p, k) => [p, { from: made[i]!.id, place: made[i]!.places[k]! }])));
    const isDone = (g: NewGroup) => !mixed.includes(g) && divided.has(g.pieces[0]!.from);
    const left = groups.filter((g) => !isDone(g));
    const joined = replace(
      sources,
      left.map((g) => ({ ...g, pieces: g.pieces.map((p) => ({ ...p, ...places.get(p) })) })),
      mates.flatMap(([mate, end, group]) => (isDone(groups[group]!) ? [] : [[mate, end, left.indexOf(groups[group]!)]])),
    );
    const all = groups.map((g) => (isDone(g) ? made[shares.findIndex((s) => s.g === g)]! : joined[left.indexOf(g)]!));
    all.forEach(({ id }, i) => world.set_masks(id, masks[i]!));
    // The contacts are displayed even if nothing moves.
    if (paused) world.refresh();
    return all.map(({ id, places }) => ({ id, origin: originOf(id), places, volumes: world.volumes(id) }));
  },
  closestParts(id, all) {
    const list = new Uint32Array(all);
    const clusters = [...world.clusters(id, list)];
    return [...new Set(clusters)].map((cluster) => {
      const parts = all.filter((_, i) => clusters[i] === cluster);
      return { parts, closest: [...world.closest_parts(id, new Uint32Array(parts), list)] };
    });
  },
  snapshot() {
    const bodies = new Map([...world.bodies()].map((id) => [id, [...world.state(id)]]));
    const mates = new Map([...world.mates()].map((id): [number, MateState] => [id, JSON.parse(world.mate(id)!)]));
    return { bodies, mates, contacts: world.contact_history() };
  },
  restore({ sources, bodies, mates, contacts }, replaced) {
    reserve(bodies.length);
    const files = sources.map((s) => ({ ...s, items: new Map(s.items) }));
    const ids: number[] = [];
    const added: number[] = [];
    try {
      for (const { id: present, pieces } of bodies) {
        if (present === undefined) {
          for (const { source, parts, place } of pieces) parts.forEach((part) => addPart(files[source]!, part, place));
        }
        const id = present ?? addBody({ value: 1000, total: false }, new Float64Array(3));
        if (id === null) throw new Error("a part has no volume");
        ids.push(id);
        if (present === undefined) added.push(id);
      }
      // Whatever is going to be replaced is still there.
      const isKnown = (i: number) => i in ids;
      if (!mates.every((m) => [...m.bodies, ...m.obstacles].every(isKnown))) throw new Error("not a valid scene");
      world.release();
      world.mates().forEach((id) => world.remove_mate(id));
      bodies.forEach(({ pieces, state, fixed }, i) => {
        const id = ids[i]!;
        world.set_densities(id, densitiesOf(pieces));
        // This stops the body.
        world.set_fixed(id, fixed);
        world.set_state(id, new Float64Array(state));
      });
      const mateIds = mates.map((m) => {
        const [mated, obstacles] = [m.bodies, m.obstacles].map((list) => list.map((i) => ids[i]));
        return world.restore_mate(JSON.stringify({ ...m, bodies: mated, obstacles }));
      });
      for (let i = 0; i < contacts.length; ) {
        const [a, b, count] = contacts.subarray(i, i + 3) as unknown as [number, number, number];
        world.restore_contacts(ids[a]!, ids[b]!, contacts.subarray(i + 3, i + 3 + 7 * count));
        i += 3 + 7 * count;
      }
      replaced.forEach((id) => world.remove_body(id));
      world.refresh();
      return { bodies: ids.map((id) => ({ id, origin: originOf(id), volumes: world.volumes(id) })), mates: mateIds };
    } catch (error) {
      added.forEach((id) => world.remove_body(id));
      throw error;
    }
  },
  setFixed: (id, fixed) => world.set_fixed(id, fixed),
  setMasks: (id, masks) => world.set_masks(id, masks),
  setCuts: (planes) => world.set_cuts(planes),
  setDensities(densities) {
    densities.forEach(([id, own]) => world.set_densities(id, new Float64Array(own)));
  },
  raycast(origin, direction) {
    const hit = world.raycast(new Float64Array(origin), new Float64Array(direction));
    if (!hit) return null;
    const { body, part, triangle, distance, on_cut: onCut } = hit;
    const point = [...hit.point] as Vec3;
    hit.free();
    return { body, part, triangle, distance, point, onCut };
  },
  probe: (rays) => rays.map(([origin, direction]) => api.raycast(origin, direction)),
  pickUp(origin, direction) {
    const hit = api.raycast(origin, direction);
    return hit && { ...hit, held: world.grab(hit.body, new Float32Array(hit.point)) };
  },
  moveGrab: (target) => world.move_grab(new Float64Array(target)),
  turnGrab: (rotation) => world.turn_grab(new Float64Array(rotation)),
  grip: (firm) => world.grip(firm),
  release: () => world.release(),
  addMate: ({ kind, a, b }) => world.add_mate(kind, a.body, featureOf(a), a.facing, b.body, featureOf(b), b.facing),
  addMatesInPlace(mates) {
    return mates.map((mate) => {
      try {
        return addInPlace(mate);
      } catch (error) {
        if (error instanceof WebAssembly.RuntimeError) throw error;
        return explain(error);
      }
    });
  },
  flipMate: (id) => world.flip_mate(id),
  setMateDistance: (id, distance) => world.set_mate_distance(id, distance),
  removeMate: (id) => world.remove_mate(id),
  setPaused(value) {
    paused = value;
    if (paused) {
      clearTimeout(timer);
      scheduled = false;
      report(true, performance.now());
    }
  },
  setShowContacts(value) {
    showContacts = value;
  },
};

/** Looking does not change anything, everything else does. */
const isPassive = (method: keyof PhysicsApi) => ["raycast", "probe", "setMasks", "setCuts"].includes(method);

type Call = { id: number; method: keyof PhysicsApi; args: unknown[] };

addEventListener("message", async ({ data }: MessageEvent<{ shared: SharedArrayBuffer } | Call>) => {
  if ("shared" in data) {
    shared = sharedPoses(data.shared);
    try {
      const module = await loadModule(moduleUrl);
      const { memory } = await init({ module_or_path: module });
      world = new World();
      stepTime = 1000 / world.rate;
      const ready: PhysicsModule = { module, memory };
      postMessage({ ready });
    } catch (error) {
      postMessage({ failure: explain(error) });
    }
    return;
  }
  const { id, method, args } = data;
  try {
    const result = (api[method] as (...args: unknown[]) => unknown)(...args);
    // The change has to be visible by the time of the reply, even if the simulation is paused.
    if (!isPassive(method)) {
      publish();
      if (showContacts) postMessage({ contacts: world.contacts() });
    }
    postMessage({ id, result });
  } catch (error) {
    postMessage({ id, error: explain(error) });
    // Nothing is going to work after this, so let the page know.
    if (error instanceof WebAssembly.RuntimeError) reportError(error);
  }
  // Looking does not change anything, everything else does.
  if (!isPassive(method)) wake();
});
