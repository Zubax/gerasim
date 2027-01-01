// The bodies and the mates at some moment, which can be saved or brought back.

import { type Body, type Piece, type Source, bodies, forgetBody, physics, registerBody, sources, structureChanged } from "./app.ts";
import { type MatedPart, addMate, forgetMates, mates } from "./mating.ts";
import { updatePoses } from "./playback.ts";
import type { Snapshot } from "./protocol.ts";
import type { SavedBody, SavedMate } from "./scene.ts";

export interface Moment {
  /** The bodies may be changed later, and have other identifiers after they have been removed and brought back. */
  bodies: { body: Body; id: number; fixed: boolean; pieces: Pick<Piece, "render" | "density">[] }[];
  mates: Map<number, { parts: [MatedPart, MatedPart]; conflict: boolean }>;
  snapshot: Promise<Snapshot>;
}

/** Everything is of the same moment even if something changes before the simulation replies. */
export function capture(): Moment {
  const all = [...bodies.values()].sort((a, b) => a.id - b.id);
  return {
    bodies: all.map((body) => {
      const pieces = body.pieces.map(({ render, density }) => ({ render: [...render], density }));
      return { body, id: body.id, fixed: body.fixed, pieces };
    }),
    mates: new Map([...mates].map(([id, { parts, row }]) => [id, { parts, conflict: row.classList.contains("conflict") }])),
    snapshot: physics.call.snapshot(),
  };
}

export interface SavedWorld {
  bodies: SavedBody[];
  mates: SavedMate[];
  contacts: Float32Array;
}

/** The bodies are identified by their indices, and so are the sources. */
export async function describe({ bodies: all, mates: kept, snapshot }: Moment, indexOf: (source: Source) => number): Promise<SavedWorld> {
  const { bodies: states, mates: savedMates, contacts } = await snapshot;
  const index = new Map(all.map(({ id }, i) => [id, i]));
  // The pairs of the bodies that are not known to the page yet are left out.
  const known = new Float32Array(contacts.length);
  let end = 0;
  for (let i = 0, next; i < contacts.length; i = next) {
    next = i + 3 + 7 * contacts[i + 2]!;
    const pair = [contacts[i]!, contacts[i + 1]!].map((id) => index.get(id));
    if (!pair.every((k) => k !== undefined)) continue;
    known.set(contacts.subarray(i, next), end);
    known.set(pair, end);
    end += next - i;
  }
  return {
    bodies: all.map(({ body, id, pieces: own, fixed }) => {
      const pieces = body.pieces.map(({ source, parts, place, node, isGuest }, i) => ({ source: indexOf(source), parts, place, node, isGuest, ...own[i]! }));
      return { pieces, glue: body.glue, fixed, state: states.get(id)! };
    }),
    mates: [...savedMates].flatMap(([id, m]) => {
      const mate = kept.get(id);
      if (!mate) return [];
      return {
        ...m,
        bodies: m.bodies.map((b) => index.get(b)!) as [number, number],
        ends: mate.parts.map(({ source, part, face }) => ({ source: indexOf(source), part, face })) as SavedMate["ends"],
        // Some of these may have been removed.
        obstacles: m.obstacles.map((b) => index.get(b)).filter((i) => i !== undefined),
        conflict: mate.conflict,
      };
    }),
    contacts: known.slice(0, end),
  };
}

/** Lists the mates that have been restored in the simulation. */
export function listMates({ mates: saved }: SavedWorld, ids: number[], files: Source[]): void {
  saved.forEach((m, i) => {
    const parts = m.ends.map((end) => ({ ...end, source: files[end.source]! }));
    addMate(ids[i]!, m.kind, parts as [MatedPart, MatedPart], m.distance, m.conflict);
  });
}

/** Brings back that moment. If it fails, nothing changes. The bodies that are still there are only moved. */
export async function bringBack(moment: Moment): Promise<void> {
  const used = [...new Set(moment.bodies.flatMap(({ body }) => body.pieces.map((p) => p.source)))];
  const world = await describe(moment, (source) => used.indexOf(source));
  const isPresent = ({ body }: Moment["bodies"][number]) => bodies.get(body.id) === body;
  const [lost, wanted] = [moment.bodies.filter((b) => !isPresent(b)), new Set(moment.bodies.map(({ body }) => body))];
  const extra = [...bodies.values()].filter((b) => !wanted.has(b));
  const files = used.map(({ name, items, parts, tree, tolerance, detailThickness }, i) => {
    // The meshes are only needed for the bodies that have to be made again.
    const own = lost.flatMap(({ body }) => body.pieces).filter((p) => p.source === used[i]);
    const needed = new Set(own.flatMap((piece) => piece.parts.map((p) => parts[p]!.item)));
    return { name, parts, tree, tolerance, detailThickness, items: [...items].filter(([item]) => needed.has(item)), opacity: [], hidden: [] };
  });
  const ids = await physics.call.restore(
    {
      ...world,
      sources: files,
      bodies: world.bodies.map((b, i) => ({
        ...b,
        pieces: b.pieces.map((p) => ({ ...p, render: [] })),
        ...(isPresent(moment.bodies[i]!) && { id: moment.bodies[i]!.body.id }),
      })),
    },
    extra.map((b) => b.id),
  );
  forgetMates();
  extra.forEach(forgetBody);
  moment.bodies.forEach(({ body, fixed, pieces }, i) => {
    const wasPresent = isPresent(moment.bodies[i]!);
    const { id, origin } = ids.bodies[i]!;
    Object.assign(body, { id, origin, fixed });
    body.pieces.forEach((piece, k) => (piece.density = pieces[k]!.density));
    if (wasPresent) return;
    body.pieces.forEach((p) => sources.add(p.source));
    registerBody(body);
  });
  // They are listed in the order of importing.
  const ordered = [...sources].sort((a, b) => a.id - b.id);
  sources.clear();
  ordered.forEach((s) => sources.add(s));
  structureChanged.emit();
  listMates(world, ids.mates, used);
  updatePoses();
}
