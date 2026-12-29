// The bodies and the mates at some moment, which can be saved or brought back.

import { type Body, type Source, bodies, forgetBody, physics, registerBody, sources, structureChanged } from "./app.ts";
import { type MatedPart, addMate, forgetMates, mates } from "./mating.ts";
import { updatePoses } from "./playback.ts";
import type { Snapshot } from "./protocol.ts";
import type { SavedBody, SavedMate } from "./scene.ts";

export interface Moment {
  /** The bodies may be changed later, and have other identifiers after they have been removed and brought back. */
  bodies: { body: Body; id: number; fixed: boolean; render: Body["render"] }[];
  mates: Map<number, { parts: [MatedPart, MatedPart]; conflict: boolean }>;
  snapshot: Promise<Snapshot>;
}

/** Everything is of the same moment even if something changes before the simulation replies. */
export function capture(): Moment {
  const all = [...bodies.values()].sort((a, b) => a.id - b.id);
  return {
    bodies: all.map((body) => ({ body, id: body.id, fixed: body.fixed, render: [...body.render] })),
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
    bodies: all.map(({ body: { source, parts }, id, render, fixed }) => {
      return { source: indexOf(source), parts, render, fixed, ...states.get(id)! };
    }),
    mates: [...savedMates].flatMap(([id, m]) => {
      const mate = kept.get(id);
      if (!mate) return [];
      return {
        ...m,
        bodies: m.bodies.map((b) => index.get(b)!) as [number, number],
        parts: mate.parts.map((p) => p.part) as [number, number],
        faces: mate.parts.map((p) => p.face) as [number, number],
        // Some of these may have been removed.
        obstacles: m.obstacles.map((b) => index.get(b)).filter((i) => i !== undefined),
        conflict: mate.conflict,
      };
    }),
    contacts: known.slice(0, end),
  };
}

/** Lists the mates that have been restored in the simulation. */
export function listMates({ bodies: all, mates: saved }: SavedWorld, ids: number[], files: Source[]): void {
  saved.forEach((m, i) => {
    const parts = m.parts.map((part, k) => ({ source: files[all[m.bodies[k]!]!.source]!, part, face: m.faces?.[k] ?? undefined }));
    addMate(ids[i]!, m.kind, parts as [MatedPart, MatedPart], m.distance, m.conflict);
  });
}

/** Brings back that moment. If it fails, nothing changes. The bodies that are still there are only moved. */
export async function bringBack(moment: Moment): Promise<void> {
  const used = [...new Set(moment.bodies.map(({ body }) => body.source))];
  const world = await describe(moment, (source) => used.indexOf(source));
  const isPresent = ({ body }: Moment["bodies"][number]) => bodies.get(body.id) === body;
  const [lost, wanted] = [moment.bodies.filter((b) => !isPresent(b)), new Set(moment.bodies.map(({ body }) => body))];
  const extra = [...bodies.values()].filter((b) => !wanted.has(b));
  const files = used.map(({ name, items, parts, tree, tolerance, detailThickness }, i) => {
    // The meshes are only needed for the bodies that have to be made again.
    const needed = new Set(lost.filter(({ body }) => used[i] === body.source).flatMap(({ body }) => body.parts.map((p) => parts[p]!.item)));
    return { name, parts, tree, tolerance, detailThickness, items: [...items].filter(([item]) => needed.has(item)), opacity: [], hidden: [] };
  });
  const ids = await physics.call.restore(
    {
      ...world,
      sources: files,
      bodies: world.bodies.map((b, i) => ({ ...b, render: [], ...(isPresent(moment.bodies[i]!) && { id: moment.bodies[i]!.body.id }) })),
    },
    extra.map((b) => b.id),
  );
  forgetMates();
  extra.forEach(forgetBody);
  moment.bodies.forEach(({ body, fixed }, i) => {
    const wasPresent = isPresent(moment.bodies[i]!);
    Object.assign(body, { ...ids.bodies[i]!, fixed });
    if (!wasPresent) {
      sources.add(body.source);
      registerBody(body);
    }
  });
  // They are listed in the order of importing.
  const ordered = [...sources].sort((a, b) => a.id - b.id);
  sources.clear();
  ordered.forEach((s) => sources.add(s));
  structureChanged.emit();
  listMates(world, ids.mates, used);
  updatePoses();
}
