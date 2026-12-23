// Imports the given STEP files and drops them onto each other to measure the speed on real geometry.
// Usage: npm run models -- file.step...

import { fitSurface } from "../src/model.ts";
import { World } from "../src/wasm/gerasim_wasm.js";
import { importStep } from "./pool.ts";

const world = await (async () => {
  let world: World | undefined;
  for (const path of process.argv.slice(2)) {
    const { file, info, meshes, parsed, retries, total } = await importStep(path, false);
    world ??= new World();
    let [parts, triangles, missing, faceMismatch, planes, axes, others] = [0, 0, 0, 0, 0, 0, 0];
    for (const [i, item] of info.items.entries()) {
      if (item.detail) continue;
      const mesh = meshes[i];
      if (!mesh) missing++;
      else {
        if (mesh.faceIds.at(-1)! + 1 !== item.faces) faceMismatch++;
        for (let f = 0; f < mesh.faceIds.length; f++) {
          const kind = fitSurface(mesh, f).kind;
          if (kind === "plane") planes++;
          else if (kind === "axis") axes++;
          else others++;
        }
      }
    }
    // The details that turn out to be somewhere else have to collide too; there are usually none.
    const hosts = new Map(info.hosts.map(([, , node, item]) => [`${node} ${item}`, [node, item] as const]));
    const start = performance.now();
    let spanning = 0;
    const detached = [...hosts.values()].flatMap(([node, item]) => {
      const mesh = meshes[item];
      if (!mesh) return [];
      file.set_host(node, item, mesh.positions, mesh.indices);
      spanning += file.spanning().length;
      return [...file.detached()];
    });
    console.log(`${hosts.size} hosts, ${detached.length} detached layers, ${spanning} around openings, ${(performance.now() - start) | 0} ms`);
    const t = performance.now();
    for (const node of info.nodes) {
      for (const i of node.items) {
        const mesh = info.items[i]!.detail ? null : meshes[i];
        if (!mesh) continue;
        world.add_part(mesh.positions, mesh.indices, mesh.faceStarts, new Float64Array(node.placement), info.tolerance, !info.items[i]!.solid);
        parts++;
        triangles += mesh.indices.length / 3;
      }
    }
    const offset = world.place(new Float64Array(info.lo), new Float64Array(info.hi), 0, 0, 20);
    const id = world.add_body(1850, false, offset)!;
    console.log(
      `${path.split("/").at(-1)}: parsed in ${parsed | 0} ms, meshed in ${total | 0} ms, body built in ` +
        `${(performance.now() - t) | 0} ms; ${parts} parts, ${triangles} triangles, ${missing} missing, ${retries} retried, ` +
        `${faceMismatch} face mismatches; ${planes} planes, ${axes} cylinders and cones, ${others} other; ` +
        `mass ${world.mass(id).toFixed(1)} g`,
    );
  }
  return world!;
})();

const count = process.argv.length - 2;
const poses = new Float32Array(7 * count);
const position = (id: number) => {
  world.write_poses(poses);
  return [...poses.subarray(id * 7, id * 7 + 3)];
};

/** Runs the simulation, possibly many times, and prints the statistics. */
function run(name: string, seconds: number, each: (time: number) => void = () => {}, starts = [() => {}]): void {
  const times: number[] = [];
  let contacts = 0;
  for (const start of starts) {
    start();
    for (let i = 0; i < world.rate * seconds && !world.idle; i++) {
      each(i / world.rate);
      const t = performance.now();
      world.step();
      times.push(performance.now() - t);
      contacts = Math.max(contacts, world.num_contacts);
    }
  }
  const simulated = (times.length / world.rate).toFixed(2);
  times.sort((a, b) => a - b);
  const at = (q: number) => times[Math.floor(q * (times.length - 1))]!.toFixed(2);
  const mean = times.reduce((a, b) => a + b, 0) / times.length;
  const where = Array.from({ length: count }, (_, id) => position(id).map((x) => x.toFixed(3)).join(" "));
  console.log(
    `${name}: ${simulated} s; step mean ${mean.toFixed(2)} ms of ${(1000 / world.rate).toFixed(2)}, median ${at(0.5)}, ` +
      `p95 ${at(0.95)}, max ${at(1)}; up to ${contacts} contacts; positions ${where.join(", ")}`,
  );
}

run("fall", 6);
if (count > 1) {
  // Press the last body against the others and drag it around.
  const top = count - 1;
  const [x, y, z] = position(top) as [number, number, number];
  world.grab(top, new Float32Array(3));
  world.grip(true);
  run("press and drag", 4, (t) => {
    const [dx, dy] = [30 * Math.sin(3 * t), 10 * Math.sin(7 * t)];
    world.move_grab(new Float64Array([x + dx, y + dy, z - 5]));
  });
  world.release();
  run("release", 6);
}

// Drop them in various orientations, because the time depends on what happens to touch what.
let seed = 1;
const random = (range: number) => {
  seed = (seed * 48271) % 0x7fffffff;
  return range * ((2 * seed) / 0x7fffffff - 1);
};
const shuffle = () => {
  for (let id = 0; id < count; id++) {
    const [tilt, yaw] = [random(0.3), random(Math.PI)];
    const rotation = [Math.sin(tilt / 2) * Math.cos(yaw / 2), Math.sin(tilt / 2) * Math.sin(yaw / 2)];
    rotation.push(Math.cos(tilt / 2) * Math.sin(yaw / 2), Math.cos(tilt / 2) * Math.cos(yaw / 2));
    const pose = [random(20), random(20), 40 + 45 * id, ...rotation];
    world.set_state(id, new Float64Array([...pose, ...pose, 0, 0, 0, 0, 0, 0]));
  }
};
run("random drops", 2, undefined, Array.from({ length: 12 }, () => shuffle));
