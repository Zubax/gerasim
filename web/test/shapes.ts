// Checks how simple shapes made by the CAD kernel are recognized and how closely they fit.
// Usage: npm run shapes

import { readFileSync } from "node:fs";
import { OcctKernel, type ShapeHandle } from "occt-wasm";
import { tessellate } from "../src/kernel.ts";
import { fitSurface, type ItemMesh, type ModelInfo } from "../src/model.ts";
import { StepFile, World, initSync } from "../src/wasm/gerasim_wasm.js";

initSync({ module: readFileSync("src/wasm/gerasim_wasm_bg.wasm") });
const cad = await OcctKernel.init();
const importer = await OcctKernel.init();
let failed = false;
const check = (ok: boolean, what: string) => {
  console.log(`${ok ? "ok" : "FAILED"}: ${what}`);
  failed ||= !ok;
};

/** Passes the shape through a STEP file, as the application does. */
async function load(shape: ShapeHandle, edit = (step: string) => step): Promise<{ mesh: ItemMesh; tolerance: number }> {
  const file = new StepFile(new TextEncoder().encode(edit(cad.exportStep(shape))));
  const info: ModelInfo = JSON.parse(file.info());
  const options = { linearDeflection: info.tolerance, angularDeflection: 0.5 };
  const extract = async () => file.extract(new Uint32Array([0]));
  const [mesh] = await tessellate(importer, await extract(), [info.items[0]!], options, extract);
  return { mesh: mesh!, tolerance: info.tolerance };
}

for (const [bottom, top, height] of [[5, 0, 5], [5, 0, 30], [5, 0, 1], [5, 2, 5]] as const) {
  const { mesh } = await load(cad.makeCone(bottom, top, height));
  const kinds = [...mesh.faceIds].map((_, f) => fitSurface(mesh, f)).sort((a, b) => a.kind.localeCompare(b.kind));
  const [side, ...rest] = kinds;
  const centered = side!.kind === "axis" && Math.hypot(side!.point[0], side!.point[1]) < 1e-3;
  check(centered && rest.every((s) => s.kind === "plane"), `a cone ${bottom}, ${top}, ${height} has an axis`);
}

// The same shell in two notations.
const shell = cad.getSubShapes(cad.makeBox(10, 20, 30), "shell")[0]!;
for (const faceBased of [false, true]) {
  const { mesh } = await load(shell, (step) =>
    faceBased
      ? step.replaceAll("SHELL_BASED_SURFACE_MODEL", "FACE_BASED_SURFACE_MODEL").replace(/(OPEN|CLOSED)_SHELL/g, "CONNECTED_FACE_SET")
      : step,
  );
  check(mesh?.faceIds.length === 6, `a surface model has ${mesh?.faceIds.length} faces, face-based: ${faceBased}`);
}

const IDENTITY = new Float64Array([1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]);
for (const r of [0.5, 1.5, 3, 10, 30]) {
  const depth = 2 * r + 2;
  const block = cad.translate(cad.makeBox(4 * r, 4 * r, depth), -2 * r, -2 * r, 0);
  const plate = await load(cad.cut(block, cad.translate(cad.makeCylinder(r, depth + 2), 0, 0, -1)));
  for (const clearance of [0, 0.005, 0.02]) {
    const head = cad.translate(cad.makeCylinder(1.5 * r, depth / 4), 0, 0, depth);
    const pin = await load(cad.fuse(cad.makeCylinder(r - clearance, depth), head));
    const world = new World();
    const add = ({ mesh, tolerance }: typeof pin, offset: number[]) => {
      world.add_part(mesh.positions, mesh.indices, mesh.faceStarts, IDENTITY, tolerance, false);
      return world.add_body(1000, false, new Float64Array(offset))!;
    };
    const [a, b] = [add(plate, [0, 0, 0]), add(pin, [6 * r, 0, depth + 1])];
    world.set_fixed(a, true);
    const axis = (id: number) => new Float32Array([...world.origin(id), 0, 0, 1]);
    world.add_mate("coaxial", a, axis(a), false, b, axis(b), false);
    for (let i = 0; i < 1200 && !world.idle; i++) world.step();
    const height = world.state(b)[2]! + world.origin(b)[2]!;
    check(Math.abs(height) < 0.01, `a pin of ${2 * r} mm with a clearance of ${clearance} enters: ${height.toFixed(4)}`);
  }
}
process.exit(failed ? 1 : 0);
