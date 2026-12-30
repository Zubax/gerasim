// Checks how simple shapes made by the CAD kernel are recognized and how closely they fit.
// Usage: npm run shapes

import { readFileSync } from "node:fs";
import { OcctKernel, type ShapeHandle } from "occt-wasm";
import { type Cut, borders, featuresOf, outlineOf } from "../src/features.ts";
import { tessellate } from "../src/kernel.ts";
import { type Shape, formatMeasurement, measure, measureOne } from "../src/measure.ts";
import { fitSurface, type ItemMesh, type ModelInfo, type Vec3, weld } from "../src/model.ts";
import { slice } from "../src/section.ts";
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

/** The edges along one of the axes. */
const edgesAlong = (shape: ShapeHandle, axis: number) =>
  cad.getSubShapes(shape, "edge").filter((e) => {
    const { xmin, ymin, zmin, xmax, ymax, zmax } = cad.getBoundingBox(e);
    const size = [xmax - xmin, ymax - ymin, zmax - zmin];
    return size.every((x, k) => (k === axis ? x > 1 : x < 0.1));
  });
const roughly = (shape: ShapeHandle, tolerance: number) => {
  const { positions, indices, triangleCount, faceGroups } = cad.meshShape(shape, { linearDeflection: tolerance, angularDeflection: 0.5 });
  const starts = Array.from({ length: faceGroups!.length / 3 }, (_, g) => faceGroups![g * 3]! / 3);
  return { positions, indices, faceStarts: new Uint32Array([...starts, triangleCount]), tolerance };
};
// A pin enters a hole whose edge is on a curved surface.
const across = (r: number, length: number) =>
  cad.translate(cad.rotate(cad.makeCylinder(r, length), { point: { x: 0, y: 0, z: 0 }, direction: { x: 0, y: 1, z: 0 } }, Math.PI / 2), -length / 2, 0, 0);
const pierced = (shape: ShapeHandle, r: number) => cad.cut(shape, cad.translate(cad.makeCylinder(r, 200), 0, 0, -100));
const rounded = () => {
  const plate = cad.getSubShapes(pierced(cad.translate(cad.makeBox(40, 40, 12), -20, -20, -6), 5), "solid")[0]!;
  return cad.fillet(plate, cad.getSubShapes(plate, "edge").filter((e) => cad.curveType(e) === "circle"), 0.5);
};
const tube = (r: number) => pierced(cad.cut(across(10, 40), across(8, 50)), r);
for (const [name, shape, size, r, clearance, rough, fine] of [
  ["a shaft of 30 mm", pierced(across(15, 80), 10), 15, 10, 0.01, 0.08, 0.005],
  ["a shaft of 30 mm", pierced(across(15, 80), 14), 15, 14, 0.01, 0.05, 0.005],
  ["a shaft of 60 mm", pierced(across(30, 80), 5), 30, 5, 0.03, 0.1, 0.005],
  ["a shaft of 60 mm", pierced(across(30, 80), 5), 30, 5, 0.03, 0.02, 0.005],
  ["a ball of 20 mm", pierced(cad.makeSphere(10), 5), 10, 5, 0.005, 0.005, 0.005],
  ["a ball of 30 mm", pierced(cad.makeSphere(15), 9), 15, 9, 0.005, 0.005, 0.005],
  ["a tube of 20 mm", tube(2.5), 10, 2.5, 0.05, 0.005, 0.005],
  ["a tube of 20 mm", tube(5), 10, 5, 0.05, 0.005, 0.005],
  ["a plate with a rounded hole", rounded(), 6, 5, 0.02, 0.082, 0.005],
] as const) {
  const world = new World();
  const [a, b] = [roughly(shape, rough), roughly(cad.makeCylinder(r - clearance, 2 * size), fine)].map(({ positions, indices, faceStarts, tolerance }, i) => {
    world.add_part(positions, indices, faceStarts, IDENTITY, tolerance, false);
    return world.add_body(1000, false, new Float64Array([0, 0, i ? 101 + size : 100]))!;
  }) as [number, number];
  world.set_fixed(a, true);
  const axis = (id: number) => new Float32Array([world.origin(id)[0]!, world.origin(id)[1]!, 0, 0, 0, 1]);
  world.add_mate("coaxial", a, axis(a), false, b, axis(b), false);
  for (let i = 0; i < 400; i++) world.step();
  const bottom = world.state(b)[2]! + world.origin(b)[2]!;
  check(bottom < 1, `a pin of ${2 * r} mm falls through ${name}: ${bottom.toFixed(2)}`);
}

// A key enters a slot with rounded ends even if the slot is much rougher.
const obround = (length: number, r: number, h: number): ShapeHandle => {
  const middle: ShapeHandle = cad.translate(cad.makeBox(length, 2 * r, h), -length / 2, -r, 0);
  return [-1, 1].reduce<ShapeHandle>((all, s) => cad.fuse(all, cad.translate(cad.makeCylinder(r, h), (s * length) / 2, 0, 0)), middle);
};
const pocket = (w: number, l: number, r: number, h: number) => {
  const block = cad.makeBox(w, l, h);
  return cad.translate(cad.fillet(block, edgesAlong(block, 2), r), -w / 2, -l / 2, 0);
};
for (const [name, make] of [
  ["a slot with a radius of 5", (c: number, h: number) => obround(20, 5 - c, h)],
  ["a slot with a radius of 10", (c: number, h: number) => obround(20, 10 - c, h)],
  ["a slot with a radius of 30", (c: number, h: number) => obround(20, 30 - c, h)],
  ["a pocket with a radius of 5", (c: number, h: number) => pocket(70 - 2 * c, 50 - 2 * c, 5 - c, h)],
  ["a pocket with a radius of 10", (c: number, h: number) => pocket(70 - 2 * c, 50 - 2 * c, 10 - c, h)],
] as const) {
  const depths = ([[0.05, 0.05], [0.03, 0.005], [0.05, 0.005], [0.1, 0.01]] as const).map(([rough, fine]) => {
    const block = cad.translate(cad.makeBox(120, 80, 10), -60, -40, 0);
    const world = new World();
    const add = ({ positions, indices, faceStarts, tolerance }: ReturnType<typeof roughly>, z: number) => {
      world.add_part(positions, indices, faceStarts, IDENTITY, tolerance, false);
      return world.add_body(1000, false, new Float64Array([0, 0, z]))!;
    };
    world.set_fixed(add(roughly(cad.cut(block, cad.translate(make(0, 20), 0, 0, -5)), rough), 0), true);
    const key = add(roughly(make(0.01, 10), fine), 10.5);
    const start = world.state(key)[2]!;
    for (let i = 0; i < 600 && !world.idle; i++) world.step();
    return start - world.state(key)[2]!;
  });
  check(depths.every((d) => Math.abs(d - 10.5) < 0.01), `a key enters ${name}: ${depths.map((d) => d.toFixed(3))}`);
}

// Features that the measurements snap to.
const counts = (mesh: ItemMesh) => {
  const { edges, corners } = featuresOf(mesh);
  const of = (kind: string) => edges.filter((e) => e.kind === kind).length;
  return [corners.length, of("line"), of("arc"), of("curve")].join();
};
const cube = cad.makeBox(20, 20, 10);
const vertical = edgesAlong(cube, 2).slice(0, 1);
const hollow = cad.cut(cube, cad.translate(cad.makeCylinder(4, 20), 10, 10, -1));
for (const [name, shape, expected] of [
  ["a box", cube, "8,12,0,0"],
  ["a box with a fillet", cad.fillet(cube, vertical, 3), "10,13,2,0"],
  ["a box with a chamfer", cad.chamfer(cube, vertical, 3), "10,15,0,0"],
  ["a box with a hole", hollow, "8,12,2,0"],
  ["a cylinder", cad.makeCylinder(5, 10), "0,0,2,0"],
] as const) {
  const { mesh } = await load(shape);
  check(counts(mesh) === expected, `${name} has these corners, lines, arcs, and curves: ${counts(mesh)}`);
}
// A straight edge that is divided with small errors, as in some of the models of connectors.
const strip = (() => {
  const top = [0, 0.13, 0.27, 0.4].map((x, i): Vec3 => [x, i % 3 ? 0.36e-3 : 0, 0]);
  const positions = new Float32Array([...top.flat(), 0.4, -1, 0, 0, -1, 0]);
  return { positions, indices: new Uint32Array([5, 1, 0, 5, 2, 1, 5, 3, 2, 5, 4, 3]), faceStarts: new Uint32Array([0, 4]), faceIds: new Uint32Array(1) };
})() as unknown as ItemMesh;
check(counts(strip) === "4,4,0,0", `a divided edge is straight: ${counts(strip)}`);
const shallow = cad.common(cad.makeBox(530, 30, 10), cad.translate(cad.makeCylinder(500, 10), 0, 0, 0));
const wide = featuresOf((await load(shallow)).mesh).edges.filter((e) => e.kind === "arc").map((e) => 2 * e.radius);
check(wide.length === 2 && wide.every((d) => Math.abs(d - 1000) < 0.3), `a shallow arc has a diameter of ${wide}`);
const drilled = (await load(hollow)).mesh;
const [circle] = featuresOf(drilled).edges.filter((e) => e.kind === "arc");
const isExact = Math.abs(circle!.radius - 4) < 1e-3 && Math.hypot(circle!.center[0] - 10, circle!.center[1] - 10) < 1e-3;
check(isExact && Math.abs(circle!.length - 8 * Math.PI) < 1e-2, `the hole has a radius of ${circle!.radius.toFixed(4)}`);
const seams = borders(drilled).length / 2;
check(seams > 12, `the edges consist of ${seams} pieces`);

// Relations between the features.
const point = (...p: Vec3): Shape => ({ kind: "point", point: p });
const line = (from: Vec3, direction: Vec3): Shape => ({ kind: "line", point: from, direction });
const plane = (from: Vec3, direction: Vec3): Shape => ({ kind: "plane", point: from, direction, area: 1 });
const slope = Math.SQRT1_2;
for (const [name, a, b, distance, angle] of [
  ["points", point(0, 0, 0), point(3, 4, 0), 5, undefined],
  ["a point and a line", point(0, 5, 7), line([0, 0, 0], [0, 0, 1]), 5, undefined],
  ["a point and a plane", point(1, 2, 7), plane([0, 0, 3], [0, 0, -1]), 4, undefined],
  ["parallel lines", line([0, 0, 0], [0, 0, 1]), line([3, 0, 9], [0, 0, -1]), 3, undefined],
  ["skew lines", line([0, 0, 0], [1, 0, 0]), line([5, 5, 2], [0, 1, 0]), 2, 90],
  ["lines that meet", line([0, 0, 0], [1, 0, 0]), line([0, 0, 0], [slope, slope, 0]), undefined, 45],
  ["parallel planes", plane([0, 0, 0], [0, 0, 1]), plane([5, 5, 6], [0, 0, -1]), 6, undefined],
  ["planes at an angle", plane([0, 0, 0], [0, 0, 1]), plane([5, 5, 6], [0, slope, slope]), undefined, 45],
  ["a line along a plane", line([0, 0, 4], [1, 0, 0]), plane([5, 5, 0], [0, 0, 1]), 4, undefined],
  ["a line perpendicular to a plane", line([0, 0, 4], [0, 0, 1]), plane([5, 5, 0], [0, 0, 1]), undefined, 90],
  ["a line across a plane", line([0, 0, 4], [0, slope, slope]), plane([5, 5, 0], [0, 0, 1]), undefined, 45],
] as const) {
  const near = (x: number | undefined, y: number | undefined) => (x === undefined || y === undefined ? x === y : Math.abs(x - y) < 1e-6);
  for (const m of [measure(a, b), measure(b, a)]) {
    const degrees = m.angle === undefined ? undefined : (m.angle * 180) / Math.PI;
    const isFinite = [...(m.corner ?? []), ...(m.span ?? [])].flat().every(Number.isFinite);
    check(near(m.distance, distance) && near(degrees, angle) && isFinite, `${name}: ${formatMeasurement(m)}`);
  }
}
// Every edge is displayed, no matter how symmetric the shape is.
for (const z of [-5, 0]) {
  const { mesh } = await load(cad.translate(cad.makeBox(10, 10, 10), -5, -5, z));
  check(borders(mesh).length === 24, `a symmetric cube has ${borders(mesh).length / 2} edges`);
}
const edge = (from: Vec3, to: Vec3): Shape => ({ kind: "line", point: from, direction: [1, 0, 0], ends: [from, to] });
const [left, right, above] = [edge([0, 0, 0], [10, 0, 0]), edge([15, 0, 0], [25, 0, 0]), edge([13, 3, 0], [23, 3, 0])];
check(measure(left, right).distance === 5, "edges in the same line are as far from each other as their ends");
check(measure(left, point(12, 0, 0)).distance === 2, "so is a point next to an edge");
const aside = measure(left, above);
check(aside.distance === 3 && aside.notes.includes("nearest 4.243 mm"), `parallel edges: ${aside.distance}, ${aside.notes}`);
const arch: Vec3[] = Array.from({ length: 41 }, (_, i) => [10 * Math.cos((i * Math.PI) / 40), 6 * Math.sin((i * Math.PI) / 40), 0]);
const curve: Shape = { kind: "curve", point: arch[20]!, length: 26, points: arch };
for (const [name, other, expected] of [
  ["a wall", plane([11, 0, 0], [1, 0, 0]), 1],
  ["a point", point(0, 8, 0), 2],
  ["another curve", { ...curve, points: arch.map(([x, y]): Vec3 => [x, y, 3]) }, 3],
] as const) {
  const found = [measure(curve, other), measure(other, curve)].map((m) => m.distance!);
  check(found.every((d) => Math.abs(d - expected) < 1e-3), `an ellipse and ${name}: ${found}`);
}
// The nearest points are not near the vertices, and the order does not matter.
const track: Shape = { kind: "curve", point: [0, 0, 0], length: 40, points: [[-20, 0, 0], [20, 0, 0]] };
const rim = Array.from({ length: 33 }, (_, i): Vec3 => [10 * Math.cos((i * Math.PI) / 16), 0, 1 + 0.4 * Math.cos((i * Math.PI) / 16)]);
const tilted: Shape = { kind: "curve", point: rim[0]!, length: 40, points: rim };
const both = [measure(track, tilted), measure(tilted, track)].map((m) => m.distance!);
check(both.every((d) => Math.abs(d - 0.6) < 1e-6), `a tilted rim above a straight curve: ${both}`);
const helix = (phase: number): Shape => {
  const points = Array.from({ length: 605 }, (_, i): Vec3 => [3 * Math.cos(i / 10 + phase), 3 * Math.sin(i / 10 + phase), i / 100]);
  return { kind: "curve", point: points[0]!, length: 200, points };
};
const started = performance.now();
const apart = measure(helix(0), helix(Math.PI)).distance!;
const elapsed = performance.now() - started;
check(Math.abs(apart - 0.314) < 0.01 && elapsed < 500, `threads: ${apart.toFixed(3)} mm in ${elapsed.toFixed(0)} ms`);
const loop: Vec3[] = Array.from({ length: 65 }, (_, i) => [10 * Math.cos((i * Math.PI) / 32), 6 * Math.sin((i * Math.PI) / 32), 0]);
const near = loop[64]!.map((x, k) => x + 0.4 * (loop[63]![k]! - x) + (k === 2 ? 0.1 : 0)) as Vec3;
const closing = measure({ kind: "curve", point: loop[0]!, length: 51, points: loop }, point(...near)).distance!;
check(Math.abs(closing - 0.1) < 1e-6, `the last segment of a closed curve counts: ${closing}`);
check(measureOne({ kind: "circle", point: [0, 0, 0], direction: [0, 0, 1], radius: 2, length: 4 * Math.PI })!.distance === 4, "size of a circle");

// The same point may be slightly different in different faces.
const almost = (x: number) => ({ positions: new Float32Array([x, 0, 0, x + 1.5e-6, 0, 0, x + 1, 0, 0]) }) as ItemMesh;
const broken = Array.from({ length: 400 }, (_, i) => weld(almost(1 + i * 1.1e-6))).filter(([a, b, c]) => a !== b || b === c);
check(broken.length === 0, `close points are the same: ${broken.length} of 400 are not`);

// Areas of the surfaces that appear where solids are cut.
const area = ({ positions: p, indices }: ReturnType<typeof slice>) => {
  let sum = 0;
  for (let i = 0; i < indices.length; i += 3) {
    const [a, b, c] = [0, 1, 2].map((k) => p.slice(indices[i + k]! * 3, indices[i + k]! * 3 + 3)) as [number[], number[], number[]];
    const [u, v] = [b.map((x, k) => x - a[k]!), c.map((x, k) => x - a[k]!)] as [number[], number[]];
    sum += 0.5 * Math.hypot(u[1]! * v[2]! - u[2]! * v[1]!, u[2]! * v[0]! - u[0]! * v[2]!, u[0]! * v[1]! - u[1]! * v[0]!);
  }
  return sum;
};
const hollowed = cad.cut(cube, cad.translate(cad.makeBox(4, 4, 4), 8, 8, 3));
const cavity = cad.cut(cube, cad.translate(cad.makeTorus(6, 2), 10, 10, 5));
for (const [name, shape, normal, offset, expected] of [
  ["a drilled box across the hole", hollow, [0, 0, 1], -5, 400 - 16 * Math.PI],
  ["the same from the other side", hollow, [0, 0, -1], 5, 400 - 16 * Math.PI],
  ["a drilled box along the hole", hollow, [1, 0, 0], -10, 120],
  ["a drilled box at its face", hollow, [0, 0, -1], 10, 0],
  ["a drilled box next to its face", hollow, [0, 0, 1], -10.001, 0],
  ["an island in a cavity", cavity, [0, 0, 1], -5, 400 - 48 * Math.PI],
  ["a cut through vertices", hollowed, [slope, slope, 0], -20 * slope, 184 * Math.SQRT2],
  ["a sloped cut", cube, [slope, 0, slope], -10 * Math.SQRT2 + 5 * slope, 200 * Math.SQRT2],
  ["a sphere", cad.makeSphere(10), [0.6, 0, 0.8], 0, 100 * Math.PI],
  ["a torus along its plane", cad.makeTorus(10, 3), [0, 0, 1], 0, Math.PI * (169 - 49)],
] as const) {
  const { mesh } = await load(shape);
  const result = slice(mesh, [...normal], offset);
  const found = area(result);
  check(Math.abs(found - expected) <= 0.01 * expected + 1e-3, `${name}: ${found.toFixed(2)} mm², expected ${expected.toFixed(2)}`);
}
// Two tetrahedra that share a side, which belongs to four triangles.
const twins = [1, -1].map((x) => [[0, 0, -1], [0, 0, 1], [x, -0.5 * x, 0], [x, 0.5 * x, 0]]);
const faces = [[0, 2, 1], [0, 1, 3], [0, 3, 2], [1, 2, 3]];
const hinged = {
  positions: new Float32Array(twins.flat(2)),
  indices: new Uint32Array([0, 4].flatMap((first) => faces.flat().map((v) => first + v))),
} as ItemMesh;
for (const side of [1, -1]) {
  const found = area(slice(hinged, [0, 0, side], 1e-3));
  check(Math.abs(found - 1) < 0.01, `solids that share a side: ${found.toFixed(3)} mm², expected 1`);
}

// The edges that appear there. The planes are slightly deeper than asked, but the edges are where they are expected.
const DEPTH = 1e-3;
const at = (normal: Vec3, position: number): Cut => ({ normal, offset: -position - DEPTH });
const tilt = (degrees: number): Vec3 => [Math.sin((degrees * Math.PI) / 180), 0, Math.cos((degrees * Math.PI) / 180)];
const wedge = () => cad.cut(cad.makeBox(100, 20, 10), cad.rotate(cad.translate(cad.makeBox(200, 40, 20), 0, 0, 1), { point: { x: 0, y: 0, z: 1 }, direction: { x: 0, y: 1, z: 0 } }, -Math.atan(0.02)));
/** With fillets along the top. */
const softened = (block: ShapeHandle, radius: number) => {
  const top = cad.getSubShapes(block, "edge").filter((e) => cad.getBoundingBox(e).zmin > cad.getBoundingBox(block).zmax - 0.1);
  return cad.fillet(block, top, radius);
};
const pipe = cad.cut(cad.makeCylinder(5, 40), cad.makeCylinder(3, 40));
for (const [name, shape, cuts, expected] of [
  ["a box", cad.makeBox(20, 30, 40), [at([1, 0, 0], 10)], "line 30, line 30, line 40, line 40; 4 corners"],
  ["two cuts", cad.makeBox(20, 30, 40), [at([1, 0, 0], 10), at([0, 1, 0], 15)], "line 10, line 10, line 15, line 15, line 40, line 40, line 40; 6 corners"],
  ["the same planes", cad.makeBox(20, 30, 40), [at([1, 0, 0], 10), at([-1, 0, 0], -15)], "line 30, line 30, line 30, line 30, line 40, line 40, line 40, line 40; 8 corners"],
  ["a pipe", pipe, [at([0, 0, 1], 30)], "⌀6 18.85, ⌀10 31.416; 0 corners"],
  ["a pipe with two cuts", pipe, [at([0, 0, 1], 30), at([1, 0, 0], 0)], "⌀6 9.425, ⌀10 15.708, line 2, line 2, line 2, line 2, line 10, line 10, line 10, line 10; 8 corners"],
  ["a pipe aside from its axis", pipe, [at([1, 0, 0], 1)], "line 2.071, line 2.071, line 2.071, line 2.071, line 40, line 40, line 40, line 40; 8 corners"],
  ["a cone", cad.makeCone(10, 5, 20), [at([0, 0, 1], 8)], "⌀16 50.265; 0 corners"],
  ["a cone along its axis", cad.makeCone(10, 5, 20), [at([1, 0, 0], 0)], "line 10, line 20, line 20.616, line 20.616; 4 corners"],
  ["a pointed cone", cad.makeCone(5, 0, 20), [at([0, 0, 1], 10)], "⌀5 15.708; 0 corners"],
  ["a thin rod at a sharp angle", cad.translate(cad.makeCylinder(3, 40), 0, 0, -20), [at(tilt(80), 0)], "curve 71.862; 0 corners"],
  ["a countersink", cad.cut(cad.makeBox(30, 30, 10), cad.translate(cad.makeCone(3, 6, 3), 15, 15, 7)), [at([0, 0, 1], 7.6)], "⌀7.2 22.619, line 30, line 30, line 30, line 30; 4 corners"],
  ["the same, flush with its face", cad.cut(cad.makeBox(30, 30, 10), cad.translate(cad.makeCone(3, 6, 3), 15, 15, 7)), [at([0, 0, -1], -10)], "⌀12 37.699, line 30, line 30, line 30, line 30; 4 corners"],
  ["a fillet, flush with its face", softened(cad.makeBox(20, 20, 20), 2), [at([0, 0, -1], -20)], "line 16, line 16, line 16, line 16; 4 corners"],
  ["a rod aside from its axis", cad.makeCylinder(5, 20), [at([1, 0, 0], 3)], "line 8, line 8, line 20, line 20; 4 corners"],
  ["a disk at an angle", cad.translate(cad.makeCylinder(10, 3), 0, 0, -1.5), [at(tilt(60), 0)], "curve 3.465, curve 3.465, line 19.925, line 19.925; 4 corners"],
] as const) {
  const { mesh } = await load(shape);
  const { edges, corners } = outlineOf(mesh, [...cuts], DEPTH);
  // The seams of the round faces divide the circles.
  const own = Map.groupBy(edges, (e) => (e.kind === "arc" ? `⌀${Number((2 * e.radius).toFixed(3))}` : ""));
  const round = [...own].filter(([kind]) => kind).map(([kind, arcs]) => `${kind} ${Number(arcs.reduce((sum, e) => sum + e.length, 0).toFixed(3))}`);
  const rest = (own.get("") ?? []).map((e) => `${e.kind} ${Number(e.length.toFixed(3))}`);
  const found = `${[...round, ...rest].sort((a, b) => a.localeCompare(b, "en", { numeric: true })).join(", ")}; ${corners.length} corners`;
  check(found === expected, `the edges of a section, ${name}: ${found}`);
}
for (const side of [1, -1]) {
  const { mesh } = await load(wedge());
  const { edges } = outlineOf(mesh, [at([0, 0, side], side * 2)], DEPTH);
  // The top rises by 2 mm over 100 mm.
  const positions = edges.flatMap((e) => e.points.map((p) => p[0])).filter((x) => x > 1 && x < 99);
  check(positions.length === 4 && positions.every((x) => Math.abs(x - 50) < 2e-3), `the edge on a slope: ${positions.map((x) => x.toFixed(3))}`);
}
process.exit(failed ? 1 : 0);
