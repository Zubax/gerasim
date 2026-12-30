// Checks how the solids and their faces are recognized in the files that have nothing but triangles.
// Usage: npm run meshes

import { readFileSync } from "node:fs";
import { OcctKernel, type ShapeHandle } from "occt-wasm";
import { featuresOf, outlineOf } from "../src/features.ts";
import { type ItemMesh, type ModelInfo, type Surface, type Vec3, fitSurface } from "../src/model.ts";
import { MeshFile, World, initSync } from "../src/wasm/gerasim_wasm.js";
import { meshOf, polygon, prism, stl, zip } from "./triangles.ts";

initSync({ module: readFileSync("src/wasm/gerasim_wasm_bg.wasm") });
const cad = await OcctKernel.init();
let failed = false;
const check = (ok: boolean, what: string) => {
  console.log(`${ok ? "ok" : "FAILED"}: ${what}`);
  failed ||= !ok;
};

interface Loaded {
  info: ModelInfo;
  meshes: ItemMesh[];
  file: MeshFile;
  /** mm³ */
  volumes: number[];
}

function volumeOf({ positions: p, indices }: ItemMesh): number {
  let sum = 0;
  for (let i = 0; i < indices.length; i += 3) {
    const [a, b, c] = [0, 1, 2].map((k) => p.subarray(indices[i + k]! * 3, indices[i + k]! * 3 + 3)) as [Float32Array, Float32Array, Float32Array];
    sum += (a[0]! * (b[1]! * c[2]! - b[2]! * c[1]!) + a[1]! * (b[2]! * c[0]! - b[0]! * c[2]!) + a[2]! * (b[0]! * c[1]! - b[1]! * c[0]!)) / 6;
  }
  return sum;
}

function read(data: Uint8Array, isStl = true): Loaded {
  const file = new MeshFile(data, isStl);
  file.recognize();
  const info: ModelInfo = JSON.parse(file.info());
  const meshes = info.items.map(({ faces }, i): ItemMesh => {
    const { positions, normals, indices, faceStarts, irregular, deviation } = file.mesh(i);
    return { positions, normals, indices, faceStarts, irregular, deviation, faceIds: Uint32Array.from({ length: faces }, (_, k) => k) };
  });
  return { info, meshes, file, volumes: meshes.map(volumeOf) };
}

/** Kinds of the faces, and the radii of the cylinders. */
function describe(mesh: ItemMesh): string {
  const surfaces = [...mesh.faceIds].map((_, f) => fitSurface(mesh, f));
  const name = ({ kind, radius }: Surface) => (kind === "axis" ? (radius === undefined ? "cone" : `r${radius.toFixed(2)}`) : kind);
  const counts = new Map<string, number>();
  for (const s of surfaces) counts.set(name(s), (counts.get(name(s)) ?? 0) + 1);
  return [...counts].sort(([a], [b]) => a.localeCompare(b)).map(([k, n]) => `${n} ${k}`).join(", ");
}

const edges = (shape: ShapeHandle) => cad.getSubShapes(shape, "edge");
const cube = () => cad.makeBox(20, 20, 10);
const hole = (r: number) => cad.translate(cad.makeCylinder(r, 40), 10, 10, -5);
const turned = (shape: ShapeHandle, x: number, y: number, z: number, angle: number) =>
  cad.rotate(shape, { point: { x: 0, y: 0, z: 0 }, direction: { x, y, z } }, angle);
const rounded = (shape: ShapeHandle, round: (shape: ShapeHandle, edges: ShapeHandle[]) => ShapeHandle) =>
  round(shape, edges(shape).filter((e) => cad.curveType(e) === "circle"));
/** The tessellation is remembered by the kernel, so the shapes have to be made again every time. */
const shapes: Record<string, [string, () => ShapeHandle]> = {
  "a tapered shaft": ["1 cone, 2 plane, 1 r5.00", () => cad.fuse(cad.makeCylinder(5, 5), cad.translate(cad.makeCone(5, 4, 5), 0, 0, 5))],
  "a taper between cylinders": ["1 cone, 2 plane, 1 r4.00, 1 r5.00", () =>
    cad.fuse(cad.fuse(cad.makeCylinder(5, 5), cad.translate(cad.makeCone(5, 4, 5), 0, 0, 5)), cad.translate(cad.makeCylinder(4, 5), 0, 0, 10))],
  "a pointed shaft": ["1 cone, 1 plane, 1 r3.00", () => cad.fuse(cad.makeCylinder(3, 10), cad.translate(cad.makeCone(3, 0, 12), 0, 0, 10))],
  "a box": ["6 plane", cube],
  "a cylinder": ["2 plane, 1 r5.00", () => cad.makeCylinder(5, 10)],
  "a thin cylinder": ["2 plane, 1 r0.50", () => cad.makeCylinder(0.5, 30)],
  "a large cylinder": ["2 plane, 1 r200.00", () => cad.makeCylinder(200, 5)],
  "a cone": ["1 cone, 1 plane", () => cad.makeCone(5, 0, 8)],
  "a flat cone": ["1 cone, 1 plane", () => cad.makeCone(20, 0, 2)],
  "a sharp cone": ["1 cone, 2 plane", () => cad.makeCone(2, 0.5, 40)],
  "a truncated cone": ["1 cone, 2 plane", () => cad.makeCone(5, 3, 4)],
  "a cone tangent to a small face": ["1 cone, 2 plane", () => cad.makeCone(1.5, 0.25, 0.61)],
  "a drilled box": ["6 plane, 1 r4.00", () => cad.cut(cube(), hole(4))],
  "a countersunk hole": ["1 cone, 6 plane, 1 r3.00", () => cad.cut(cad.cut(cube(), hole(3)), cad.translate(cad.makeCone(3, 6, 3), 10, 10, 7.001))],
  "a box with a fillet": ["6 plane, 1 r3.00", () => { const c = cube(); return cad.fillet(c, edges(c).slice(0, 1), 3); }],
  "holes that cross": ["6 plane, 2 r2.00, 1 r3.00", () => cad.cut(cad.cut(cube(), hole(3)), cad.translate(turned(cad.makeCylinder(2, 60), 1, 0, 0, Math.PI / 2), 10, 40, 5))],
  "a sphere": ["1 other", () => cad.makeSphere(10)],
  "a torus": ["1 other", () => cad.makeTorus(10, 3)],
  "a rounded box": ["8 other, 6 plane, 12 r2.00", () => { const c = cube(); return cad.fillet(c, edges(c), 2); }],
  "a thin rounded box": ["8 other, 6 plane, 12 r1.00", () => { const c = cad.makeBox(20, 15, 5); return cad.fillet(c, edges(c), 1); }],
  "a rounded cylinder": ["2 other, 2 plane, 1 r8.00", () => rounded(cad.makeCylinder(8, 20), (c, e) => cad.fillet(c, e, 2))],
  "a chamfered cylinder": ["2 cone, 2 plane, 1 r8.00", () => rounded(cad.makeCylinder(8, 20), (c, e) => cad.chamfer(c, e, 2))],
};
for (const [name, [expected, make]] of Object.entries(shapes)) {
  const variants = [0.01, 0.05, 0.3].flatMap((deflection) => {
    const moved = cad.translate(turned(make(), 0.3, 0.5, 0.7, 1.1), 300, -200, 100);
    return [
      cad.exportStl(make(), deflection),
      new TextEncoder().encode(cad.exportStl(make(), deflection, true)),
      cad.exportStl(moved, deflection),
    ];
  });
  const found = variants.map((data) => read(data).meshes.map(describe).join(" and "));
  const wrong = found.filter((f) => f !== expected);
  check(wrong.length === 0, `${name}: ${wrong[0] ?? expected}`);
}

// The mesh of a narrow fillet is ragged, so it may be divided, but there must be no wrong faces in it.
for (const deflection of [0.01, 0.05, 0.2]) {
  const slightly = rounded(cad.makeCylinder(10, 10), (c, e) => cad.fillet(c, e, 0.2));
  const found = describe(read(cad.exportStl(slightly, deflection)).meshes[0]!);
  check(/^\d other, 2 plane, 1 r10.00$/.test(found), `a slightly rounded cylinder: ${found}`);
}

// They fit as well as the ones that come from the CAD kernel.
const IDENTITY = new Float64Array([1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]);
for (const r of [0.5, 3, 10, 30]) {
  const depth = 2 * r + 2;
  for (const [deflection, clearance] of [[0.01, 0], [0.01, 0.02], [0.1, 0], [0.1, 0.02]] as const) {
    const block = cad.translate(cad.makeBox(4 * r, 4 * r, depth), -2 * r, -2 * r, 0);
    const plate = cad.cut(block, cad.translate(cad.makeCylinder(r, depth + 2), 0, 0, -1));
    const pin = cad.fuse(cad.makeCylinder(r - clearance, depth), cad.translate(cad.makeCylinder(1.5 * r, depth / 4), 0, 0, depth));
    const world = new World();
    const add = (shape: ShapeHandle, offset: number[]) => {
      const { meshes } = read(cad.exportStl(shape, deflection));
      const { positions, indices, faceStarts, deviation } = meshes[0]!;
      world.add_part(positions, indices, faceStarts, IDENTITY, deviation!, false);
      return world.add_body(1000, false, new Float64Array(offset))!;
    };
    const [a, b] = [add(plate, [0, 0, 0]), add(pin, [6 * r, 0, depth + 1])];
    world.set_fixed(a, true);
    const axis = (id: number) => new Float32Array([...world.origin(id), 0, 0, 1]);
    world.add_mate("coaxial", a, axis(a), false, b, axis(b), false);
    for (let i = 0; i < 1200 && !world.idle; i++) world.step();
    const height = world.state(b)[2]! + world.origin(b)[2]!;
    check(Math.abs(height) < 0.01, `a pin of ${2 * r} mm with a clearance of ${clearance} enters, deflection ${deflection}: ${height.toFixed(4)}`);
  }
}

const square: [number, number][] = [[0, 0], [10, 0], [10, 10], [0, 10]];
const box = prism(square, 10);
const inverted = (triangles: Vec3[][]) => triangles.map(([a, b, c]) => [a!, c!, b!]);
/** A cylinder cut by a program that does not know that it is one: some of the vertices are in the middle of its facets. */
const clipped = polygon(24, 5).flatMap((p, i, all) => {
  const [q, limit] = [all[(i + 1) % all.length]!, 2.2];
  const middle = p[0] < limit !== q[0] < limit ? [[limit, p[1] + ((q[1] - p[1]) * (limit - p[0])) / (q[0] - p[0])] as [number, number]] : [];
  return [...(p[0] < limit ? [p] : []), ...middle];
});
const hollow = [...box, ...inverted(prism(square.map(([x, y]) => [x / 2 + 2, y / 2 + 2]), 5, [0, 0, 2]))];
const circle = polygon(48, 5);
const cone = (n: number) =>
  polygon(n, 5).flatMap(([x, y], i, all): Vec3[][] => {
    const [u, v] = all[(i + 1) % n]!;
    return [[[x, y, 0], [u, v, 0], [0, 0, 10]], [[0, 0, 0], [u, v, 0], [x, y, 0]]];
  });
const tube = [...prism(circle, 50), ...inverted(prism(circle.map(([x, y]) => [0.8 * x, 0.8 * y]), 50))].filter((t) => t.some((p) => p[2] !== t[0]![2]));
const annulus = circle.flatMap(([x, y], i): Vec3[][] => {
  const [u, v] = circle[(i + 1) % circle.length]!;
  return [[[x, y, 0], [0.8 * u, 0.8 * v, 0], [u, v, 0]], [[x, y, 0], [0.8 * x, 0.8 * y, 0], [0.8 * u, 0.8 * v, 0]]];
});
const raised = inverted(annulus).map((t) => t.map(([x, y]): Vec3 => [x!, y!, 50]));
const stray: Vec3[] = [[20, 0, 0], [20.5, 0, 0], [20, 0.5, 0]];
const corner: [number, number][] = [[0, 0], [10, 0], [10, 5], [5, 5], [5, 10], [0, 10]];
const summary = ({ info, meshes, volumes }: Loaded) =>
  meshes.map((mesh, i) => `${info.items[i]!.solid ? "solid" : "surface"} ${describe(mesh)}, ${volumes[i]!.toFixed(0)} mm³`).join(" and ");
for (const [name, triangles, expected] of [
  ["a box", box, "solid 6 plane, 1000 mm³"],
  ["a box without a triangle", box.slice(1), "solid 6 plane, 1000 mm³"],
  ["a box that is inside out", inverted(box), "solid 6 plane, 1000 mm³"],
  ["a box with triangles in different directions", box.map((t, i) => (i % 3 ? t : inverted([t])[0]!)), "solid 6 plane, 1000 mm³"],
  ["a box without a side", box.filter((t) => t.some((p) => p[2] === 0)), "surface"],
  ["a box with a cavity", hollow, "solid 12 plane, 875 mm³"],
  ["the same if one of the triangles is inside out", [inverted([hollow[0]!])[0]!, ...hollow.slice(1)], "solid 12 plane, 875 mm³"],
  ["the same if everything is inside out", inverted(hollow), "solid 12 plane, 875 mm³"],
  ["a tube", [...tube, ...annulus, ...raised], "solid 2 plane, 1 r4.00, 1 r5.00, 1410 mm³"],
  ["a tube without an end", [...tube, ...annulus], "surface"],
  ["a tube with a slot", tube.slice(0, 2 * 46), "surface"],
  ["a concave hole", prism(corner, 40).filter((t) => t.some((p) => p[2] !== 40)), "solid 8 plane, 3000 mm³"],
  ["a pointed cone", cone(48), "solid 1 cone, 1 plane, 261 mm³"],
  ["a smooth cone", cone(300), "solid 1 cone, 1 plane, 262 mm³"],
  ["a box that is there twice", [...box, ...box], "solid 6 plane, 1000 mm³"],
  ["a box with a stray triangle", [...box, stray], "solid 6 plane, 1000 mm³"],
  ["an ellipse", prism(polygon(120, 5).map(([x, y]) => [1.5 * x, y]), 10), "solid 1 other, 2 plane, 1178 mm³"],
  ["a box in the cavity of another one", [...box, ...inverted(prism(square.map(([x, y]) => [x / 2 + 2, y / 2 + 2]), 5, [0, 0, 2])), ...prism(square.map(([x, y]) => [x / 5 + 3, y / 5 + 3]), 2, [0, 0, 3])], "solid 12 plane, 875 mm³ and solid 6 plane, 8 mm³"],
  ["boxes with a common side", [...box, ...prism(square, 5, [0, 0, 10])], "solid 6 plane, 1000 mm³ and solid 6 plane, 500 mm³"],
  ["boxes with a common edge", [...box, ...prism(square, 10, [10, 10, 0])], "solid 6 plane, 1000 mm³ and solid 6 plane, 1000 mm³"],
  ["a hexagon", prism(polygon(6, 5), 10), "solid 8 plane, 650 mm³"],
  ["a decagon", prism(polygon(10, 5), 10), "solid 12 plane, 735 mm³"],
  ["a polygon with 12 sides", prism(polygon(12, 5), 10), "solid 2 plane, 1 r5.00, 750 mm³"],
  ["a cylinder that is cut across its facets", prism(clipped, 10), "solid 3 plane, 1 r5.00, 600 mm³"],
  ["a shallow ridge", prism([[0, 0], [20, 0], [20, 5], [14, 7], [6, 7], [0, 5]], 10), "solid 8 plane, 1280 mm³"],
] as const) {
  const found = summary(read(stl(triangles.map((t) => [...t]), "solid")));
  check(expected === "surface" ? found.startsWith("surface") : found === expected, `${name}: ${found}`);
}
// The numbers may be rounded.
const [sin, cos] = [Math.sin(0.7), Math.cos(0.7)];
const tilted = prism(clipped.map(([x, y]) => [8 * x, 8 * y]), 3).map((t) => t.map(([x, y, z]): Vec3 => [x! * cos - z! * sin, y! * cos - (x! * sin + z! * cos) * sin, y! * sin + (x! * sin + z! * cos) * cos]));
for (const digits of [3, 4, 5]) {
  const lines = tilted.map((t) => `facet normal 0 0 0\nouter loop\n${t.map((p) => `vertex ${p.map((x) => x.toFixed(digits)).join(" ")}\n`).join("")}endloop\nendfacet\n`);
  const found = describe(read(new TextEncoder().encode(`\uFEFFsolid\n${lines.join("")}endsolid\n`)).meshes[0]!);
  check(found === "3 plane, 1 r40.00", `a tilted cylinder with ${digits} decimals: ${found}`);
}

const facet = (t: Vec3[]) => `facet normal 0 0 0\nouter loop\n${t.map((p) => `vertex ${p.join(" ")}\n`).join("")}endloop\nendfacet\n`;
for (const [name, outline, height, scale, expected] of [
  ["inches", [[0, 0], [12, 0], [12, 0.125], [0.125, 0.125], [0.125, 12], [0, 12]], 4, 25.4, 195619],
  ["meters", [[0, 0], [0.1, 0], [0.1, 0.002], [0, 0.002]], 0.05, 1000, 10000],
  ["meters far away", [[1, 0], [1.125, 0], [1.125, 0.05], [1, 0.05]], 0.0005, 1000, 3125],
] as [string, [number, number][], number, number, number][]) {
  const { file } = read(new TextEncoder().encode(`solid\n${prism(outline, height).map(facet).join("")}endsolid\n`));
  file.rescale(scale);
  file.recognize();
  const [volume] = [volumeOf(file.mesh(0) as unknown as ItemMesh)];
  check(Math.abs(volume / expected - 1) < 1e-3, `numbers without extra zeros, in ${name}: ${volume.toFixed(0)} mm³`);
}

const shim = prism([[1000, 0], [1100.5, 0], [1100.5, 20], [1000, 20]], 0.1);
const far = read(new TextEncoder().encode(`solid\n${shim.map(facet).join("")}endsolid\n`));
check(Math.abs(far.volumes[0]! - 201) < 0.1, `a shim far from the origin: ${far.volumes[0]} mm³`);

// A thin wall does not disappear when its concave side is moved, so what lies on a part of it remains there.
for (const [r, deflection] of [[60, 0.4], [40, 0.5]] as const) {
  const pipe = cad.cut(cad.makeCylinder(r, 20), cad.translate(cad.makeCylinder(r - 0.4, 30), 0, 0, -5));
  const world = new World();
  const add = (data: Uint8Array, z: number) => {
    const { meshes } = read(data);
    const { positions, indices, faceStarts, deviation } = meshes[0]!;
    world.add_part(positions, indices, faceStarts, IDENTITY, deviation!, false);
    return world.add_body(1000, false, new Float64Array([0, 0, z]))!;
  };
  const wall = add(cad.exportStl(pipe, deflection), 0);
  world.set_fixed(wall, true);
  const heights = Array.from({ length: 12 }, (_, i) => {
    const angle = (i * Math.PI) / 41;
    const across = ([x, y]: [number, number]): [number, number] => [x * Math.cos(angle) - y * Math.sin(angle), x * Math.sin(angle) + y * Math.cos(angle)];
    const strip = add(stl(prism([[-r - 2, -0.2], [r + 2, -0.2], [r + 2, 0.2], [-r - 2, 0.2]].map((p) => across(p as [number, number])), 1)), 20.2);
    for (let k = 0; k < 100 && !world.idle; k++) world.step();
    const height = world.state(strip)[2]! + world.origin(strip)[2]!;
    world.remove_body(strip);
    return height;
  });
  check(heights.every((h) => h > 19.9), `a strip rests on a thin wall with a radius of ${r}: ${heights.map((h) => h.toFixed(2))}`);
  if (r < 60) continue; // This one is too rough.
  const plug = add(cad.exportStl(cad.makeCylinder(r - 0.42, 20), 0.05), 25);
  const upright = (id: number) => new Float32Array([...world.origin(id), 0, 0, 1]);
  world.add_mate("coaxial", wall, upright(wall), false, plug, upright(plug), false);
  for (let i = 0; i < 1200 && !world.idle; i++) world.step();
  const depth = world.state(plug)[2]! + world.origin(plug)[2]!;
  check(depth < 0.01, `but a pin of almost the same size enters: ${depth.toFixed(3)}`);
}

/** A bar along X whose ridge is divided on one side only, so there is a triangle without an area. The other one is turned over. */
function bar(isUpper: boolean): Vec3[][] {
  const [a, b, c, d]: Vec3[] = [[-20, -5, 0], [20, -5, 0], [20, 5, 0], [-20, 5, 0]] as [Vec3, Vec3, Vec3, Vec3];
  const ridge = [-20, -7, 6, 20].map((x): Vec3 => [x, 0, 5]);
  const [first, last] = [ridge[0]!, ridge.at(-1)!];
  const out = [[a!, d!, c!], [a!, c!, b!], [a!, b!, last], [a!, last, first], [c!, d!, first], [a!, first, d!], [b!, c!, last]];
  for (let i = 1; i < ridge.length; i++) out.push([c!, ridge[i - 1]!, ridge[i]!]);
  return isUpper ? out.map((t) => t.map(([x, y, z]): Vec3 => [y, x, -z])) : out;
}
const bars = new World();
const [lower, upper] = [false, true].map((isUpper) => {
  const { meshes, info } = read(stl(bar(isUpper)));
  const { positions, indices, faceStarts, deviation } = meshes[0]!;
  bars.add_part(positions, indices, faceStarts, IDENTITY, deviation!, !info.items[0]!.solid);
  return bars.add_body(1000, false, new Float64Array([0, 0, isUpper ? 10.3 : 0]))!;
}) as [number, number];
bars.set_fixed(lower, true);
const upright = (id: number) => new Float32Array([0, 0, bars.origin(id)[2]!, 0, 0, 1]);
bars.add_mate("coaxial", lower, upright(lower), false, upper, upright(upper), false);
for (let i = 0; i < 1200 && !bars.idle; i++) bars.step();
const crossing = bars.state(upper)[2]! + bars.origin(upper)[2]!;
check(Math.abs(crossing - 10) < 0.01, `a ridge rests on another one: ${crossing.toFixed(3)}`);

// A repeated triangle is not a reason to make a hole.
const fold: Vec3[] = [[0, 0, 0], [10, 0, 0], [5, 0, 5]];
const pleated = read(stl([...box, fold, inverted([fold])[0]!, fold, inverted([fold])[0]!]));
check(pleated.info.items[0]!.solid && Math.abs(pleated.volumes[0]! - 1000) < 1, `a box with pleats: ${summary(pleated)}`);
const damaged = read(stl([...prism(circle, 10).slice(1), prism(circle, 10)[1]!]));
check(damaged.info.items[0]!.solid && Math.abs(damaged.volumes[0]! - 783) < 1, `a triangle is repeated instead of another one: ${summary(damaged)}`);
const bottom = box.filter((t) => t.every((p) => p[2] === 0));
const twice = read(stl([...box, ...box, ...prism(square, 5, [50, 0, 0])]));
check(summary(twice) === "solid 6 plane, 1000 mm³ and solid 6 plane, 500 mm³", `one of two solids is there twice: ${summary(twice)}`);
const lined = read(stl([...box, ...bottom]));
check(summary(lined) === "solid 6 plane, 1000 mm³", `a side is there twice: ${summary(lined)}`);
// Something that is flat remains so even if it is divided into many pieces.
const bevel = (shape: ShapeHandle, sign: number) =>
  cad.cut(shape, cad.translate(turned(cad.translate(cad.makeBox(80, 40, 10), -10, sign > 0 ? 0 : -40, 0), 1, 0, 0, (-sign * Math.PI) / 6), 0, sign > 0 ? 14 : 6, 5));
let comb = bevel(bevel(cad.makeBox(60, 20, 5), 1), -1);
for (let i = 0; i < 6; i++) comb = cad.cut(comb, cad.translate(cad.makeBox(2, 40, 3), 6 + 9 * i, -10, 3));
const divided = describe(read(cad.exportStl(comb, 0.05)).meshes[0]!);
check(/^\d+ plane$/.test(divided), `a bar with bevels and slots: ${divided}`);

const { edges: lines, corners } = featuresOf(read(cad.exportStl(cad.cut(cube(), hole(4)), 0.1)).meshes[0]!);
const kinds = ["line", "arc", "curve"].map((kind) => lines.filter((e) => e.kind === kind).length);
check(corners.length === 8 && kinds.join() === "12,2,0", `a drilled box has ${corners.length} corners, and ${kinds} edges`);

// The vertices of a pointed cone are all at its base except for the apex.
const [halfway] = outlineOf(read(cad.exportStl(cad.makeCone(5, 0, 20), 0.03)).meshes[0]!, [{ normal: [0, 0, 1], offset: -10 }], 0).edges;
check(halfway?.kind === "arc" && Math.abs(halfway.radius - 2.5) < 1e-3, `a section of a pointed cone: ${halfway?.kind}, ⌀${2 * (halfway?.radius ?? 0)}`);

const oval = (rx: number, ry: number, n: number) => polygon(n, 1).map(([x, y]): [number, number] => [x * rx, y * ry]);
{
  const world = new World();
  // The hole is a quarter of a ring repeated four times.
  const outer = oval(20, 20, 40);
  const inner = oval(5, 3.5, 40);
  const ring = outer.flatMap((p, i): Vec3[][] => {
    const k = (i + 1) % outer.length;
    const [q, r, s] = [outer[k]!, inner[k]!, inner[i]!];
    const at = ([x, y]: [number, number], z: number): Vec3 => [x, y, z];
    const flat = (z: number) => [[at(p, z), at(q, z), at(r, z)], [at(p, z), at(r, z), at(s, z)]];
    const wall = ([a, b]: [[number, number], [number, number]]) => [[at(a, 0), at(b, 0), at(b, 10)], [at(a, 0), at(b, 10), at(a, 10)]];
    return [...inverted(flat(0)), ...flat(10), ...wall([p, q]), ...wall([r, s])];
  });
  const add = (triangles: Vec3[][], z: number) => {
    const { meshes } = read(stl(triangles));
    const { positions, indices, faceStarts, deviation } = meshes[0]!;
    world.add_part(positions, indices, faceStarts, IDENTITY, deviation!, false);
    return world.add_body(1000, false, new Float64Array([0, 0, z]))!;
  };
  const [a, b] = [add(ring, 0), add(prism(oval(4.99, 3.49, 100), 20), 10.5)];
  world.set_fixed(a, true);
  for (let i = 0; i < 1200 && !world.idle; i++) world.step();
  const height = world.state(b)[2]! + world.origin(b)[2]!;
  check(height < 0.01, `an oval pin enters an oval hole: ${height.toFixed(3)}`);
}

/** Which side of the box the triangle is on. */
const sideOf = (t: Vec3[]) => [0, 1, 2].flatMap((k) => [0, 10].map((x) => t.every((p) => p[k] === x))).indexOf(true);
const text = (...names: string[]) =>
  names.map((name, i) => `solid ${name}\n${prism(square, 10, [20 * i, 0, 0]).map((t) => `facet normal 0 0 0\nouter loop\n${t.map((p) => `vertex ${p.join(" ")}\n`).join("")}endloop\nendfacet\n`).join("")}endsolid ${name}\n`).join("");
const encode = (s: string) => new TextEncoder().encode(s);
const named = read(encode(text("left one", "right")));
check(named.info.nodes.map((n) => n.name).join() === "left one,right", `the solids have names: ${named.info.nodes.map((n) => n.name)}`);
check(!named.file.is_truncated(), "a complete file");
const unnamed = read(encode(text("", ""))).info.nodes.map((n) => n.name);
check(unnamed.join() === "Solid 1,Solid 2", `or numbers: ${unnamed}`);
check(read(encode(text("a").slice(0, 900))).file.is_truncated(), "the end of a text file is missing");
check(read(stl(box).slice(0, 400)).file.is_truncated(), "the end of a binary file is missing");
const tiny = read(stl(box.map((t) => t.map((p) => p.map((x) => x / 1000) as Vec3))));
check(tiny.file.suggested_scale() === 1000 && Math.abs(tiny.volumes[0]! - 1000) < 0.1, `the unit is a meter: ${tiny.volumes[0]}`);
tiny.file.rescale(25.4);
check(Math.abs(JSON.parse(tiny.file.info()).hi[0] - 0.254) < 1e-6, "the unit can be changed");
const patches = Array.from({ length: 6 }, (_, i) => `solid side${i}\n${box.filter((t) => sideOf(t) === i).map(facet).join("")}endsolid\n`);
const whole = read(encode(patches.join("")));
check(summary(whole) === "solid 6 plane, 1000 mm³", `a box whose sides are separate: ${summary(whole)}`);
const sections = [[...tube].filter((_, i) => i < 96), [...tube].filter((_, i) => i >= 96), annulus, raised].map((t, i) => `solid part${i}\n${t.map(facet).join("")}endsolid\n`);
const bore = read(encode(sections.join("")));
check(summary(bore) === "solid 2 plane, 1 r4.00, 1 r5.00, 1410 mm³", `a tube whose sides are separate: ${summary(bore)}`);
const joined = read(encode([...patches, `solid sheet\n${facet([[50, 0, 0], [51, 0, 0], [50, 1, 0]])}endsolid\n`].join("")));
check(joined.meshes.length === 7, `nothing is lost if there is a separate sheet: ${joined.meshes.length} parts`);
const cup = prism(polygon(12, 1.5), 3).filter((t) => t.some((p) => p[2] === 0));
const boxes = Array.from({ length: 9 }, (_, i) => `solid box${i}\n${prism(square, 10, [20 * i, 0, 0]).map(facet).join("")}endsolid\n`);
const mixed = read(encode([...boxes, `solid cup\n${cup.map(facet).join("")}endsolid\n`].join(""))).info;
check(mixed.nodes.length === 10 && mixed.nodes.at(-1)!.name === "cup" && !mixed.items.at(-1)!.solid, `an open solid among the others: ${mixed.nodes.map((n) => n.name)}`);
const errorOf = (data: Uint8Array, isStl = true) => {
  try {
    return read(data, isStl) && "";
  } catch (e) {
    return (e as Error).message;
  }
};
for (const [data, isStl, expected] of [
  [encode("something"), true, "not an STL file"],
  [encode("something ".repeat(100)), true, "not an STL file"],
  [new Uint8Array(84), true, "there are no triangles in the file"],
  [encode("something"), false, "not a 3MF file"],
] as const) {
  check(errorOf(data, isStl) === expected, `an error: ${errorOf(data, isStl)}`);
}

const model = (resources: string, build: string, unit = "millimeter") =>
  `<?xml version="1.0"?><!-- A comment. --><model unit="${unit}" xmlns:m="m" xmlns:p="p"><resources>${resources}</resources><build>${build}</build></model>`;
const [slab, rod] = [prism([[0, 0], [4, 0], [4, 2], [0, 2]], 1), prism(polygon(36, 1), 10)];
const main = model(
  `<basematerials id="1"><base name="red" displaycolor="#FF0000"/><base name="green" displaycolor="#00FF0080"/></basematerials>
   <m:colorgroup id="2"><m:color color="#0000FF"/></m:colorgroup>
   <object id="3" name="Slab &amp; co" pid="1" pindex="0">${meshOf(slab, (i) => (i < 2 ? ' pid="1" p1="1"' : i < 4 ? ' pid="2" p1="0"' : ""))}</object>
   <object id="5" name="Pair"><components>
     <component objectid="3"/>
     <component p:path="/3D/other.model" objectid="3" transform="0 1 0 -1 0 0 0 0 1 10 20 30"/>
   </components></object>
   <object id="6" type="support">${meshOf(box)}</object>`,
  `<item objectid="5" transform="1 0 0 0 1 0 0 0 1 100 0 0"/>
   <item objectid="3" transform="-1 0 0 0 1 0 0 0 1 0 0 0"/>
   <item p:path="/3D/other.model" objectid="3" transform="2 0 0 0 1 0 0 0 1 0 0 0"/>
   <item objectid="6"/>`,
  "centimeter",
);
const relation = (target: string) =>
  `<Relationships><Relationship Target="${target}" Id="a" Type="http://schemas.microsoft.com/3dmanufacturing/2013/01/3dmodel"/></Relationships>`;
const other = model(`<object id="3" name="Rod">${meshOf(rod)}</object>`, "");
const assembly = read(zip({ "_rels/.rels": relation("/3D/Main.model"), "3D/main.model": main, "3D/Other.model": other }), false);
const { nodes, items, lo, hi } = assembly.info;
const tree = nodes.map(({ name, parent, items: i }) => `${name} < ${parent === null ? "" : nodes[parent]!.name}: ${i}`).join("; ");
check(tree === "Pair < : ; Slab & co < Pair: 0; Rod < Pair: 1; Slab & co < : 2; Rod < : 3", `the structure: ${tree}`);
check(assembly.meshes.map(describe).join(" and ") === "6 plane and 2 plane, 1 r1.00 and 6 plane and 1 other, 2 plane", `the faces: ${assembly.meshes.map(describe).join(" and ")}`);
const volumes = assembly.volumes.map((v) => v.toFixed(0)).join();
check(volumes === "8000,31,8000,63", `the volumes: ${volumes}`);
// The rod is 10 mm long because the other file has its own unit; it is turned about its axis and lifted.
const bounds = [...lo, ...hi].map((x) => x.toFixed(1)).join();
check(bounds === "-40.0,-1.0,0.0,1101.0,201.0,310.0", `the bounding box: ${bounds}`);
const colors = items[0]!.faceColors.map(([, c]) => c.map((x) => Math.round(x * 255)).join(" "));
check(colors.sort().join() === "0 0 255 255,0 255 0 128,255 0 0 255,255 0 0 255,255 0 0 255,255 0 0 255", `the colors: ${colors}`);
check(assembly.file.suggested_scale() === undefined && assembly.file.num_negative() === 0, "the units are known");

// What the slicers add.
const parts = model(
  `<object id="1">${meshOf(box)}</object><object id="2">${meshOf(rod)}</object><object id="7">${meshOf([...box, ...prism(square, 10, [20, 0, 0]), ...prism(square, 10, [40, 0, 0])])}</object>
   <object id="4"><components><component objectid="1"/><component objectid="2"/><component objectid="2"/></components></object>`,
  `<item objectid="4"/><item objectid="7"/>`,
);
const note = (id: string, name: string, type: string) => `<part id="${id}" subtype="${type}"><metadata key="name" value="${name}"/><metadata key="matrix" value="1 0 0 5"/></part>`;
const bambu = `<config><object id="4"><metadata key="name" value="Case"/>${note("1", "Shell", "normal_part")}${note("2", "Hole", "negative_part")}</object><plate><metadata key="name" value="Plate"/></plate></config>`;
const volume = (i: number, name: string, type: string) =>
  `<volume firstid="${12 * i}" lastid="${12 * i + 11}"><metadata type="volume" key="name" value="${name}"/><metadata type="volume" key="volume_type" value="${type}"/></volume>`;
const prusa = `<config><object id="7"><metadata type="object" key="name" value="Row"/>${volume(0, "First", "ModelPart")}${volume(1, "Second", "ParameterModifier")}${volume(2, "Third", "ModelPart")}</object></config>`;
const old = prusa.replace('"volume_type" value="ParameterModifier"', '"modifier" value="1"').replaceAll('<metadata type="volume" key="volume_type" value="ModelPart"/>', "");
const legacy = read(zip({ "3D/3dmodel.model": parts, "Metadata/Slic3r_PE_model.config": old }), false).info.nodes.map((n) => n.name);
check(legacy.includes("First") && legacy.includes("Third") && !legacy.includes("Second"), `the parts in an old file: ${legacy}`);
const sliced = read(zip({ "3D/3dmodel.model": parts, "Metadata/model_settings.config": bambu, "Metadata/Slic3r_PE_model.config": prusa }), false);
const names = sliced.info.nodes.map(({ name, items }) => `${name}: ${items}`).join("; ");
check(names === "Case: ; Shell: 0; Row: ; First: 1; Third: 2", `the parts: ${names}`);
check(sliced.file.num_negative() === 2, `${sliced.file.num_negative()} negative volumes`);

const palette = box.map(() => '<m:color color="#336699"/>').join("");
const painted = model(`<m:colorgroup id="9">${palette}</m:colorgroup><object id="1">${meshOf(box, (i) => ` pid="9" p1="${i}"`)}</object>`, '<item objectid="1"/>');
const sides = read(zip({ "3D/3dmodel.model": painted }), false).info.items[0]!.faces;
check(sides === 6, `the same color of every triangle does not divide the faces: ${sides}`);
const project = JSON.stringify({ objects: [{ id: 4, volumes: [{ id: 1, type: "ModelPart" }, { id: 2, type: "NegativeVolume" }] }], project: {} });
const latest = read(zip({ "3D/3dmodel.model": parts, "Metadata/PrusaSlicer3_project.json": project }), false);
check(latest.file.num_negative() === 2 && latest.info.items.length === 4, `the newest format: ${latest.info.items.length} solids`);
const diagonal = `${Math.SQRT1_2} ${Math.SQRT1_2} 0 ${-Math.SQRT1_2} ${Math.SQRT1_2} 0 0 0 1 0 0 0`;
const round = read(zip({ "3D/3dmodel.model": model(`<object id="1">${meshOf(rod)}</object>`, `<item objectid="1" transform="${diagonal}"/>`) }), false).info;
check(Math.abs(round.hi[0] - round.lo[0] - 2) < 0.01, `the size of a rod that is turned about its axis: ${round.hi[0] - round.lo[0]}`);
// Several parts may have the same shape.
const twins = read(
  zip({
    "3D/3dmodel.model": model(
      `<object id="1">${meshOf(rod)}</object><object id="2"><components><component objectid="1"/><component objectid="1" transform="1 0 0 0 1 0 0 0 1 5 0 0"/></components></object>`,
      '<item objectid="2"/>',
    ),
    "Metadata/model_settings.config": `<config><object id="2">${note("1", "Pin", "normal_part")}${note("1", "Hole", "negative_part")}</object></config>`,
  }),
  false,
);
check(twins.info.nodes.at(-1)!.name === "Pin" && twins.file.num_negative() === 1, "each of the parts of the same shape has its own role");

for (const [files, expected] of [
  [{ "3D/3dmodel.model": model("", "") }, "there are no triangles in the file"],
  [{ "3D/3dmodel.model": model("", '<item objectid="1"/>') }, "an object is missing"],
  [{ "3D/3dmodel.model": model('<object id="1"><components><component objectid="1"/></components></object>', '<item objectid="1"/>') }, "an object contains itself"],
  [{ "something.txt": "" }, "there is no model in the file"],
  [
    { "3D/3dmodel.model": main.replace("<model ", '<model xmlns:b="http://schemas.microsoft.com/3dmanufacturing/beamlattice/2017/02" requiredextensions="b" ') },
    "beam lattices are not supported",
  ],
] as [Record<string, string>, string][]) {
  check(errorOf(zip(files), false) === expected, `an error: ${errorOf(zip(files), false)}`);
}
check(errorOf(zip({ "3D/3dmodel.model": parts }).slice(0, -40), false).includes("damaged"), "the end of an archive is missing");
process.exit(failed ? 1 : 0);
