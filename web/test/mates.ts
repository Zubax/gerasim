// Tests the mates that are added where the parts are: gears, racks, balls, and paths.

import { readFileSync } from "node:fs";
import { gunzipSync, gzipSync } from "node:zlib";
import type { Source } from "../src/app.ts";
import type { PlacedMate } from "../src/mating.ts";
import type { PathRow, PhysicsApi } from "../src/protocol.ts";
import { type Exposed, box, check, kernel, panelOf, run, saveText, shot } from "./browser.ts";

type Application = {
  gerasim: Exposed["gerasim"] & {
    physics: { call: { [K in keyof PhysicsApi]: (...args: Parameters<PhysicsApi[K]>) => Promise<ReturnType<PhysicsApi[K]>> } };
    sources: Set<Source>;
    addMatesInPlace(mates: PlacedMate[]): Promise<(string | null)[]>;
  };
};

type Point = [number, number, number];
type Shape = ReturnType<typeof box>;

/** Every component is a body, and the handles are used to pull them. The parts of the file are in the same order. */
const NAMES = ["plate", "large", "large handle", "small", "small handle", "bar", "bar handle", "stick", "cart", "cart handle"] as const;
type Name = (typeof NAMES)[number];

/** Axes of the wheels and the center of the ball. The bar is moved by the large wheel. */
const [LARGE, SMALL, BALL]: [Point, Point, Point] = [[0, 0, 20], [30, 0, 20], [-60, 0, 30]];

/** Wheels that overlap their axles, with nothing between the parts that would hold them. */
function makeMachine(): string {
  const handle = ([x, y, z]: Point): Shape => box([4, 4, 20], [x - 2, y - 2, z]);
  const wheel = (radius: number, [x, y, z]: Point) => kernel.translate(kernel.makeCylinder(radius, 5), x, y, z);
  const axle = ([x, y]: Point) => kernel.translate(kernel.makeCylinder(3, 20), x, y, 10);
  const bore = (shape: Shape, [x, y]: Point) => kernel.cut(shape, kernel.translate(kernel.makeCylinder(2.9, 40), x, y, 0));
  const plate = [LARGE, SMALL].reduce((all, at) => kernel.fuse(all, axle(at)), box([200, 100, 10], [-100, -50, 0]));
  const components: Partial<Record<Name, Shape>>[] = [
    { plate },
    { large: bore(wheel(20, LARGE), LARGE), "large handle": handle([0, 15, 25]) },
    { small: bore(wheel(9.5, SMALL), SMALL), "small handle": handle([30, 6, 25]) },
    { bar: box([100, 5, 5], [-50, -25.5, 20]), "bar handle": handle([-30, -23, 25]) },
    // It is not balanced.
    { stick: box([4, 4, 40], [-61, -2, 30]) },
    { cart: box([10, 10, 5], [60, 20, 20]), "cart handle": handle([65, 25, 25]) },
  ];
  const document = kernel.createXCAFDocument();
  const root = document.addShape(kernel.makeCompound([]), { name: "machine", assembly: true });
  for (const component of components) {
    const [name] = Object.keys(component);
    const node = document.addShape(kernel.makeCompound([]), { name: `${name} unit`, assembly: true });
    for (const [part, shape] of Object.entries(component)) document.addReference(node, document.addShape(shape, { name: part }), { name: part });
    document.addReference(root, node, { name: `${name} unit` });
  }
  return saveText("machine.step", document.exportSTEP());
}

/** A scene as it was saved before there were such mates. */
function makeOld(saved: Buffer): Buffer {
  const data = gunzipSync(saved);
  const end = 4 + data.readUInt32LE(0);
  const file = JSON.parse(data.toString("utf8", 4, end));
  file.version = 7;
  for (const mate of file.scene.mates) for (const key of ["in_place", "overlaps", "coupling", "guide"]) delete mate[key];
  const header = Buffer.from(JSON.stringify(file));
  const length = Buffer.alloc(4);
  length.writeUInt32LE(header.length);
  return gzipSync(Buffer.concat([length, header, data.subarray(end)]));
}

await run(4190, async (page) => {
  const { load, expectBodies } = panelOf(page);
  page.setDefaultTimeout(8000);
  await page.evaluate(() => Reflect.deleteProperty(window, "showSaveFilePicker"));
  const settle = () => page.waitForFunction(() => (window as unknown as Application).gerasim.isSettled(), null, { timeout: 30000 });
  const press = async (key: string) => {
    await page.keyboard.press(key);
    await settle();
  };
  const rows = () => page.locator("#mates li .name").evaluateAll((all) => all.map((e) => e.textContent!.replace(/:.*/, "")).join());
  const expectMates = async (expected: string, what: string) => {
    for (let k = 0; k < 100 && (await rows()) !== expected; k++) await page.waitForTimeout(50);
    check((await rows()) === expected, `${what}: ${await rows()}`);
  };
  /** Where a point of the file is now. */
  const where = (name: Name, point: Point) =>
    page.evaluate(
      ([part, point]) => {
        const { viewer } = (window as unknown as Application).gerasim;
        const [id] = [...viewer.pieces].find(([, p]) => p.boxes.has(part))!;
        viewer.boxes(id);
        return viewer.toWorld(id, point).toArray() as Point;
      },
      [NAMES.indexOf(name), point] as const,
    );
  /** The same relative to the plate, which is not turned. */
  const at = async (name: Name, point: Point): Promise<Point> => {
    const [p, origin] = [await where(name, point), await where("plate", [0, 0, 0])];
    return [p[0] - origin[0], p[1] - origin[1], p[2] - origin[2]];
  };
  const distance = (a: Point, b: Point) => Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]);
  /** How far a wheel has turned, in degrees. */
  const angle = async (name: Name, [x, y, z]: Point) => {
    const [center, rim] = [await at(name, [x, y, z]), await at(name, [x + 1, y, z])];
    return (Math.atan2(rim[1] - center[1], rim[0] - center[0]) * 180) / Math.PI;
  };
  const turn = async (name: Name, degrees: number, center: Point, handle: Point) => {
    const steps = 30;
    const top = await at(name, handle);
    const along = Array.from({ length: steps }, (_, k) => {
      const a = (degrees * Math.PI * (k + 1)) / steps / 180;
      const [x, y] = [top[0] - center[0], top[1] - center[1]];
      return [center[0] + x * Math.cos(a) - y * Math.sin(a), center[1] + x * Math.sin(a) + y * Math.cos(a), top[2]] as Point;
    });
    await pull(name, handle, along);
  };
  /** Pulls a handle by its top, which is given in the file, along the given points relative to the plate. */
  const pull = async (name: Name, top: Point, along: Point[]) => {
    const [start, origin] = [await where(name, top), await where("plate", [0, 0, 0])];
    await page.evaluate(
      async ([start, origin, along]) => {
        const { call } = (window as unknown as Application).gerasim.physics;
        const hit = await call.pickUp([start[0], start[1], start[2] + 5], [0, 0, -1]);
        if (!hit?.held) throw new Error("there is nothing to hold");
        for (const p of along) {
          await call.moveGrab([p[0] + origin[0], p[1] + origin[1], p[2] + origin[2]]);
          await new Promise((resolve) => setTimeout(resolve, 20));
        }
        await new Promise((resolve) => setTimeout(resolve, 400));
        await call.release();
      },
      [start, origin, along] as const,
    );
    await page.waitForTimeout(100);
  };
  const [LARGE_TOP, CART_TOP]: [Point, Point] = [[0, 15, 45], [65, 25, 45]];

  await press("Space");
  await load(makeMachine(), "Per component", 6);
  const names = await page.evaluate(() => [...(window as unknown as Application).gerasim.sources][0]!.parts.length);
  check(names === NAMES.length, `the parts of the file: ${names}`);
  const before = await Promise.all(NAMES.map((name) => where(name, [0, 0, 0])));

  /** The source has to be added in the page. */
  type Draft = { ends: [Name, Name] } & ({ kind: "path"; paths: PathRow[][] } | { kind: "coaxial" | "coplanar" | "ball" | "gear" | "rack"; points: [Point, Point]; axes: [Point, Point]; ratio?: number });
  const add = async (drafts: Draft[]) => {
    const mates = drafts.map(({ ends, ...rest }) => ({ ...rest, ends: ends.map((name) => NAMES.indexOf(name)) }));
    const result = await page.evaluate((mates) => {
      const { sources, addMatesInPlace } = (window as unknown as Application).gerasim;
      const [source] = sources;
      return addMatesInPlace(mates.map(({ ends, ...rest }) => ({ ...rest, parts: ends.map((part) => ({ source: source!, part })) }) as unknown as PlacedMate));
    }, mates);
    await settle();
    return result;
  };
  const Z: Point = [0, 0, 1];
  const X: Point = [1, 0, 0];
  const hinge = (name: Name, point: Point): Draft[] =>
    (["coaxial", "coplanar"] as const).map((kind) => ({ kind, ends: ["plate", name], points: [point, point], axes: [Z, Z] }));

  // What does not hold is not added, and there is nothing to undo then.
  const wrong = await add([{ kind: "coaxial", ends: ["plate", "large"], points: [LARGE, [1, 0, 0]], axes: [Z, Z] }]);
  check(wrong.length === 1 && wrong[0]!.includes("not in place"), `a mate that does not hold: ${wrong}`);
  await expectMates("", "it is not listed");
  const [idle] = await add([{ kind: "gear", ends: ["large", "small"], points: [LARGE, SMALL], axes: [Z, X] }]);
  check(!!idle?.includes("ratio"), `a gear without a ratio: ${idle}`);
  const undoable = await page.locator("#undo").isEnabled();
  await press("Control+z");
  check(undoable, "the import can be undone");
  await expectBodies(0, "nothing else has been remembered");
  await press("Control+y");
  await expectBodies(6, "done again");

  const slide: PathRow[] = [
    [0, 0, 0, 0, 0, 0, 0],
    [25, 0, -25, 0, 0, 0, 0],
  ];
  const sway: PathRow[] = [
    [-50, -50, 0, 0, 0, 0, 0],
    [50, 50, 0, 0, 0, 0, 0],
  ];
  const added = await add([
    ...hinge("large", LARGE),
    ...hinge("small", SMALL),
    { kind: "path", ends: ["plate", "bar"], paths: [sway] },
    { kind: "gear", ends: ["large", "small"], points: [LARGE, SMALL], axes: [Z, Z], ratio: -2 },
    { kind: "rack", ends: ["large", "bar"], points: [LARGE, [0, -23, 20]], axes: [Z, X], ratio: 20 },
    { kind: "ball", ends: ["plate", "stick"], points: [BALL, BALL], axes: [Z, Z] },
    { kind: "path", ends: ["plate", "cart"], paths: [slide] },
  ]);
  const all = "Coaxial,Coplanar,Coaxial,Coplanar,Path,Gear,Rack,Ball,Path";
  check(added.every((problem) => problem === null), `all of them hold: ${added}`);
  await expectMates(all, "they are listed");
  const after = await Promise.all(NAMES.map((name) => where(name, [0, 0, 0])));
  check(Math.max(...before.map((p, i) => distance(p, after[i]!))) < 1e-4, "nothing has moved");
  const buttons = await page.locator("#mates li").evaluateAll((all) => all.map((row) => `${row.querySelectorAll(":scope > svg").length} ${row.querySelectorAll("button").length}`).join());
  check(buttons === "1 2,1 2,1 2,1 2,1 1,1 1,1 1,1 1,1 1", `icons and buttons: ${buttons}`);
  await page.locator("#mates li").nth(5).click();
  await page.waitForTimeout(100);
  check((await page.locator("#mates li.selected").count()) === 1, "a mate without faces can be selected");
  await shot(page, "mates-in-place");
  await press("Escape");

  // Everything hangs on the plate, although the axles are too thick for the wheels.
  await page.locator("#parts li.body", { has: page.locator(".name", { hasText: "plate unit" }) }).first().click();
  await press("l");
  await press("Space");
  await page.waitForTimeout(500);
  const isInPlace = async (what: string) => {
    const off = [
      distance(await at("large", LARGE), LARGE),
      distance(await at("small", SMALL), SMALL),
      distance(await at("stick", BALL), BALL),
      Math.abs((await at("bar", [0, -23, 20]))[2] - 20),
      Math.abs((await at("cart", CART_TOP))[0] - CART_TOP[0]),
    ];
    check(Math.max(...off) < 0.05, `${what}: ${off.map((x) => x.toFixed(3))} mm off`);
    check((await page.locator("#mates li.conflict").count()) === 0, "there are no conflicts");
  };
  await isInPlace("the parts are held");
  const stick = await at("stick", [-60, 0, 70]);
  check(stick[2] < BALL[2], `the stick has fallen over and hangs on its ball: ${stick[2].toFixed(1)} mm`);

  /** The wheel is turned by its handle and drives the others. */
  const drive = async (degrees: number) => {
    const start = [await angle("large", LARGE), await angle("small", SMALL), (await at("bar", [0, -23, 20]))[0]] as Point;
    await turn("large", degrees, LARGE, LARGE_TOP);
    const [large, small] = [(await angle("large", LARGE)) - start[0], (((await angle("small", SMALL)) - start[1] + 540) % 360) - 180];
    const bar = (await at("bar", [0, -23, 20]))[0] - start[2];
    check(Math.abs(large - degrees) < 6, `the wheel is turned by ${large.toFixed(1)}°`);
    check(Math.abs(small + 2 * large) < 0.1, `the other one by ${small.toFixed(2)}°`);
    check(Math.abs(bar - (20 * large * Math.PI) / 180) < 0.02, `the bar is moved by ${bar.toFixed(2)} mm`);
  };
  await drive(40);
  await pull("cart", CART_TOP, [[65, 10, 45], [65, 0, 45], [65, -20, 45]]);
  const cart = await at("cart", CART_TOP);
  check(Math.abs(cart[1]) < 0.05, `the cart stops at the end of its path: ${cart[1].toFixed(3)} mm`);
  await isInPlace("the parts are still held");

  // Undone along with the motion, and done again.
  const moved = await angle("large", LARGE);
  await press("Space");
  await page.locator("#mates li").nth(5).getByTitle("Remove").click();
  await expectMates("Coaxial,Coplanar,Coaxial,Coplanar,Path,Rack,Ball,Path", "the gear is removed");
  await press("Control+z");
  await expectMates(all, "and it is back");
  check(Math.abs((await angle("large", LARGE)) - moved) < 0.01, "the wheel is where it was");
  await press("Space");
  await drive(-20);
  await press("Space");

  // The scene contains them.
  const replace = async (file: string, what: string) => {
    await page.setInputFiles("#scene-file", file);
    await page.click("dialog.confirm button.primary", { timeout: 10000 });
    await page.waitForFunction(() => !document.querySelector("dialog.confirm") && !document.querySelector(".toast.info"), null, { timeout: 10000 });
    await settle();
    await expectBodies(6, what);
  };
  const [copy] = await Promise.all([page.waitForEvent("download", { timeout: 20000 }), page.click("#save")]);
  const saved = readFileSync(await copy.path());
  const turned = await angle("large", LARGE);
  await replace(saveText("machine.gerasim", saved), "opened");
  await expectMates(all, "the mates are there");
  check(Math.abs((await angle("large", LARGE)) - turned) < 0.01, "the wheel is where it was saved");
  await press("Space");
  await drive(20);
  await isInPlace("the parts are held after this");
  await press("Space");

  // They stay with their parts when the bodies are glued together and split.
  const unit = (name: string) => page.locator("#parts li.body", { has: page.locator(".name", { hasText: name }) }).first();
  await press("Escape");
  await unit("small").click();
  await unit("stick").click({ modifiers: ["Control"] });
  await press("Shift+G");
  await expectBodies(5, "glued");
  await press("p");
  await expectBodies(6, "split");
  await expectMates(all, "the mates are still there");
  await press("Space");
  await drive(-30);
  await isInPlace("the parts are held after this");
  await press("Space");

  // The ordinary mates of the files that have been saved before.
  for (const name of ["Path", "Gear", "Rack", "Ball", "Path"]) await page.locator("#mates li", { hasText: name }).first().getByTitle("Remove").click();
  await expectMates("Coaxial,Coplanar,Coaxial,Coplanar", "only the ordinary ones are left");
  const [last] = await Promise.all([page.waitForEvent("download", { timeout: 20000 }), page.click("#save")]);
  await replace(saveText("old.gerasim", makeOld(readFileSync(await last.path()))), "a file of an older version is opened");
  await expectMates("Coaxial,Coplanar,Coaxial,Coplanar", "its mates are there");
  await press("Space");
  await page.waitForTimeout(300);
  const held = distance(await at("large", LARGE), LARGE);
  check(held < 0.05, `they hold: ${held.toFixed(3)} mm`);
  await press("Space");

  // A part that is not there anymore does not affect the other mates.
  await unit("stick").click();
  await press("Delete");
  await expectBodies(5, "the stick is removed");
  const mixed = await add((["stick", "cart", "stick"] as const).map((name) => ({ kind: "path", ends: ["plate", name], paths: [sway] })));
  check(String(mixed) === "no such part,,no such part", `only the mates of the missing part are rejected: ${mixed}`);
  await expectMates("Coaxial,Coplanar,Coaxial,Coplanar,Path", "the other one is added");

  // The objects that describe a mate may be used again and changed. Here it is the bar twice, and then the cart.
  const reused = await page.evaluate(
    async ([plate, bar, cart, sway]) => {
      const { sources, addMatesInPlace } = (window as unknown as Application).gerasim;
      const [source] = sources;
      const mate = { kind: "path", parts: [{ source: source!, part: plate }, { source: source!, part: bar }], paths: [sway] } as PlacedMate;
      const bars = addMatesInPlace([mate, mate]);
      mate.parts[1].part = cart;
      return [...(await bars), ...(await addMatesInPlace([mate]))];
    },
    [NAMES.indexOf("plate"), NAMES.indexOf("bar"), NAMES.indexOf("cart"), sway] as const,
  );
  await settle();
  check(reused.length === 3 && reused.every((problem) => problem === null), `all of them are added: ${reused}`);
  await expectMates("Coaxial,Coplanar,Coaxial,Coplanar,Path,Path,Path,Path", "all of them are listed");
  await unit("cart").click();
  await press("Delete");
  await expectBodies(4, "the cart is removed");
  await expectMates("Coaxial,Coplanar,Coaxial,Coplanar,Path,Path", "only the mates of the cart are removed with it");
});
