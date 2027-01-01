// Tests how parts are moved from one body to another.

import { readFileSync } from "node:fs";
import { decode, encode } from "../src/scene.ts";
import { type Exposed, box, check, kernel, panelOf, run, save, saveText, shot } from "./browser.ts";

/** Solids in a row. One of the screws of the stator is next to the shaft, the other one is next to the disc. */
const X = { far: -8, shaft: 0, disc: 30, near: 52, housing: 90, cover: 120 };

type Shape = ReturnType<typeof box>;

interface Components {
  [name: string]: Shape | Components;
}

function makeFile(name: string, components: Components): string {
  const document = kernel.createXCAFDocument();
  const add = (name: string, content: Shape | Components): ReturnType<typeof document.addShape> => {
    if (typeof content !== "object") return document.addShape(content, { name });
    const node = document.addShape(kernel.makeCompound([]), { name, assembly: true });
    for (const [inner, part] of Object.entries(content)) document.addReference(node, add(inner, part), { name: inner });
    return node;
  };
  add(name, components);
  return saveText(`${name}.step`, document.exportSTEP());
}

function makeMachine(): string {
  const cube = (part: keyof typeof X, size: number) => ({ [part]: box([size, size, size], [X[part], 0, 0]) });
  const stator = { ...cube("housing", 20), ...cube("cover", 20), ...cube("near", 6), ...cube("far", 6) };
  return makeFile("machine", { rotor: { ...cube("shaft", 20), ...cube("disc", 20) }, stator });
}

/** An axle in the middle of a wide ring, and a rivet next to the axle. */
function makeBearing(): string {
  const ring = kernel.cut(kernel.makeCylinder(45, 10), kernel.makeCylinder(40, 10));
  const rivet = kernel.translate(kernel.makeCylinder(1, 10), 5.2, 0, 0);
  return makeFile("bearing", { spindle: { axle: kernel.makeCylinder(4, 10), ring }, seals: { rivet, seal: box([5, 5, 5], [60, 0, 0]) } });
}

/** The screws are a component of their own, but each of them is next to another part. */
function makeScrews(): string {
  const cube = (x: number, size: number) => box([size, size, size], [x, 0, 0]);
  const screws = { left: cube(-8, 6), right: cube(52, 6) };
  return makeFile("kit", { rotor: { shaft: cube(0, 20), disc: cube(30, 20) }, stator: { housing: cube(90, 20), screws } });
}

/** A washer touches the first screw, and a nut touches the second one, although it is closer to the other side. */
function makeHardware(): string {
  const at = (x: number, y: number, size: number) => box([size, size, size], [x, y, 0]);
  const screws = { first: at(-8, 0, 6), second: at(52, 0, 6) };
  const hardware = { screws, washer: at(-8, 6, 6), nut: at(58, 0, 6) };
  return makeFile("kit", { rotor: { shaft: at(0, 0, 20), disc: at(30, 0, 20) }, stator: { housing: at(90, 0, 20), hardware } });
}

/** A block on a table, both of them with something else beside them. */
const BLOCK = 2;
function makeStack(): string {
  return makeFile("stack", {
    table: { top: box([60, 60, 5], [0, 0, 20]), hook: box([5, 5, 5], [80, 0, 20]) },
    load: { block: box([20, 20, 20], [20, 20, 25]), knob: box([5, 5, 5], [80, 20, 40]) },
  });
}

await run(4189, async (page) => {
  const { load, expectBodies, expectRows, row } = panelOf(page);
  const any = (name: string) => page.locator("#parts li", { has: page.locator(".name", { hasText: name }) }).first();
  const expand = (name: string) => any(name).locator(".twisty").click();
  const open = async (name: string) => (await any(name).locator(".twisty").getAttribute("aria-expanded")) === "false" && expand(name);
  const grams = async (name: string) => Number.parseFloat((await any(name).locator(".mass").textContent())!);
  const press = async (key: string) => {
    await page.keyboard.press(key);
    // The next key may come too early if the browser is slow.
    if (process.env["SOFTWARE"]) await page.waitForFunction(() => (window as unknown as Exposed).gerasim.isSettled(), null, { timeout: 30000 });
  };
  /** What is glued to something else has to be clicked twice, because the first click selects the whole body: `name!`. */
  const pick = async (...names: string[]) => {
    await press("Escape");
    for (const [k, name] of names.entries()) {
      for (let n = 0; n < (name.endsWith("!") ? 2 : 1); n++) await any(name.replace("!", "")).click({ modifiers: k ? ["Control"] : [] });
    }
    await page.waitForTimeout(50);
  };
  const total = async () => {
    await press("Control+a");
    return page.locator("#properties .mass-field input").inputValue();
  };
  const isNear = (a: number, b: number) => Math.abs(a / b - 1) < 0.01;
  page.setDefaultTimeout(8000);
  // The dialog of the system cannot be used by the tests.
  await page.evaluate(() => Reflect.deleteProperty(window, "showSaveFilePicker"));
  await press("Space");
  await load(makeMachine(), "Per component", 2);
  await expectRows("rotor, stator", "the components");
  const [rotor, stator, all] = [await grams("rotor"), await grams("stator"), await total()];
  const screw = (rotor * 6 ** 3) / (2 * 20 ** 3);

  // One part moves to the other body, and both components stay what they are.
  await expand("stator");
  await pick("near", "rotor");
  const title = await page.locator("#properties .actions button", { hasText: "Glue" }).getAttribute("title");
  check(title!.startsWith("Move the selected parts"), `what is going to happen: ${title}`);
  await press("Shift+G");
  await expectRows("rotor glued selected, stator", "the screw has been moved");
  await expectBodies(2, "the number of the bodies is the same");
  check(isNear(await grams("stator"), stator - screw) && isNear(await grams("rotor"), rotor), `the masses of the components: ${await grams("rotor")}, ${await grams("stator")} g`);
  await expand("rotor");
  await expectRows("rotor glued selected, near glued guest selected, stator", "it is listed where it is now");
  const tip = await row("near").locator(".name").getAttribute("title");
  check(tip === "near, from stator", `where it is from: ${tip}`);
  check((await page.locator("#parts .name", { hasText: "near" }).count()) === 1, "it is listed once");
  await shot(page, "guest");
  check((await total()) === all, "the total mass is the same");

  // The component does not include it anymore, neither when it is selected nor when it is taken away.
  await pick("stator");
  check(isNear(Number(await page.locator("#properties .mass-field input").inputValue()), stator - screw), "the rest of the component is selected");
  await press("Delete");
  await expectBodies(1, "the rest is removed");
  await expectRows("rotor glued, near glued guest", "the screw is still there");
  await press("Control+z");
  await expectBodies(2, "undone");

  // What is left of the component is divided, and the component does not include what is elsewhere.
  await pick("stator");
  await press("p");
  await expectBodies(4, "the stator is divided");
  await any("stator").click();
  await press("Delete");
  await expectBodies(1, "only what is there is removed");
  await expectRows("rotor glued, near glued guest", "the rotor stays, and so does the screw");
  for (const count of [4, 2]) {
    await press("Control+z");
    await expectBodies(count, "undone");
  }

  // It is not undone by the next split: the screw stays with what is next to it.
  const isDivided = async (what: string) => {
    await pick("rotor");
    await press("p");
    await expectBodies(3, what);
    await expectRows("shaft selected, disc glued selected, stator", "the screw stays with the disc");
  };
  await isDivided("the rotor is divided");
  await pick("disc");
  await press("p");
  await expectBodies(4, "there is nothing else to divide");
  await expectRows("shaft, disc selected, stator, near selected", "the screw is on its own, next to where it is from");
  await expand("stator");
  await expectRows("shaft, disc selected, stator, near selected", "it is listed even if the component is not expanded");
  for (const count of [3, 2, 2]) {
    await press("Control+z");
    await expectBodies(count, "undone");
  }
  await expectRows("rotor, stator", "everything is where it has been");
  await press("Escape");
  await press("Control+y");
  await expectRows("rotor glued, near glued guest, stator", "done again");

  // Every screw stays with its own neighbor, even if there is nothing left of the component that they are from.
  await press("Control+z");
  await expectRows("rotor, stator", "undone");
  await expand("stator");
  await pick("near", "far", "rotor");
  await press("Shift+G");
  await pick("stator");
  await press("Delete");
  await expectBodies(1, "the rest is removed");
  check((await page.locator("#parts li.selected").count()) === 0, "nothing else is selected instead");
  await pick("rotor");
  await press("p");
  await expectBodies(2, "the rotor is divided");
  await expectRows("shaft glued selected, disc glued selected", "the screws stay with their neighbors");
  await expand("shaft");
  await expand("disc");
  await expectRows("shaft glued selected, far glued guest selected, disc glued selected, near glued guest selected", "they are listed there");
  const bodyOf = (part: number) =>
    page.evaluate((part) => [...(window as unknown as Exposed).gerasim.viewer.pieces.values()].find((p) => p.boxes.has(part))!.body, part);
  const [SHAFT, DISC, NEAR, FAR] = [0, 1, 4, 5];
  check((await bodyOf(NEAR)) === (await bodyOf(DISC)) && (await bodyOf(FAR)) === (await bodyOf(SHAFT)), "each of them stays with its own one");
  for (const count of [1, 2, 2]) {
    await press("Control+z");
    await expectBodies(count, "undone");
  }
  await page.waitForTimeout(200);
  await pick("near", "rotor");
  await press("Shift+G");
  await expectRows("rotor glued selected, near glued guest selected, stator", "moved again");
  await press("Escape");

  // The scene contains it.
  const [copy] = await Promise.all([page.waitForEvent("download", { timeout: 20000 }), page.click("#save")]);
  await page.setInputFiles("#scene-file", saveText("moved.gerasim", readFileSync(await copy.path())));
  await page.click("dialog.confirm button.primary", { timeout: 10000 });
  await page.waitForFunction(() => !document.querySelector("dialog.confirm") && !document.querySelector(".toast.info"), null, { timeout: 10000 });
  await expectRows("rotor glued, stator", "opened");
  check((await total()) === all, "the total mass is the same");
  await isDivided("the rotor is divided after this");
  await press("Control+z");
  await expectBodies(2, "undone");

  // Most of a component is moved, and the little that is left still stands for it.
  await expand("stator");
  await pick("housing", "cover", "rotor");
  await press("Shift+G");
  await expectRows("rotor glued selected, near glued guest selected, housing glued guest selected, cover glued guest selected, stator", "most of the stator has been moved");
  check(isNear(await grams("stator"), screw), `what is left: ${await grams("stator")} g`);
  await pick("housing!", "stator");
  await press("Shift+G");
  await expectRows("rotor glued, near glued guest, cover glued guest, stator glued selected, housing glued selected", "one of them is moved back");
  await pick("stator");
  await press("p");
  await expectBodies(3, "what has been moved back comes apart like the other components");
  await press("Control+z");
  await expectBodies(2, "undone");
  for (let k = 0; k < 2; k++) {
    await press("Control+z");
    await page.waitForTimeout(200);
  }
  await press("Escape");
  await expectRows("rotor glued, near glued guest, stator", "undone");

  // Nothing moves in the meantime, even if the simulation is running.
  const heightOf = (part: number) =>
    page.evaluate((part) => {
      const { viewer } = (window as unknown as Exposed).gerasim;
      return [...viewer.pieces.keys()].flatMap((id) => viewer.boxes(id, new Set([part])))[0]!.min.z;
    }, part);
  await press("Control+a");
  await press("l");
  await press("Space");
  const height = await heightOf(FAR);
  await pick("far", "rotor");
  await press("Shift+G");
  await expectRows("rotor glued selected fixed, near glued guest selected fixed, far glued guest selected fixed, stator fixed", "moved while the simulation is running");
  await page.waitForTimeout(200);
  check(height > 5 && Math.abs((await heightOf(FAR)) - height) < 1e-3, `it is where it has been: ${height.toFixed(3)}, ${(await heightOf(FAR)).toFixed(3)} mm`);
  await press("Space");
  for (let k = 0; k < 2; k++) {
    await press("Control+z");
    await page.waitForTimeout(200);
  }
  await press("Escape");
  await expectRows("rotor glued, near glued guest, stator", "undone");

  // What is moved does not fix anything, and it does not stay fixed itself.
  await pick("stator");
  await press("l");
  await pick("far", "rotor");
  await press("Shift+G");
  await expectRows("rotor glued selected, near glued guest selected, far glued guest selected, stator fixed", "taken out of a fixed body");
  await pick("far!", "stator");
  await press("Shift+G");
  await expectRows("rotor glued, near glued guest, stator glued selected fixed, far glued selected fixed", "moved to a fixed body");
  await pick("stator");
  await press("l");
  await expectRows("rotor glued, near glued guest, stator glued selected, far glued selected", "not fixed anymore");

  // Parts of several bodies are glued to each other if none of the bodies is selected as a whole.
  await pick("cover", "shaft");
  await press("Shift+G");
  await expectBodies(3, "a body of two parts");
  await expectRows("rotor glued, near glued guest, shaft glued selected, stator glued, cover glued selected, far glued", "both components go on without them");
  await press("p");
  await expectBodies(4, "glued as a whole, so this comes apart first");
  for (const count of [3, 2]) {
    await press("Control+z");
    await expectBodies(count, "undone");
  }

  // Bodies that have been glued come apart first, and the guests stay with their neighbors. This one is from another file.
  await load(save({ plate: box([40, 40, 5], [0, 0, 0]) })[0]!, "Single", 3);
  await pick("plate", "stator");
  await press("Shift+G");
  await expectBodies(2, "glued");
  await pick("near!", "plate");
  await press("Shift+G");
  await expectBodies(2, "the screw is moved to both of them");
  await pick("plate");
  await press("p");
  await expectBodies(3, "split");
  await expectRows("rotor, stator glued selected, far glued selected, plate glued selected, near glued guest selected", "the screw stays with the closest one");
  for (let k = 0; k < 4; k++) {
    await press("Control+z");
    await page.waitForTimeout(200);
  }
  await expectBodies(2, "everything is undone, and so is the import");

  // A mate moves along with its part, and has no effect while both parts are in the same body.
  await page.evaluate(() => {
    const { viewer } = (window as unknown as Exposed).gerasim;
    viewer.fit();
    viewer.navigation.align("z", false);
  });
  // The screw is not behind the shaft then.
  await press("o");
  await page.waitForTimeout(600);
  const click = async (part: number) => {
    const at = await page.evaluate((part) => {
      const { viewer } = (window as unknown as Exposed).gerasim;
      const [bounds] = [...viewer.pieces.keys()].flatMap((id) => viewer.boxes(id, new Set([part])));
      const { x, y } = bounds!.getCenter(bounds!.min.clone()).setZ(bounds!.max.z).project(viewer.camera);
      const area = viewer.canvas.getBoundingClientRect();
      return [area.x + ((x + 1) / 2) * area.width, area.y + ((1 - y) / 2) * area.height] as const;
    }, part);
    await page.mouse.click(...at);
    await page.waitForTimeout(300);
  };
  await press("Escape");
  await press("Shift+P");
  await page.waitForTimeout(100);
  await click(FAR);
  await click(SHAFT);
  await shot(page, "guest-mate");
  const expectMate = async (name: string, inner: number, what: string) => {
    await page.waitForTimeout(200);
    const names = String(await page.locator("#mates li .name").allTextContents());
    check(names === name && (await page.locator("#mates li.inner").count()) === inner, `${what}: ${names}`);
  };
  await expectMate("Parallel: far, rotor", 0, "mated");
  await pick("far!", "rotor");
  await press("Shift+G");
  await expectRows("rotor glued selected, near glued guest selected, far glued guest selected, stator", "the mated screw is moved to the other body");
  await expectMate("Parallel: far, rotor", 1, "the mate is kept");
  await pick("far!");
  await press("p");
  await expectBodies(3, "it is split off");
  await expectMate("Parallel: far, rotor", 0, "the mate works again");

  // What is inside of a hole is not next to the wall of the hole, but to what is closer.
  await press("Control+a");
  await press("Delete");
  await expectBodies(0, "removed");
  await load(makeBearing(), "Per component", 2);
  await expand("seals");
  await pick("rivet", "spindle");
  await press("Shift+G");
  await expectRows("spindle glued selected, seals", "the rivet is moved");
  await pick("spindle");
  await press("p");
  await expectBodies(3, "the spindle is divided");
  await expand("axle");
  await expectRows("axle glued selected, rivet glued guest selected, ring selected, seals", "the rivet stays with the axle and not with the ring around it");

  // All parts of a component are moved, but they do not touch each other, so each of them stays with its own neighbor.
  await press("Control+a");
  await press("Delete");
  await expectBodies(0, "removed");
  await load(makeScrews(), "Per component", 2);
  await expand("stator");
  await pick("screws", "rotor");
  await press("Shift+G");
  await expectRows("rotor glued selected, stator", "both screws are moved");
  // A body is listed even if it has been split off from a guest of another one that is not expanded.
  await expand("rotor");
  await expand("screws");
  await pick("right");
  await press("p");
  await expectBodies(3, "one of them is split off");
  await expand("rotor");
  await press("Escape");
  await expectRows("rotor glued, right, stator", "it is still listed");
  await press("Control+z");
  await expectBodies(2, "undone");
  await pick("rotor");
  // What is fixed in the meantime stays so.
  await page.evaluate(async () => {
    const press = (key: string, code: string) => document.body.dispatchEvent(new KeyboardEvent("keydown", { key, code, bubbles: true }));
    press("p", "KeyP");
    for (let k = 0; k < 5; k++) await Promise.resolve();
    press("l", "KeyL");
  });
  await expectBodies(3, "the rotor is divided");
  await expectRows("shaft glued selected fixed, disc glued selected fixed, stator", "each of them has a screw, and stays fixed");
  const [LEFT, RIGHT] = [3, 4];
  check((await bodyOf(LEFT)) === (await bodyOf(SHAFT)) && (await bodyOf(RIGHT)) === (await bodyOf(DISC)), "the screws stay with their neighbors");

  // The parts of one component stay with different neighbors, and each of them can still be found. What touches stays together.
  await press("Control+a");
  await press("Delete");
  await expectBodies(0, "removed");
  await load(makeHardware(), "Per component", 2);
  await expand("stator");
  await pick("hardware", "rotor");
  await press("Shift+G");
  await pick("rotor");
  await press("p");
  await expectBodies(3, "the rotor is divided");
  await expand("shaft");
  await expand("disc");
  await expectRows("shaft glued selected, first glued guest selected, washer glued guest selected, disc glued selected, second glued guest selected, nut glued guest selected, stator", "each part is listed where it is");

  // It is on its own.
  await pick("nut!");
  await press("p");
  await expectBodies(4, "the nut is split off");
  await expand("disc");
  await press("Escape");
  await expectRows("shaft glued, first glued guest, washer glued guest, disc glued, stator, nut", "it is listed where it is from");

  // Scenes that have been saved before the pieces told what they stand for.
  await press("Control+a");
  await press("Delete");
  await expectBodies(0, "removed");
  await load(makeMachine(), "Single", 1);
  await expand("stator");
  await pick("near", "far");
  await press("p");
  await expectBodies(2, "both screws are split off");
  const [saved] = await Promise.all([page.waitForEvent("download", { timeout: 20000 }), page.click("#save")]);
  const scene = await decode(new Blob([readFileSync(await saved.path())]));
  for (const piece of scene.bodies.flatMap((b) => b.pieces)) delete piece.node;
  const old = saveText("old.gerasim", new Uint8Array(await (await encode(scene)).arrayBuffer()));
  await page.setInputFiles("#scene-file", old);
  await page.click("dialog.confirm button.primary", { timeout: 10000 });
  await page.waitForFunction(() => !document.querySelector("dialog.confirm") && !document.querySelector(".toast.info"), null, { timeout: 10000 });
  await expectBodies(2, "opened");
  await expectRows("machine, near glued, far glued", "the bodies are the same");
  await expand("stator");
  for (const name of ["housing", "cover"]) check((await any(name).count()) === 1, `${name} is listed`);
  await pick("machine");
  await press("p");
  await expectBodies(3, "the rest is divided");
  await pick("rotor");
  await press("p");
  await expectBodies(4, "and the rotor too");
  await expectRows("shaft selected, disc selected, stator, near glued, far glued", "everything is listed");

  // The same if everything has been in one body at first: the component that the part is from is still there.
  await press("Control+a");
  await press("Delete");
  await expectBodies(0, "removed");
  await load(makeMachine(), "Single", 1);
  await pick("stator");
  await press("p");
  await expectBodies(2, "the stator is split off");
  await expand("stator");
  await pick("near", "machine");
  await press("Shift+G");
  await expectRows("machine glued selected, near glued guest selected, stator", "the screw is moved");
  await pick("machine");
  await press("p");
  await expectBodies(3, "the rotor is divided");
  check((await bodyOf(NEAR)) === (await bodyOf(DISC)), "the screw stays with the disc");

  // A file as a whole is moved from one body to another, and a part is left in a body without its component.
  await press("Control+a");
  await press("Delete");
  await expectBodies(0, "removed");
  await load(makeMachine(), "Per component", 2);
  await load(makeFile("kit", { left: box([5, 5, 5], [0, 0, 0]), middle: box([5, 5, 5], [10, 0, 0]), right: box([5, 5, 5], [20, 0, 0]) }), "Single", 3);
  await pick("kit", "rotor");
  await press("Shift+G");
  await pick("kit!", "stator");
  await press("Shift+G");
  await open("stator");
  await expectRows("rotor, stator glued selected, kit glued guest selected", "the file is moved");
  await pick("stator");
  await press("p");
  await expectBodies(5, "the stator is divided, and the file stays with one of its parts");
  for (const count of [2, 2, 3]) {
    await press("Control+z");
    await page.waitForTimeout(200);
    await expectBodies(count, "undone");
  }
  await pick("stator", "kit");
  await press("Shift+G");
  await expectBodies(2, "glued");
  await open("stator");
  await pick("cover", "rotor");
  await press("Shift+G");
  await open("rotor");
  await pick("cover!", "stator");
  await press("Shift+G");
  await expectRows("rotor, stator glued selected, cover glued selected, kit glued selected", "the cover is moved away and back");
  const whole = await total();
  await pick("stator!");
  await press("p");
  await expectBodies(3, "the stator is split off");
  await pick("kit");
  await press("p");
  await expectBodies(5, "the kit is divided");
  check((await total()) === whole, `nothing is lost: ${await total()}, ${whole} g`);

  // What is elsewhere does not look selected along with its component.
  await press("Control+a");
  await press("Delete");
  await expectBodies(0, "removed");
  await load(makeMachine(), "Per component", 2);
  await open("stator");
  await pick("near", "rotor");
  await press("Shift+G");
  await pick("stator");
  await press("p");
  await expectBodies(4, "the stator is divided");
  await open("rotor");
  await press("Escape");
  await any("stator").click();
  check((await page.locator("#parts li.within .name").allTextContents()).join() === "housing,cover,far", "only what is there is selected with the component");
  await any("rotor").click({ modifiers: ["Control"] });
  await press("Shift+G");
  await expectBodies(1, "all of them are glued");

  // A component that has been away and is back again is still one of two.
  await press("Control+a");
  await press("Delete");
  await expectBodies(0, "removed");
  await load(makeScrews(), "Single", 1);
  await load(save({ plate: box([40, 40, 5], [0, 0, 0]) })[0]!, "Single", 2);
  await pick("stator", "plate");
  await press("Shift+G");
  await expectRows("kit, plate glued selected, stator glued guest selected", "the component is moved to the plate");
  await pick("stator!", "kit");
  await press("Shift+G");
  await expectRows("kit glued selected, stator glued selected, plate", "and back");
  await pick("kit");
  await press("p");
  await expectBodies(3, "the file is divided into its components");
  await expectRows("rotor selected, stator selected, plate", "they are still the same");

  // Parts of two bodies that rest on each other are glued to each other, and the bodies still rest on each other.
  await press("Control+a");
  await press("Delete");
  await expectBodies(0, "removed");
  await load(makeStack(), "Per component", 2);
  await pick("table");
  await press("l");
  await press("Space");
  await page.waitForFunction(() => document.querySelector<HTMLElement>("#status")!.hidden, null, { timeout: 20000 });
  const before = await heightOf(BLOCK);
  await expand("table");
  await expand("load");
  await pick("hook", "knob");
  await press("Shift+G");
  await expectBodies(3, "the hook and the knob are a body");
  await page.waitForTimeout(500);
  check(Math.abs((await heightOf(BLOCK)) - before) < 0.05, `the block has not fallen: ${before.toFixed(3)}, ${(await heightOf(BLOCK)).toFixed(3)} mm`);
  check((await page.locator(".toast.error, .toast.fatal").count()) === 0, "no error messages");
});
