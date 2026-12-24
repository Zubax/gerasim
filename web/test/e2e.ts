// Drives the built application in Chrome. Usage: npm run e2e -- [file.step...]
// Without arguments, it imports models that it makes on its own. Set SHOTS to a directory to save screenshots,
// and SOFTWARE to do without a GPU.

import { spawn } from "node:child_process";
import { createReadStream, mkdtempSync, readFileSync, statSync, writeFileSync } from "node:fs";
import { createServer } from "node:http";
import { tmpdir } from "node:os";
import { OcctKernel, type ShapeHandle } from "occt-wasm";
import { chromium } from "playwright-core";
import type { Viewer } from "../src/viewer.ts";

/** What the application exposes for experiments. */
type Exposed = { gerasim: { viewer: Viewer } };

const kernel = await OcctKernel.init();
const box = (size: [number, number, number], at: [number, number, number]) =>
  kernel.translate(kernel.makeBox(...size), ...at);

/** Saves the shapes in STEP files named after them. */
function save(shapes: Record<string, ShapeHandle>): string[] {
  const directory = mkdtempSync(`${tmpdir()}/gerasim-`);
  return Object.entries(shapes).map(([name, shape]) => {
    const path = `${directory}/${name}.step`;
    writeFileSync(path, kernel.exportStep(shape));
    return path;
  });
}

/** Makes a 6 mm thick plate with a hole of 1 mm, and a square pin of 0.64 mm pointing up from its head. */
function makePinAndSocket(): string[] {
  const hole = kernel.translate(kernel.makeCylinder(0.5, 8), 0, 0, -1);
  const socket = kernel.cut(box([10, 10, 6], [-5, -5, 0]), hole);
  const pin = kernel.fuse(box([4, 4, 3], [-2, -2, -3]), box([0.64, 0.64, 5.5], [-0.32, -0.32, -0.5]));
  return save({ socket, pin });
}

/** Makes a 0.05 mm layer on a 2 mm plate with a hole of 10 mm. The layer either surrounds the hole or covers it. */
function makeLayers(): string[] {
  const at = (shape: ShapeHandle, z: number) => kernel.translate(shape, 0, 0, z);
  const plate = kernel.cut(box([50, 30, 2], [-17, -19, 0]), at(kernel.makeCylinder(5, 4), -1));
  const cover = at(kernel.makeCylinder(8, 0.05), 2);
  const ring = kernel.cut(cover, at(kernel.makeCylinder(5.5, 1), 1.5));
  return save({ covered: kernel.makeCompound([plate, cover]), ringed: kernel.makeCompound([plate, ring]) });
}

/** Makes a panel with buttons and thin labels, and a knob. */
function makePanelAndKnob(): string[] {
  const parts = [box([80, 50, 3], [0, 0, 0])];
  for (let k = 0; k < 40; k++) {
    const [x, y] = [5 + 10 * (k % 8), 5 + 10 * Math.floor(k / 8)];
    parts.push(k % 2 ? box([5, 5, 4], [x - 2.5, y - 2.5, 3]) : kernel.translate(kernel.makeCylinder(2.5, 6), x, y, 3));
    parts.push(box([4, 0.5, 0.03], [x - 2, y + 3.5, 3]));
  }
  const knob = kernel.fuse(kernel.makeCylinder(15, 6), kernel.translate(kernel.makeCone(10, 7, 12), 0, 0, 6));
  return save({ panel: kernel.makeCompound(parts), knob });
}

/**
 * An assembly of two components that has a solid of its own, next to an empty component. The shapes are not real.
 */
const ASSEMBLY = `ISO-10303-21;HEADER;ENDSEC;DATA;
  #1=PRODUCT('asm','asm','',());#2=PRODUCT_DEFINITION_FORMATION('','',#1);#3=PRODUCT_DEFINITION('','',#2,$);
  #4=PRODUCT_DEFINITION_SHAPE('','',#3);#5=SHAPE_DEFINITION_REPRESENTATION(#4,#6);
  #6=SHAPE_REPRESENTATION('',(#30,#40),#90);
  #11=PRODUCT('part','part','',());#12=PRODUCT_DEFINITION_FORMATION('','',#11);#13=PRODUCT_DEFINITION('','',#12,$);
  #14=PRODUCT_DEFINITION_SHAPE('','',#13);#15=SHAPE_DEFINITION_REPRESENTATION(#14,#16);
  #16=ADVANCED_BREP_SHAPE_REPRESENTATION('',(#30,#50),#90);
  #17=PRODUCT('sketch','sketch','',());#18=PRODUCT_DEFINITION_FORMATION('','',#17);
  #19=PRODUCT_DEFINITION('','',#18,$);#20=NEXT_ASSEMBLY_USAGE_OCCURRENCE('3','sketch','',#73,#19,$);
  #70=PRODUCT('top','top','',());#71=PRODUCT_DEFINITION_FORMATION('','',#70);#73=PRODUCT_DEFINITION('','',#71,$);
  #74=NEXT_ASSEMBLY_USAGE_OCCURRENCE('4','asm','',#73,#3,$);
  #21=NEXT_ASSEMBLY_USAGE_OCCURRENCE('1','left','',#3,#13,$);
  #22=NEXT_ASSEMBLY_USAGE_OCCURRENCE('2','right','',#3,#13,$);
  #30=AXIS2_PLACEMENT_3D('',#60,$,$);#40=MANIFOLD_SOLID_BREP('',#51);#50=MANIFOLD_SOLID_BREP('',#51);
  #51=CLOSED_SHELL('',(#52));#52=ADVANCED_FACE('',(#54,#55),#30,.T.);#54=VERTEX_POINT('',#60);
  #55=VERTEX_POINT('',#62);#60=CARTESIAN_POINT('',(0.,0.,0.));#62=CARTESIAN_POINT('',(9.,9.,9.));
  #90=(GEOMETRIC_REPRESENTATION_CONTEXT(3)GLOBAL_UNIT_ASSIGNED_CONTEXT((#93))REPRESENTATION_CONTEXT('',''));
  #93=(LENGTH_UNIT()NAMED_UNIT(*)SI_UNIT(.MILLI.,.METRE.));ENDSEC;END-ISO-10303-21;`;

const PORT = 4179;
const files = process.argv.length > 2 ? process.argv.slice(2) : makePanelAndKnob();
const shots = process.env["SHOTS"];
const server = spawn("node_modules/.bin/vite", ["preview", "--port", String(PORT), "--strictPort", "--bypass-lock"], { stdio: "ignore" });
const browser = await chromium.launch({
  channel: "chrome",
  args: process.env["SOFTWARE"]
    ? ["--disable-gpu", "--use-angle=swiftshader", "--enable-unsafe-swiftshader"]
    : ["--enable-unsafe-webgpu", "--enable-features=Vulkan", "--use-angle=vulkan", "--ignore-gpu-blocklist"],
});
let failed = false;
const check = (ok: boolean, what: string) => {
  console.log(`${ok ? "ok" : "FAILED"}: ${what}`);
  failed ||= !ok;
};

try {
  const page = await browser.newPage({ viewport: { width: 1400, height: 850 } });
  page.on("console", (m) => ["error", "warning"].includes(m.type()) && console.log(`  [${m.type()}] ${m.text()}`));
  page.on("pageerror", (e) => check(false, `no exceptions: ${e.message}`));
  const url = `http://localhost:${PORT}/`;
  for (let k = 0; k < 50 && !(await fetch(url).catch(() => null)); k++) await page.waitForTimeout(100);
  await page.goto(url);
  await page.waitForSelector("body[data-ready]", { state: "attached", timeout: 15000 });
  const shot = (name: string) => shots && page.screenshot({ path: `${shots}/${name}.png` });
  const status = () => page.textContent("#status").then((s) => s ?? "");
  const parts = () => page.locator("#parts li").count();
  const atRest = () => page.waitForFunction(() => document.querySelector("#status")!.textContent!.startsWith("At rest"), null, { timeout: 20000 });
  await shot("empty");

  /** Everything that has to survive saving; the poses are rounded to what is allowed to change. */
  const describe = async () => ({
    parts: await page.locator("#parts li").allTextContents(),
    mates: await page.locator("#mates li").allTextContents(),
    conflicts: await page.locator("#mates li").evaluateAll((all) => all.map((m) => m.classList.contains("conflict"))),
    // Whether the parts are fixed or hidden, and whether everything is paused.
    toggles: await page.locator("#parts li [aria-pressed], #pause").evaluateAll((all) => all.map((b) => b.ariaPressed)),
    ...(await page.evaluate(() => {
      const { viewer } = (window as unknown as Exposed).gerasim;
      const bodies = [...viewer["bodies"].values()];
      return {
        poses: bodies.map(({ group }) => [...group.position.toArray(), ...group.quaternion.toArray()]),
        meshes: bodies.map(({ group }) => group.children.length),
        camera: [...viewer.camera.position.toArray(), ...viewer.camera.quaternion.toArray(), ...viewer.navigation.center.toArray()],
      };
    })),
  });
  /** Saves the scene, reloads the page, opens the scene, and compares. */
  const roundTrip = async (what: string) => {
    const before = await describe();
    const path = `${mkdtempSync(`${tmpdir()}/gerasim-`)}/saved.gerasim`;
    // The native dialog cannot be controlled from here, so test the ordinary download.
    await page.evaluate(() => delete window.showSaveFilePicker);
    let t = Date.now();
    const [download] = await Promise.all([page.waitForEvent("download", { timeout: 30000 }), page.keyboard.press("Control+s")]);
    await download.saveAs(path);
    const saving = Date.now() - t;
    await page.reload();
    await page.waitForSelector("body[data-ready]", { state: "attached", timeout: 15000 });
    check((await parts()) === 0, `${what}: the page is empty after reloading`);
    t = Date.now();
    await page.setInputFiles("#scene-file", path);
    await page.waitForFunction((n) => document.querySelectorAll("#parts li").length === n, before.parts.length, { timeout: 30000 });
    const opening = Date.now() - t;
    await page.waitForTimeout(1000);
    const after = await describe();
    const same = (a: unknown, b: unknown) => JSON.stringify(a) === JSON.stringify(b);
    check(same(before.parts, after.parts) && same(before.mates, after.mates), `${what}: the same parts and mates: ${after.parts.length}, ${after.mates.length}`);
    check(same(before.conflicts, after.conflicts), `${what}: the same conflicts: ${after.conflicts}`);
    check(same(before.toggles, after.toggles), `${what}: the same switches: ${after.toggles}`);
    check(same(before.meshes, after.meshes), `${what}: the same meshes: ${after.meshes}`);
    const error = (a: number[], b: number[]) => Math.max(...a.map((x, k) => Math.abs(x - b[k]!)));
    const moved = error(before.poses.flat(), after.poses.flat());
    check(moved < 0.01, `${what}: nothing has moved: ${moved.toFixed(4)}`);
    check(error(before.camera, after.camera) < 1e-6, `${what}: the same view`);
    check((await page.locator(".toast.error").count()) === 0, `${what}: no error messages`);
    console.log(`  ${what}: ${(statSync(path).size / 1e6).toFixed(1)} MB, saved in ${saving} ms, opened in ${opening} ms; ${await status()}`);
    return path;
  };

  for (const [i, file] of files.entries()) {
    const t = Date.now();
    await page.setInputFiles("#files", file);
    await page.waitForSelector("dialog.import button.primary:enabled", { timeout: 20000 });
    const summary = Date.now() - t;
    await shot(`dialog-${i}`);
    if (i === 0) {
      // The number of solids depends on what is considered to be negligible.
      const count = () => page.textContent("dialog.import .facts");
      const [thickness, before] = [page.locator("dialog.import input[type=number]").last(), await count()];
      const initial = await thickness.inputValue();
      await thickness.fill("0");
      await thickness.press("Tab");
      await page.waitForTimeout(300);
      check((await count()) !== before, `the summary is updated: ${before}; ${await count()}`);
      await thickness.fill(initial);
      await thickness.press("Tab");
      await page.waitForTimeout(300);
      check((await count()) === before, "the summary is restored");
    }
    await page.click("dialog.import button.primary");
    await page.waitForFunction((n) => document.querySelectorAll("#parts li").length > n, i, { timeout: 60000 });
    const body = Date.now() - t;
    await page.waitForTimeout(250);
    console.log(`  falling: ${await status()}`);
    await atRest();
    const rest = Date.now() - t;
    await shot(`primary-${i}`);
    await page.waitForFunction(() => !document.querySelector(".toast.info"), null, { timeout: 90000 });
    console.log(`  ${file.split("/").at(-1)}: summary ${summary} ms, body ${body} ms, at rest ${rest} ms, details ${Date.now() - t} ms`);
    await page.keyboard.press("f");
    await page.waitForTimeout(300);
    await shot(`complete-${i}`);
  }
  check((await parts()) === files.length, "every file became a body");
  check((await page.locator(".toast.error").count()) === 0, "no error messages");
  await atRest();
  await roundTrip("imported files");
  await shot("restored");

  if (files.length > 1) {
    // Lock the parts together by whatever faces are found in the view.
    await page.keyboard.press("4");
    await page.waitForSelector("#prompt:not([hidden])");
    const view = page.viewportSize()!;
    let picks = 0;
    await page.keyboard.down("Shift");
    for (let k = 0; k < 10; k++) {
      await page.mouse.click(view.width / 2 + 20 * k * Math.cos(k), view.height / 2 + 10 * k * Math.sin(k));
      await page.waitForTimeout(25);
    }
    await page.keyboard.up("Shift");
    const hint = await page.textContent("#prompt");
    check(hint!.includes("stationary"), "a modified click does nothing while mating");
    for (let k = 0; k < 400 && picks < 2; k++) {
      const [r, a] = [5 * Math.sqrt(k), k * 2.4];
      await page.mouse.click(view.width / 2 + 3.5 * r * Math.cos(a), view.height / 2 + 1.5 * r * Math.sin(a));
      await page.waitForTimeout(25);
      if (await page.locator("#mates li").count()) picks = 2;
      else if ((await page.textContent("#prompt"))!.includes("moving")) picks = 1;
    }
    check(picks === 2, "two parts can be locked");
    await atRest();
    await shot("locked");
    await page.locator("#mates li").getByText("Remove").click();
    check((await page.locator("#mates li").count()) === 0, "the mate is removed");
    await page.keyboard.press("f");
    await page.waitForTimeout(300);
  }

  // Pick up the last part, move it, and let it go.
  const box = (await page.locator("#view canvas").boundingBox())!;
  let [cx, cy] = [0, 0];
  await page.keyboard.down("Shift");
  for (let k = 0; k < 60 && !(await page.isVisible("#prompt")); k++) {
    // Search in a spiral from the center because the part may be not convex.
    cx = box.x + box.width / 2 + 4 * k * Math.cos(k);
    cy = box.y + box.height / 2 + 4 * k * Math.sin(k);
    await page.mouse.click(cx, cy);
    await page.waitForTimeout(40);
  }
  await page.keyboard.up("Shift");
  await page.waitForSelector("#prompt:not([hidden])", { timeout: 3000 });
  check((await page.textContent("#prompt"))!.startsWith("Shift+click: release"), "the part is held");
  for (let k = 1; k <= 20; k++) await page.mouse.move(cx + k * 8, cy - k * 9);
  await page.waitForTimeout(900);
  await shot("hanging");
  const turnedBefore = (await describe()).poses;
  await page.keyboard.press("Shift+KeyR");
  await page.waitForTimeout(900);
  const angles = (await describe()).poses.map((p, i) => {
    const w = p.slice(3).reduce((sum, x, k) => sum + x * turnedBefore[i]![3 + k]!, 0);
    return (2 * Math.acos(Math.min(Math.abs(w), 1)) * 180) / Math.PI;
  });
  check(Math.abs(Math.max(...angles) - 90) < 1, `the held part is turned: ${Math.max(...angles).toFixed(1)}°`);
  console.log(`  holding: ${await status()}`);
  await shot("held");
  await page.keyboard.press("Escape");
  await atRest();
  await shot("released");
  check((await page.locator("#prompt:not([hidden])").count()) === 0, "the part is released");

  const row = page.locator("#parts li.selected");
  const name = (await row.locator(".name").textContent())!;
  const click = async () => {
    await page.mouse.click(cx, cy);
    await page.waitForTimeout(100);
    return page.locator("#parts li.selected .name").allTextContents();
  };

  // Clearing the mass must not remove the part.
  await row.locator(".edit input").click();
  await page.keyboard.press("End");
  for (let k = 0; k < 8; k++) await page.keyboard.press("Backspace");
  await page.keyboard.type("5");
  await page.keyboard.press("Enter");
  await page.waitForTimeout(100);
  check((await row.locator(".mass").textContent()) === "5 g", "the mass can be edited");

  // Hidden parts are not in the way.
  await row.getByText("Hide").click();
  const behind = new Set<string>();
  for (let k = 0; k < 12; k++) {
    [cx, cy] = [box.x + box.width / 2 + 12 * k * Math.cos(k), box.y + box.height / 2 + 12 * k * Math.sin(k)];
    (await click()).forEach((n) => behind.add(n));
  }
  check(!behind.has(name), "a hidden part does not intercept clicks");
  await page.locator("#parts li", { hasText: name }).first().click();
  await page.locator("#parts li.selected").getByText("Hide").click();

  // Remove it while it is being held.
  await page.keyboard.press("f");
  await page.waitForTimeout(100);
  await page.keyboard.down("Shift");
  for (let k = 0; k < 60 && !(await page.isVisible("#prompt")); k++) {
    await page.mouse.click(box.x + box.width / 2 + 4 * k * Math.cos(k), box.y + box.height / 2 + 4 * k * Math.sin(k));
    await page.waitForTimeout(40);
  }
  await page.keyboard.up("Shift");
  await page.keyboard.press("Delete");
  await page.waitForTimeout(100);
  check((await parts()) === files.length - 1, "the held part is removed");
  check(!(await page.isVisible("#prompt")), "nothing remains in the hand");

  // Several files at once.
  const before = await parts();
  await page.setInputFiles("#files", [files[0]!, files[0]!]);
  for (let k = 0; k < 2; k++) {
    await page.waitForSelector("dialog.import button.primary:enabled", { timeout: 20000 });
    await page.click("dialog.import button.primary");
    await page.waitForTimeout(100);
  }
  await page.waitForFunction((n) => document.querySelectorAll("#parts li").length === n, before + 2, { timeout: 30000 });
  check(true, "two files are imported at once");
  await page.waitForFunction(() => !document.querySelector(".toast.info"), null, { timeout: 60000 });
  check((await page.locator(".toast.error").count()) === 0, "still no error messages");

  // A rectangular pin and a round hole.
  while (await parts()) {
    await page.locator("#parts li").first().click();
    await page.keyboard.press("Delete");
    await page.waitForTimeout(50);
  }
  // Drop them next to each other, looking from above.
  const look = (x: number) =>
    page.evaluate((x) => {
      const { navigation } = (window as unknown as Exposed).gerasim.viewer;
      const center = navigation.center.clone().set(x, 0, 0);
      navigation.look(center.clone().set(x + 30, -60, 70), center);
    }, x);
  const pair = makePinAndSocket();
  const pinPath = pair[1];
  for (const [k, file] of pair.entries()) {
    await look(400 * k);
    await page.setInputFiles("#files", file);
    await page.waitForSelector("dialog.import button.primary:enabled", { timeout: 20000 });
    await page.click("dialog.import button.primary");
    await page.waitForFunction((n) => document.querySelectorAll("#parts li").length === n, k + 1, { timeout: 30000 });
    await atRest();
  }
  await page.keyboard.press("Escape"); // Nothing is selected.
  await page.keyboard.press("f");
  await page.waitForTimeout(200);
  // Points are given in the coordinates of the models.
  const [socket, pin] = await page.evaluate(() => [...(window as unknown as Exposed).gerasim.viewer.bodies.keys()].slice(-2));
  const place = (id: number, point: number[]) =>
    page.evaluate(
      ([id, point]) => {
        const { viewer } = (window as unknown as Exposed).gerasim;
        const { group, origin } = viewer.bodies.get(id)!;
        const p = group.localToWorld(group.position.clone().fromArray(point.map((x, k) => x + origin[k]!)));
        const world = p.toArray();
        const box = viewer.canvas.getBoundingClientRect();
        p.project(viewer.camera);
        return { world, x: box.x + ((p.x + 1) / 2) * box.width, y: box.y + ((1 - p.y) / 2) * box.height };
      },
      [id, point] as [number, number[]],
    );

  // Zoom in on the pin, which is far from everything else.
  const distance = async (p: { world: number[] }) => {
    const camera = await page.evaluate(() => (window as unknown as Exposed).gerasim.viewer.camera.position.toArray());
    return Math.hypot(...camera.map((c, k) => c - p.world[k]!));
  };
  const target = await place(pin!, [0, 0, -1.5]);
  const initial = await distance(target);
  await page.mouse.move(target.x, target.y);
  for (let k = 0; k < 100; k++) {
    await page.mouse.wheel(0, -120);
    await page.waitForTimeout(15);
  }
  const zoomed = await place(pin!, [0, 0, -1.5]);
  const final = await distance(zoomed);
  check(final < 10, `a distant part can be zoomed in: ${initial.toFixed(0)} to ${final.toFixed(1)} mm`);
  for (let k = 0; k < 40; k++) {
    await page.mouse.wheel(0, 120);
    await page.waitForTimeout(15);
  }
  // Set the center there and turn around it.
  const mark = () => page.evaluate(() => (window as unknown as Exposed).gerasim.viewer.navigation.center.toArray());
  await page.mouse.click(target.x, target.y, { button: "middle" });
  await page.waitForTimeout(100);
  const pinAt = (await place(pin!, [0, 0, -1.5])).world;
  const away2 = Math.hypot(...(await mark()).map((c, k) => c - pinAt[k]!));
  check(away2 < 5, `middle click sets the center: ${away2.toFixed(1)} mm from the middle of the part`);
  const [range, orbitStart] = [await distance({ world: await mark() }), { x: 900, y: 500 }];
  await page.mouse.move(orbitStart.x, orbitStart.y);
  await page.mouse.down();
  await page.mouse.move(orbitStart.x + 200, orbitStart.y + 40, { steps: 5 });
  await page.mouse.up();
  check(Math.abs((await distance({ world: await mark() })) - range) < 1e-6, "the camera orbits the center");
  await shot("center");
  // What is being dragged becomes the center.
  const held = await place(pin!, [0, 0, -1.5]);
  await page.mouse.move(held.x, held.y);
  await page.mouse.down({ button: "right" });
  await page.waitForTimeout(100);
  await page.mouse.move(held.x + 150, held.y - 80, { steps: 5 });
  await page.mouse.up({ button: "right" });
  const center2 = await page.evaluate(() => {
    const { viewer } = (window as unknown as Exposed).gerasim;
    const [box, p] = [viewer.canvas.getBoundingClientRect(), viewer.navigation.center.clone().project(viewer.camera)];
    return [box.x + ((p.x + 1) / 2) * box.width, box.y + ((1 - p.y) / 2) * box.height];
  });
  const drift = Math.hypot(center2[0]! - held.x - 150, center2[1]! - held.y + 80);
  check(drift < 1, `the dragged point stays under the cursor and becomes the center: off by ${drift.toFixed(2)} pixels`);
  await page.keyboard.press("Escape");

  // Two buttons at once, released in the opposite order.
  const camera2 = () => page.evaluate(() => (window as unknown as Exposed).gerasim.viewer.camera.position.toArray());
  await page.mouse.move(700, 450);
  await page.mouse.down();
  await page.mouse.move(720, 450, { steps: 3 });
  await page.mouse.down({ button: "right" });
  await page.mouse.up();
  await page.mouse.up({ button: "right" });
  const released = await camera2();
  await page.mouse.move(900, 500, { steps: 3 });
  await page.waitForTimeout(100);
  check(String(await camera2()) === String(released), "the camera stops when the buttons are released");
  // A drag that ends before the simulation tells what is being dragged.
  const quickDrag = () =>
    page.evaluate(() => {
      const { canvas } = (window as unknown as Exposed).gerasim.viewer;
      const send = (type: string, x: number) => {
        const buttons = type === "pointerup" ? 0 : 2;
        canvas.dispatchEvent(new PointerEvent(type, { button: 2, buttons, clientX: x, clientY: 450, pointerId: 1 }));
      };
      canvas.setPointerCapture = () => {};
      send("pointerdown", 700);
      send("pointermove", 800);
      send("pointerup", 800);
      delete (canvas as Partial<HTMLElement>).setPointerCapture;
    });
  await quickDrag();
  await page.waitForTimeout(200);
  check(String(await camera2()) !== String(released), "a quick drag is not lost");
  // The answer comes after the camera has been moved elsewhere.
  const delayProbe = () =>
    page.evaluate(() => {
      const { navigation } = (window as unknown as Exposed).gerasim.viewer;
      const { probe } = navigation;
      navigation.probe = async (x, y) => {
        navigation.probe = probe;
        await new Promise((r) => setTimeout(r, 300));
        return probe(x, y);
      };
    });
  await delayProbe();
  await quickDrag();
  await look(0);
  const looked = await camera2();
  await page.waitForTimeout(600);
  check(String(await camera2()) === String(looked), "a late answer does not move the camera");
  // The next drag begins before the previous one takes effect, which moves the camera.
  await delayProbe();
  await quickDrag();
  await page.mouse.move(700, 450);
  await page.mouse.down({ button: "right" });
  await page.waitForTimeout(600);
  const pressed = await camera2();
  await page.mouse.move(800, 450, { steps: 3 });
  await page.waitForTimeout(100);
  await page.mouse.up({ button: "right" });
  check(String(pressed) !== String(looked) && String(await camera2()) !== String(pressed), "consecutive drags work");
  // None of the drags is lost, even if the answers come after all of them have ended.
  const shifts: number[] = [];
  for (const count of [1, 2]) {
    await look(0);
    const from = await camera2();
    await delayProbe();
    for (let k = 0; k < count; k++) await quickDrag();
    await page.waitForTimeout(600);
    shifts.push(Math.hypot(...(await camera2()).map((c, k) => c - from[k]!)));
  }
  check(Math.abs(shifts[1]! / shifts[0]! - 2) < 0.2, `two quick drags are twice as long as one: ${shifts}`);
  await look(0);

  // The parts are too far from each other to be picked in one view, so look at each of them.
  await look(0);
  await page.waitForTimeout(50);
  const camera = await page.evaluate(() => (window as unknown as Exposed).gerasim.viewer.camera.position.toArray());
  const center = (await place(socket!, [0, 0, 6])).world;
  const away = Math.atan2(center[1]! - camera[1]!, center[0]! - camera[0]!);
  const wall = await place(socket!, [0.5 * Math.cos(away), 0.5 * Math.sin(away), 5.8]);
  await page.click("#coaxial");
  // The pose may have just changed.
  const offset = await page.evaluate((id) => {
    const { viewer } = (window as unknown as Exposed).gerasim;
    const { position } = viewer.bodies.get(id)!.group;
    viewer.fit([id]);
    const before = viewer.navigation.center.x;
    position.x += 100;
    viewer.fit([id]);
    position.x -= 100;
    return viewer.navigation.center.x - before;
  }, socket!);
  check(Math.abs(offset - 100) < 1e-3, `the camera finds a part that has just moved: ${offset.toFixed(3)}`);
  // The list of parts must not cover it. The outline is estimated by the vertices.
  const [rightmost, panel] = await page.evaluate(() => {
    const { viewer } = (window as unknown as Exposed).gerasim;
    viewer.fit();
    viewer.camera.updateMatrixWorld();
    const box = viewer.canvas.getBoundingClientRect();
    const xs = [...viewer.bodies.values()].flatMap(({ meshes }) =>
      meshes.flatMap((mesh) => {
        const { position } = mesh.geometry.attributes;
        return Array.from({ length: position!.count }, (_, k) => {
          const p = viewer.camera.position.clone().fromBufferAttribute(position as never, k);
          return box.x + ((mesh.localToWorld(p).project(viewer.camera).x + 1) / 2) * box.width;
        });
      }),
    );
    return [Math.max(...xs), document.querySelector("#side")!.getBoundingClientRect().left] as const;
  });
  check(rightmost < panel, `the panel does not cover the parts: ${rightmost.toFixed(0)}, ${panel.toFixed(0)}`);
  await look(0);
  // The marks of the features are not a part of the body.
  const fitted = (id: number) =>
    page.evaluate((id) => {
      const { viewer } = (window as unknown as Exposed).gerasim;
      viewer.fit([id]);
      return [viewer.bodies.get(id)!.group.children.length, viewer.camera.position.distanceTo(viewer.navigation.center)] as const;
    }, id);
  const unmarked = await fitted(socket!);
  await look(0);
  await page.mouse.move(wall.x, wall.y);
  await page.waitForTimeout(300);
  const marked = await fitted(socket!);
  check(marked[0] > unmarked[0] && Math.abs(marked[1] - unmarked[1]) < 1e-6, `the marks do not affect the view: ${marked}; ${unmarked}`);
  await look(0);
  await page.mouse.click(wall.x, wall.y);
  await page.waitForFunction(() => document.querySelector("#prompt")!.textContent!.includes("moving"), null, { timeout: 3000 });
  await look(400);
  await page.waitForTimeout(50);
  const end = await place(pin!, [0, 0, 5]);
  await page.mouse.move(end.x, end.y);
  await page.waitForTimeout(200);
  await shot("coaxial-picking");
  await page.mouse.click(end.x, end.y);
  await page.waitForSelector("#mates li", { timeout: 3000 });
  await page.waitForTimeout(300);
  await atRest();
  await look(0);
  await page.waitForTimeout(50);
  await shot("coaxial");
  const [tip, head, bottom] = [await place(pin!, [0, 0, 5]), await place(pin!, [0, 0, 0]), await place(socket!, [0, 0, 0])];
  const off = Math.hypot(tip.world[0]! - bottom.world[0]!, tip.world[1]! - bottom.world[1]!);
  check(off < 0.01, `the pin is in the axis of the hole: ${off.toFixed(4)} mm`);
  const height = head.world[2]! - bottom.world[2]!;
  check(Math.abs(height - 6) < 0.02 && tip.world[2]! < head.world[2]!, `the pin is inserted: ${height.toFixed(3)} mm`);

  // The contacts are visible: the socket rests on the ground.
  const red = async () => {
    const image = (await page.screenshot()).toString("base64");
    return page.evaluate(async (image) => {
      const bitmap = await createImageBitmap(await (await fetch(`data:image/png;base64,${image}`)).blob());
      const context = new OffscreenCanvas(bitmap.width, bitmap.height).getContext("2d")!;
      context.drawImage(bitmap, 0, 0);
      const { data } = context.getImageData(0, 100, bitmap.width, bitmap.height - 100);
      let count = 0;
      for (let i = 0; i < data.length; i += 4) count += +(data[i]! > 200 && data[i + 1]! < 90 && data[i + 2]! < 90);
      return count;
    }, image);
  };
  const without = await red();
  await page.click("#contacts");
  await page.locator("#parts li .name").first().click(); // Something has to wake it up.
  await page.locator("#parts li .edit input").fill("0.6");
  await page.keyboard.press("Enter");
  await page.waitForTimeout(400);
  await shot("contacts");
  const points = (await red()) - without;
  check(points > 60, `the contacts are visible: ${points} pixels`);
  await page.click("#contacts");
  await page.waitForTimeout(100);
  check(Math.abs((await red()) - without) < 10, "the contacts are hidden");
  await page.keyboard.press("Escape");
  await atRest();

  // A mate that cannot hold is marked even if nothing moves.
  const toggleFixed = async () => {
    for (const k of [0, 1]) {
      await page.locator("#parts li .name").nth(k).click();
      await page.locator("#parts li").nth(k).locator("button").first().click();
    }
    await page.keyboard.press("Escape");
  };
  const flip = page.locator("#mates li button").first();
  const conflicts = (count: number) =>
    page.waitForFunction((n) => document.querySelectorAll("#mates li.conflict").length === n, count, { timeout: 2000 });
  await toggleFixed();
  await flip.click();
  await conflicts(1);
  await flip.click();
  await conflicts(0);
  await toggleFixed();
  check(true, "a mate that cannot hold is marked");
  await atRest();

  // Saved scenes, now with mates.
  const saved = await roundTrip("mated parts");
  const item = (k: number) => page.locator("#parts li").nth(k);
  await item(0).locator(".name").click();
  // Fixing a part makes the hand let it go even if it is only being picked up.
  await page.evaluate(() => {
    const { viewer } = (window as unknown as Exposed).gerasim;
    viewer.fit([...viewer.bodies.keys()].slice(0, 1));
  });
  await page.waitForTimeout(100);
  const promptHidden = () => page.evaluate(() => document.querySelector<HTMLElement>("#prompt")!.hidden === true);
  const pickUpFirst = (toggles: number) =>
    page.evaluate((toggles) => {
      const { viewer } = (window as unknown as Exposed).gerasim;
      const box = viewer.canvas.getBoundingClientRect();
      const { x, y } = viewer.bodies.values().next().value!.group.position.clone().project(viewer.camera);
      const [clientX, clientY] = [box.x + ((x + 1) / 2) * box.width, box.y + ((1 - y) / 2) * box.height];
      viewer.canvas.dispatchEvent(new PointerEvent("pointerdown", { button: 0, buttons: 1, shiftKey: true, clientX, clientY }));
      for (let k = 0; k < toggles; k++) document.querySelector<HTMLElement>("#parts li.selected button")!.click();
    }, toggles);
  await pickUpFirst(2);
  await page.waitForTimeout(300);
  check(await promptHidden(), "a part that has been fixed is not held");
  await pickUpFirst(0);
  await page.waitForTimeout(300);
  check(!(await promptHidden()), "it can be picked up again");
  await page.keyboard.press("Escape");
  await item(0).locator(".name").click();
  await item(0).locator("button").nth(0).click(); // Fix.
  await item(1).locator(".name").click();
  await item(1).locator("button").nth(0).click(); // Fix.
  await item(1).locator("button").nth(1).click(); // Hide.
  await page.keyboard.press("f");
  const fittedToSelected = await camera2();
  await page.keyboard.press("Escape");
  await page.keyboard.press("f");
  const jump = Math.hypot(...(await camera2()).map((c, k) => c - fittedToSelected[k]!));
  check(jump < 1e-3, `the camera does not look at what is hidden: ${jump}`);
  await flip.click();
  await conflicts(1);
  await page.click("#pause");
  await roundTrip("fixed, hidden, paused");
  // Chrome lets the user choose the file; use one that is private to the page instead.
  const direct = await page.evaluate(async () => {
    const directory = await navigator.storage.getDirectory();
    const handle = await directory.getFileHandle("chosen.gerasim", { create: true });
    window.showSaveFilePicker = async () => handle;
    document.querySelector<HTMLElement>("#save")!.click();
    for (let k = 0; k < 50 && !(await handle.getFile()).size; k++) await new Promise((r) => setTimeout(r, 100));
    return (await handle.getFile()).size;
  });
  check(direct > 1000, `saved into the chosen file: ${direct} bytes`);
  await shot("restored-mates");
  // The page does not respond while the scene is being replaced.
  await page.evaluate(() => {
    const states: boolean[] = [];
    Object.assign(window, { states });
    new MutationObserver(() => states.push(document.body.inert === true)).observe(document.body, { attributeFilter: ["inert"] });
  });
  await page.setInputFiles("#scene-file", saved);
  await page.click("dialog.confirm button.primary", { timeout: 10000 });
  await page.waitForFunction(() => !document.querySelector("dialog.confirm") && !document.querySelector(".toast.info"), null, { timeout: 10000 });
  check((await parts()) === 2 && (await page.locator("#mates li").count()) === 1, "the opened scene replaces the current one");
  const states = await page.evaluate(() => (window as unknown as { states: boolean[] }).states);
  check(String(states) === "true,false", `the page is inert in the meantime: ${states}`);
  // A value that is still being typed is saved too.
  await page.locator("#parts li .name").first().click();
  await page.locator("#parts li .edit input").fill("7");
  await page.evaluate(() => delete window.showSaveFilePicker);
  const [draft] = await Promise.all([page.waitForEvent("download", { timeout: 30000 }), page.keyboard.press("Control+s")]);
  const { decode, encode } = await import("../src/scene.ts");
  const draftScene = await decode(new Blob([readFileSync(await draft.path())]));
  // Selecting the number with a double click must not affect the view.
  const steady = await camera2();
  await page.locator("#parts li .name").first().click();
  await page.locator("#parts li .edit input").dblclick();
  check(String(await camera2()) === String(steady), "a double click on the mass does not move the camera");
  // The keys work after a number has been entered.
  await page.locator("#parts li .edit input").press("Enter");
  await page.keyboard.press("c");
  check((await page.getAttribute("#contacts", "aria-pressed")) === "true", "the shortcuts work after entering a mass");
  await page.keyboard.press("c");
  check(draftScene.bodies[0]!.mass === 7, `the last edit is saved: ${draftScene.bodies[0]!.mass} g`);
  await page.locator("#mates li button").last().click();
  check((await page.locator("#mates li").count()) === 0, "a restored mate can be removed");
  // A scene and another part are dropped together.
  await page.evaluate(
    ([scene, step]) => {
      const dataTransfer = new DataTransfer();
      const bytes = Uint8Array.from(atob(scene!), (c) => c.charCodeAt(0));
      dataTransfer.items.add(new File([step!], "extra.step"));
      dataTransfer.items.add(new File([bytes], "saved.gerasim"));
      const init = { dataTransfer, clientX: 700, clientY: 500, bubbles: true, cancelable: true };
      window.dispatchEvent(new DragEvent("drop", init));
    },
    [readFileSync(saved).toString("base64"), readFileSync(pinPath!, "latin1")],
  );
  await page.click("dialog.confirm button.primary", { timeout: 10000 });
  await page.click("dialog.import button.primary:enabled", { timeout: 20000 });
  await page.waitForFunction(() => document.querySelectorAll("#parts li").length === 3, null, { timeout: 20000 });
  check((await page.locator("#mates li").count()) === 1, "a scene and a model can be dropped together");
  await page.waitForFunction(() => !document.querySelector(".toast.info"), null, { timeout: 20000 });
  await page.locator("#parts li .name").getByText("extra").click();
  await page.keyboard.press("Delete");

  // The solids that belong to the assembly itself are separate from its components.
  const assembly = `${mkdtempSync(`${tmpdir()}/gerasim-`)}/assembly.step`;
  writeFileSync(assembly, ASSEMBLY);
  await page.setInputFiles("#files", assembly);
  await page.waitForSelector("dialog.import button.primary:enabled", { timeout: 20000 });
  const options = await page.locator("dialog.import .option").allTextContents();
  check(options.includes("Per component (3)"), `components are counted: ${options.slice(-2).join(", ")}`);
  await page.locator("dialog.import").getByText("Cancel").click();

  // A layer that covers an opening is a part of the body, and the one that surrounds it is not.
  const masses: number[] = [];
  for (const file of makeLayers()) {
    const count = await parts();
    await page.setInputFiles("#files", file);
    await page.click("dialog.import button.primary:enabled", { timeout: 20000 });
    await page.waitForFunction((n) => document.querySelectorAll("#parts li").length > n, count, { timeout: 20000 });
    await page.waitForFunction(() => !document.querySelector(".toast.info"), null, { timeout: 20000 });
    await page.locator("#parts li .name").last().click();
    masses.push(await page.locator("#parts li .edit input").evaluate((e) => (e as HTMLInputElement).valueAsNumber));
    await page.keyboard.press("Delete");
  }
  const difference = 1000 * (masses[0]! - masses[1]!);
  check(Math.abs(difference - Math.PI * 64 * 0.05) < 1, `the cover is solid, and the ring is not: ${difference.toFixed(1)} mg`);

  // A scene that cannot be restored leaves the current one alone.
  const damaged = await decode(new Blob([readFileSync(saved)]));
  damaged.mates[0]!.bodies[1] = 100;
  const damagedPath = `${mkdtempSync(`${tmpdir()}/gerasim-`)}/damaged.gerasim`;
  writeFileSync(damagedPath, Buffer.from(await (await encode(damaged)).arrayBuffer()));
  await page.setInputFiles("#scene-file", damagedPath);
  await page.click("dialog.confirm button.primary", { timeout: 10000 });
  await page.waitForSelector(".toast.error", { timeout: 5000 });
  await atRest();
  check((await parts()) === 2, "a scene that cannot be restored does not replace the current one");
  const poses = (await describe()).poses;
  const heights = poses.map((p) => p[2]!);
  check(poses.length === 2 && heights.every((z) => z > 0), `the parts are where they were: ${heights}`);
  await page.locator(".toast.error").click();
  await page.waitForFunction(() => !document.querySelector(".toast.error"), null, { timeout: 15000 });
  // So do wrong files.
  const wrong = `${mkdtempSync(`${tmpdir()}/gerasim-`)}/wrong.gerasim`;
  writeFileSync(wrong, "ISO-10303-21;");
  await page.setInputFiles("#scene-file", wrong);
  const complaint = await page.textContent(".toast.error", { timeout: 5000 });
  check(complaint!.includes("not a valid scene") && (await parts()) === 2, `a wrong file is rejected: ${complaint}`);

  // A server that does not send the headers.
  const plain = createServer((request, response) => {
    const path = `dist${request.url === "/" ? "/index.html" : request.url}`;
    const types: Record<string, string> = { html: "text/html", js: "text/javascript", css: "text/css" };
    response.setHeader("Content-Type", types[path.split(".").at(-1)!] ?? "application/octet-stream");
    createReadStream(path).on("error", () => response.destroy()).pipe(response);
  }).listen(PORT + 1);
  const other = await browser.newPage();
  await other.goto(`http://localhost:${PORT + 1}/`);
  const message = await other.textContent(".toast.fatal", { timeout: 5000 });
  check(message!.startsWith("Cannot start"), "missing headers are reported");
  plain.close();
} catch (error) {
  check(false, String(error));
} finally {
  await browser.close();
  server.kill();
}
process.exit(failed ? 1 : 0);
