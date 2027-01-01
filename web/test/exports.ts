// Tests the files for 3D printing that the built application makes.

import { readFileSync, writeFileSync } from "node:fs";
import { inflateRawSync } from "node:zlib";
import type { ItemMesh, ModelInfo } from "../src/model.ts";
import { MeshFile, initSync } from "../src/wasm/gerasim_wasm.js";
import { BODY, type Exposed, PROMPT, box, check, kernel, run, save, saveText, shot } from "./browser.ts";

initSync({ module: readFileSync("src/wasm/gerasim_wasm_bg.wasm") });

/** A plate with a hole, two pegs, one of which is a mirror image of the other one, and a sheet. */
function makeAssembly(): string {
  const document = kernel.createXCAFDocument();
  const root = document.addShape(kernel.makeCompound([]), { name: "kit", assembly: true });
  const add = (name: string, shape: ReturnType<typeof box>) => document.addChild(root, shape, { name });
  add("plate", kernel.cut(box([40, 30, 5], [100, 100, 50]), kernel.translate(kernel.makeCylinder(4, 20), 120, 115, 40)));
  add("peg", kernel.translate(kernel.makeCylinder(3, 20), 200, 100, 50));
  add("peg", kernel.translate(kernel.makeCone(5, 3, 10), 250, 100, 50));
  add('a/b "c" & <d>', box([10, 10, 10], [300, 100, 50]));
  return saveText("kit.step", document.exportSTEP());
}

/** The contents of an archive; the checksums are verified by the other tools. */
function unzip(data: Buffer): Map<string, Buffer> {
  const end = data.lastIndexOf(Buffer.from([0x50, 0x4b, 5, 6]));
  const out = new Map<string, Buffer>();
  let at = data.readUInt32LE(end + 16);
  for (let k = 0; k < data.readUInt16LE(end + 10); k++) {
    const [size, length, local] = [data.readUInt32LE(at + 20), data.readUInt16LE(at + 28), data.readUInt32LE(at + 42)];
    const from = local + 30 + data.readUInt16LE(local + 26) + data.readUInt16LE(local + 28);
    out.set(data.toString("utf8", at + 46, at + 46 + length), inflateRawSync(data.subarray(from, from + size)));
    at += 46 + length;
  }
  return out;
}

interface Solid {
  name: string;
  volume: number;
  size: string;
  triangles: number;
  isClosed: boolean;
}

/** Reads a 3MF file the way it is imported. */
function read(data: Buffer): { solids: Solid[]; low: string } {
  const file = new MeshFile(data, false);
  file.recognize();
  const info: ModelInfo = JSON.parse(file.info());
  const solids = info.items.map((item, i): Solid => {
    const { positions: p, indices } = file.mesh(i) as unknown as ItemMesh;
    let volume = 0;
    for (let t = 0; t < indices.length; t += 3) {
      const [a, b, c] = [indices[t]! * 3, indices[t + 1]! * 3, indices[t + 2]! * 3];
      for (let k = 0; k < 3; k++) {
        const [u, v] = [(k + 1) % 3, (k + 2) % 3];
        volume += (p[a + k]! * (p[b + u]! * p[c + v]! - p[b + v]! * p[c + u]!)) / 6;
      }
    }
    const extent = [0, 1, 2].map((k) => {
      const own = p.filter((_, i) => i % 3 === k);
      return (own.reduce((x, y) => Math.max(x, y)) - own.reduce((x, y) => Math.min(x, y))).toFixed(1);
    });
    const name = info.nodes.find((n) => n.items.includes(i))?.name ?? item.name;
    return { name, volume, size: extent.join("×"), triangles: indices.length / 3, isClosed: item.solid };
  });
  return { solids, low: info.lo.map((x) => Math.abs(x).toFixed(3)).join() };
}

const describe = ({ solids }: ReturnType<typeof read>) => solids.map((s) => `${s.name}: ${s.volume.toFixed(1)} mm³, ${s.size}, ${s.triangles} triangles, ${s.isClosed ? "closed" : "open"}`).join("; ");
const near = (a: number, b: number) => Math.abs(a / b - 1) < 4e-3;
const PLATE = 40 * 30 * 5 - Math.PI * 16 * 5;
const PEG = Math.PI * 9 * 20;
const CONE = (Math.PI * 10 * (25 + 15 + 9)) / 3;

await run(4188, async (page) => {
  // The dialog of the system cannot be used by the tests.
  await page.evaluate(() => Reflect.deleteProperty(window, "showSaveFilePicker"));
  const row = (name: string, n = 0) => page.locator("#parts li", { has: page.locator(".name", { hasText: name }) }).nth(n);
  const download = async () => {
    const [file] = await Promise.all([page.waitForEvent("download", { timeout: 30000 }), page.click("#export")]);
    if (process.env["SHOTS"]) writeFileSync(`${process.env["SHOTS"]}/${file.suggestedFilename()}`, readFileSync(await file.path()));
    await page.waitForFunction(() => !document.querySelector("#toasts")!.textContent!.includes("Exporting"), null, { timeout: 15000 });
    return { name: file.suggestedFilename(), data: readFileSync(await file.path()) };
  };
  await page.keyboard.press("Space");
  check(await page.isDisabled("#export"), "there is nothing to export");
  await page.setInputFiles("#files", makeAssembly());
  await page.locator("dialog.import button.primary:enabled").waitFor({ timeout: 20000 });
  await page.locator("dialog.import").getByText("Single").click();
  await page.click("dialog.import button.primary");
  await page.waitForSelector(BODY, { timeout: 20000 });
  await page.waitForFunction(() => !document.querySelector(".toast.info"), null, { timeout: 20000 });

  // One part of the assembly.
  await row("plate").click();
  const plate = await download();
  const one = read(plate.data);
  check(plate.name === "plate.3mf" && one.solids.length === 1, `one file: ${plate.name}`);
  check(one.solids[0]!.isClosed && near(one.solids[0]!.volume, PLATE), `its shape is precise: ${describe(one)}, ${PLATE.toFixed(1)} mm³ expected`);
  check(one.low === "0.000,0.000,0.000", `it is at the origin: ${one.low}`);
  await shot(page, "export");

  // Several of them, and the names have to be different.
  await row("peg", 0).click({ modifiers: ["Control"] });
  await row("peg", 1).click({ modifiers: ["Control"] });
  await row("a/b").click({ modifiers: ["Control"] });
  const all = await download();
  const files = unzip(all.data);
  check(all.name === "kit parts.zip" && [...files.keys()].join() === "plate.3mf,peg.3mf,peg (2).3mf,a_b _c_ & _d_.3mf", `an archive: ${all.name}, ${[...files.keys()]}`);
  const contents = [...files.values()].map(read);
  const volumes = contents.map((c) => c.solids[0]!.volume);
  check([PLATE, PEG, CONE, 1000].every((v, i) => near(v, volumes[i]!)), `the parts: ${contents.map(describe).join("; ")}`);
  check(contents.every((c) => c.solids.every((s) => s.isClosed)), "they are closed");
  check(contents[3]!.solids[0]!.name === 'a/b "c" & <d>', `the name is the same: ${contents[3]!.solids[0]!.name}`);

  // The whole body is one object, no matter how it lies.
  await page.keyboard.press("Escape");
  await row("kit").click();
  const whole = await download();
  const body = read(whole.data);
  check(whole.name === "kit.3mf" && body.solids.length === 4, `the whole assembly: ${whole.name}, ${describe(body)}`);

  // The original is not there after a scene is opened.
  const [scene] = await Promise.all([page.waitForEvent("download", { timeout: 20000 }), page.click("#save")]);
  await page.setInputFiles("#scene-file", saveText("kit.gerasim", readFileSync(await scene.path())));
  await page.click("dialog.confirm button.primary", { timeout: 10000 });
  await page.waitForFunction(() => !document.querySelector("dialog.confirm"), null, { timeout: 10000 });
  await row("plate").click();
  const coarse = read((await download()).data);
  const notice = await page.locator(".toast", { hasText: "accurate to" }).textContent();
  check(coarse.solids[0]!.isClosed && coarse.solids[0]!.triangles < one.solids[0]!.triangles, `less accurate: ${describe(coarse)}; ${notice}`);

  // Every file has the orientation of its original, even if the part has been turned before it was glued to something else.
  await page.keyboard.press("Control+a");
  await page.keyboard.press("Delete");
  for (const [k, file] of save({ slab: box([60, 60, 5], [0, 0, 0]), bar: box([30, 10, 2], [0, 0, 0]) }).entries()) {
    await page.setInputFiles("#files", file);
    await page.click("dialog.import button.primary:enabled", { timeout: 20000 });
    await page.waitForFunction((n) => document.querySelectorAll("#parts li.body").length === n, k + 1, { timeout: 20000 });
  }
  await page.waitForFunction(() => !document.querySelector(".toast.info"), null, { timeout: 20000 });
  await page.keyboard.press("Space");
  // It is not where it has been anymore if it is still falling when it is clicked.
  await page.waitForFunction(() => {
    const { viewer } = (window as unknown as Exposed).gerasim;
    const state = window as unknown as { lowest?: number };
    const { z } = viewer.boxes([...viewer.pieces.keys()].at(-1)!)[0]!.min;
    const isResting = Math.abs(z - (state.lowest ?? Infinity)) < 1e-3;
    state.lowest = z;
    return isResting;
  }, null, { polling: 300, timeout: 20000 });
  const spot = await page.evaluate(() => {
    const { viewer } = (window as unknown as Exposed).gerasim;
    viewer.fit();
    const { min, max } = viewer.boxes([...viewer.pieces.keys()].at(-1)!)[0]!;
    const at = min.clone().lerp(max, 0.5).setZ(max.z).project(viewer.camera);
    const area = viewer.canvas.getBoundingClientRect();
    return [area.x + ((at.x + 1) / 2) * area.width, area.y + ((1 - at.y) / 2) * area.height] as const;
  });
  await page.keyboard.down("Shift");
  await page.mouse.click(...spot);
  await page.keyboard.up("Shift");
  await page.waitForSelector(PROMPT, { timeout: 15000 });
  await page.keyboard.press("Shift+KeyR");
  await page.mouse.move(spot[0], spot[1] - 200, { steps: 10 });
  await page.waitForTimeout(1200);
  await page.keyboard.press("Space");
  await page.keyboard.press("Escape");
  const height = await page.evaluate(() => {
    const { viewer } = (window as unknown as Exposed).gerasim;
    const { min, max } = viewer.boxes([...viewer.pieces.keys()].at(-1)!)[0]!;
    return max.z - min.z;
  });
  check(height > 5, `the bar has been turned: its height is ${height.toFixed(1)} mm`);
  await page.keyboard.press("Control+a");
  await page.keyboard.press("Shift+G");
  await page.waitForFunction(() => document.querySelector("#part-count")!.textContent === "1", null, { timeout: 15000 });
  const glued = await download();
  check(glued.name === "slab and 1 more.3mf" && read(glued.data).solids.length === 2, `both of them: ${glued.name}`);
  await page.keyboard.press("Escape");
  for (let k = 0; k < 2; k++) await row("bar").click();
  const bar = read((await download()).data);
  check(bar.solids[0]!.size === "30.0×10.0×2.0", `its original orientation: ${describe(bar)}`);
  check((await page.locator(".toast.error, .toast.fatal").count()) === 0, "no error messages");
});
