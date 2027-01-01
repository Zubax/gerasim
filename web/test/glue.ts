// Tests how bodies are glued together and split again.

import { readFileSync } from "node:fs";
import { decode } from "../src/scene.ts";
import { BODY, type Exposed, PROMPT, box, check, kernel, run, save, saveText, shot } from "./browser.ts";

/** Two groups of parts that stand in a row: a panel and a leaf; a table, a base, and a bolt that consists of two solids. */
function makeAssembly(): string {
  const document = kernel.createXCAFDocument();
  const root = document.addShape(kernel.makeCompound([]), { name: "stand", assembly: true });
  const group = (name: string, parts: Record<string, ReturnType<typeof box>>) => {
    const node = document.addShape(kernel.makeCompound([]), { name, assembly: true });
    for (const [name, shape] of Object.entries(parts)) document.addReference(node, document.addShape(shape, { name }), { name });
    document.addReference(root, node, { name });
  };
  const at = (k: number) => box([20, 20, 20], [30 * k, 0, 0]);
  group("lid", { panel: at(0), leaf: at(1) });
  group("frame", { table: at(2), base: at(3), bolt: kernel.makeCompound([box([20, 9, 20], [120, 0, 0]), box([20, 9, 20], [120, 11, 0])]) });
  return saveText("assembly.step", document.exportSTEP());
}

/** A post on a plate, and a peg with a head. They are placed such that nothing touches anything. */
function makeModels(): string[] {
  const document = kernel.createXCAFDocument();
  const root = document.addShape(kernel.makeCompound([]), { name: "stand", assembly: true });
  document.addChild(root, box([60, 40, 5], [0, 0, 0]), { name: "plate" });
  document.addChild(root, box([10, 10, 30], [5, 5, 5]), { name: "post" });
  const peg = kernel.makeCompound([box([6, 6, 20], [0, 0, 0]), box([12, 12, 4], [-3, -3, 20])]);
  return [saveText("stand.step", document.exportSTEP()), ...save({ peg })];
}

await run(4186, async (page) => {
  const [stand, peg] = makeModels();
  const bodies = () => page.locator("#part-count").textContent().then(Number);
  const expectBodies = async (count: number, what: string) => {
    for (let k = 0; k < 60 && (await bodies()) !== count; k++) await page.waitForTimeout(50);
    check((await bodies()) === count, `${what}: ${await bodies()}`);
  };
  const load = async (file: string, split: string, count: number) => {
    await page.setInputFiles("#files", file);
    await page.locator("dialog.import button.primary:enabled").waitFor({ timeout: 20000 });
    await page.locator("dialog.import").getByText(split).click();
    await page.click("dialog.import button.primary");
    await expectBodies(count, "imported");
    await page.waitForFunction(() => !document.querySelector(".toast.info"), null, { timeout: 20000 });
  };
  const rows = () =>
    page.locator(BODY).evaluateAll((all) =>
      all.map((row) => [row.querySelector(".name")!.textContent, row.querySelector(".glue") ? "glued" : "", ...["selected", "fixed"].filter((c) => row.classList.contains(c))].filter(Boolean).join(" ")).join(", "),
    );
  const expectRows = async (expected: string, what: string) => {
    for (let k = 0; k < 40 && (await rows()) !== expected; k++) await page.waitForTimeout(50);
    check((await rows()) === expected, `${what}: ${await rows()}`);
  };
  const row = (name: string) => page.locator(BODY, { has: page.locator(".name", { hasText: name }) });
  /** Where some points of every piece are, in the order of importing. */
  const places = () =>
    page.evaluate(() => {
      const { pieces } = (window as unknown as Exposed).gerasim.viewer;
      const all = [...pieces.values()].map(({ group, boxes }) => {
        group.updateWorldMatrix(true, false);
        const { min, max } = [...boxes.values()][0]!;
        return [min, max].flatMap((p) => p.clone().applyMatrix4(group.matrixWorld).toArray());
      });
      // They are recognized by the shapes, because they are made again.
      const size = ([a, b, c, d, e, f]: number[]) => Math.hypot(a! - d!, b! - e!, c! - f!);
      return all.sort((a, b) => size(a) - size(b));
    });
  const distance = (a: number[][], b: number[][]) => Math.max(...a.flatMap((p, i) => p.map((x, k) => Math.abs(x - b[i]![k]!))));
  /** The simulation may be slow to answer. */
  const expectPlaces = async (expected: number[][], what: string) => {
    await page.waitForTimeout(100);
    const found = await places();
    check(found.length === expected.length && distance(found, expected) < 2e-3, `${what}: ${distance(found, expected).toFixed(5)} mm`);
  };
  const field = (name: string) => page.locator(`#properties .${name} input`);
  const isEnabled = async () => [await page.isEnabled("#glue"), await page.isEnabled("#split")].join();
  const material = async (name: string, text: string) => {
    await row(name).click();
    await field("material").fill(text);
    await field("material").press("Enter");
    await page.waitForTimeout(100);
  };

  // Everything stays where it is while the parts are being glued.
  await page.keyboard.press("Space");
  await load(stand!, "Per solid", 2);
  await load(peg!, "Single", 3);
  check((await isEnabled()) === "false,false", "there is nothing to glue");
  await material("plate", "steel");
  await material("post", "abs");
  check((await isEnabled()) === "false,false", "there is nothing to glue it to, and nothing to split");
  await row("peg").click();
  check((await isEnabled()) === "false,true", "what consists of several parts can be split");
  // Let them fall, such that the parts of one file do not fit together anymore.
  await page.keyboard.press("Space");
  await page.waitForFunction(() => document.querySelector<HTMLElement>("#status")!.hidden, null, { timeout: 20000 });
  await page.keyboard.press("Space");
  const start = await places();
  const masses = () => page.locator(`${BODY} .mass`).allTextContents().then(String);
  const before = await masses();
  await page.keyboard.press("Control+a");
  check((await isEnabled()) === "true,true", "several bodies can be glued");
  await page.click("#glue");
  await expectBodies(1, "all of them are glued");
  await expectRows("plate glued selected, post glued selected, peg glued selected", "every piece stays in its file");
  await expectPlaces(start, "nothing has moved");
  await shot(page, "glued");
  check((await masses()) === before, `the masses are the same: ${await masses()}`);
  check((await field("material").inputValue()) === "" && (await field("density-field").getAttribute("placeholder")) === "Various", "the materials are different");

  // A click selects the whole body first, and then what is inside of it.
  await page.keyboard.press("Escape");
  await row("post").click();
  await expectRows("plate glued selected, post glued selected, peg glued selected", "the whole body is selected");
  await row("post").click();
  await expectRows("plate glued, post glued selected, peg glued", "only the piece is");
  check((await isEnabled()) === "false,true", "it can be split off on its own");
  await page.keyboard.press("p");
  await expectBodies(2, "split off");
  await expectRows("plate glued, post selected, peg glued", "the others are still glued");
  await expectPlaces(start, "nothing has moved");
  check((await masses()) === before, `the masses are the same: ${await masses()}`);
  await page.keyboard.press("Control+z");
  await expectBodies(1, "undone");
  await expectRows("plate glued, post glued selected, peg glued", "it is glued again");

  // It moves as a whole, and it can be split at another place.
  await page.keyboard.press("Escape");
  await page.keyboard.press("Space");
  await page.keyboard.down("Shift");
  const spot = await page.evaluate(() => {
    const { viewer } = (window as unknown as Exposed).gerasim;
    const area = viewer.canvas.getBoundingClientRect();
    const { min, max } = viewer.boxes([...viewer.pieces.keys()][0]!)[0]!;
    const at = min.clone().lerp(max, 0.6).setZ(max.z).project(viewer.camera);
    return [area.x + ((at.x + 1) / 2) * area.width, area.y + ((1 - at.y) / 2) * area.height] as const;
  });
  await page.mouse.click(...spot);
  await page.keyboard.up("Shift");
  await page.waitForSelector(PROMPT, { timeout: 3000 });
  await page.keyboard.press("Shift+KeyR");
  await page.mouse.move(spot[0] + 60, spot[1] - 150, { steps: 10 });
  await page.waitForTimeout(1200);
  await page.keyboard.press("Space");
  await page.waitForTimeout(200);
  const lifted = await places();
  check(distance(lifted, start) > 10, "the body has been moved");
  const spread = (all: number[][]) => all.flatMap((p, i) => all.slice(i + 1).map((q) => Math.hypot(...[0, 1, 2].map((k) => p[k]! - q[k]!))));
  const drift = Math.max(...spread(lifted).map((d, i) => Math.abs(d - spread(start)[i]!)));
  check(drift < 1e-2, `the pieces have not moved relative to each other: ${drift.toFixed(5)} mm`);
  await shot(page, "glued-lifted");
  await page.keyboard.press("Escape");
  await expectRows("plate glued selected, post glued selected, peg glued selected", "the whole body stays selected");
  await page.keyboard.press("p");
  await expectBodies(3, "split again");
  await expectRows("plate selected, post selected, peg selected", "these are the same bodies");
  await expectPlaces(lifted, "nothing has moved");
  check((await masses()) === before, `the masses are the same: ${await masses()}`);
  await row("plate").click();
  check((await field("material").inputValue()) === "Steel", "so are the materials");

  // Glued step by step, and split in the opposite order.
  await page.keyboard.press("l");
  await row("post").click({ modifiers: ["Control"] });
  await page.keyboard.press("Shift+G");
  await expectRows("plate glued selected fixed, post glued selected fixed, peg", "what is glued to a fixed body is fixed too");
  await row("peg").click({ modifiers: ["Control"] });
  await page.keyboard.press("Shift+G");
  await expectBodies(1, "glued once more");

  // This can be saved.
  await page.evaluate(() => Reflect.deleteProperty(window, "showSaveFilePicker"));
  const [download] = await Promise.all([page.waitForEvent("download", { timeout: 20000 }), page.click("#save")]);
  const path = await download.path();
  const scene = await decode(new Blob([readFileSync(path)]));
  const densities = scene.bodies[0]!.pieces.map((p) => Math.round(p.density)).join();
  check(scene.bodies.length === 1 && densities === "7850,1040,1000", `the densities are saved: ${densities}`);
  const undo = async (count: number, expected: string, what: string) => {
    await page.click("#undo");
    await expectBodies(count, "undone");
    await expectRows(expected, what);
    await expectPlaces(lifted, "nothing has moved");
  };
  await page.keyboard.press("Escape");
  await undo(2, "plate glued fixed, post glued fixed, peg", "the last glue is undone");
  await undo(3, "plate fixed, post, peg", "so is the first one");
  check((await masses()) === before, `the masses are the same: ${await masses()}`);
  for (const count of [2, 1]) {
    await page.click("#redo");
    await expectBodies(count, "done again");
  }
  await expectPlaces(lifted, "nothing has moved");
  await page.setInputFiles("#scene-file", saveText("glued.gerasim", readFileSync(path)));
  await page.click("dialog.confirm button.primary", { timeout: 10000 });
  await page.waitForFunction(() => !document.querySelector("dialog.confirm") && !document.querySelector(".toast.info"), null, { timeout: 10000 });
  await expectRows("plate glued fixed, post glued fixed, peg glued fixed", "opened");
  await expectPlaces(lifted, "nothing has moved");
  await row("peg").click();
  await page.keyboard.press("p");
  await expectRows("plate glued selected fixed, post glued selected fixed, peg selected", "the last glue is split first");
  await page.keyboard.press("p");
  await expectBodies(4, "everything is split by one level");
  await page.keyboard.press("Escape");
  await row("plate").click();
  check((await field("material").inputValue()) === "Steel", "the materials are the same");
  check((await page.locator(`${BODY}.fixed`).count()) === 1, "only the plate has been fixed on its own");

  // The mates stay with their parts, unless both of these are in the same body.
  const mates = () => page.locator("#mates .name").allTextContents().then(String);
  await page.locator(BODY).last().click();
  await page.keyboard.press("Delete");
  await expectBodies(3, "removed");
  await page.keyboard.press("Escape");
  const top = (name: number) =>
    page.evaluate((index) => {
      const { viewer } = (window as unknown as Exposed).gerasim;
      viewer.fit();
      const area = viewer.canvas.getBoundingClientRect();
      const sorted = [...viewer.pieces.keys()].map((id) => viewer.boxes(id)[0]!).sort((a, b) => b.getSize(b.min.clone()).length() - a.getSize(a.min.clone()).length());
      const { min, max } = sorted[index]!;
      const at = max.clone().lerp(min, 0.1).setZ(max.z).project(viewer.camera);
      return [area.x + ((at.x + 1) / 2) * area.width, area.y + ((1 - at.y) / 2) * area.height] as const;
    }, name);
  await page.keyboard.press("Shift+P");
  await page.waitForTimeout(100);
  for (const k of [0, 1]) {
    await page.mouse.click(...(await top(k)));
    await page.waitForTimeout(300);
  }
  await page.waitForSelector("#mates li", { timeout: 5000 }).catch(() => {});
  const names = (await mates()).replace("Parallel: ", "").split(", ");
  check(names.length === 2, `mated: ${await mates()}`);
  const third = page.locator(BODY).filter({ hasNot: page.locator(".name", { hasText: new RegExp(`^(${names.join("|")})$`) }) });
  await row(names[0]!).click();
  await third.first().click({ modifiers: ["Control"] });
  await page.keyboard.press("Shift+G");
  await expectBodies(2, "glued to something else");
  check((await mates()) === `Parallel: ${names}`.replace(",", ", "), `the mate is kept: ${await mates()}`);
  // The file contains one of the pieces of this body, and the other one is selected along with it.
  await page.keyboard.press("Escape");
  await page.locator("#parts li.group .name").first().click();
  check((await page.locator(`${BODY}.selected, ${BODY}.within`).count()) === 3, "a glued body is selected as a whole along with the file");
  await page.keyboard.press("Control+a");
  await page.keyboard.press("Shift+G");
  await expectBodies(1, "glued to each other");
  const inner = () => page.locator("#mates li.inner").count();
  check((await mates()).startsWith("Parallel") && (await inner()) === 1, "the mate waits for them to be split");
  await page.keyboard.press("p");
  await expectBodies(2, "split");
  check((await mates()).startsWith("Parallel") && (await inner()) === 0, "it works again");
  // Whatever is hidden is not highlighted.
  const marks = () =>
    page.evaluate(() => {
      const all = [...(window as unknown as Exposed).gerasim.viewer.pieces.values()];
      return all.flatMap((p) => p.group.children).filter((c) => "clippingPlanes" in c && c.children[0]?.renderOrder === 10).length;
    });
  await page.locator("#mates .name").click();
  check((await marks()) === 2, "the mate is highlighted");
  const eye = row(names[1]!).locator(".eye");
  await eye.click({ force: true });
  await page.waitForTimeout(100);
  check((await marks()) === 1 && (await page.locator("#mates li.selected").count()) === 1, "but not on what is hidden");
  await eye.click({ force: true });
  await page.waitForTimeout(100);
  check((await marks()) === 2, "it is back");
  await page.keyboard.press("Escape");
  check((await marks()) === 0, "it is gone");

  // Adding another body does not change what is selected already.
  const [large, small] = [await top(0), await top(1)];
  const selected = () => page.locator(`${BODY}.selected`).count();
  for (let k = 0; k < 2; k++) {
    await page.mouse.click(...large);
    await page.waitForTimeout(300);
  }
  check((await selected()) === 1, "one piece is selected");
  await page.keyboard.down("Control");
  await page.mouse.click(...small);
  await page.keyboard.up("Control");
  await page.waitForTimeout(300);
  check((await selected()) === 2 && (await page.isEnabled("#glue")), "the other body is selected too");

  // What the user does while the bodies are being glued does not affect the wrong ones.
  await page.keyboard.press("Control+a");
  const busy = await page.evaluate(async (name) => {
    const press = (key: string, code: string, shiftKey = false) =>
      document.body.dispatchEvent(new KeyboardEvent("keydown", { key, code, shiftKey, bubbles: true }));
    press("G", "KeyG", true);
    // It has begun, but the simulation has not replied yet.
    for (let k = 0; k < 20; k++) await Promise.resolve();
    const row = [...document.querySelectorAll<HTMLElement>("#parts li.body")].find((r) => r.querySelector(".name")!.textContent === name);
    row!.click();
    press("Delete", "Delete");
    return document.querySelector("#part-count")!.textContent;
  }, names[1]!);
  check(busy === "2", "they are still being glued");
  await expectBodies(1, "glued, and nothing is removed");
  check((await page.locator(BODY).count()) === 3, "all of the pieces are there");
  // All of the bodies that it consisted of are selected after this, which is the same as the whole of it.
  await page.keyboard.press("Control+a");
  await page.keyboard.press("p");
  await expectBodies(2, "split");
  await page.keyboard.press("Control+z");
  await expectBodies(1, "undone");
  check((await page.locator(`${BODY}.selected`).count()) === 3, "it is still selected");
  await row(names[0]!).click({ modifiers: ["Control"] });
  check((await page.locator(`${BODY}.selected`).count()) === 0, "it can be deselected as a whole");

  // Some of the parts of an assembly are split off, and the rest of it stays in one piece.
  await page.keyboard.press("Control+a");
  await page.keyboard.press("Delete");
  await expectBodies(0, "removed");
  await load(makeAssembly(), "Single", 1);
  await page.evaluate(() => {
    const { viewer } = (window as unknown as Exposed).gerasim;
    viewer.fit();
    viewer.navigation.align("z", false);
  });
  await page.waitForTimeout(600);
  const click = async (part: number, ...modifiers: "Control"[]) => {
    const at = await page.evaluate((part) => {
      const { viewer } = (window as unknown as Exposed).gerasim;
      const [bounds] = [...viewer.pieces.keys()].flatMap((id) => viewer.boxes(id, new Set([part])));
      const { x, y } = bounds!.getCenter(bounds!.min.clone()).setZ(bounds!.max.z).project(viewer.camera);
      const area = viewer.canvas.getBoundingClientRect();
      return [area.x + ((x + 1) / 2) * area.width, area.y + ((1 - y) / 2) * area.height] as const;
    }, part);
    for (const m of modifiers) await page.keyboard.down(m);
    await page.mouse.click(...at);
    for (const m of modifiers) await page.keyboard.up(m);
    await page.waitForTimeout(200);
  };
  const [PANEL, LEAF, TABLE, BASE, BOLT] = [0, 1, 2, 3, 4];
  const chosen = () => page.locator("#parts li.selected .name").allTextContents().then(String);
  const hint = async () => (await page.textContent("#prompt"))!;
  const total = async () => {
    await page.keyboard.press("Control+a");
    return field("mass-field").inputValue();
  };
  const whole = await total();
  await page.keyboard.press("Escape");
  check(!(await page.isVisible("#prompt")), "no hints if nothing is selected");

  // Every body may have a color of its own. The numbers tell which of the parts look the same.
  const colors = async () => {
    await page.mouse.move(2, 2);
    await page.waitForTimeout(250);
    const spots = await page.evaluate((parts) => {
      const { viewer } = (window as unknown as Exposed).gerasim;
      const area = viewer.canvas.getBoundingClientRect();
      return parts.map((part) => {
        const [bounds] = [...viewer.pieces.keys()].flatMap((id) => viewer.boxes(id, new Set([part])));
        // The bolt has a gap in the middle.
        const { x, y } = bounds!.getCenter(bounds!.min.clone()).setY(bounds!.min.y + 5).setZ(bounds!.max.z).project(viewer.camera);
        return [area.x + ((x + 1) / 2) * area.width, area.y + ((1 - y) / 2) * area.height] as const;
      });
    }, [PANEL, LEAF, TABLE, BASE, BOLT]);
    const image = (await page.screenshot()).toString("base64");
    const found = await page.evaluate(async ({ image, spots }) => {
      const bitmap = await createImageBitmap(await (await fetch(`data:image/png;base64,${image}`)).blob());
      const context = new OffscreenCanvas(bitmap.width, bitmap.height).getContext("2d")!;
      context.drawImage(bitmap, 0, 0);
      return spots.map(([x, y]) => [...context.getImageData(x, y, 1, 1).data.slice(0, 3)]);
    }, { image, spots });
    const isSame = (a: number[], b: number[]) => a.every((x, k) => Math.abs(x - b[k]!) < 20);
    return found.map((c) => found.findIndex((other) => isSame(c, other))).join("");
  };
  const tints = () => page.locator("#parts.tinted li.body").evaluateAll((all) => all.map((row) => (row as HTMLElement).style.getPropertyValue("--tint")));
  const expectColors = async (expected: string, what: string) => {
    const found = await colors();
    check(found === expected, `${what}: ${found}`);
  };
  await page.keyboard.press("b");
  await expectColors("00000", "one body has one color");
  const [first] = await tints();
  await page.keyboard.press("Control+a");
  await page.keyboard.press("p");
  await expectBodies(2, "divided");
  await page.keyboard.press("Escape");
  await expectColors("00222", "the lid and the frame");
  await shot(page, "bodies");
  check((await tints()).length === 2 && (await tints())[1] === first, `the larger one keeps the color: ${first}, ${await tints()}`);
  await row("frame").click();
  await page.keyboard.press("p");
  await expectBodies(4, "divided again");
  await page.keyboard.press("Escape");
  await expectColors("00234", "the parts of the frame too");
  check(new Set(await tints()).size === 4, `the same colors are in the list: ${await tints()}`);
  await row("lid").click();
  await row("base").click({ modifiers: ["Control"] });
  await page.keyboard.press("Shift+G");
  await expectBodies(3, "glued");
  await page.keyboard.press("Escape");
  await expectColors("00204", "the lid and the base are glued");
  await page.click("#bodies");
  check((await tints()).length === 0 && (await page.getAttribute("#bodies", "aria-pressed")) === "false", "their own colors are back");
  for (let k = 0; k < 3; k++) await page.keyboard.press("Control+z");
  await expectBodies(1, "undone");

  for (const [name, isLast] of [["assembly", false], ["lid", false], ["leaf", true]] as const) {
    await click(LEAF);
    check((await chosen()) === name, `one level deeper: ${await chosen()}`);
    check((await hint()).includes("one level deeper") === !isLast && (await hint()).includes(name === "assembly" ? "P: split" : "P: split off"), `the hint: ${await hint()}`);
  }
  await shot(page, "hint");
  await click(BOLT, "Control");
  check((await chosen()) === "leaf,bolt", `a component is added as a whole: ${await chosen()}`);
  await click(BOLT, "Control");
  check((await chosen()) === "leaf", `it is removed: ${await chosen()}`);
  await click(PANEL, "Control");
  await click(TABLE, "Control");
  await click(BASE, "Control");
  await click(BOLT, "Control");
  check((await chosen()) === "panel,leaf,table,base,bolt" && !(await hint()).includes("deeper"), `all of them are chosen: ${await chosen()}; ${await hint()}`);
  for (const part of [PANEL, TABLE, BOLT]) await click(part, "Control");
  check((await chosen()) === "leaf,base", `some of them are removed again: ${await chosen()}`);
  await page.keyboard.press("p");
  await expectBodies(2, "split off together");
  const divided = "panel glued, leaf glued selected, table glued, base glued selected, bolt glued";
  await expectRows(divided, "the rest is in one piece");
  check((await total()) === whole, `the mass is the same: ${await total()} g`);
  await click(TABLE);
  await expectRows("panel glued selected, leaf glued, table glued selected, base glued, bolt glued selected", "the rest is selected as a whole");
  await click(TABLE);
  await row("panel").click({ modifiers: ["Control"] });
  check((await chosen()) === "panel,table", `its parts can be chosen in the panel too: ${await chosen()}`);
  await click(PANEL, "Control");
  check((await chosen()) === "table", `and in the view: ${await chosen()}`);
  for (const part of [PANEL, BOLT, TABLE]) await click(part, "Control");
  check((await chosen()) === "panel,bolt", `one of them is removed after all of them have been chosen: ${await chosen()}`);
  for (const part of [TABLE, PANEL, BOLT]) await click(part, "Control");

  await page.keyboard.press("Control+z");
  await expectBodies(1, "undone");
  await expectRows("assembly", "it is in one piece again");
  const actions = () => page.locator("#properties .actions button").allTextContents().then(String);
  check((await actions()) === "Split off", `the buttons are for a part of it: ${await actions()}`);
  await page.keyboard.press("Control+y");
  await expectBodies(2, "done again");
  await page.waitForTimeout(200);
  check((await chosen()) === "table" && (await actions()) === "Split off", `the buttons after this: ${await actions()}`);
  const [copy] = await Promise.all([page.waitForEvent("download", { timeout: 20000 }), page.click("#save")]);
  await page.setInputFiles("#scene-file", saveText("divided.gerasim", readFileSync(await copy.path())));
  await page.click("dialog.confirm button.primary", { timeout: 10000 });
  await page.waitForFunction(() => !document.querySelector("dialog.confirm") && !document.querySelector(".toast.info"), null, { timeout: 10000 });
  for (const name of ["lid", "frame"]) await page.locator("#parts li.group", { has: page.locator(".name", { hasText: name }) }).locator(".twisty").click();
  await expectRows(divided.replaceAll(" selected", ""), "opened");
  check((await total()) === whole, "the mass is the same");
  await page.keyboard.press("Escape");

  // A mate stays with its parts.
  await page.keyboard.press("Shift+P");
  await page.waitForTimeout(100);
  await click(LEAF);
  await click(PANEL);
  await page.waitForSelector("#mates li", { timeout: 5000 }).catch(() => {});
  const isMated = async (what: string) => check((await mates()) === "Parallel: leaf, panel" && (await inner()) === 0, `${what}: ${await mates()}`);
  await isMated("mated");
  await page.keyboard.press("Escape");
  await click(PANEL);
  await click(PANEL);
  await page.keyboard.press("p");
  await expectBodies(3, "one more is split off");
  await expectRows("panel selected, leaf glued, table glued, base glued, bolt glued", "it is on its own");
  await isMated("the mate is kept");
  // What is left is divided into the components of the next level as usual.
  await row("leaf").click();
  await page.keyboard.press("p");
  await expectBodies(4, "split further");
  await expectRows("panel, leaf selected, table glued, base selected, bolt glued", "the parts that were split off together");
  await row("table").click();
  await page.keyboard.press("Delete");
  await expectRows("panel, leaf, base", "only the rest is removed");
  await page.keyboard.press("Control+z");
  await expectBodies(4, "undone");

  // What has been removed is not counted, not even in a file that does not contain it anymore.
  await row("base").click();
  await page.keyboard.press("Delete");
  await expectBodies(3, "removed");
  await expectRows("panel, leaf, frame", "the rest of the group is on its own");
  const mass = await row("frame").locator(".mass").textContent();
  const [last] = await Promise.all([page.waitForEvent("download", { timeout: 20000 }), page.click("#save")]);
  await page.setInputFiles("#scene-file", saveText("removed.gerasim", readFileSync(await last.path())));
  await page.click("dialog.confirm button.primary", { timeout: 10000 });
  await page.waitForFunction(() => !document.querySelector("dialog.confirm") && !document.querySelector(".toast.info"), null, { timeout: 10000 });
  const saved = await row("frame").locator(".mass").textContent();
  check(saved === mass && Number.parseFloat(mass!) > 0, `the mass is the same: ${mass}, ${saved}`);

  // If something inside of a body is selected, only this is split off, and the other bodies stay the way they are.
  await page.locator("#parts li.group", { has: page.locator(".name", { hasText: "lid" }) }).locator(".twisty").click();
  await row("panel").click();
  await row("leaf").click({ modifiers: ["Control"] });
  await page.keyboard.press("Shift+G");
  await expectBodies(2, "glued");
  await page.keyboard.press("Escape");
  await click(TABLE);
  await click(TABLE);
  await click(LEAF, "Control");
  check((await chosen()) === "panel,leaf,table", `a part and another body: ${await chosen()}`);
  await page.keyboard.press("p");
  await expectBodies(3, "only the part is split off");
  check((await page.locator(".toast.error, .toast.fatal").count()) === 0, "no error messages");
});
