// Tests how the files with nothing but triangles are imported.

import { readFileSync } from "node:fs";
import { BODY, type Exposed, box, check, kernel, openApplication, run, saveText, shot } from "./browser.ts";
import { meshOf, polygon, prism, stl, zip } from "./triangles.ts";

/** A plate with a hole, which goes through its middle. */
const plate = kernel.cut(box([40, 40, 10], [-20, -20, 0]), kernel.translate(kernel.makeCylinder(8, 20), 0, 0, -5));
const [head, pin] = [prism(polygon(60, 12), 5, [0, 0, 20]), prism(polygon(60, 7.9), 20)];
const pegs = `<?xml version="1.0"?><model unit="millimeter"><resources>
  <basematerials id="9"><base name="red" displaycolor="#FF0000"/></basematerials>
  <object id="1" name="Head" pid="9" pindex="0">${meshOf(head)}</object><object id="2" name="Pin">${meshOf(pin)}</object>
  <object id="3" name="Peg"><components><component objectid="1"/><component objectid="2"/></components></object>
</resources><build><item objectid="3" transform="1 0 0 0 1 0 0 0 1 60 0 0"/><item objectid="3" transform="0 0 1 0 1 0 -1 0 0 60 60 0"/></build></model>`;
const config = `<config><object id="3"><metadata key="name" value="Peg"/><part id="2" subtype="negative_part"/></object></config>`;

await run(4187, async (page, url) => {
  // The CAD kernel is large and not needed for these files.
  await page.route(/occt-wasm.*\.wasm/, (r) => r.abort());
  await openApplication(page, url);
  const dialog = page.locator("dialog.import");
  const accept = dialog.locator("button.primary:enabled");
  const open = async (name: string, content: string | Uint8Array) => {
    await page.setInputFiles("#files", saveText(name, content));
    await accept.waitFor({ timeout: 20000 });
  };
  const facts = async (expected: string, what: string) => {
    const isReady = (expected: string) => document.querySelector("dialog.import .facts")!.textContent === expected;
    await page.waitForFunction(isReady, expected, { timeout: 15000 }).catch(() => {});
    const found = await dialog.locator(".facts").textContent();
    check(found === expected, `${what}: ${found}`);
  };
  const bodies = async (count: number, what: string) => {
    const isReady = ([selector, n]: readonly [string, number]) => document.querySelectorAll(selector).length === n;
    await page.waitForFunction(isReady, [BODY, count] as const, { timeout: 20000 }).catch(() => {});
    const names = await page.locator(`${BODY} .name`).allTextContents();
    check(names.length === count, `${what}: ${names.join(", ")}`);
  };
  /** The message is dismissed after that. */
  const toast = async (expected: string) => {
    const found = page.locator(".toast.error");
    await found.first().waitFor({ timeout: 10000 }).catch(() => {});
    const messages = await found.allTextContents();
    check(messages.length === 1 && messages[0]!.includes(expected), `a message: ${messages}`);
    await found.first().click().catch(() => {});
  };
  /** Where the point of the model is in the window. */
  const place = (body: number, p: [number, number, number]) =>
    page.evaluate(
      ([body, p]) => {
        const { viewer } = (window as unknown as Exposed).gerasim;
        const { group } = [...viewer.pieces.values()][body]!;
        const at = group.localToWorld(group.position.clone().set(...p)).project(viewer.camera);
        const box = viewer.canvas.getBoundingClientRect();
        return { x: box.x + ((at.x + 1) / 2) * box.width, y: box.y + ((1 - at.y) / 2) * box.height };
      },
      [body, p] as const,
    );
  const click = async (body: number, p: [number, number, number]) => {
    const { x, y } = await place(body, p);
    await page.mouse.click(x, y);
    await page.waitForTimeout(150);
  };

  await page.keyboard.press("Space");
  await open("plate.STL", kernel.exportStl(plate, 0.05));
  await facts("40.0 × 40.0 × 10.0 mm, 1 solid", "the numbers are millimeters");
  check(!(await dialog.getByText("Tolerance").isVisible()), "there is nothing to tessellate");
  await shot(page, "import-stl");
  await dialog.getByLabel("in", { exact: true }).check();
  await facts("1016 × 1016 × 254 mm, 1 solid", "or inches");
  await dialog.getByLabel("mm", { exact: true }).check();
  await facts("40.0 × 40.0 × 10.0 mm, 1 solid", "and millimeters again");
  await accept.click();
  await bodies(1, "imported without the kernel");
  await open("tiny.stl", stl(prism(polygon(60, 0.05), 0.2)));
  await facts("100 × 100 × 200 mm, 1 solid", "the numbers are probably meters");
  await page.keyboard.press("Escape");

  await open("pegs.3mf", zip({ "3D/3dmodel.model": pegs }));
  check(!(await dialog.getByText("Units").isVisible()), "the units are known");
  check((await dialog.locator(".option").allTextContents()).includes("Per component (2)"), "there are two components");
  await dialog.getByText("Per component").click();
  await accept.click();
  await bodies(3, "divided into components");

  // The faces are recognized.
  await page.evaluate(() => {
    const { viewer } = (window as unknown as Exposed).gerasim;
    const center = viewer.navigation.center.clone().set(30, 20, 5);
    viewer.navigation.look(center.clone().add(center.clone().set(40, -110, 170)), center);
  });
  await page.waitForTimeout(200);
  await shot(page, "import-meshes");
  await page.keyboard.press("m");
  await click(0, [0, 8, 10]);
  await page.waitForSelector("#measurements li", { timeout: 15000 }).catch(() => {});
  const measured = await page.locator("#measurements li .name").allTextContents();
  check(measured.join() === "⌀ 16 mm", `the hole is measured: ${measured}`);
  await page.keyboard.press("Escape");
  await page.click("#coaxial");
  await click(0, [0, 8, 5]);
  await click(1, [60, -12, 22.5]);
  await page.waitForFunction(() => document.querySelectorAll("#mates li").length === 1, null, { timeout: 15000 }).catch(() => {});
  check((await page.locator("#mates li").count()) === 1, "a peg is mated with the hole");
  await page.keyboard.press("Escape");
  await page.keyboard.press("Space");
  const distance = () =>
    page.evaluate(() => {
      const { viewer } = (window as unknown as Exposed).gerasim;
      const [plate, peg] = [...viewer.pieces.values()].map(({ group }, i) => group.localToWorld(group.position.clone().set(60 * i, 0, 0)));
      return peg!.distanceTo(plate!);
    });
  // They stand on the ground both before and after that.
  for (let k = 0; k < 100 && (await distance()) > 0.1; k++) await page.waitForTimeout(100);
  check((await distance()) < 0.1, `the peg goes through the hole: ${(await distance()).toFixed(3)}`);
  await shot(page, "import-inserted");

  await page.evaluate(() => delete window.showSaveFilePicker);
  const [download] = await Promise.all([page.waitForEvent("download", { timeout: 30000 }), page.keyboard.press("Control+s")]);
  const saved = readFileSync(await download.path());
  await page.setInputFiles("#scene-file", saveText("saved.gerasim", saved));
  await page.click("dialog.confirm button.primary", { timeout: 10000 });
  await page.waitForFunction(() => !document.querySelector("dialog.confirm") && !document.querySelector(".toast.info"), null, { timeout: 10000 });
  await bodies(3, "the scene is opened");

  // What may be wrong with the files.
  await open("cut.3mf", zip({ "3D/3dmodel.model": pegs, "Metadata/model_settings.config": config }));
  await accept.click();
  await toast("2 negative volumes are not subtracted");
  await open("open.stl", stl(prism([[0, 0], [30, 0], [30, 30], [0, 30]], 30).filter((t) => t.some((p) => p[2] === 0))));
  await accept.click();
  await toast("the surface of a part has large holes");
  await open("part.stl", stl(pin).slice(0, -30));
  await accept.click();
  await toast("the end of the file is missing");
  await page.setInputFiles("#files", saveText("wrong.stl", "something"));
  await toast("wrong.stl: not an STL file");
  await page.setInputFiles("#files", saveText("wrong.3mf", "something"));
  await toast("wrong.3mf: not a 3MF file");
  await page.setInputFiles("#files", saveText("wrong.obj", "something"));
  await toast("wrong.obj: not a STEP, STL, or 3MF file");
});
