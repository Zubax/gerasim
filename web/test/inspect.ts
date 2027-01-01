// Tests how the models are inspected in the built application: the tree, opacity, division, cuts, and measurements.
// Usage: npm run inspect

import { readFileSync } from "node:fs";
import type { Object3D } from "three/webgpu";
import { decode } from "../src/scene.ts";
import { BODY, type Exposed, PROMPT, box, check, kernel, openApplication, run, saveText, shot } from "./browser.ts";

type Point = [number, number, number];

/** Two stations on a base; each of them is a block with a beveled corner and a pin that stands next to it. */
function makeRig(): string {
  const document = kernel.createXCAFDocument();
  const assembly = (name: string) => document.addShape(kernel.makeCompound([]), { name, assembly: true });
  const station = assembly("station");
  const block = box([20, 20, 10], [0, 0, 0]);
  const corner = kernel.getSubShapes(block, "edge").filter((e) => {
    const { xmin, xmax, ymin, ymax } = kernel.getBoundingBox(e);
    return xmax - xmin < 0.1 && ymax - ymin < 0.1 && xmin > 10 && ymax < 10;
  });
  document.addChild(station, kernel.chamfer(block, corner, 4), { name: "block" });
  document.addChild(station, kernel.translate(kernel.makeCylinder(3, 12), 30, 10, 0), { name: "pin" });
  const rig = assembly("rig");
  document.addChild(rig, box([60, 70, 4], [0, 0, 0]), { name: "base" });
  document.addReference(rig, station, { name: "front", matrix: [1, 0, 0, 10, 0, 1, 0, 5, 0, 0, 1, 4] });
  document.addReference(rig, station, { name: "back", matrix: [1, 0, 0, 10, 0, 1, 0, 40, 0, 0, 1, 4] });
  return saveText("rig.step", document.exportSTEP());
}

/** A pipe with a flat on one side of its upper half. */
function makeShaft(): string {
  const shaft = kernel.cut(kernel.makeCylinder(5, 40), kernel.makeCylinder(3, 40));
  return saveText("shaft.step", kernel.exportStep(kernel.cut(shaft, box([2, 10, 20], [4, -5, 20]))));
}

await run(4183, async (page, url) => {
  const rows = () =>
    page.locator("#parts li").evaluateAll((all) =>
      all.map((row) => {
        const kind = ["body", "inner", "group"].find((c) => row.classList.contains(c));
        const marks = ["selected", "off", "fixed"].filter((c) => row.classList.contains(c));
        return [kind, row.querySelector(".name")!.textContent!.split(" · ")[0], ...marks].join(" ");
      }),
    );
  const expectRows = async (what: string, ...expected: string[]) => {
    // The simulation may be slow to answer.
    let found = await rows();
    for (let k = 0; k < 50 && String(found) !== String(expected); k++) {
      await page.waitForTimeout(50);
      found = await rows();
    }
    check(String(found) === String(expected), `${what}: ${found.join(", ")}`);
  };
  const row = (name: string, k = 0) => page.locator("#parts li", { has: page.locator(".name", { hasText: name }) }).nth(k);
  /** Where the point of the model is in the window. All of the bodies are where they have been in the model. */
  const place = (p: Point) =>
    page.evaluate((p) => {
      const { viewer } = (window as unknown as Exposed).gerasim;
      const { group } = viewer.pieces.values().next().value!;
      const at = group.localToWorld(group.position.clone().set(...p));
      at.project(viewer.camera);
      const box = viewer.canvas.getBoundingClientRect();
      return { x: box.x + ((at.x + 1) / 2) * box.width, y: box.y + ((1 - at.y) / 2) * box.height };
    }, p);
  const click = async (p: Point, button: "left" | "right" = "left") => {
    const { x, y } = await place(p);
    await page.mouse.click(x, y, { button });
    await page.waitForTimeout(150);
  };
  /** Color of the pixel at the given point of the model. */
  const color = async (p: Point) => {
    const { x, y } = await place(p);
    await page.waitForTimeout(150);
    const image = (await page.screenshot({ clip: { x: Math.round(x) - 3, y: Math.round(y) - 3, width: 7, height: 7 } })).toString("base64");
    return page.evaluate(async (image) => {
      const bitmap = await createImageBitmap(await (await fetch(`data:image/png;base64,${image}`)).blob());
      const context = new OffscreenCanvas(7, 7).getContext("2d")!;
      context.drawImage(bitmap, 0, 0);
      const { data } = context.getImageData(0, 0, 7, 7);
      return [0, 1, 2].map((k) => data.reduce((sum, x, i) => (i % 4 === k ? sum + x : sum), 0) / 49);
    }, image);
  };
  const differ = (a: number[], b: number[]) => Math.max(...a.map((x, k) => Math.abs(x - b[k]!)));
  const save = async () => {
    await page.evaluate(() => delete window.showSaveFilePicker);
    const [download] = await Promise.all([page.waitForEvent("download", { timeout: 30000 }), page.keyboard.press("Control+s")]);
    return readFileSync(await download.path());
  };
  const measurements = () => page.locator("#measurements li .name").allTextContents();
  const expectCount = async (selector: string, count: number, what: string) => {
    const isReady = ([selector, n]: readonly [string, number]) => document.querySelectorAll(selector).length === n;
    await page.waitForFunction(isReady, [selector, count] as const, { timeout: 15000 }).catch(() => {});
    check((await page.locator(selector).count()) === count, what);
  };
  /** Checks the last one of the given number of measurements. */
  const expectMeasured = async (count: number, expected: string, what: string) => {
    // The size of the first feature is displayed until the second one is found.
    const isReady = ([n, text]: readonly [number, string]) => {
      const names = document.querySelectorAll("#measurements li .name");
      return names.length === n && names[n - 1]?.textContent === text;
    };
    await page.waitForFunction(isReady, [count, expected] as const, { timeout: 15000 }).catch(() => {});
    const found = await measurements();
    check(found.length === count && found.at(-1) === expected, `${what}: ${found}`);
  };

  await page.keyboard.press("Space");
  await page.setInputFiles("#files", makeRig());
  await page.click("dialog.import button.primary:enabled", { timeout: 20000 });
  await page.waitForSelector(BODY, { timeout: 20000 });
  await expectRows("the tree of the model", "body rig", "inner base", "inner front", "inner back");
  await page.evaluate(() => {
    const { viewer } = (window as unknown as Exposed).gerasim;
    const box = viewer.boxes(viewer.pieces.keys().next().value!)[0]!;
    const center = box.getCenter(viewer.camera.position.clone());
    viewer.navigation.look(center.clone().add(center.clone().set(60, -110, 90)), center);
  });
  await shot(page, "rig");

  // Every click goes one level deeper.
  const top: Point = [20, 15, 14];
  await click(top);
  await expectRows("the body is selected first", "body rig selected", "inner base", "inner front", "inner back");
  await click(top);
  await expectRows("then the component", "body rig", "inner base", "inner front selected", "inner back");
  await click(top);
  await expectRows("then the part", "body rig", "inner base", "inner front", "inner block selected", "inner pin", "inner back");

  // Opacity.
  const edge: Point = [20, 5, 14];
  const selected = await color(edge);
  await page.keyboard.press("Escape");
  const plain = await color(top);
  const edges = await color(edge);
  check(differ(selected, edges) > 10, `the selection is visible: ${selected.map(Math.round)}, ${edges.map(Math.round)}`);
  await click(top, "right");
  check(await page.locator("#menu").isVisible(), "a right click opens the menu");
  await shot(page, "menu");
  await page.locator("#menu").getByText("Hide").click();
  await expectRows("the menu hides the body", "body rig selected off", "inner base off", "inner front off", "inner block off", "inner pin off", "inner back off");
  const empty = await color(top);
  await page.keyboard.press("h");
  await page.keyboard.press("Escape");
  await row("rig").click();
  await page.locator("#properties input[type=range]").fill("50");
  const translucent = await color(top);
  const isBetween = differ(translucent, plain) > 5 && differ(translucent, empty) > 5;
  check(isBetween, `translucent: ${[plain, translucent, empty].map((c) => c.map(Math.round)).join(" / ")}`);
  await page.keyboard.press("t");
  await row("front").click();
  await page.keyboard.press("h");
  await page.keyboard.press("Escape");
  await expectRows("a component can be hidden", "body rig", "inner base", "inner front off", "inner block off", "inner pin off", "inner back");
  await click(top);
  await click(top);
  await expectRows("what is behind can be selected", "body rig", "inner base selected", "inner front off", "inner block off", "inner pin off", "inner back");
  await page.keyboard.press("i");
  await expectRows("isolated", "body rig", "inner base selected", "inner front off", "inner block off", "inner pin off", "inner back off");
  await page.keyboard.press("Shift+H");
  await expectRows("everything is shown", "body rig", "inner base selected", "inner front", "inner block", "inner pin", "inner back");
  await page.keyboard.press("Escape");

  // What is hidden stays so when the rest changes, and the opacity is not forgotten.
  const opacities = () =>
    page.evaluate(() => [...(window as unknown as Exposed).gerasim.viewer.pieces.values()].map((b) => [...b.styles.values()].map((s) => s.opacity)).join());
  await row("base").click();
  await page.keyboard.press("h");
  await row("rig").click();
  await page.keyboard.press("t");
  await page.waitForTimeout(100);
  const partly = await opacities();
  await row("front").click();
  await page.keyboard.press("h");
  await page.keyboard.press("h");
  await page.waitForTimeout(100);
  check(partly === "0,0.3,0.3,0.3,0.3" && (await opacities()) === partly, `the opacity is restored: ${await opacities()}`);
  await page.keyboard.press("Shift+H");
  await row("rig").click();
  await page.keyboard.press("t");
  await page.keyboard.press("t");
  await page.waitForTimeout(100);
  check((await opacities()) === "1,1,1,1,1", `opaque again: ${await opacities()}`);
  await page.keyboard.press("Escape");

  // Deleting a cut does not remove the part.
  await row("rig").click();
  await page.keyboard.press("c");
  await page.keyboard.press("Delete");
  check((await page.locator("#cuts li").count()) === 0 && (await page.locator(BODY).count()) === 1, "a new cut is deleted alone");
  await page.keyboard.press("Escape");

  await row("rig").click();
  await page.keyboard.press("c");
  await row("front").click();
  check((await page.locator("#cuts li.selected").count()) === 0, "selecting a part deactivates the cut");
  await page.locator("#cuts").getByTitle("Remove").click();

  await page.click("#cut");
  await page.keyboard.press("m");
  const isHandleHidden = (await page.locator("#cuts li.selected").count()) === 0;
  check(isHandleHidden && (await page.getAttribute("#measure", "aria-pressed")) === "true", "the handle is not in the way of the tools");
  await page.click("#cut");
  check((await page.getAttribute("#measure", "aria-pressed")) === "false", "a new cut stops the tool");
  for (let k = 0; k < 2; k++) await page.locator("#cuts").getByTitle("Remove").first().click();
  await row("front").click();

  // Dragging the slider through zero does not reveal what is hidden.
  await page.keyboard.press("h");
  await row("rig").click();
  for (const value of ["0", "100"]) await page.locator("#properties input[type=range]").fill(value);
  await page.waitForTimeout(100);
  check((await opacities()) === "1,0,0,1,1", `the slider does not affect hidden parts: ${await opacities()}`);
  for (const [name, value] of [["base", "20"], ["back", "40"]] as const) {
    await row(name).click();
    await page.locator("#properties input[type=range]").fill(value);
  }
  await page.waitForTimeout(100);
  check((await opacities()) === "0.2,0,0,0.4,0.4", `the opacity of several parts: ${await opacities()}`);
  await page.click("#show-all");
  await page.waitForTimeout(100);
  check((await opacities()) === "1,1,1,0.4,0.4", `everything is visible again: ${await opacities()}`);
  await row("back").click();
  await page.locator("#properties input[type=range]").fill("100");
  await page.keyboard.press("Escape");

  // The edges, and the measurements, which snap to the features, including the corner that has been cut off.
  const spread = async () => {
    const [a, b] = [await place([10, 5, 14]), await place([40, 50, 16])];
    return Math.hypot(a.x - b.x, a.y - b.y);
  };
  for (const projection of ["orthographic", "perspective"]) {
    const size = await spread();
    await page.keyboard.press("o");
    await page.waitForTimeout(150);
    const ratio = (await spread()) / size;
    check(Math.abs(ratio - 1) < 0.1, `the size is almost the same after switching to the ${projection} projection: ${ratio.toFixed(3)}`);
    const [low, high] = [await place([40, 50, 8]), await place([40, 50, 16])];
    check(projection !== "orthographic" || Math.abs(low.x - high.x) < 0.1, `vertical edges are vertical: ${high.x - low.x}`);
    const withEdges = await color(edge);
    await page.keyboard.press("e");
    const withoutEdges = await color(edge);
    await page.keyboard.press("e");
    check(withEdges[0]! < withoutEdges[0]! - 10, `the edges are visible: ${withEdges.map(Math.round)}, ${withoutEdges.map(Math.round)}`);

    await page.keyboard.press("m");
    await click([10, 5, 14]);
    await click([30, 5, 14]);
    await expectMeasured(1, "20 mm", "the beveled corner is found");
    await click([15, 5, 14]);
    await click([10, 20, 14]);
    await expectMeasured(2, "90°", "angle between the edges");
    const rim: Point = [40, 12, 16];
    await click(rim);
    await expectMeasured(3, "⌀ 6 mm", "size of a circle");
    await click([40, 47, 16]);
    await expectMeasured(3, "35 mm", "it is replaced by the distance to something else");
    await page.locator("#measurements").getByTitle("Remove").last().click();
    await click(rim);
    // The simulation may not have answered yet.
    await page.keyboard.press("m");
    await page.keyboard.press("m");
    await expectMeasured(3, "⌀ 6 mm", "the size is not lost if the tool is stopped right after the click");
    await click([15, 45, 14]);
    await expectMeasured(4, "392 mm²", "the size remains if the tool is restarted");
    await page.keyboard.press("Escape");
    await page.locator("#measurements").getByTitle("Remove").last().click();
    await page.keyboard.press("m");
    await click([40, 15, 16]);
    await click([40, 50, 16]);
    await expectMeasured(4, "35 mm", "distance between the centers");
    await page.keyboard.press("m");
    if (projection === "perspective") break;
    await shot(page, "orthographic");
    const [before, { x, y }] = [await spread(), await place(rim)];
    await page.mouse.move(x, y);
    for (const direction of [-1, 1]) {
      for (let k = 0; k < 6; k++) await page.mouse.wheel(0, direction * 120);
      await page.waitForTimeout(700);
      const [moved, zoom] = [await place(rim), (await spread()) / before];
      const isZoomed = direction < 0 ? zoom > 1.2 : Math.abs(zoom - 1) < 0.01;
      check(isZoomed && Math.hypot(moved.x - x, moved.y - y) < 1, `the point under the cursor stays there: ${zoom.toFixed(3)}, ${JSON.stringify(moved)}`);
    }
    for (let k = 0; k < 4; k++) await page.locator("#measurements").getByTitle("Remove").first().click();
  }
  await shot(page, "measurements");

  // Clicking a dimension highlights what it is about, but not what is behind it.
  const dimension = async (k: number) => (await page.locator("#labels .label").nth(k).boundingBox())!;
  const highlighted = () => page.locator("#measurements li.selected .name, #labels .label.selected").allTextContents().then(String);
  const clickLabel = async (k: number) => {
    const { x, y, width, height } = await dimension(k);
    await page.mouse.move(x + width / 2, y + height / 2);
    check((await page.evaluate(() => (window as unknown as Exposed).gerasim.viewer.canvas.style.cursor)) === "pointer", "the dimension looks clickable");
    await page.mouse.click(x + width / 2, y + height / 2);
    await page.waitForTimeout(150);
  };
  const bare = await color([37, 50, 16]);
  await clickLabel(3);
  await shot(page, "dimension");
  check((await highlighted()) === "35 mm,35 mm", `the dimension is highlighted: ${await highlighted()}`);
  check(!(await rows()).some((r) => r.endsWith("selected")), "the part behind it is not selected");
  check(differ(await color([37, 50, 16]), bare) > 5, "and so is the circle");
  await clickLabel(0);
  check((await highlighted()) === "20 mm,20 mm", "only one at a time");
  await clickLabel(0);
  check((await highlighted()) === "", "clicking again removes the highlight");
  await clickLabel(3);
  await click(top);
  await page.waitForTimeout(200);
  check((await highlighted()) === "" && (await rows()).some((r) => r.endsWith("selected")), "selecting a part removes it too");
  await clickLabel(3);
  await page.keyboard.press("Delete");
  check((await measurements()).length === 3, "the highlighted dimension can be deleted");
  await page.keyboard.press("Control+z");
  await expectMeasured(4, "35 mm", "and brought back");

  // A dimension can be clicked even if the handle of a cut is behind it.
  await page.keyboard.press("c");
  const label = await dimension(3);
  const spot = { x: label.x + label.width / 2, y: label.y + label.height / 2 };
  await page.evaluate(({ x, y }) => {
    const { viewer } = (window as unknown as Exposed).gerasim;
    viewer["scene"].traverse((o) => {
      const { controls } = o as unknown as { controls?: { object?: Object3D } };
      if (controls?.object) controls.object.position.copy(viewer.navigation.acrossView(x, y, viewer.navigation.center)!);
    });
    viewer.invalidate();
  }, spot);
  await page.waitForTimeout(200);
  await clickLabel(3);
  const handled = () => page.locator("#cuts li.selected").count();
  check((await highlighted()) === "35 mm,35 mm" && (await handled()) === 0, "a dimension in front of the handle");
  await page.locator("#cuts li .name").click();
  check((await highlighted()) === "" && (await handled()) === 1, "either a dimension or a cut is active");
  // The slider goes from one side of the parts to the other.
  const slider = page.locator("#cuts input[type=range]");
  const [least, most] = [Number(await slider.getAttribute("min")), Number(await slider.getAttribute("max"))];
  await slider.fill(String(least));
  const slid = Number(await page.locator("#cuts input[type=number]").inputValue());
  check(most - least > 10 && Math.abs(slid - least) < 2e-3, `the cut follows the slider: ${slid} of ${least} to ${most}`);
  await page.locator("#cuts").getByTitle("Remove").click();
  await clickLabel(3);
  await page.keyboard.press("m");
  check((await highlighted()) === "", "starting a tool removes the highlight");
  await page.keyboard.press("m");
  await page.keyboard.press("Escape");

  // The views along the axes; the center stays where it is.
  const viewpoint = () =>
    page.evaluate(() => {
      const { camera, navigation } = (window as unknown as Exposed).gerasim.viewer;
      const axis = (x: number, y: number, z: number) => camera.position.clone().set(x, y, z).applyQuaternion(camera.quaternion).toArray().map((c) => Math.round(c) + 0).join();
      return { axes: [axis(0, 0, 1), axis(0, 1, 0)].join(" "), center: navigation.center.clone().project(camera).toArray().slice(0, 2) };
    });
  const initial = await page.evaluate(() => (window as unknown as Exposed).gerasim.viewer.navigation.state);
  const { center } = await viewpoint();
  for (const [key, expected] of Object.entries({
    x: "1,0,0 0,0,1", "Shift+X": "-1,0,0 0,0,1", y: "0,-1,0 0,0,1", "Shift+Y": "0,1,0 0,0,1", z: "0,0,1 0,1,0", "Shift+Z": "0,0,-1 0,1,0",
  })) {
    await page.keyboard.press(key);
    const { axes, center: moved } = await viewpoint();
    const shift = Math.hypot(moved[0]! - center[0]!, moved[1]! - center[1]!);
    check(axes === expected && shift < 1e-6, `the view ${key}: ${axes}, ${shift}`);
  }
  // It turns smoothly around the center, also if another key is pressed on the way.
  for (const keys of [["x"], ["z", "y"]]) {
    await page.waitForTimeout(400);
    await page.evaluate(() => {
      const { viewer } = (window as unknown as Exposed).gerasim;
      const { camera, navigation, beforeRender } = viewer;
      const frames: { rotation: typeof camera.quaternion; distance: number; time: number }[] = [];
      Object.assign(window, { frames });
      beforeRender.push(() => frames.push({ rotation: camera.quaternion.clone(), distance: camera.position.distanceTo(navigation.center), time: performance.now() }));
    });
    const start = await page.evaluate(() => (window as unknown as Exposed).gerasim.viewer.camera.quaternion.toArray());
    for (const key of keys) {
      await page.keyboard.press(key);
      await page.waitForTimeout(keys.length > 1 ? 80 : 0);
    }
    await page.waitForTimeout(800);
    const turn = await page.evaluate((start) => {
      const { beforeRender, camera } = (window as unknown as Exposed).gerasim.viewer;
      beforeRender.pop();
      const { frames } = window as unknown as { frames: { rotation: typeof camera.quaternion; distance: number; time: number }[] };
      const all = [camera.quaternion.clone().fromArray(start), ...frames.map((f) => f.rotation)];
      const steps = all.slice(1).map((q, i) => q.angleTo(all[i]!));
      const onTheWay = frames.filter((f) => f.rotation.angleTo(camera.quaternion) > 1e-3);
      const distances = frames.map((f) => f.distance);
      return {
        largest: Math.max(...steps),
        count: onTheWay.length,
        time: onTheWay.length ? onTheWay.at(-1)!.time - onTheWay[0]!.time : 0,
        rest: all.at(-1)!.angleTo(camera.quaternion),
        spread: Math.max(...distances) - Math.min(...distances),
      };
    }, start);
    // There are few frames without a graphics card, and a single one may take longer than all of this.
    const isSmooth = process.env["SOFTWARE"] ? turn.count > 0 : turn.count > 5 && turn.largest < 0.5 && turn.time < 400;
    const isRight = isSmooth && turn.rest < 1e-6 && turn.spread < 1e-3;
    check(isRight, `the view turns smoothly, ${keys}: ${turn.count} frames, ${Math.round(turn.time)} ms, steps up to ${turn.largest.toFixed(2)} rad, ${turn.rest}, ${turn.spread}`);
  }
  // The keys move the view up even if it is vertical.
  for (const key of ["z", "Shift+Z"]) {
    await page.keyboard.press(key);
    const before = (await viewpoint()).center[1]!;
    const from = await page.evaluate(() => (window as unknown as Exposed).gerasim.viewer.camera.position.y);
    await page.keyboard.down("w");
    await page.waitForTimeout(300);
    await page.keyboard.up("w");
    const to = await page.evaluate(() => (window as unknown as Exposed).gerasim.viewer.camera.position.y);
    check(to > from + 1 && Math.abs((await viewpoint()).center[1]! - before) < 1e-6, `W moves the view up: ${(to - from).toFixed(1)} mm`);
  }
  await page.evaluate((state) => void ((window as unknown as Exposed).gerasim.viewer.navigation.state = state), initial);
  // What is under the pointer changes along with the view.
  await page.keyboard.press("z");
  await page.keyboard.press("m");
  const upper = await place([15, 15, 14]);
  await page.mouse.move(upper.x, upper.y);
  const prompted = (text: string) =>
    page.waitForFunction((text) => document.querySelector("#prompt")!.textContent!.includes(text), text, { timeout: 15000 }).then(() => true, () => false);
  check(await prompted("Face 392 mm²"), "the top face is under the pointer");
  await page.keyboard.press("Shift+Z");
  const changed = () => page.waitForFunction(() => !document.querySelector("#prompt")!.textContent!.includes("392"), null, { timeout: 15000 });
  check(await changed().then(() => true, () => false), "and something else after turning the view over");
  await page.keyboard.press("m");
  await page.keyboard.press("z");
  await page.keyboard.press("f");
  check((await viewpoint()).axes === "0,0,1 0,1,0", "fitting does not turn the view from the top");
  await shot(page, "top");
  await page.evaluate((state) => void ((window as unknown as Exposed).gerasim.viewer.navigation.state = state), initial);
  await page.waitForTimeout(150);
  await page.keyboard.press("?");
  await shot(page, "controls");
  await page.keyboard.press("Escape");

  const sections = async () => {
    // They are made when they are displayed for the first time.
    await page.waitForTimeout(150);
    return page.evaluate(() =>
      [...(window as unknown as Exposed).gerasim.viewer.pieces.values()].flatMap(({ sections }) =>
        sections.map(({ surface }) => surface.geometry.index?.count ?? 0),
      ),
    );
  };

  // Ranges of the tree, and exceptions from them.
  await row("base").click();
  await row("block").click({ modifiers: ["Shift"] });
  await expectRows("a group is not selected in part", "body rig", "inner base selected", "inner front", "inner block selected", "inner pin", "inner back");
  await row("back").click({ modifiers: ["Shift"] });
  await row("block").click({ modifiers: ["Control"] });
  await expectRows("a part of a group is deselected", "body rig", "inner base selected", "inner front", "inner block", "inner pin selected", "inner back selected");
  await page.keyboard.press("Escape");
  await row("base").click();
  await row("pin").click({ modifiers: ["Shift"] });
  await row("front").click({ modifiers: ["Control"] });
  await expectRows("a group is deselected with everything in it", "body rig", "inner base selected", "inner front", "inner block", "inner pin", "inner back");
  await page.keyboard.press("Escape");
  await page.waitForTimeout(100);

  await row("base").click();
  await row("front").click({ modifiers: ["Shift"] });
  await expectRows("a range that ends with an expanded group", "body rig", "inner base selected", "inner front selected", "inner block", "inner pin", "inner back");
  check((await page.locator("#properties h2").textContent()) === "2 selected", "the parts of a group are not counted");
  await page.keyboard.press("Escape");

  // The keys apply to what has just been clicked, even if the simulation has not answered yet.
  const at = await place(top);
  await page.evaluate(({ x, y }) => {
    const { canvas } = (window as unknown as Exposed).gerasim.viewer;
    canvas.setPointerCapture = () => {};
    for (const type of ["pointerdown", "pointerup"]) {
      canvas.dispatchEvent(new PointerEvent(type, { button: 0, buttons: +(type === "pointerdown"), clientX: x, clientY: y, pointerId: 1, bubbles: true }));
    }
    delete (canvas as Partial<HTMLElement>).setPointerCapture;
    document.body.dispatchEvent(new KeyboardEvent("keydown", { key: "h", code: "KeyH", bubbles: true }));
  }, at);
  await expectRows("hidden right after the click", "body rig selected off", "inner base off", "inner front off", "inner block off", "inner pin off", "inner back off");
  await page.keyboard.press("h");
  await page.keyboard.press("Escape");

  // An edge can be measured even if one of its ends is behind the camera.
  const viewBefore = await page.evaluate(() => {
    const { navigation, camera } = (window as unknown as Exposed).gerasim.viewer;
    return [camera.position.toArray(), navigation.center.toArray()];
  });
  await page.evaluate(() => {
    const { viewer } = (window as unknown as Exposed).gerasim;
    const { group } = viewer.pieces.values().next().value!;
    const point = (x: number, y: number, z: number) => group.localToWorld(viewer.camera.position.clone().set(x, y, z));
    viewer.navigation.look(point(15, -6, 9), point(45, 0, 4));
  });
  await page.keyboard.press("m");
  await page.waitForTimeout(100);
  await click([50, 0, 4]);
  await click([50, 0, 4]);
  await expectMeasured(5, "60 mm", "an edge that begins behind the camera");
  await page.locator("#measurements").getByTitle("Remove").last().click();
  await page.keyboard.press("m");
  await page.evaluate(([from, center]) => {
    const { navigation, camera } = (window as unknown as Exposed).gerasim.viewer;
    const vector = (p: number[]) => camera.position.clone().fromArray(p);
    navigation.look(vector(from!), vector(center!));
  }, viewBefore);
  await page.waitForTimeout(100);

  // Cut only one of the components.
  await row("front").click();
  await page.click("#cut");
  await page.locator("#cuts li").getByText("X", { exact: true }).click();
  // It removes what is in front of the camera.
  await page.locator("#cuts").getByTitle("Flip").click();
  await page.locator("#cuts input[type=number]").fill("-5");
  await page.keyboard.press("Enter");
  await page.waitForTimeout(150);
  check((await page.locator("#cuts .target").textContent()) === "2 parts", "the cut is for the selected component");
  // There is a face of the block at zero.
  const setPosition = async (x: number) => {
    await page.locator("#cuts input[type=number]").fill(String(x));
    await page.keyboard.press("Enter");
    await page.waitForTimeout(150);
  };
  await setPosition(0);
  check(!(await sections()).some((n) => n > 0), `nothing is left of a part whose face is in the plane: ${await sections()}`);
  await page.locator("#cuts").getByTitle("Flip").click();
  await page.waitForTimeout(150);
  check((await sections()).some((n) => n > 0), `the face is visible from the other side: ${await sections()}`);
  await page.locator("#cuts").getByTitle("Flip").click();
  await setPosition(-5);
  // Pull it by the arrow, which is somewhere along the normal.
  const position = () => page.locator("#cuts input[type=number]").evaluate((e) => (e as HTMLInputElement).valueAsNumber);
  const view = () => page.evaluate(() => (window as unknown as Exposed).gerasim.viewer.camera.position.toArray().join());
  const camera = await view();
  const [from, to] = [await place([20, 15, 10]), await place([30, 15, 10])];
  let pulled = -5;
  for (let k = -4; k < 6 && pulled === -5; k += 0.15) {
    const [x, y] = [from.x + (to.x - from.x) * k, from.y + (to.y - from.y) * k];
    await page.mouse.move(x, y);
    await page.waitForTimeout(30);
    const isOnArrow = await page.evaluate(() => {
      let found = false;
      (window as unknown as Exposed).gerasim.viewer["scene"].traverse((o) => {
        found ||= (o as unknown as { controls?: { axis: string | null } }).controls?.axis === "Z";
      });
      return found;
    });
    if (!isOnArrow) continue;
    await page.mouse.down();
    await page.mouse.move(x + (to.x - from.x) * 0.3, y + (to.y - from.y) * 0.3, { steps: 4 });
    await page.mouse.up();
    pulled = await position();
  }
  check(Math.abs(pulled + 2) < 1, `the cut can be pulled: ${pulled}`);
  check((await view()) === camera, "the camera does not move in the meantime");
  // It sticks to the axes and to the faces. The angle is relative to the axis X, and the position is that of the plane.
  const align = (mode: string, value: number, bodyTurn = 0) =>
    page.evaluate(([mode, value, bodyTurn]) => {
      const { pieces } = (window as unknown as Exposed).gerasim.viewer;
      for (const { group } of pieces.values()) group.rotation.z += bodyTurn;
      type Controls = { mode: string; object: Object3D; dispatchEvent(e: { type: string }): void };
      const found: Controls[] = [];
      (window as unknown as Exposed).gerasim.viewer["scene"].traverse((o) => {
        const { controls } = o as unknown as { controls?: Controls };
        if (controls?.mode === mode) found.push(controls);
      });
      const { object, dispatchEvent } = found[0]!;
      const [position, quaternion] = [object.position.clone(), object.quaternion.clone()];
      dispatchEvent.call(found[0], { type: "mouseDown" });
      const up = position.clone().set(0, 0, 1);
      if (mode === "rotate") object.quaternion.premultiply(quaternion.clone().setFromAxisAngle(up, value as number));
      else object.position.x += value as number;
      dispatchEvent.call(found[0], { type: "objectChange" });
      const normal = up.applyQuaternion(object.quaternion);
      const result = mode === "rotate" ? Math.acos(Math.min(Math.abs(normal.x), 1)) : object.position.x - position.x;
      object.position.copy(position);
      object.quaternion.copy(quaternion);
      dispatchEvent.call(found[0], { type: "objectChange" });
      for (const { group } of pieces.values()) group.rotation.z -= bodyTurn;
      return result;
    }, [mode, value, bodyTurn] as const);
  // The rings respond to the mouse in the same way in both projections.
  const ring = () =>
    page.evaluate(() => {
      const { viewer } = (window as unknown as Exposed).gerasim;
      type Controls = { mode: string; axis: string | null; object?: Object3D };
      let state = { axis: null as string | null, isFacing: false, normal: [0, 0, 0], x: 0, y: 0 };
      viewer["scene"].traverse((o) => {
        const { controls } = o as unknown as { controls?: Controls };
        if (controls?.mode !== "rotate" || !controls.object) return;
        const { position, quaternion } = controls.object;
        const [at, box] = [position.clone().project(viewer.camera), viewer.canvas.getBoundingClientRect()];
        const normal = position.clone().set(0, 0, 1).applyQuaternion(quaternion).toArray();
        const own = position.clone().set(+(controls.axis === "X"), +(controls.axis === "Y"), 0).applyQuaternion(quaternion);
        const isFacing = Math.abs(own.dot(viewer.camera.getWorldDirection(position.clone()))) > 0.99;
        state = { axis: controls.axis, isFacing, normal, x: box.x + ((at.x + 1) / 2) * box.width, y: box.y + ((1 - at.y) / 2) * box.height };
      });
      return state;
    });
  const swings: number[] = [];
  for (const _ of ["orthographic", "perspective"]) {
    await page.keyboard.press("o");
    await page.waitForTimeout(150);
    const { x, y, normal } = await ring();
    search: for (let radius = 30; radius < 130; radius += 4) {
      for (let k = 0; k < 24; k++) {
        const [px, py] = [x + radius * Math.cos((k * Math.PI) / 12), y + radius * Math.sin((k * Math.PI) / 12)];
        await page.mouse.move(px, py);
        if (!["X", "Y"].includes((await ring()).axis!)) continue;
        await page.keyboard.down("Alt");
        await page.mouse.down();
        let largest = 0;
        for (const [dx, dy] of [[70, 0], [0, 70]] as const) {
          await page.mouse.move(px + dx, py + dy, { steps: 3 });
          const now = (await ring()).normal;
          largest = Math.max(largest, Math.acos(Math.min(normal.reduce((sum, c, i) => sum + c * now[i]!, 0), 1)));
        }
        await page.mouse.move(px, py);
        await page.mouse.up();
        await page.keyboard.up("Alt");
        await page.mouse.move(px + 1, py);
        swings.push((largest * 180) / Math.PI);
        break search;
      }
    }
  }
  const [flat, deep] = swings;
  check(swings.length === 2 && Math.min(...swings) > 10 && Math.abs(flat! / deep! - 1) < 0.5, `the plane is turned by the mouse: ${swings.map((a) => a.toFixed(1))}°`);
  // The ring that faces the viewer follows the pointer around the center.
  const viewState = await page.evaluate(() => (window as unknown as Exposed).gerasim.viewer.navigation.state);
  await page.keyboard.press("o");
  const direction = async () => (await ring()).normal.map((c) => Math.round(1e6 * c) + 0).join();
  const original = await direction();
  await page.locator("#cuts li").getByText("Z", { exact: true }).click();
  for (const key of ["x", "Shift+X", "y", "Shift+Y"]) {
    await page.keyboard.press(key);
    // The handle is where it is displayed, and the view is still turning at first.
    await page.waitForTimeout(400);
    const { x, y, normal } = await ring();
    const at = (radius: number, angle: number) => [x + radius * Math.cos(angle), y - radius * Math.sin(angle)] as const;
    let turnedBy = NaN;
    for (let k = 0; k < 200 && Number.isNaN(turnedBy); k++) {
      const [radius, start] = [20 + 3 * Math.floor(k / 4), 0.6 + 1.5 * (k % 4)];
      await page.mouse.move(...at(radius, start));
      if (!(await ring()).isFacing) continue;
      // The dimensions are in front of the handle.
      if (await page.evaluate(() => (window as unknown as Exposed).gerasim.viewer.canvas.style.cursor)) continue;
      await page.keyboard.down("Alt");
      await page.mouse.down();
      await page.mouse.move(...at(radius, start + 0.2), { steps: 3 });
      await page.mouse.move(...at(radius, start + 0.5), { steps: 3 });
      const now = (await ring()).normal;
      const [back, up] = await page.evaluate(() => {
        const { camera } = (window as unknown as Exposed).gerasim.viewer;
        return [[0, 0, 1], [0, 1, 0]].map((v) => camera.position.clone().fromArray(v).applyQuaternion(camera.quaternion).toArray());
      });
      const right = [up![1]! * back![2]! - up![2]! * back![1]!, up![2]! * back![0]! - up![0]! * back![2]!, up![0]! * back![1]! - up![1]! * back![0]!];
      const dot = (a: number[], b: number[]) => a.reduce((sum, c, i) => sum + c * b[i]!, 0);
      const angle = (n: number[]) => Math.atan2(dot(n, up!), dot(n, right));
      turnedBy = Math.atan2(Math.sin(angle(now) - angle(normal)), Math.cos(angle(now) - angle(normal)));
      await page.mouse.move(...at(radius, start), { steps: 3 });
      await page.mouse.up();
      await page.keyboard.up("Alt");
      await page.mouse.move(x, y);
    }
    check(Math.abs(turnedBy - 0.5) < 0.05, `the ring follows the pointer in the view ${key}: ${turnedBy.toFixed(3)} of 0.5`);
  }
  await page.keyboard.press("o");
  await page.keyboard.press("Control+z");
  await page.waitForTimeout(150);
  check((await direction()) === original, `the turns that have been reverted are not steps: ${original}, ${await direction()}`);
  await page.evaluate((state) => void ((window as unknown as Exposed).gerasim.viewer.navigation.state = state), viewState);
  await page.waitForTimeout(150);
  // The same if the body is turned, the ring is seen at an angle, and it is dragged far.
  const far = await page.evaluate(() => {
    const { viewer } = (window as unknown as Exposed).gerasim;
    type Controls = { mode: string; object?: Object3D; eye: Object3D["position"]; dispatchEvent(e: { type: string }): void } & Record<string, unknown>;
    let c: Controls | undefined;
    viewer["scene"].traverse((o) => {
      const { controls } = o as unknown as { controls?: Controls };
      if (controls?.mode === "rotate" && controls.object) c = controls;
    });
    const { object } = c!;
    const vector = () => object!.position.clone();
    const [saved, start] = [object!.quaternion.clone(), object!.quaternion.clone().setFromAxisAngle(vector().set(1, 2, 3).normalize(), 0.7)];
    const own = vector().set(1, 0, 0).applyQuaternion(start);
    const side = vector().set(0, 1, 0).applyQuaternion(start);
    const eye = own.clone().applyAxisAngle(side, 0.5);
    const across = own.clone().cross(side);
    // Points of the ring as they are seen in the plane that faces the viewer.
    const seen = (angle: number) => {
      const p = side.clone().multiplyScalar(Math.cos(angle)).addScaledVector(across, Math.sin(angle));
      return p.addScaledVector(eye, -p.dot(eye));
    };
    const before = { axis: c!["axis"], eye: c!.eye.clone() };
    Object.assign(c!, { axis: "X" });
    c!.eye.copy(eye);
    (c!["worldQuaternionStart"] as typeof start).copy(start);
    (c!["pointStart"] as typeof eye).copy(seen(0));
    window.dispatchEvent(new Event("blur"));
    let worst = 0;
    const alt = new PointerEvent("pointermove", { altKey: true });
    viewer.canvas.dispatchEvent(alt);
    for (const angle of [1, 2, 2.8, 2.7, 2.8, 2.75, 2.8, -2.8, 1.5]) {
      (c!["pointEnd"] as typeof eye).copy(seen(angle));
      for (let k = 0; k < 5; k++) c!.dispatchEvent({ type: "objectChange" });
      const expected = start.clone().premultiply(start.clone().setFromAxisAngle(own, angle));
      worst = Math.max(worst, expected.angleTo(object!.quaternion));
    }
    viewer.canvas.dispatchEvent(new PointerEvent("pointermove"));
    c!.eye.copy(before.eye);
    Object.assign(c!, { axis: before.axis });
    object!.quaternion.copy(saved);
    return worst;
  });
  check(far < 1e-3, `the ring does not run away: ${far}`);
  const turns = [await align("rotate", 0.07), await align("rotate", 0.2)];
  check(turns[0]! < 1e-3 && Math.abs(turns[1]! - 0.2) < 1e-3, `the plane sticks to the axis: ${turns}`);
  const turned = [await align("rotate", 0.23, 0.3), await align("rotate", 0.07, 0.3)];
  check(Math.abs(turned[0]! - 0.3) < 1e-3 && Math.abs(turned[1]! - 0.07) < 1e-3, `to that of the body, not of the world: ${turned}`);
  // The rings of the handle are aligned with the body as well.
  const twist = await page.evaluate(() => {
    const { viewer } = (window as unknown as Exposed).gerasim;
    const { pieces } = viewer;
    for (const { group } of pieces.values()) group.rotation.z += 0.5;
    [...document.querySelectorAll<HTMLButtonElement>("#cuts .edit button")].find((b) => b.textContent === "X")!.click();
    let worst = 1;
    viewer["scene"].traverse((o) => {
      const { controls } = o as unknown as { controls?: { object?: Object3D } };
      if (!controls?.object) return;
      const { quaternion, position } = controls.object;
      for (const own of [[1, 0, 0], [0, 1, 0], [0, 0, 1]]) {
        const d = position.clone().fromArray(own).applyQuaternion(quaternion).applyQuaternion(pieces.values().next().value!.group.quaternion.clone().invert());
        worst = Math.min(worst, Math.max(...d.toArray().map(Math.abs)));
      }
    });
    for (const { group } of pieces.values()) group.rotation.z -= 0.5;
    return worst;
  });
  check(twist > 0.999, `the handle is aligned with the body: ${twist}`);
  await page.keyboard.press("Control+z");
  await page.waitForTimeout(150);
  const face = -(await position());
  const shifts = [await align("translate", face + 0.2), await align("translate", face - 2.5)];
  check(Math.abs(shifts[0]! - face) < 1e-3 && Math.abs(shifts[1]! - face + 2.5) < 1e-3, `the plane sticks to the face at ${face}: ${shifts}`);
  await page.locator("#cuts input[type=number]").fill("-5");
  await page.keyboard.press("Enter");
  await page.waitForTimeout(150);
  await page.keyboard.press("Escape");
  await page.keyboard.press("Escape");
  await shot(page, "cut");
  check((await sections()).some((n) => n > 0), `the inside is visible: ${await sections()}`);

  // Divide it step by step. Everything stays with the parts that it is attached to.
  await page.keyboard.press("Shift+H");
  await row("back").click();
  await page.keyboard.press("h");
  await row("rig").click();
  // Saving waits for the simulation.
  await page.evaluate(() => {
    const press = (key: string, code: string, shiftKey = false) =>
      document.body.dispatchEvent(new KeyboardEvent("keydown", { key, code, shiftKey, bubbles: true }));
    press("p", "KeyP");
    press("H", "KeyH", true);
  });
  const during = await decode(new Blob([await save()]));
  check(during.bodies.length === 3 && during.bodies.every((b) => b.pieces[0]!.density > 0), "a scene can be saved while a body is being divided");
  const selected3 = await rows();
  await page.keyboard.press("Escape");
  await click([20, 50, 14]);
  check((await rows()).includes("body back selected"), `a part that has been shown in the meantime can be clicked: ${await rows()}`);
  for (const name of ["base", "front", "back"]) await row(name).click({ modifiers: name === "base" ? [] : ["Control"] });
  check(String(await rows()) === String(selected3), "several bodies can be selected");
  await expectRows("components", "group rig", "body base selected", "body front selected", "inner block", "inner pin", "body back selected");
  const mates = () => page.locator("#mates li .name").allTextContents().then(String);
  await page.keyboard.press("Shift+KeyP");
  await page.waitForTimeout(100);
  await click([50, 5, 4]);
  await click([28, 20, 14]);
  await page.waitForSelector("#mates li", { timeout: 15000 });
  check((await mates()) === "Parallel: base, front", `parts are mated: ${await mates()}`);
  await row("front").click();
  await page.locator("#properties").getByText("Split").click();
  await page.waitForFunction(() => document.querySelector("#part-count")!.textContent === "4", null, { timeout: 10000 });
  check((await mates()) === "Parallel: base, block", `the mate is kept: ${await mates()}`);
  await expectRows("one of them is divided further", "group rig", "body base", "group front", "body block selected", "body pin selected", "body back");
  check((await measurements()).length === 4, "the measurements are kept");
  await page.keyboard.press("Escape");
  await row("base").click();
  await page.keyboard.press("l");
  await page.keyboard.press("Escape");
  await expectRows("fixed", "group rig", "body base fixed", "group front", "body block", "body pin", "body back");
  await row("back").click();
  await page.keyboard.press("t");
  await page.keyboard.press("Escape");
  await page.waitForTimeout(150);

  // All of this can be saved.
  await page.keyboard.press("e");
  await page.keyboard.press("g");
  await page.keyboard.press("o");
  const state = async () => ({
    mates: await mates(),
    projection: await page.getAttribute("#ortho", "aria-pressed"),
    view: await page.evaluate(() => (window as unknown as Exposed).gerasim.viewer.navigation.state),
    displayed: await page.locator("#edges[aria-pressed=true], #grid[aria-pressed=true]").count(),
    measurements: await page.locator("#measurements li").allTextContents(),
    cuts: await page.locator("#cuts li").allTextContents(),
    bodies: await page.locator(BODY).allTextContents(),
    fixed: await page.locator(`${BODY}.fixed`).count(),
    sections: await sections(),
    opacity: await page.evaluate(() =>
      [...(window as unknown as Exposed).gerasim.viewer.pieces.values()].map(({ styles }) => [...styles.values()].map((s) => s.opacity)),
    ),
  });
  const before = JSON.stringify(await state());
  check((await state()).displayed === 0, "the edges and the grid can be hidden");
  const saved = await save();
  const asked = page.waitForEvent("dialog", { timeout: 15000 }).then((d) => d.type(), () => "none");
  await openApplication(page, url);
  check((await asked) === "beforeunload", `the page does not close without asking: ${await asked}`);
  await page.setInputFiles("#scene-file", saveText("rig.gerasim", saved));
  await page.waitForFunction(() => document.querySelector("#part-count")!.textContent === "4", null, { timeout: 10000 });
  await page.waitForTimeout(500);
  await row("front").locator(".twisty").click();
  const after = JSON.stringify(await state());
  check(before === after, `the scene is the same after opening${before === after ? "" : `:\n${before}\n${after}`}`);
  const scene = await decode(new Blob([saved]));
  check(scene.sources.length === 1 && scene.bodies.length === 4, "the file is stored once");
  await shot(page, "reopened");

  // Everything can be undone, one step at a time.
  check(await page.isDisabled("#undo"), "there is nothing to undo after a scene has been opened");
  const everything = async () => {
    const poses = await page.evaluate(() =>
      [...(window as unknown as Exposed).gerasim.viewer.pieces.values()].map(({ group: { position, quaternion } }) =>
        [...position.toArray(), ...quaternion.toArray()].map((x) => Number(x.toFixed(3)) + 0).join(),
      ).sort(),
    );
    const { view, ...rest } = await state();
    return JSON.stringify([{ ...rest, bodies: rest.bodies.sort(), opacity: rest.opacity.map(String).sort(), sections: rest.sections.sort() }, poses, await page.locator("#cuts input[type=number]").evaluateAll((list) => list.map((e) => (e as HTMLInputElement).value))]);
  };
  const steps: [string, () => Promise<void>][] = [
    ["hiding", async () => {
      await row("back").click();
      await page.keyboard.press("h");
    }],
    ["removal of a measurement", () => page.locator("#measurements").getByTitle("Remove").first().click()],
    ["a cut that is moved", async () => {
      await page.locator("#cuts input[type=number]").fill("-7");
      await page.keyboard.press("Enter");
    }],
    ["removal of a part that is mated", async () => {
      await row("block").click();
      await page.keyboard.press("Delete");
    }],
    ["a mate", async () => {
      await page.keyboard.press("Shift+KeyP");
      await page.waitForTimeout(100);
      await click([50, 5, 4]);
      await click([40, 15, 16]);
      await page.waitForFunction(() => document.querySelectorAll("#mates li").length === 1, null, { timeout: 15000 });
    }],
    ["fixing", async () => {
      await row("base").click();
      await page.keyboard.press("l");
    }],
    ["removal of everything", async () => {
      for (const name of ["base", "pin", "back"]) await row(name).click({ modifiers: name === "base" ? [] : ["Control"] });
      await page.keyboard.press("Delete");
    }],
  ];
  /** Waits until this is so, or until nothing changes anymore if the state is not known. */
  const settle = async (expected?: string) => {
    let found = await everything();
    for (let k = 0; k < 50 && found !== expected; k++) {
      await page.waitForTimeout(200);
      const next = await everything();
      if (expected === undefined && next === found && k > 2) break;
      found = next;
    }
    return found;
  };
  const compare = (found: string, expected: string, what: string) =>
    check(found === expected, `${what}${found === expected ? "" : `:\n${expected}\n${found}`}`);
  const states = [await settle()];
  for (const [name, act] of steps) {
    await act();
    states.push(await settle());
    check(states.at(-1) !== states.at(-2), `${name} changes something`);
  }
  for (const [i, [name]] of [...steps.entries()].reverse()) {
    await page.keyboard.press("Control+z");
    compare(await settle(states[i]), states[i]!, `${name} is undone`);
  }
  check(await page.isDisabled("#undo"), "everything has been undone");
  for (const [i, [name]] of steps.entries()) {
    await page.keyboard.press("Control+y");
    compare(await settle(states[i + 1]), states[i + 1]!, `${name} is done again`);
  }
  for (const i of [...steps.keys()].reverse()) {
    await page.click("#undo");
    await settle(states[i]);
  }
  compare(await settle(states[0]), states[0]!, "it can be undone again");
  await page.keyboard.press("Escape");

  // Something that turns out to change nothing does not affect what can be done again.
  const base = await place([50, 5, 4]);
  await page.keyboard.down("Shift");
  await page.mouse.click(base.x, base.y);
  await page.keyboard.up("Shift");
  await page.waitForFunction(() => document.querySelector("#toasts")!.textContent!.includes("is fixed"), null, { timeout: 15000 });
  check((await page.isEnabled("#redo")) && (await page.isDisabled("#undo")), "a fixed part cannot be picked up, which is not a step");
  const handles = () => page.locator("#cuts li.selected").count();
  await page.locator("#cuts input[type=number]").fill("-6");
  await page.keyboard.press("Enter");
  check((await handles()) === 1, "the cut can be moved further");
  await page.keyboard.press("Control+z");
  await settle(states[0]);
  check((await handles()) === 1, "it still can after undoing the movement");
  await page.keyboard.press("Escape");
  await page.keyboard.press("Shift+H");
  await page.waitForTimeout(100);
  check(await page.isEnabled("#redo"), "a command that changes nothing is not a step");
  // A corner has no size, so this click has not changed anything yet.
  await page.keyboard.press("m");
  const points = (await measurements()).length;
  await click([60, 0, 4]);
  await page.waitForFunction(() => document.querySelector("#prompt")!.textContent!.includes("another feature"), null, { timeout: 15000 });
  await page.keyboard.press("Control+z");
  await click([60, 20, 4]);
  await expectMeasured(points + 1, "70 mm", "the corner has been forgotten");
  await page.keyboard.press("m");
  await page.keyboard.press("Control+z");
  await expectCount("#measurements li", points, "this is undone too");
  // The size of the first feature is undone together with its selection.
  const count = (await measurements()).length;
  await page.keyboard.press("m");
  await click([20, 0, 4]);
  await expectMeasured(count + 1, "60 mm", "an edge");
  await page.keyboard.press("Control+z");
  await expectCount("#measurements li", count, "the measurement is undone");
  await click([60, 20, 4]);
  await expectMeasured(count + 1, "70 mm", "the next click begins another measurement");
  await page.keyboard.press("m");
  await page.keyboard.press("Control+z");
  await expectCount("#measurements li", count, "everything is as it was");

  // The parts fall apart, and the measurements follow them.
  await page.keyboard.press("Space");
  await row("pin").click();
  await page.keyboard.press("Delete");
  await expectRows("removed", "group rig", "body base fixed", "group front", "body block", "body back");
  check((await measurements()).length === 2, `the measurements disappear with the part: ${await measurements()}`);
  await page.locator("#cuts .target").click();
  await page.waitForTimeout(100);
  check((await page.locator("#cuts .target").textContent()) === "All", "the cut can be applied to everything");
  await page.locator("#cuts").getByTitle("Remove").click();
  check(!(await page.locator("#cut-section").isVisible()) && !(await sections()).length, "the cut is removed");
  check((await mates()) === "Parallel: base, block", "the mate is still there");
  // Its faces are highlighted.
  const marks = () =>
    page.evaluate(() => {
      const all = [...(window as unknown as Exposed).gerasim.viewer.pieces.values()];
      return all.flatMap((b) => b.group.children).filter((c) => c.renderOrder === 0 && "clippingPlanes" in c && c.children[0]?.renderOrder === 10).length;
    });
  await page.locator("#mates .name").click();
  check((await marks()) === 2 && (await page.locator("#mates li.selected").count()) === 1, "the faces of the mate are highlighted");
  await shot(page, "mate");
  await page.locator("#mates .name").click();
  check((await marks()) === 0 && (await page.locator("#mates li.selected").count()) === 0, "they are not anymore");
  await row("block").click();
  await page.keyboard.press("Delete");
  await page.waitForTimeout(100);
  check((await mates()) === "", "the mate disappears with the part");
  // The last cut is the one to be deleted, even if its body has been divided since then.
  await row("back").click();
  await page.keyboard.press("c");
  await page.keyboard.press("p");
  await expectRows("divided", "group rig", "body base fixed", "group back", "body block selected", "body pin selected");
  await page.keyboard.press("Delete");
  await page.waitForTimeout(100);
  check((await page.locator("#cuts li").count()) === 0 && (await page.locator(BODY).count()) === 3, "only the cut is deleted");

  // The shortcuts of the selection.
  await page.keyboard.press("Control+i");
  await expectRows("inverted", "group rig", "body base selected fixed", "group back", "body block", "body pin");
  await page.keyboard.press("Control+a");
  await expectRows("all are selected", "group rig", "body base selected fixed", "group back", "body block selected", "body pin selected");
  await page.keyboard.press("Control+i");
  await expectRows("none are left", "group rig", "body base fixed", "group back", "body block", "body pin");
  await page.keyboard.press("Control+i");
  await expectRows("all of them again", "group rig", "body base selected fixed", "group back", "body block selected", "body pin selected");
  // The same with the mouse. The first body is under the others.
  await page.keyboard.press("Escape");
  const spots = await page.evaluate(() => {
    const { viewer } = (window as unknown as Exposed).gerasim;
    const area = viewer.canvas.getBoundingClientRect();
    return [...viewer.pieces.keys()].slice(1).map((id) => {
      const { min, max } = viewer.boxes(id)[0]!;
      const at = min.clone().lerp(max, 0.5).setZ(max.z).project(viewer.camera);
      return [area.x + ((at.x + 1) / 2) * area.width, area.y + ((1 - at.y) / 2) * area.height] as const;
    });
  });
  const numbers: number[] = [];
  await page.keyboard.down("Control");
  for (const [x, y] of [...spots, ...spots]) {
    await page.mouse.click(x, y);
    await page.waitForTimeout(150);
    numbers.push(await page.locator(`${BODY}.selected`).count());
  }
  await page.keyboard.up("Control");
  check(numbers.join() === "1,2,1,0", `several bodies can be selected in the view: ${numbers}`);
  // The text fields keep their own meaning of the first one.
  await row("block").click();
  await page.locator("#properties .mass-field input").click();
  await page.keyboard.press("Control+a");
  await expectRows("only the text is selected", "group rig", "body base fixed", "group back", "body block selected", "body pin");
  await page.keyboard.press("Escape");

  // The hidden parts remind of themselves while they are moving.
  const ghosts = () =>
    page.evaluate(() => [...(window as unknown as Exposed).gerasim.viewer.pieces.values()].filter((b) => b.ghost?.visible && b.ghost.children.length).length);
  const expectGhosts = async (count: number, what: string) => {
    for (let k = 0; k < 50 && (await ghosts()) !== count; k++) await page.waitForTimeout(100);
    check((await ghosts()) === count, `${what}: ${await ghosts()}`);
  };
  await row("block").click();
  await row("pin").click({ modifiers: ["Control"] });
  await page.keyboard.press("h");
  await page.keyboard.press("Escape");
  await expectGhosts(0, "the hidden parts are not displayed while they are at rest");
  await row("base").click();
  await page.keyboard.press("l");
  const corner = await place([50, 5, 4]);
  await page.keyboard.down("Shift");
  await page.mouse.click(corner.x, corner.y);
  await page.keyboard.up("Shift");
  await page.waitForSelector(PROMPT, { timeout: 15000 });
  for (let k = 1; k <= 20; k++) {
    await page.mouse.move(corner.x + 5 * k, corner.y);
    await page.waitForTimeout(20);
  }
  await expectGhosts(2, "the edges of the parts that are being moved");
  await shot(page, "ghosts");
  await page.keyboard.press("Escape");
  await expectGhosts(0, "they disappear when everything is at rest");

  // The edges that appear where a part is cut can be measured too.
  await page.keyboard.press("Control+a");
  await page.keyboard.press("Delete");
  await expectCount(BODY, 0, "everything is removed");
  await page.setInputFiles("#files", makeShaft());
  await page.click("dialog.import button.primary:enabled", { timeout: 20000 });
  await page.waitForSelector(BODY, { timeout: 20000 });
  // The plane does not follow the part, which has to fall first.
  await page.waitForFunction(() => document.querySelector<HTMLElement>("#status")!.hidden, null, { timeout: 20000 });
  const aim = (direction: Point, at: Point) =>
    page.evaluate(([direction, at]) => {
      const { viewer } = (window as unknown as Exposed).gerasim;
      const { group } = viewer.pieces.values().next().value!;
      const center = group.localToWorld(group.position.clone().set(...at));
      viewer.navigation.look(center.clone().add(center.clone().set(...direction)), center);
    }, [direction, at] as const);
  /** The plane is this far from the highest or the farthest point of the part. */
  const cutAt = async (axis: string, depth: number) => {
    await page.locator("#cuts li").getByText(axis, { exact: true }).click();
    const most = await page.locator("#cuts input[type=range]").evaluate((e) => Number((e as HTMLInputElement).max));
    await page.locator("#cuts input[type=number]").fill(String(most - depth));
    await page.keyboard.press("Enter");
    await page.waitForTimeout(150);
  };
  const measureAt = async (expected: string, what: string, ...points: Point[]) => {
    await page.keyboard.press("m");
    for (const p of points) await click(p);
    await expectMeasured(1, expected, what);
    await page.keyboard.press("m");
    await page.locator("#measurements").getByTitle("Remove").first().click();
  };
  await aim([20, -15, 30], [0, 0, 30]);
  await page.keyboard.press("c");
  await cutAt("Z", 10);
  await shot(page, "section");
  const [side, c] = [[4, 1, 30], Math.SQRT1_2] as [Point, number];
  await measureAt("6 mm", "the edge of the section of a flat face", side);
  await measureAt("90°, 4 mm", "from this edge to the axis", side, [-3, 0, 25]);
  await measureAt("⌀ 6 mm", "the hole is round in the section", [-3 * c, 3 * c, 30]);
  await measureAt("⌀ 10 mm", "so is the outer surface", [-5 * c, -5 * c, 30]);
  await measureAt("6 mm", "the corners of the section", [4, -3, 30], [4, 3, 30]);
  await measureAt("10 mm", "from the section to the other end of the flat face", side, [4, 1, 20]);
  // The other end of the flat face is right behind the section if seen from above.
  const isPerspective = (await page.getAttribute("#ortho", "aria-pressed")) !== "true";
  if (isPerspective) await page.keyboard.press("o");
  await aim([0, 0, 50], [0, 0, 30]);
  await page.keyboard.press("m");
  await click([4, -3, 30]);
  await aim([20, -15, 30], [0, 0, 30]);
  await click([4, -3, 20]);
  await expectMeasured(1, "10 mm", "the nearest one of the corners");
  await page.keyboard.press("m");
  await page.locator("#measurements").getByTitle("Remove").first().click();
  if (isPerspective) await page.keyboard.press("o");

  // The outline of what is cut away, such as the end of the shaft.
  const removed: Point = [-5, 0, 40];
  const remains = () => page.evaluate(() => (window as unknown as Exposed).gerasim.viewer.pieces.values().next().value!.remains.length);
  const background = await color(removed);
  const outline = page.locator("#cuts").getByTitle("Show the outline");
  await outline.click();
  await page.waitForTimeout(150);
  await shot(page, "cut-outline");
  check((await remains()) === 1 && differ(await color(removed), background) > 8, `the outline is displayed: ${(await color(removed)).map(Math.round)}, ${background.map(Math.round)}`);
  await page.keyboard.press("Control+z");
  await page.waitForTimeout(300);
  check((await remains()) === 0 && differ(await color(removed), background) < 2, "this can be undone");
  await page.keyboard.press("Control+y");
  await page.waitForTimeout(300);
  check((await remains()) === 1 && (await outline.getAttribute("aria-pressed")) === "true", "and done again");
  await page.keyboard.press("e");
  await page.waitForTimeout(150);
  check(differ(await color(removed), background) > 8, "it does not depend on the other edges");
  await page.keyboard.press("e");
  // Something else that removes it applies to the outline too.
  await page.keyboard.press("Escape");
  await page.keyboard.press("c");
  await page.locator("#cuts li").nth(1).getByText("Z", { exact: true }).click();
  await page.waitForTimeout(150);
  check((await remains()) === 1 && differ(await color(removed), background) < 2, `another cut without an outline: ${await remains()}`);
  await page.locator("#cuts").getByTitle("Remove").last().click();
  await page.waitForTimeout(150);
  await page.locator("#cuts li").first().click();

  await cutAt("Y", 5);
  await aim([20, -60, 20], [0, 0, 20]);
  await shot(page, "section-along");
  await measureAt("6 mm", "the width of the hole in a section along it", [-3, 0, 15], [3, 0, 15]);
  await measureAt("10 mm", "the width of the shaft", [-5, 0, 15], [5, 0, 15]);
  await measureAt("9 mm", "the width at the flat face", [-5, 0, 28], [4, 0, 28]);
  check((await page.locator(".toast.error").count()) === 0, "no error messages");
});
