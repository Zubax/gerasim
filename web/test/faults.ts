// Tests what the user is told if something is wrong.

import { once } from "node:events";
import { createReadStream, readFileSync } from "node:fs";
import { createServer } from "node:http";
import type { AddressInfo } from "node:net";
import type { BrowserContextOptions, Page } from "playwright-core";
import type { PhysicsClient } from "../src/physics.ts";
import { explain } from "../src/loading.ts";
import { BODY, type Exposed, box, check, kernel, run, save, saveText, shot } from "./browser.ts";

check(explain(new RangeError("WebAssembly.Memory(): could not allocate memory")) === "not enough memory", "the lack of memory");

await run(4185, async (page, url) => {
  const browser = page.context().browser()!;
  const visit = async (prepare: (page: Page) => Promise<unknown>, options: BrowserContextOptions = {}, address = url) => {
    const context = await browser.newContext(options);
    const visitor = await context.newPage();
    visitor.on("dialog", (d) => d.accept());
    await prepare(visitor);
    await visitor.goto(address);
    return visitor;
  };
  /** Checks the message, which is the only one. */
  const expect = async (visitor: Page, kind: string, expected: string) => {
    await visitor.locator(kind).first().waitFor({ timeout: 20000 }).catch(() => {});
    const found = await visitor.locator(kind).allTextContents();
    check(found.length === 1 && found[0]!.includes(expected), `${expected}: ${found.join(" | ")}`);
  };
  const isReady = (visitor: Page) => visitor.locator("body[data-ready]").waitFor({ state: "attached", timeout: 20000 });

  const requests: string[] = [];
  const phone = {
    userAgent: "Mozilla/5.0 (Linux; Android 16; K) AppleWebKit/537.36 (KHTML, like Gecko) Chrome/158.0.0.0 Mobile Safari/537.36",
    viewport: { width: 412, height: 900 },
    isMobile: true,
    hasTouch: true,
  };
  const mobile = await visit(async (p) => p.on("request", (r) => requests.push(r.url())), phone);
  await expect(mobile, "#refusal", "does not work on phones");
  await mobile.waitForTimeout(500);
  check(!requests.some((r) => r.includes(".wasm")), "the application is not downloaded there");
  await shot(mobile, "phone");
  await mobile.context().close();

  // Something is not supported by the browser.
  const old = await visit((p) => p.addInitScript(() => Reflect.deleteProperty(Promise, "withResolvers")));
  await expect(old, "#refusal", "This browser is too old");
  const blind = await visit((p) =>
    p.addInitScript(() => {
      Object.defineProperty(navigator, "gpu", { value: undefined });
      HTMLCanvasElement.prototype.getContext = () => null;
    }),
  );
  await expect(blind, "#refusal", "graphics acceleration");
  check(!(await blind.locator("#toolbar").isVisible()), "nothing else is displayed");
  await shot(blind, "refusal");
  const bare = await visit((p) => p.addInitScript(() => Reflect.deleteProperty(window, "WebAssembly")));
  await expect(bare, "#refusal", "WebAssembly is turned off");
  const ancient = await visit((p) => p.route(/assets\/index-.*\.js/, (r) => r.fulfill({ contentType: "text/javascript", body: "}" })));
  await expect(ancient, "#refusal", "This browser is too old");
  for (const visitor of [old, blind, bare, ancient]) await visitor.context().close();

  // Something cannot be downloaded.
  const without = (path: RegExp) => visit((p) => p.route(path, (r) => r.abort()));
  for (const [path, expected] of [
    [/assets\/index-.*\.js/, "The application cannot be downloaded"],
    [/assets\/main-.*\.js/, "The application cannot be downloaded"],
    [/assets\/index-.*\.css/, "The application cannot be downloaded"],
    [/assets\/physics-.*\.js/, "The simulation cannot be downloaded"],
    [/gerasim_wasm.*\.wasm/, "The connection to the server is lost"],
  ] as const) {
    const visitor = await without(path);
    await expect(visitor, "#refusal", expected);
    await visitor.context().close();
  }
  const partial = await visit((p) =>
    p.route(/gerasim_wasm.*\.wasm/, async (r) => {
      const response = await r.fetch();
      await r.fulfill({ response, body: (await response.body()).subarray(0, 100_000) });
    }),
  );
  await expect(partial, "#refusal", "The connection to the server is lost");
  await partial.context().close();
  const [file] = save({ block: box([20, 20, 10], [0, 0, 0]) });
  for (const [path, expected] of [
    [/assets\/import-.*\.js/, "the importer cannot be downloaded"],
    [/occt-wasm.*\.wasm/, "cannot load the CAD kernel: the connection to the server is lost"],
  ] as const) {
    const visitor = await without(path);
    await isReady(visitor);
    await visitor.setInputFiles("#files", file!);
    await expect(visitor, ".toast.error", expected);
    await visitor.context().close();
  }

  // A server that does not send the headers.
  const plain = createServer((request, response) => {
    const path = `dist${request.url === "/" ? "/index.html" : request.url}`;
    const types: Record<string, string> = { html: "text/html", js: "text/javascript", css: "text/css" };
    response.setHeader("Content-Type", types[path.split(".").at(-1)!] ?? "application/octet-stream");
    createReadStream(path).on("error", () => response.destroy()).pipe(response);
  }).listen(0);
  await once(plain, "listening");
  const other = await visit(async () => {}, {}, `http://localhost:${(plain.address() as AddressInfo).port}/`);
  await expect(other, "#refusal", "cross-origin isolation");
  await other.context().close();
  plain.close();

  // A bug report contains what the user would hardly think of.
  await page.context().route("https://github.com/**", (r) => r.fulfill({ body: "GitHub" }));
  // It is built by the server for a certain commit.
  const commit = process.env["GITHUB_SHA"];
  const version = await page.locator("#version").evaluate((a) => `${a.textContent} ${(a as HTMLAnchorElement).href}`);
  check(commit ? version.endsWith(` · ${commit.slice(0, 7)} https://github.com/Zubax/gerasim/commit/${commit}`) : version === "Local build ", `the version: ${version}`);
  const [issue] = await Promise.all([page.context().waitForEvent("page", { timeout: 10000 }), page.click("#bug")]);
  const report = new URL(issue.url());
  const facts = report.searchParams.get("body") ?? "";
  check(report.href.startsWith("https://github.com/Zubax/gerasim/issues/new?") && /Version: .+\nBrowser: Mozilla.+\nGraphics: Web(GPU|GL), .+/.test(facts), `a bug can be reported: ${facts.split("---")[1]!.trim().replaceAll("\n", "; ")}`);
  await issue.close();

  // Wrong files.
  for (const [text, expected] of [["", "not a STEP file"], ["ISO-10303-21;\nHEADER;\nENDSEC;\nDATA;\nENDSEC;\nEND-ISO-10303-21;", "no solids found"]] as const) {
    await page.setInputFiles("#files", saveText("wrong.step", text));
    await expect(page, ".toast.error", expected);
    await page.locator(".toast.error").click();
  }

  // The transfer of this one has been interrupted.
  const [pair] = save({ pair: kernel.makeCompound([box([20, 20, 10], [0, 0, 0]), box([10, 10, 10], [40, 0, 0])]) });
  const text = readFileSync(pair!, "latin1");
  await page.setInputFiles("#files", saveText("partial.step", text.slice(0, text.lastIndexOf("ENDSEC"))));
  await page.click("dialog.import button.primary:enabled", { timeout: 20000 });
  await expect(page, ".toast.error", "the end of the file is missing");
  await page.locator(".toast.error").click();
  await page.locator(BODY).first().click();
  await page.keyboard.press("Delete");

  // The work can be saved after both the graphics card and the server have been disconnected.
  await page.setInputFiles("#files", file!);
  await page.click("dialog.import button.primary:enabled", { timeout: 20000 });
  await page.locator(BODY).waitFor({ timeout: 20000 });
  await page.evaluate(() => {
    const renderer = (window as unknown as Exposed).gerasim.viewer["renderer"];
    const { device, gl } = renderer.backend as { device?: { destroy(): void }; gl?: WebGL2RenderingContext };
    gl?.getExtension("WEBGL_lose_context")!.loseContext();
    if (!device) return;
    device.destroy();
    // This is not considered an error if done on purpose.
    renderer.onDeviceLost({ api: "WebGPU", message: "test", reason: null, originalEvent: {} as never });
  });
  await expect(page, ".toast.fatal", "Save the scene and reload the page");
  await page.context().setOffline(true);
  await page.evaluate(() => Reflect.deleteProperty(window, "showSaveFilePicker"));
  const [download] = await Promise.all([page.waitForEvent("download", { timeout: 20000 }), page.click("#save")]);
  check(download.suggestedFilename().endsWith(".gerasim"), "the scene is saved after that");
  await page.locator(".toast.info", { hasText: "Passed to the downloads" }).waitFor({ timeout: 20000 });
  const [again] = await Promise.all([page.waitForEvent("download", { timeout: 20000 }), page.click("#save")]);
  check(again.suggestedFilename().endsWith(".gerasim"), "and once more");

  // The simulation crashes because of wrong data.
  const crashed = await visit(async () => {});
  await isReady(crashed);
  await crashed.evaluate(() => {
    const { physics } = (window as unknown as { gerasim: { physics: PhysicsClient } }).gerasim;
    for (let k = 0; k < 3; k++) physics.call.moveGrab([] as never).catch(() => {});
  });
  await expect(crashed, ".toast.fatal", "The simulation has crashed. Reload the page");
  await crashed.setInputFiles("#files", file!);
  await crashed.click("dialog.import button.primary:enabled", { timeout: 20000 });
  await expect(crashed, ".toast.error", "the simulation has crashed");
});
