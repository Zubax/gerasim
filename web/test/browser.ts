// Serves the built application and opens it in Chrome. Set SOFTWARE to do without a GPU, and SHOTS to a directory to
// save screenshots.

import { spawn } from "node:child_process";
import { mkdtempSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { OcctKernel, type ShapeHandle } from "occt-wasm";
import { type Page, chromium } from "playwright-core";
import type { Viewer } from "../src/viewer.ts";

/** What the application exposes for experiments. */
export type Exposed = { gerasim: { viewer: Viewer; isSettled: () => boolean } };

/** Rows of the tree; the others are groups of bodies or parts of them. */
export const BODY = "#parts li.body";

/** Tells what to do next while a tool is in use or something is held; a hint about the selection may be there otherwise. */
export const PROMPT = "#prompt:not([hidden], .hint)";

export const kernel = await OcctKernel.init();
export const box = (size: [number, number, number], at: [number, number, number]) =>
  kernel.translate(kernel.makeBox(...size), ...at);

export function saveText(name: string, content: string | Uint8Array): string {
  const path = `${mkdtempSync(`${tmpdir()}/gerasim-`)}/${name}`;
  writeFileSync(path, content);
  return path;
}

/** Saves the shapes in STEP files named after them. */
export function save(shapes: Record<string, ShapeHandle>): string[] {
  return Object.entries(shapes).map(([name, shape]) => saveText(`${name}.step`, kernel.exportStep(shape)));
}

let failed = false;

export function check(ok: boolean, what: string): void {
  console.log(`${ok ? "ok" : "FAILED"}: ${what}`);
  failed ||= !ok;
}

export async function openApplication(page: Page, url: string): Promise<void> {
  await page.goto(url);
  await page.waitForSelector("body[data-ready]", { state: "attached", timeout: 15000 });
}

/** Runs the test and exits. */
export async function run(port: number, test: (page: Page, url: string) => Promise<void>): Promise<never> {
  // Both variants can be tested at the same time.
  if (process.env["SOFTWARE"]) port += 100;
  const args = ["preview", "--port", String(port), "--strictPort", "--bypass-lock"];
  const server = spawn("node_modules/.bin/vite", args, { stdio: "ignore" });
  const browser = await chromium.launch({
    channel: "chrome",
    args: process.env["SOFTWARE"]
      ? ["--disable-gpu", "--use-angle=swiftshader", "--enable-unsafe-swiftshader"]
      : ["--enable-unsafe-webgpu", "--enable-features=Vulkan", "--use-angle=vulkan", "--ignore-gpu-blocklist"],
  });
  try {
    const page = await browser.newPage({ viewport: { width: 1400, height: 850 } });
    page.on("console", (m) => ["error", "warning"].includes(m.type()) && console.log(`  [${m.type()}] ${m.text()}`));
    // The page asks for a confirmation when it is about to be closed.
    page.on("dialog", (d) => d.accept());
    page.on("pageerror", (e) => check(false, `no exceptions: ${e.message}`));
    const url = `http://localhost:${port}/`;
    for (let k = 0; k < 50 && !(await fetch(url).catch(() => null)); k++) await page.waitForTimeout(100);
    await openApplication(page, url);
    await test(page, url);
  } catch (error) {
    check(false, String(error));
  } finally {
    await browser.close();
    server.kill();
  }
  process.exit(failed ? 1 : 0);
}

export async function shot(page: Page, name: string): Promise<void> {
  if (process.env["SHOTS"]) await page.screenshot({ path: `${process.env["SHOTS"]}/${name}.png` });
}

/** What the tests do with the files and the tree. */
export function panelOf(page: Page) {
  const bodies = () => page.locator("#part-count").textContent().then(Number);
  const expectBodies = async (count: number, what: string) => {
    for (let k = 0; k < 200 && (await bodies()) !== count; k++) await page.waitForTimeout(50);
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
  /** The marks of the rows that stand for bodies or for something that they have been made of. */
  const rows = () =>
    page.locator(BODY).evaluateAll((all) =>
      all
        .map((row) => {
          const marks = ["guest", "selected", "fixed"].filter((c) => row.classList.contains(c));
          return [row.querySelector(".name")!.textContent, row.querySelector(".glue") ? "glued" : "", ...marks].filter(Boolean).join(" ");
        })
        .join(", "),
    );
  const expectRows = async (expected: string, what: string) => {
    for (let k = 0; k < 40 && (await rows()) !== expected; k++) await page.waitForTimeout(50);
    check((await rows()) === expected, `${what}: ${await rows()}`);
  };
  const row = (name: string) => page.locator(BODY, { has: page.locator(".name", { hasText: name }) });
  return { load, expectBodies, expectRows, row };
}
