// Imports a file as separate components and measures the speed of the pile. Usage: npm run split -- file.step

import { chromium } from "playwright-core";
import { spawn } from "node:child_process";

const server = spawn("node_modules/.bin/vite", ["preview", "--port", "4181", "--strictPort", "--bypass-lock"], { stdio: "ignore" });
const browser = await chromium.launch({ channel: "chrome", args: ["--enable-unsafe-webgpu", "--enable-features=Vulkan", "--use-angle=vulkan", "--ignore-gpu-blocklist"] });
const page = await browser.newPage({ viewport: { width: 1400, height: 850 } });
page.on("pageerror", (e) => console.log("exception", e.message));
await new Promise((r) => setTimeout(r, 700));
await page.goto("http://localhost:4181/");
await page.waitForSelector("body[data-ready]", { state: "attached" });
await page.setInputFiles("#files", process.argv[2]!);
await page.waitForSelector("dialog.import button.primary:enabled");
await page.check(`input[value=${process.argv[3] ?? "components"}]`);
await page.click("dialog.import button.primary");
await page.waitForFunction(() => document.querySelectorAll("#parts li").length > 1, null, { timeout: 30000 });
console.log(await page.textContent("#part-count"), "bodies");
for (let i = 0; i < 24; i++) {
  await page.waitForTimeout(500);
  const s = await page.textContent("#status");
  if (i % 3 === 0 || s!.startsWith("At rest")) console.log((i + 1) / 2, s);
  if (s!.startsWith("At rest")) break;
}
if (process.env["SHOTS"]) await page.screenshot({ path: `${process.env["SHOTS"]}/split.png` });
console.log("errors:", await page.locator(".toast.error").allTextContents());
await browser.close();
server.kill();
