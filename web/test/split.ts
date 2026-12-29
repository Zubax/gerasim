// Imports a file as separate components and measures the speed of the pile. Usage: npm run split -- file.step

import { BODY, check, run, shot } from "./browser.ts";

await run(4181, async (page) => {
  await page.setInputFiles("#files", process.argv[2]!);
  await page.waitForSelector("dialog.import button.primary:enabled");
  await page.check(`input[value=${process.argv[3] ?? "components"}]`);
  await page.click("dialog.import button.primary");
  await page.waitForFunction(() => document.querySelector("#part-count")!.textContent, null, { timeout: 30000 });
  console.log(await page.textContent("#part-count"), "bodies,", await page.locator(BODY).count(), "in the list");
  for (let i = 0; i < 24; i++) {
    await page.waitForTimeout(500);
    const [s, isIdle] = [await page.textContent("#status"), await page.isHidden("#status")];
    if (i % 3 === 0 || isIdle) console.log((i + 1) / 2, isIdle ? "at rest" : s);
    if (isIdle) break;
  }
  await shot(page, "split");
  check((await page.locator(".toast.error").count()) === 0, "no error messages");
});
