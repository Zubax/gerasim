// Tests how the user sets the masses of the parts.

import { MATERIALS, findMaterials } from "../src/densities.ts";
import { BODY, box, check, kernel, openApplication, run, save, shot } from "./browser.ts";

const densities = MATERIALS.map((m) => m.density);
check(new Set(densities).size === densities.length, `the densities of the ${densities.length} materials are different`);
for (const [text, expected] of Object.entries({
  glass: "Glass",
  silicon: "Silicon",
  pp: "Polypropylene (PP)",
  carbon: "Carbon fiber (CFRP)",
  fr4: "PCB (FR-4)",
  aluminium: "Aluminum (6061)",
  "steel stainl": "Steel, stainless (304, 316)",
  pe: "PEEK",
  st: "Steel",
  pa66: "Nylon (PA6, PA66)",
  "balsa wood": "Balsa",
})) {
  const name = findMaterials(text).likely?.name;
  check(name === expected, `${text}: ${name}`);
}
check(findMaterials("wood").found.length === 8, "a group can be found");
for (const text of ["something else", "сталь", "", "(", "wood"]) check(findMaterials(text).likely === undefined, `nothing is meant by "${text}"`);

await run(4184, async (page, url) => {
  await openApplication(page, url);
  const pair = kernel.makeCompound([box([20, 20, 10], [0, 0, 0]), box([10, 10, 10], [40, 0, 0])]);
  const [file] = save({ pair });
  await page.setInputFiles("#files", file!);

  // The import.
  const dialog = page.locator("dialog.import");
  await page.locator("dialog.import button.primary:enabled").waitFor({ timeout: 20000 });
  const search = dialog.locator(".material input");
  const density = dialog.getByRole("spinbutton").first();
  check((await search.inputValue()) === "", "the initial density is not of any material");
  await search.click();
  await search.pressSequentially("stainl");
  check((await dialog.locator(".choices li[role=option]").count()) === 1, "the search finds the material");
  await shot(page, "material-import");
  await search.press("Escape");
  check(await dialog.isVisible(), "the search is cancelled without closing the dialog");
  check((await density.inputValue()) === "1000", "the density is the same");
  await search.click();
  await search.pressSequentially("steel stainl");
  await search.press("Enter");
  check((await density.inputValue()) === "8000", "the density is of the material");
  check(await density.evaluate((e) => e === document.activeElement), "the next press of Enter accepts it");
  await search.click();
  // The scroll bar is not displayed during the tests, but it is a part of the list too.
  await dialog.locator(".choices .group").first().click();
  check(await dialog.locator(".choices").isVisible(), "the list stays open when it is pressed elsewhere");
  const scroll = (by = 0) => dialog.locator(".choices").evaluate((e, by) => ((e.scrollTop += by), e.scrollTop), by);
  await scroll(500);
  await search.press("Escape");
  await search.click();
  check((await scroll()) === 0, "it is shown from the beginning again");
  await search.fill("copper");
  await density.click();
  check((await density.inputValue()) === "8960", "it is enough to type the name");
  await search.fill("steel");
  await density.click();
  check((await density.inputValue()) === "7850", "the exact name is preferred");
  await search.fill("pet");
  await search.press("ArrowDown");
  await search.press("Tab");
  check((await density.inputValue()) === "1270", "what is highlighted with the arrows is chosen");
  await density.fill("7850");
  await search.fill("al");
  await density.click();
  check((await density.inputValue()) === "2700", "whatever is highlighted is chosen");
  await search.fill("wood");
  await density.click();
  check((await density.inputValue()) === "2700", "nothing is chosen if nothing is highlighted");
  await density.fill("7850");
  check((await search.inputValue()) === "Steel", "the material is known from the density");
  await dialog.getByText("Per solid").click();
  await dialog.locator("button.primary").click();
  await page.waitForFunction((row) => document.querySelectorAll(row).length === 2, BODY, { timeout: 20000 });

  // The properties.
  const rows = page.locator(BODY);
  const masses = () => page.locator(`${BODY} .mass`).allTextContents();
  const field = (name: string) => page.locator(`#properties .${name} input`);
  const values = async () => [(await masses()).join(" + "), await field("material").inputValue(), await field("density-field").inputValue(), await field("mass-field").inputValue()].join();
  const expect = async (expected: string, what: string) => {
    for (let i = 0; i < 40 && (await values()) !== expected; i++) await page.waitForTimeout(50);
    const found = await values();
    check(found === expected, `${what}: ${found}`);
  };
  await rows.nth(0).click();
  await expect("31.4 g + 7.85 g,Steel,7850,31.4", "the properties of the first part");
  await field("material").click();
  await shot(page, "material-list");
  await field("material").pressSequentially("6061");
  await page.locator("#properties .choices li[role=option]").click();
  await expect("10.8 g + 7.85 g,Aluminum (6061),2700,10.8", "the material is changed");
  await field("density-field").fill("1000");
  await field("density-field").press("Tab");
  await expect("4 g + 7.85 g,,1000,4", "the density is changed");
  await page.keyboard.type("10.8");
  await page.keyboard.press("Enter");
  await expect("10.8 g + 7.85 g,Aluminum (6061),2700,10.8", "the mass is changed");
  await field("density-field").fill("5000");
  await field("density-field").press("Escape");
  await page.waitForTimeout(100);
  await expect("10.8 g + 7.85 g,Aluminum (6061),2700,10.8", "the change is cancelled");
  await field("density-field").fill("0");
  await field("density-field").press("Enter");
  await expect("10.8 g + 7.85 g,Aluminum (6061),2700,10.8", "the density cannot be zero");

  // Several parts at once.
  await rows.nth(1).click({ modifiers: ["Control"] });
  await expect("10.8 g + 7.85 g,,,18.65", "the parts are of different materials");
  await field("density-field").press("ArrowUp");
  await page.waitForTimeout(200);
  await expect("10.8 g + 7.85 g,,,18.65", "there is no density to be increased");
  await shot(page, "material-various");
  await field("mass-field").fill("37.3");
  await field("mass-field").press("Enter");
  await expect("21.6 g + 15.7 g,,,37.3", "the total mass is changed in proportion");
  await rows.nth(1).click({ button: "right" });
  await shot(page, "material-menu");
  await page.locator("#menu").getByText("Material…").click();
  await page.keyboard.type("copper");
  await page.keyboard.press("ArrowDown");
  await page.keyboard.press("Enter");
  await expect("35.8 g + 8.96 g,Copper,8960,44.8", "both are of the same material");
  await field("material").fill("copper");
  await field("material").press("Enter");
  await page.waitForTimeout(100);
  for (let k = 0; k < 2; k++) await page.keyboard.press("Control+z");
  await expect("10.8 g + 7.85 g,,,18.65", "this is undone");
  await rows.nth(0).click();
  await field("density-field").fill("12345");
  for (let k = 0; k < 5; k++) await field("density-field").press("ArrowUp");
  await expect("49.4 g + 7.85 g,,12350,49.4", "the density is changed step by step");
  await field("density-field").press("Enter");
  await page.keyboard.press("Control+z");
  // The steps are far apart in time if the browser is slow, so each of them is undone on its own there.
  const initial = "10.8 g + 7.85 g,Aluminum (6061),2700,10.8";
  for (let k = 0; k < 5 && process.env["SOFTWARE"]; k++) {
    await page.waitForTimeout(500);
    if ((await values()) !== initial) await page.keyboard.press("Control+z");
  }
  await expect(initial, "this is undone at once");
  check((await page.locator(".toast").count()) === 0, "no error messages");
});
