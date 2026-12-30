// Which version this is, and bug reports.

import { byId } from "./ui.ts";

/** The commit that this has been built from; nothing if this is not an official build. */
declare const VERSION: string;
/** When this has happened, ms since the epoch. It goes live a few minutes later, as soon as the tests pass. */
declare const BUILD_TIME: number;

const REPOSITORY = "https://github.com/Zubax/gerasim";

/** Displays it along with a link to the commit. */
export function showVersion(): void {
  const link = byId<HTMLAnchorElement>("version");
  if (!VERSION) return void (link.textContent = "Local build");
  const [name, time] = [VERSION.slice(0, 7), new Date(BUILD_TIME)];
  const short = time.toLocaleString(undefined, { month: "short", day: "numeric", hour: "numeric", minute: "2-digit" });
  link.textContent = `${short} · ${name}`;
  link.title = `Version ${name} of ${time.toLocaleString(undefined, { dateStyle: "long", timeStyle: "short" })}; open the commit on GitHub`;
  link.href = `${REPOSITORY}/commit/${VERSION}`;
}

/** Opens the page for a new issue, which the user can edit before submitting it. */
export function reportBug(graphics: string): void {
  const facts = [`Version: ${VERSION || "local build"}`, `Browser: ${navigator.userAgent}`, `Graphics: ${graphics}`];
  const body = `What happened:\n\n\nHow to repeat it (attach the model if you can):\n\n\n---\n${facts.join("\n")}\n`;
  window.open(`${REPOSITORY}/issues/new?${new URLSearchParams({ body })}`, "_blank", "noopener");
}
