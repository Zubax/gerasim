// Bug reports.

/** The commit that this has been built from; nothing if this is not an official build. */
declare const VERSION: string;

const NEW_ISSUE = "https://github.com/Zubax/gerasim/issues/new";

/** Opens the page for a new issue, which the user can edit before submitting it. */
export function reportBug(graphics: string): void {
  const facts = [`Version: ${VERSION || "local build"}`, `Browser: ${navigator.userAgent}`, `Graphics: ${graphics}`];
  const body = `What happened:\n\n\nHow to repeat it (attach the model if you can):\n\n\n---\n${facts.join("\n")}\n`;
  window.open(`${NEW_ISSUE}?${new URLSearchParams({ body })}`, "_blank", "noopener");
}
