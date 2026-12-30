// Lets the user save something.

import { el, toast } from "./ui.ts";

declare global {
  interface Window {
    /** Not available in all browsers. */
    showSaveFilePicker?(options: object): Promise<FileSystemFileHandle>;
  }
}

export interface Target {
  name: string;
  /** Missing if the browser puts it into the downloads on its own. */
  handle: FileSystemFileHandle | undefined;
}

/**
 * Asks where to save the file. It has to be done right after the user has clicked something, otherwise the browser does
 * not permit it. Returns nothing if the user has cancelled this.
 */
export async function chooseTarget(name: string, extension: string, description: string, type: string): Promise<Target | null> {
  try {
    const types = [{ description, accept: { [type]: [extension] } }];
    const handle = await window.showSaveFilePicker?.({ suggestedName: name + extension, types });
    return { name: handle?.name ?? name + extension, handle };
  } catch (error) {
    if ((error as Error).name !== "AbortError") toast(`Cannot save: ${(error as Error).message}`);
    return null;
  }
}

export async function store(blob: Blob, { name, handle }: Target): Promise<void> {
  const size = blob.size < 1e5 ? `${(blob.size / 1e3).toFixed(1)} kB` : `${(blob.size / 1e6).toFixed(1)} MB`;
  if (handle) {
    const stream = await handle.createWritable();
    await stream.write(blob);
    await stream.close();
    return void toast(`Saved, ${size}`, "info");
  }
  const link = el("a", { href: URL.createObjectURL(blob), download: name });
  link.click();
  setTimeout(() => URL.revokeObjectURL(link.href), 60_000);
  // It is not known if the browser succeeds.
  toast(`Passed to the downloads of the browser, ${size}`, "info");
}
