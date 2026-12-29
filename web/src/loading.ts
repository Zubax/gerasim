// Loading of WebAssembly, and what to tell the user about its errors.

export function explain(error: unknown): string {
  if (error instanceof WebAssembly.RuntimeError) return `internal error, ${error.message}`;
  const message = error instanceof Error ? error.message : String(error);
  return error instanceof RangeError && /memory|allocat|array/i.test(message) ? "not enough memory" : message;
}

/** The connection may also be lost while the file is being received. */
export function loadModule(url: string): Promise<WebAssembly.Module> {
  return receive(url).catch((error: unknown) => {
    throw error instanceof TypeError ? new Error("no connection to the server") : error;
  });
}

async function receive(url: string): Promise<WebAssembly.Module> {
  const response = await fetch(url);
  if (!response.ok) throw new Error(`the server replied with the error ${response.status}`);
  const type = response.headers.get("Content-Type") ?? "";
  // Some servers do not know this type of files.
  if (!type.startsWith("application/wasm")) return WebAssembly.compile(await response.arrayBuffer());
  return WebAssembly.compileStreaming(response);
}
