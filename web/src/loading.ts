// Loading of WebAssembly, and what to tell the user about its errors.

export function explain(error: unknown): string {
  if (error instanceof WebAssembly.RuntimeError) return `internal error, ${error.message}`;
  const message = error instanceof Error ? error.message : String(error);
  return error instanceof RangeError && /memory|allocat|array/i.test(message) ? "not enough memory" : message;
}

export async function loadModule(url: string): Promise<WebAssembly.Module> {
  const response = await fetch(url).catch(() => {
    throw new Error("no connection to the server, reload the page");
  });
  if (!response.ok) throw new Error(`the server replied with the error ${response.status}`);
  const type = response.headers.get("Content-Type") ?? "";
  // Some servers do not know this type of files.
  if (!type.startsWith("application/wasm")) return WebAssembly.compile(await response.arrayBuffer());
  return WebAssembly.compileStreaming(response);
}
