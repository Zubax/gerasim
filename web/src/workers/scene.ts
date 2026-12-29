// Packs and unpacks scenes, which may take several seconds.

import { explain } from "../loading.ts";
import { type Scene, decode, encode } from "../scene.ts";

export type SceneRequest = { encode: Scene } | { decode: Blob };
export type SceneReply = { blob: Blob } | { scene: Scene } | { error: string };

addEventListener("message", async ({ data }: MessageEvent<SceneRequest>) => {
  try {
    const reply = "encode" in data ? { blob: await encode(data.encode) } : { scene: await decode(data.decode) };
    postMessage(reply satisfies SceneReply);
  } catch (error) {
    postMessage({ error: explain(error) } satisfies SceneReply);
  }
});
