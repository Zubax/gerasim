// Compresses the built site in advance for the servers that support it. The CAD kernel becomes four times smaller.

import { readdirSync, readFileSync, writeFileSync } from "node:fs";
import { availableParallelism } from "node:os";
import { promisify } from "node:util";
import { brotliCompress, constants } from "node:zlib";

process.env.UV_THREADPOOL_SIZE = String(availableParallelism());
const files = readdirSync("dist", { recursive: true }).filter((f) => /\.(html|css|js|wasm)$/.test(f));
await Promise.all(
  files.map(async (file) => {
    const data = readFileSync(`dist/${file}`);
    const params = {
      [constants.BROTLI_PARAM_QUALITY]: 10,
      [constants.BROTLI_PARAM_LGWIN]: 24,
      [constants.BROTLI_PARAM_SIZE_HINT]: data.length,
    };
    writeFileSync(`dist/${file}.br`, await promisify(brotliCompress)(data, { params }));
  }),
);
