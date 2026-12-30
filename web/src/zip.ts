// Writes ZIP archives.

const TABLE = Uint32Array.from({ length: 256 }, (_, i) => {
  for (let k = 0; k < 8; k++) i = i & 1 ? (i >>> 1) ^ 0xedb88320 : i >>> 1;
  return i;
});

function checksum(data: Uint8Array): number {
  let crc = 0xffffffff;
  for (const byte of data) crc = TABLE[(crc ^ byte) & 0xff]! ^ (crc >>> 8);
  return (crc ^ 0xffffffff) >>> 0;
}

async function deflate(data: Uint8Array<ArrayBuffer>): Promise<Uint8Array<ArrayBuffer>> {
  const stream = new Blob([data]).stream().pipeThrough(new CompressionStream("deflate-raw"));
  return new Uint8Array(await new Response(stream).arrayBuffer());
}

/** Numbers of two or four bytes. */
function record(...fields: [value: number, size: 2 | 4][]): Uint8Array<ArrayBuffer> {
  const out = new DataView(new ArrayBuffer(fields.reduce((n, [, size]) => n + size, 0)));
  let at = 0;
  for (const [value, size] of fields) {
    if (size === 2) out.setUint16(at, value, true);
    else out.setUint32(at, value, true);
    at += size;
  }
  return new Uint8Array(out.buffer);
}

/** The names are the paths inside of the archive. */
export async function zip(files: Iterable<[name: string, data: Uint8Array<ArrayBuffer>]>, type: string): Promise<Blob> {
  const content: Uint8Array<ArrayBuffer>[] = [];
  const directory: Uint8Array<ArrayBuffer>[] = [];
  const sizeOf = (list: Uint8Array[]) => list.reduce((n, p) => n + p.length, 0);
  // The names are in UTF-8, and the date is January 1, 1980, which is the earliest one that is possible.
  const [version, flags, time, date] = [20, 0x800, 0, 0x21];
  for (const [name, data] of files) {
    const path = new TextEncoder().encode(name);
    const packed = await deflate(data);
    const at = sizeOf(content);
    const common = [
      [version, 2], [flags, 2], [8, 2], [time, 2], [date, 2], [checksum(data), 4], [packed.length, 4], [data.length, 4], [path.length, 2], [0, 2],
    ] as [number, 2 | 4][];
    content.push(record([0x04034b50, 4], ...common), path, packed);
    directory.push(record([0x02014b50, 4], [version, 2], ...common, [0, 2], [0, 2], [0, 2], [0, 4], [at, 4]), path);
  }
  const count = directory.length / 2;
  const end = record([0x06054b50, 4], [0, 2], [0, 2], [count, 2], [count, 2], [sizeOf(directory), 4], [sizeOf(content), 4], [0, 2]);
  return new Blob([...content, ...directory, end], { type });
}
