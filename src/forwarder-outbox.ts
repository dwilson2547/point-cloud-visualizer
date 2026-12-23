// What the forwarder has and the server has not confirmed yet (docs/nuc-capture-relay.md).
//
// Every frame of a capture has a number, from 0. A frame is kept until the server says that
// it is in its recording, and a new connection goes on with the number the server asks for.
// So there is one order, whatever the link does: nothing is lost on the way, nothing is sent
// twice, and live frames cannot overtake older ones.
//
// The newest frames are in memory. When the server falls behind or is away, the older ones
// move to files on the buffer disk, `<session>-<number of the first frame>.outbox`, each a
// row of [u32 length][payload]. A file goes when all its frames are confirmed.
//
// Nothing is ever left out here. If the disk is full or missing the frames stay in memory,
// and `onDiskTrouble` says so.

import fs from 'node:fs';
import path from 'node:path';

const LENGTH_BYTES = 4;
const MEMORY_BYTES = 8 * 1024 * 1024; // about 8 s of a lidar
const MOVE_BYTES = 1024 * 1024; // at a time
const FILE_BYTES = 16 * 1024 * 1024;
const RETRY_DISK_MS = 5_000;

interface OutboxFile {
  path: string;
  first: number;
  count: number;
  bytes: number;
}

export class Outbox {
  private memory: Buffer[] = [];
  private memoryBytes = 0;
  private memoryFirst = 0; // number of memory[0]
  private readonly files: OutboxFile[] = []; // oldest first, right before memory[0]
  private confirmed = 0; // every frame below this is in the server's recording
  private reading: { file: OutboxFile; frames: Buffer[] } | null = null;
  private diskRetryMs = 0;

  constructor(
    private readonly dir: string,
    private readonly baseName: string,
    private readonly onDiskTrouble: (message: string) => void = () => {},
    private readonly memoryLimit = MEMORY_BYTES,
  ) {}

  // What an earlier process saved: its undelivered frames, with their numbers.
  static saved(dir: string, baseName: string): Outbox {
    const outbox = new Outbox(dir, baseName);
    const names = fs.readdirSync(dir).filter((n) => n.startsWith(`${baseName}-`) && /^\d{10}\.outbox$/.test(n.slice(baseName.length + 1)));
    for (const name of names.sort()) {
      const file = path.join(dir, name);
      const first = Number(name.slice(baseName.length + 1, -'.outbox'.length));
      if (outbox.files.length > 0 && first !== outbox.memoryFirst) throw new Error(`outbox: frames are missing before ${file}`);
      const count = readFrames(file).length;
      outbox.files.push({ path: file, first, count, bytes: fs.statSync(file).size });
      outbox.memoryFirst = first + count;
    }
    outbox.confirmed = outbox.start;
    return outbox;
  }

  // The number the next new frame gets.
  get end(): number {
    return this.memoryFirst + this.memory.length;
  }

  // The oldest frame that is still here.
  get start(): number {
    return this.files[0]?.first ?? this.memoryFirst;
  }

  get unconfirmed(): number {
    return this.end - this.confirmed;
  }

  get bytesOnDisk(): number {
    return this.files.reduce((sum, file) => sum + file.bytes, 0);
  }

  add(frame: Buffer): void {
    this.memory.push(frame);
    this.memoryBytes += frame.byteLength;
    if (this.memoryBytes > this.memoryLimit) this.moveToDisk(this.memoryLimit - Math.min(MOVE_BYTES, this.memoryLimit));
  }

  // Everything that is still in memory, for when this process has to end.
  saveAll(): boolean {
    this.diskRetryMs = 0;
    this.moveToDisk(0);
    return this.memory.length === 0;
  }

  frame(number: number): Buffer {
    if (number >= this.memoryFirst) {
      const frame = this.memory[number - this.memoryFirst];
      if (!frame) throw new Error(`outbox: there is no frame ${number} yet`);
      return frame;
    }
    const file = this.files.find((f) => number >= f.first && number < f.first + f.count);
    if (!file) throw new Error(`outbox: frame ${number} is not here any more`);
    if (this.reading?.file !== file || this.reading.frames.length !== file.count) {
      this.reading = { file, frames: readFrames(file.path) };
      if (this.reading.frames.length < file.count) throw new Error(`outbox: ${file.path} is damaged`);
    }
    return this.reading.frames[number - file.first];
  }

  // Frames below `count` are recorded and may go.
  confirm(count: number): void {
    if (count <= this.confirmed) return;
    this.confirmed = Math.min(count, this.end);
    while (this.files.length > 0 && this.files[0].first + this.files[0].count <= this.confirmed) {
      const file = this.files.shift()!;
      if (this.reading?.file === file) this.reading = null;
      fs.rmSync(file.path, { force: true });
    }
    if (this.confirmed > this.memoryFirst) {
      const gone = this.memory.splice(0, this.confirmed - this.memoryFirst);
      for (const frame of gone) this.memoryBytes -= frame.byteLength;
      this.memoryFirst = this.confirmed;
    }
  }

  private moveToDisk(keepBytes: number): void {
    if (Date.now() < this.diskRetryMs) return;
    while (this.memoryBytes > keepBytes) {
      let bytes = 0;
      let count = 0;
      while (count < this.memory.length && this.memoryBytes - bytes > keepBytes && bytes < MOVE_BYTES) {
        bytes += this.memory[count].byteLength;
        count += 1;
      }
      const parts: Buffer[] = [];
      for (const frame of this.memory.slice(0, count)) {
        const length = Buffer.allocUnsafe(LENGTH_BYTES);
        length.writeUInt32LE(frame.byteLength);
        parts.push(length, frame);
      }
      const block = Buffer.concat(parts);
      try {
        this.append(block, count);
      } catch (error) {
        this.diskRetryMs = Date.now() + RETRY_DISK_MS;
        const mb = (this.memoryBytes / 1e6).toFixed(0);
        this.onDiskTrouble(`cannot write to ${this.dir} (${(error as Error).message}); keeping ${mb} MB in memory`);
        return;
      }
      this.memory.splice(0, count);
      this.memoryBytes -= bytes;
      this.memoryFirst += count;
    }
  }

  private append(block: Buffer, count: number): void {
    let file = this.files.at(-1);
    if (!file || file.bytes + block.byteLength > FILE_BYTES) {
      fs.mkdirSync(this.dir, { recursive: true });
      const name = `${this.baseName}-${String(this.memoryFirst).padStart(10, '0')}.outbox`;
      file = { path: path.join(this.dir, name), first: this.memoryFirst, count: 0, bytes: 0 };
    }
    // At a position, so that what a failed write left behind is written over.
    const isNew = file.count === 0;
    const fd = fs.openSync(file.path, isNew ? 'wx' : 'r+');
    let whole = false;
    try {
      let written = 0;
      while (written < block.byteLength) {
        written += fs.writeSync(fd, block, written, block.byteLength - written, file.bytes + written);
      }
      whole = true;
    } finally {
      // Not waited for: a slow disk would hold up the reading of the lidar's packets, and
      // those the kernel does not keep for long.
      fs.fsync(fd, () => fs.close(fd, () => {}));
      if (isNew && !whole) fs.rmSync(file.path, { force: true });
    }
    if (isNew) this.files.push(file);
    file.count += count;
    file.bytes += block.byteLength;
  }
}

export function readFrames(filePath: string): Buffer[] {
  const data = fs.readFileSync(filePath);
  const frames: Buffer[] = [];
  for (let at = 0; at + LENGTH_BYTES <= data.byteLength; ) {
    const end = at + LENGTH_BYTES + data.readUInt32LE(at);
    if (end > data.byteLength) break;
    frames.push(data.subarray(at + LENGTH_BYTES, end));
    at = end;
  }
  return frames;
}
