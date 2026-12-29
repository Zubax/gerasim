// Main-thread side of the physics worker.

import type { PhysicsApi, PhysicsModule, PhysicsStats } from "./protocol.ts";
import { workerError } from "./loading.ts";
import { POSE_SIZE, SHARED_SIZE, sharedPoses } from "./protocol.ts";

type Reply = { id: number; result?: unknown; error?: string };
type Event =
  | { ready: PhysicsModule }
  | { failure: string }
  | { stats: PhysicsStats }
  | { contacts: Float32Array }
  | Reply;

/** There are few computations that could be divided among more threads than that. */
const MAX_HELPERS = 3;
const CRASHED = "the simulation has crashed";

export type Physics = {
  [K in keyof PhysicsApi]: (...args: Parameters<PhysicsApi[K]>) => Promise<ReturnType<PhysicsApi[K]>>;
};

export class PhysicsClient {
  /** The functions of the worker. */
  readonly call: Physics;
  readonly ready: Promise<void>;
  onStats: (stats: PhysicsStats) => void = () => {};
  onContacts: (contacts: Float32Array) => void = () => {};
  onFailure: (message: string) => void = () => {};
  private readonly shared: ReturnType<typeof sharedPoses>;
  private readonly pending = new Map<number, { resolve(x: unknown): void; reject(e: Error): void }>();
  private poses = new Float32Array(0);
  private lastSequence = -1;
  private lastCount = 0;
  private nextCall = 0;
  private isReady = false;
  /** Nothing can be done after that. */
  hasCrashed = false;

  constructor() {
    const buffer = new SharedArrayBuffer(SHARED_SIZE);
    this.shared = sharedPoses(buffer);
    const worker = new Worker(new URL("./workers/physics.ts", import.meta.url), { type: "module" });
    const { promise, resolve: markReady, reject: markFailed } = Promise.withResolvers<void>();
    this.ready = promise;
    worker.onmessage = ({ data }: MessageEvent<Event>) => {
      if ("ready" in data) {
        this.addHelpers(data.ready);
        this.isReady = true;
        markReady();
      } else if ("failure" in data) markFailed(new Error(data.failure));
      else if ("stats" in data) this.onStats(data.stats);
      else if ("contacts" in data) this.onContacts(data.contacts);
      else {
        const call = this.pending.get(data.id);
        this.pending.delete(data.id);
        if (data.error === undefined) call?.resolve(data.result);
        else call?.reject(new Error(data.error));
      }
    };
    worker.onerror = (e) => {
      markFailed(new Error(workerError(e, "the simulation")));
      if (this.isReady) this.fail(e.message);
    };
    worker.postMessage({ shared: buffer });
    this.call = new Proxy({} as Physics, {
      get: (_, method: string) => (...args: unknown[]) =>
        new Promise((resolve, reject) => {
          if (this.hasCrashed) return reject(new Error(CRASHED));
          const id = this.nextCall++;
          this.pending.set(id, { resolve, reject });
          worker.postMessage({ id, method, args });
        }),
    });
  }

  /** The first error is the cause of the others. */
  private fail(message: string): void {
    if (this.hasCrashed) return;
    this.hasCrashed = true;
    // There may be nobody to reply anymore.
    this.pending.forEach(({ reject }) => reject(new Error(CRASHED)));
    this.pending.clear();
    this.onFailure(message);
  }

  /** Some of the cores are left for the rest of the application. */
  private addHelpers(module: PhysicsModule): void {
    const count = Math.min(MAX_HELPERS, Math.floor(navigator.hardwareConcurrency / 2) - 1);
    for (let i = 0; i < count; i++) {
      const helper = new Worker(new URL("./workers/helper.ts", import.meta.url), { type: "module" });
      // The simulation works without them too, if they cannot be downloaded.
      helper.onerror = (e) => e.message && this.fail(e.message);
      helper.postMessage(module);
    }
  }

  /** A consistent copy of the poses, or `undefined` if nothing has changed since the last call. */
  read(count: number): Float32Array | undefined {
    const { sequence, poses } = this.shared;
    if (this.poses.length < count * POSE_SIZE) {
      this.poses = new Float32Array(Math.max(64, count * 2) * POSE_SIZE);
    }
    if (count !== this.lastCount) this.lastSequence = -1;
    this.lastCount = count;
    for (let attempt = 0; attempt < 100; attempt++) {
      const before = Atomics.load(sequence, 0);
      if (before === this.lastSequence) return undefined;
      if (before & 1) continue;
      this.poses.set(poses.subarray(0, count * POSE_SIZE));
      if (Atomics.load(sequence, 0) === before) {
        this.lastSequence = before;
        return this.poses;
      }
    }
    return undefined;
  }
}
