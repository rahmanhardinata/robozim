// Thin wrapper over simbot.wasm's C ABI (api/api.zig). No simulation logic here.
import { makeWasiImports } from './wasi.js';

export const GEOM = { PLANE: 0, HFIELD: 1, SPHERE: 2, CAPSULE: 3, ELLIPSOID: 4, CYLINDER: 5, BOX: 6, MESH: 7 };

export class Simbot {
  /** @param {WebAssembly.Instance} instance */
  constructor(instance) {
    this.x = instance.exports;
    this.memory = this.x.memory;
    this.ngeom = 0;
  }

  /** Instantiate from raw wasm bytes (the browser path fetches them first). */
  static async fromBytes(bytes, onWrite) {
    let memory;
    const imports = makeWasiImports(() => memory, onWrite);
    const { instance } = await WebAssembly.instantiate(bytes, imports);
    memory = instance.exports.memory;
    instance.exports._initialize();      // reactor: run libc/C++ static init once
    return new Simbot(instance);
  }

  static async create(wasmUrl, onWrite) {
    const res = await fetch(wasmUrl);
    if (!res.ok) throw new Error(`${wasmUrl}: HTTP ${res.status} (did you run "zig build web"?)`);
    return Simbot.fromBytes(await res.arrayBuffer(), onWrite);
  }

  /** @param {Uint8Array} mjb compiled model; throws if MuJoCo rejects it */
  load(mjb) {
    const ptr = this.x.simbot_alloc(mjb.length);
    if (!ptr) throw new Error('simbot_alloc failed');
    new Uint8Array(this.memory.buffer, ptr, mjb.length).set(mjb);
    const rc = this.x.simbot_load(ptr, mjb.length);
    this.x.simbot_free(ptr, mjb.length);
    if (rc !== 0) throw new Error('MuJoCo rejected the model (wrong version or corrupt MJB?)');
    this.ngeom = this.x.simbot_ngeom();
  }

  step(n = 1) { this.x.simbot_step(n); }
  reset() { this.x.simbot_reset(); }
  get time() { return this.x.simbot_time(); }
  get timestep() { return this.x.simbot_timestep(); }

  // Views are rebuilt on every call: wasm memory may grow and detach old buffers.
  geomType() { return new Int32Array(this.memory.buffer, this.x.simbot_geom_type_ptr(), this.ngeom); }
  geomSize() { return new Float64Array(this.memory.buffer, this.x.simbot_geom_size_ptr(), this.ngeom * 3); }
  geomRgba() { return new Float32Array(this.memory.buffer, this.x.simbot_geom_rgba_ptr(), this.ngeom * 4); }
  geomXpos() { return new Float64Array(this.memory.buffer, this.x.simbot_geom_xpos_ptr(), this.ngeom * 3); }
  geomXmat() { return new Float64Array(this.memory.buffer, this.x.simbot_geom_xmat_ptr(), this.ngeom * 9); }
}
