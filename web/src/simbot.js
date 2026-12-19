// Thin wrapper over simbot.wasm's C ABI (api/api.zig). No simulation logic here.
import { makeWasiImports } from './wasi.js';

export const GEOM = { PLANE: 0, HFIELD: 1, SPHERE: 2, CAPSULE: 3, ELLIPSOID: 4, CYLINDER: 5, BOX: 6, MESH: 7 };
const MODES = ['manual', 'auto', 'logic'];
export const LOGIC_ACTIONS = { forward: 0, left: 1, right: 2, stop: 3 };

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
    try {
      new Uint8Array(this.memory.buffer, ptr, mjb.length).set(mjb);
      if (this.x.simbot_load(ptr, mjb.length) !== 0) {
        throw new Error('MuJoCo rejected the model (wrong version or corrupt MJB?)');
      }
    } finally {
      this.x.simbot_free(ptr, mjb.length);
    }
    this.ngeom = this.x.simbot_ngeom();
  }

  /** Call `fn(ptr)` with a NUL-terminated copy of `str` in wasm memory. */
  _withCString(str, fn) {
    const bytes = new TextEncoder().encode(str + '\u0000');
    const ptr = this.x.simbot_alloc(bytes.length);
    if (!ptr) throw new Error('simbot_alloc failed');
    new Uint8Array(this.memory.buffer, ptr, bytes.length).set(bytes);
    try { return fn(ptr); } finally { this.x.simbot_free(ptr, bytes.length); }
  }

  findSensor(name) { return this._withCString(name, (p) => this.x.simbot_find_sensor(p)); }
  findSite(name) { return this._withCString(name, (p) => this.x.simbot_find_site(p)); }
  findGeom(name) { return this._withCString(name, (p) => this.x.simbot_find_geom(p)); }
  numeric(name, fallback) { return this._withCString(name, (p) => this.x.simbot_numeric(p, fallback)); }

  /** Differential drive: v (m/s forward), omega (rad/s, CCW). False if the model has no drive. */
  drive(v, omega) { return this.x.simbot_drive(v, omega) === 0; }

  /** @returns {{x:number,y:number,yaw:number}|null} pose of the body named "base" */
  pose2d() {
    this._pose ??= this.x.simbot_alloc(24);
    if (this.x.simbot_pose2d(this._pose) !== 0) return null;
    const a = new Float64Array(this.memory.buffer, this._pose, 3);
    return { x: a[0], y: a[1], yaw: a[2] };
  }

  // --- autopilot (core/src/autopilot.zig). STATE order matches the C enum. ---
  /** @param {'manual'|'auto'|'logic'} mode @returns {boolean} whether the controller is available */
  setMode(mode) { return this.x.simbot_set_mode(MODES.indexOf(mode)) === 0; }
  get mode() { return MODES[this.x.simbot_mode()]; }
  goto(x, y) { return this.x.simbot_goto(x, y) === 0; }
  cancelGoal() { this.x.simbot_cancel_goal(); }
  /** 0 = waypoint patrol / click-to-goal, 1 = maze solver, null = none */
  get autoKind() { const k = this.x.simbot_auto_kind(); return k < 0 ? null : k; }
  // Waypoint states 0..3, maze states 4..9 (core/src/autopilot.zig, core/src/wallfollow.zig)
  get autoState() { return ['goto', 'avoid', 'backup', 'arrived', 'look', 'turn_right', 'drive', 'turn_left', 'solved', 'turn_around'][this.x.simbot_auto_state()] ?? null; }
  get turns() { return this.x.simbot_auto_turns(); }
  /** simulated seconds at which the maze was solved, or null */
  get solvedAt() { const t = this.x.simbot_solved_at(); return t < 0 ? null : t; }
  get reached() { return this.x.simbot_auto_reached(); }
  get skipped() { return this.x.simbot_auto_skipped(); }
  /** @returns {{x:number,y:number,kind:'patrol'|'click'|'exit'}|null} */
  autoTarget() {
    this._tgt ??= this.x.simbot_alloc(24);
    if (this.x.simbot_auto_target(this._tgt) !== 0) return null;
    const a = new Float64Array(this.memory.buffer, this._tgt, 3);
    return { x: a[0], y: a[1], kind: ['patrol', 'click', 'exit'][a[2]] ?? 'patrol' };
  }

  get supportsLogic() { return this.x.simbot_supports_logic() === 1; }

  runLogic(threshold, near, clear) {
    return this.x.simbot_run_logic(threshold, near, clear) === 0;
  }

  logicStatus() {
    if (!this._logicDistance) {
      this._logicDistance = this.x.simbot_alloc(8);
      if (!this._logicDistance) throw new Error('simbot_alloc failed');
    }
    const branch = this.x.simbot_logic_status(this._logicDistance);
    if (branch < 0) return null;
    const [distance] = new Float64Array(this.memory.buffer, this._logicDistance, 1);
    return { branch: branch === 0 ? 'near' : 'clear', distance };
  }

  // --- virtual hardware (core/src/hardware.zig) ---
  /** realistic: HC-SR04-like sensors; odometry: the autopilot navigates by encoder odometry instead of the true pose */
  setHardware(realistic, odometry) { return this.x.simbot_set_hardware(realistic ? 1 : 0, odometry ? 1 : 0) === 0; }
  /** Latest ultrasonic readings (m), 8 slots counter-clockwise from the front; -1 = no sensor in that slot. */
  us() { return new Float64Array(this.memory.buffer, this.x.simbot_us_ptr(), this.x.simbot_us_count()); }
  /** @returns {{x:number,y:number,yaw:number}|null} pose estimated from the wheel encoders */
  odom() {
    this._odom ??= this.x.simbot_alloc(24);
    if (this.x.simbot_odom(this._odom) !== 0) return null;
    const a = new Float64Array(this.memory.buffer, this._odom, 3);
    return { x: a[0], y: a[1], yaw: a[2] };
  }

  sensorData() { return new Float64Array(this.memory.buffer, this.x.simbot_sensordata_ptr(), this.x.simbot_nsensordata()); }
  siteXpos() { return new Float64Array(this.memory.buffer, this.x.simbot_site_xpos_ptr(), this.x.simbot_nsite() * 3); }
  siteXmat() { return new Float64Array(this.memory.buffer, this.x.simbot_site_xmat_ptr(), this.x.simbot_nsite() * 9); }

  // --- actuators (generic) ---
  get nu() { return this.x.simbot_nu(); }
  /** @returns {{name:string, lo:number, hi:number}} */
  actuator(i) {
    const p = this.x.simbot_actuator_name_ptr(i);
    const bytes = new Uint8Array(this.memory.buffer);
    let end = p; while (bytes[end] !== 0) end++;
    const name = new TextDecoder().decode(bytes.subarray(p, end));
    this._rng ??= this.x.simbot_alloc(16);
    const ok = this.x.simbot_actuator_range(i, this._rng) === 0;
    const r = new Float64Array(this.memory.buffer, this._rng, 2);
    return { name, lo: ok ? r[0] : -1, hi: ok ? r[1] : 1 };
  }
  setCtrl(i, v) { new Float64Array(this.memory.buffer, this.x.simbot_ctrl_ptr(), this.nu)[i] = v; }
  ctrl() { return new Float64Array(this.memory.buffer, this.x.simbot_ctrl_ptr(), this.nu); }
  actuatorLength() { return new Float64Array(this.memory.buffer, this.x.simbot_actuator_length_ptr(), this.nu); }

  // --- meshes ---
  geomDataId() { return new Int32Array(this.memory.buffer, this.x.simbot_geom_dataid_ptr(), this.ngeom); }

  /** Triangles of mesh `mesh` as copies: {positions: Float32Array (xyz per vertex), indices: Uint32Array}, or null. */
  meshGeometry(mesh) {
    this._minfo ??= this.x.simbot_alloc(16);
    if (this.x.simbot_mesh_info(mesh, this._minfo) !== 0) return null;
    const [vadr, vnum, fadr, fnum] = new Int32Array(this.memory.buffer, this._minfo, 4);
    const verts = new Float32Array(this.memory.buffer, this.x.simbot_mesh_vert_ptr() + 12 * vadr, 3 * vnum);
    const faces = new Int32Array(this.memory.buffer, this.x.simbot_mesh_face_ptr() + 12 * fadr, 3 * fnum);
    return { positions: Float32Array.from(verts), indices: Uint32Array.from(faces) };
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
