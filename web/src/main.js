import { Simbot } from './simbot.js';
import { Scene } from './scene.js';
import { toMjcf, compile } from './builder.js';
import { mountBuilder } from './builder-ui.js';

const $ = (id) => document.getElementById(id);
const status = (msg, isErr = false) => { $('status').textContent = msg; $('status').className = isErr ? 'err' : ''; };

const PROJECT = '__project__';   // not a file: built from the shapes in the "New project" panel

// view: camera position + look-at target for this model
const MODELS = [
  ['mobile_robot', 'Mobile robot (arena)', { position: [0, -8.5, 6.5], target: [0, 0, 0] }],
  [PROJECT, 'New project (add your own shapes)', { position: [1.8, -2.1, 1.5], target: [0, 0, 0.2] }],
  ['maze', 'Maze (8 ultrasonic sensors)', { position: [0, -1.5, 9.5], target: [0, 0, 0] }],
  ['arm', '3-DOF arm + gripper (pick up the box)', { position: [1.5, -1.4, 1.0], target: [0.4, 0.1, 0.35] }],
  ['playground', 'Playground (box, sphere, capsule, cylinder)', { position: [2.2, -2.6, 1.6], target: [0, 0, 0.5] }],
  ['falling_box', 'Falling box', { position: [2.2, -2.6, 1.6], target: [0, 0, 0.5] }],
];

// Ultrasonic ring, counter-clockwise from the front. The arena robot has the first, second and last
// ones (front, +45, -45); the maze robot has all 8. Names come from the model XML files.
const RING = [
  { sensor: 'range_front', site: 'site_front', label: 'Front 0°' },
  { sensor: 'range_left', site: 'site_left', label: 'Left 45°' },
  { sensor: 'range_left90', site: 'site_left90', label: 'Left 90°' },
  { sensor: 'range_rear_left', site: 'site_rear_left', label: 'Rear-left 135°' },
  { sensor: 'range_rear', site: 'site_rear', label: 'Rear 180°' },
  { sensor: 'range_rear_right', site: 'site_rear_right', label: 'Rear-right 225°' },
  { sensor: 'range_right90', site: 'site_right90', label: 'Right 270°' },
  { sensor: 'range_right', site: 'site_right', label: 'Right 315°' },
];
const REQUIRED = new Set(['range_front', 'range_left', 'range_right']);   // a drivable robot has at least these
const V_MAX = 0.6, W_MAX = 1.8;   // teleop speeds: m/s and rad/s

let sim, scene, playing = true, speed = 1, last = 0, acc = 0;
let builder = null;               // the New project panel (mounted once)
let lastModel = null;
let robot = null;                 // null when the loaded model has no drivable robot
let actuators = [];               // slider rows for models that have actuators but no drivable robot (the arm)
let mode = 'manual';              // 'manual' (keyboard) | 'auto' (core/src/autopilot.zig)
const keys = new Set();
const ARENA_LIMIT = 4.3;          // ignore clicks outside the walls (+-4.5 m)

async function loadModel(name) {
  const entry = MODELS.find((m) => m[0] === name);
  $('builder').hidden = name !== PROJECT;
  let bytes;
  if (name === PROJECT) {
    bytes = await compile(toMjcf(builder.shapes()));          // compiled by the dev server (tools/serve.py)
  } else {
    const res = await fetch(`./public/models/${name}.mjb`);
    if (!res.ok) throw new Error(`models/${name}.mjb: HTTP ${res.status} (did you run "zig build web"?)`);
    bytes = new Uint8Array(await res.arrayBuffer());
  }
  sim.load(bytes);
  const unsupported = scene.build(sim);
  if (name !== lastModel) scene.setView(entry[2].position, entry[2].target);   // keep the camera while rebuilding a project
  lastModel = name;
  acc = 0;

  // Is there a robot? (a sensor + site per entry, and a drive; pose is read from body "base")
  const all = RING.map((s, slot) => ({ ...s, slot, adr: sim.findSensor(s.sensor), siteId: sim.findSite(s.site) }));
  const found = all.filter((s) => s.adr >= 0 && s.siteId >= 0);                // whichever of the ring exist
  const ok = [...REQUIRED].every((n) => found.some((s) => s.sensor === n)) && sim.pose2d() !== null;
  robot = ok ? { sensors: found, max: sim.numeric('range_max', 6) } : null;
  scene.buildBeams(robot ? robot.sensors.length : 0);
  $('hud').hidden = !robot;
  if (robot) buildHud();
  buildActuatorPanel();
  mode = 'manual';                 // a freshly loaded model starts under keyboard control
  $('hw-realistic').checked = false;      // a fresh model starts with ideal sensors and the true pose
  $('hw-odom').checked = false;
  if (robot) sim.setHardware(false, false);
  scene.setGoal(null);
  refreshModeUi();

  status(unsupported.length
    ? `loaded ${name}; geom types not drawn yet: ${unsupported.join(', ')}`
    : `loaded ${name} (${sim.ngeom} geoms, ${robot ? robot.sensors.length + ' sensors, ' : ''}dt=${sim.timestep}s)` + (robot ? ' — drive with WASD / arrow keys' : ''));
}

function buildHud() {
  const box = $('sensors');
  box.replaceChildren();
  for (const s of robot.sensors) {
    const row = document.createElement('div');
    row.className = 'srow';
    row.innerHTML = `<span class="slabel"></span><span class="sbar"><i></i></span><span class="sval"></span>`;
    row.querySelector('.slabel').textContent = s.label;
    s.bar = row.querySelector('i');
    s.val = row.querySelector('.sval');
    box.append(row);
  }
}

/** One slider per actuator, for models with actuators and no drivable robot (e.g. the arm). */
function buildActuatorPanel() {
  const box = $('acts');
  box.replaceChildren();
  actuators = [];
  const show = !robot && sim.nu > 0;
  $('actpanel').hidden = !show;
  if (!show) return;
  const ctrl = sim.ctrl();
  for (let i = 0; i < sim.nu; i++) {
    const a = sim.actuator(i);
    const row = document.createElement('div');
    row.className = 'arow';
    row.innerHTML = '<span class="alabel"></span><input type="range"><span class="aval"></span>';
    row.querySelector('.alabel').textContent = a.name;
    const slider = row.querySelector('input');
    slider.min = a.lo; slider.max = a.hi; slider.step = (a.hi - a.lo) / 400; slider.value = ctrl[i];
    slider.oninput = () => sim.setCtrl(i, Number(slider.value));
    const val = row.querySelector('.aval');
    actuators.push({ a, slider, val, i });
    box.append(row);
  }
}

/** Read each actuator back (the joint's real position, which lags the slider) and show it. */
function updateActuatorPanel() {
  if (!actuators.length) return;
  const len = sim.actuatorLength();
  for (const r of actuators) {
    const v = len[r.i];
    r.val.textContent = r.a.name === 'gripper' ? `${(v * 1000).toFixed(0)} mm` : `${(v * 180 / Math.PI).toFixed(0)}°`;
  }
}

function refreshModeUi() {
  const can = !!robot && sim.autoState !== null;      // autopilot needs the 3 sensors + drive
  for (const m of ['manual', 'auto']) $(`mode-${m}`).setAttribute('aria-pressed', String(mode === m));
  $('mode-auto').disabled = !can;
  $('auto').hidden = !(robot && mode === 'auto');
  $('help-manual').hidden = mode === 'auto';
  const maze = sim.autoKind === 1;
  $('help-auto').hidden = mode !== 'auto' || maze;
  $('help-maze').hidden = mode !== 'auto' || !maze;
  if (mode !== 'auto') scene.setGoal(null);
}

function setControlMode(m) {
  if (!robot || m === mode) return;
  if (!sim.setMode(m)) { status('this model has no autopilot', true); return; }
  mode = m;
  if (m === 'auto') mazeStart = sim.time;
  keys.clear();
  refreshModeUi();
  status(m === 'auto'
    ? (sim.autoKind === 1 ? 'auto: solving the maze with the left-hand rule' : 'auto: patrolling; click the floor to send the robot somewhere')
    : 'manual: drive with WASD / arrow keys');
}

/** Teleop command from the held keys: [v, omega]. */
function teleop() {
  const f = (keys.has('w') || keys.has('arrowup') ? 1 : 0) - (keys.has('s') || keys.has('arrowdown') ? 1 : 0);
  const t = (keys.has('a') || keys.has('arrowleft') ? 1 : 0) - (keys.has('d') || keys.has('arrowright') ? 1 : 0);
  return [f * V_MAX, t * W_MAX];
}

function updateRobotView() {
  const us = sim.us(), pos = sim.siteXpos(), mat = sim.siteXmat();   // readings come from the virtual hardware
  const beams = robot.sensors.map((s) => {
    const dist = us[s.slot] < 0 ? robot.max : us[s.slot];          // -1 = no sensor in that slot
    const i = s.siteId;
    return {
      origin: [pos[3 * i], pos[3 * i + 1], pos[3 * i + 2]],
      dir: [mat[9 * i + 2], mat[9 * i + 5], mat[9 * i + 8]],       // site +z axis = ray direction
      dist, max: robot.max,
    };
  });
  scene.updateBeams(beams);
  robot.sensors.forEach((s, k) => {
    const d = beams[k].dist, frac = Math.min(d / robot.max, 1);
    s.bar.style.width = `${frac * 100}%`;
    s.bar.style.background = `hsl(${Math.round(120 * frac)} 80% 50%)`;
    s.val.textContent = d >= robot.max - 1e-3 ? '—' : `${d.toFixed(2)} m`;
  });
  if (mode === 'auto') updateAutoView();
  const p = sim.pose2d();
  const o = sim.odom();
  if (o) {
    const off = Math.hypot(o.x - p.x, o.y - p.y);
    const dyaw = Math.abs(Math.atan2(Math.sin(o.yaw - p.yaw), Math.cos(o.yaw - p.yaw))) * 180 / Math.PI;
    $('odomerr').textContent = `odometry is off by ${off.toFixed(2)} m, ${dyaw.toFixed(0)}°`;
  }
  $('pose').textContent = `x ${p.x.toFixed(2)}  y ${p.y.toFixed(2)}  yaw ${(p.yaw * 180 / Math.PI).toFixed(0)}°`;
}

const STATE_LABEL = {
  goto: 'Heading to target', avoid: 'Avoiding obstacle', backup: 'Backing up', arrived: 'Arrived',
  look: 'Reading the walls', turn_left: 'Turning left', turn_right: 'Turning right',
  turn_around: 'Dead end: turning around', drive: 'Driving one cell', solved: 'Solved!',
};
let mazeStart = 0;   // simulated time when auto mode was switched on (for the elapsed-time readout)

function updateAutoView() {
  const st = sim.autoState, t = sim.autoTarget();
  $('autostate').textContent = STATE_LABEL[st] ?? st;
  $('autostate').dataset.state = st;
  if (sim.autoKind === 1) {                              // maze solver
    const done = sim.solvedAt;
    $('autotarget').textContent = t ? `Exit at (${t.x.toFixed(1)}, ${t.y.toFixed(1)})` : '';
    $('autocount').textContent = done !== null ? `Solved in ${(done - mazeStart).toFixed(0)} s, ${sim.turns} turns`
      : `${(sim.time - mazeStart).toFixed(0)} s, ${sim.turns} turns`;
  } else {
    $('autotarget').textContent = t ? `${t.kind === 'click' ? 'Clicked goal' : 'Patrol point'}  (${t.x.toFixed(1)}, ${t.y.toFixed(1)})` : 'no target';
    $('autocount').textContent = `reached ${sim.reached}` + (sim.skipped ? `   gave up on ${sim.skipped}` : '');
  }
  scene.setGoal(t);
  $('cmd').textContent = '';
}

function frame(now) {
  requestAnimationFrame(frame);
  const dt = Math.min((now - last) / 1000, 0.1);   // clamp after tab switches
  last = now;
  if (robot && mode === 'manual') {         // in auto mode the core drives; the host must stay out
    const [v, w] = teleop();
    sim.drive(v, w);
    $('cmd').textContent = `v ${v.toFixed(1)} m/s   ω ${w.toFixed(1)} rad/s`;
  }
  if (playing && sim.ngeom) {
    acc += dt * speed;
    const n = Math.floor(acc / sim.timestep);
    if (n > 0) { sim.step(n); acc -= n * sim.timestep; }
  }
  scene.sync(sim);
  if (robot) updateRobotView();
  updateActuatorPanel();
  scene.render();
  $('time').textContent = `t = ${sim.time.toFixed(2)} s`;
}

const DRIVE_KEYS = new Set(['w', 'a', 's', 'd', 'arrowup', 'arrowdown', 'arrowleft', 'arrowright']);

async function main() {
  scene = new Scene($('view'));
  status('loading simbot.wasm…');
  sim = await Simbot.create('./public/simbot.wasm');

  builder = mountBuilder($('builder'), { onBuild: () => loadModel(PROJECT).then(() => builder.setMessage('Built.')).catch((e) => { status(e.message, true); builder.setMessage(e.message); }) });
  const sel = $('model');
  for (const [id, label] of MODELS) sel.add(new Option(label, id));
  sel.onchange = () => { sel.blur(); loadModel(sel.value).catch((e) => status(e.message, true)); };
  $('play').onclick = () => { playing = !playing; $('play').textContent = playing ? 'Pause' : 'Play'; };
  $('reset').onclick = () => { sim.reset(); acc = 0; for (const r of actuators) r.slider.value = sim.ctrl()[r.i]; };
  $('speed').oninput = (e) => { speed = Number(e.target.value); $('speedv').textContent = `${speed}×`; };

  const applyHardware = () => sim.setHardware($('hw-realistic').checked, $('hw-odom').checked);
  $('hw-realistic').onchange = applyHardware;
  $('hw-odom').onchange = applyHardware;
  $('mode-manual').onclick = () => setControlMode('manual');
  $('mode-auto').onclick = () => setControlMode('auto');

  // Click-to-goal: a press-and-release that barely moved (a drag orbits the camera instead).
  const canvas = $('view');
  let down = null;
  canvas.addEventListener('pointerdown', (e) => { down = { x: e.clientX, y: e.clientY, t: performance.now() }; });
  canvas.addEventListener('pointerup', (e) => {
    const d = down; down = null;
    if (!d || mode !== 'auto' || !robot || sim.autoKind !== 0) return;     // click-to-goal: waypoint autopilot only
    if (Math.hypot(e.clientX - d.x, e.clientY - d.y) > 5 || performance.now() - d.t > 500) return;
    const p = scene.pickFloor(e.clientX, e.clientY);
    if (!p || Math.abs(p.x) > ARENA_LIMIT || Math.abs(p.y) > ARENA_LIMIT) return;
    sim.goto(p.x, p.y);
  });

  addEventListener('keydown', (e) => {
    if (e.key.toLowerCase() === 'm' && !(e.target instanceof HTMLSelectElement) && !e.repeat) {
      setControlMode(mode === 'auto' ? 'manual' : 'auto');
      return;
    }
    const k = e.key.toLowerCase();
    if (mode === 'auto' || !DRIVE_KEYS.has(k) || e.target instanceof HTMLSelectElement) return;
    keys.add(k);
    e.preventDefault();                                  // stop arrows from scrolling / changing the select
  });
  addEventListener('keyup', (e) => keys.delete(e.key.toLowerCase()));
  addEventListener('blur', () => keys.clear());          // don't keep driving after the tab loses focus

  await loadModel(MODELS[0][0]);
  requestAnimationFrame((t) => { last = t; frame(t); });
}

main().catch((e) => { console.error(e); status(String(e.message ?? e), true); });
