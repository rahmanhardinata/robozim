import { Simbot } from './simbot.js';
import { Scene } from './scene.js';
import { toMjcf, compile, shapeGeomName } from './builder.js';
import { mountBuilder } from './builder-ui.js';
import { mountLogic } from './logic-ui.js';

const $ = (id) => document.getElementById(id);
const status = (msg, isErr = false) => { $('status').textContent = msg; $('status').className = isErr ? 'err' : ''; };

const PROJECT = '__project__';
const DEFAULT_MODEL = 'mobile_robot';
const MODELS = {
  mobile_robot: { label: 'Robot arena', position: [0.96, -1.25, 0.88], target: [0.14, -0.03, 0.08] },
  maze: { label: 'Robot labirin', position: [0, -1.5, 9.5], target: [0, 0, 0] },
  arm: { label: 'Lengan 3-DOF', position: [1.5, -1.4, 1.0], target: [0.4, 0.1, 0.35] },
  playground: { label: 'Arena bentuk', position: [2.2, -2.6, 1.6], target: [0, 0, 0.5] },
  falling_box: { label: 'Kotak jatuh', position: [2.2, -2.6, 1.6], target: [0, 0, 0.5] },
  [PROJECT]: { label: 'Proyek baru', position: [1.8, -2.1, 1.5], target: [0, 0, 0.2] },
};
const WORKSPACES = { build: 'Properti adegan', logic: 'Logika robot', simulation: 'Simulasi' };

// Ultrasonic ring, counter-clockwise from the front. The arena robot has the first, second and last
// ones (front, +45, -45); the maze robot has all 8. Names come from the model XML files.
const RING = [
  { sensor: 'range_front', site: 'site_front', label: 'Depan 0°' },
  { sensor: 'range_left', site: 'site_left', label: 'Kiri 45°' },
  { sensor: 'range_left90', site: 'site_left90', label: 'Kiri 90°' },
  { sensor: 'range_rear_left', site: 'site_rear_left', label: 'Kiri 135°' },
  { sensor: 'range_rear', site: 'site_rear', label: 'Belakang' },
  { sensor: 'range_rear_right', site: 'site_rear_right', label: 'Kanan 225°' },
  { sensor: 'range_right90', site: 'site_right90', label: 'Kanan 270°' },
  { sensor: 'range_right', site: 'site_right', label: 'Kanan 315°' },
];
const REQUIRED = new Set(['range_front', 'range_left', 'range_right']);   // a drivable robot has at least these
const V_MAX = 0.6, W_MAX = 1.8;   // teleop speeds: m/s and rad/s

let sim, scene, playing = true, speed = 1, last = 0, acc = 0;
let builder = null;               // the New project panel (mounted once)
let logicEditor;
let workspace = 'simulation';
let selectedModel = DEFAULT_MODEL;
let modelRequest = 0;
let lastModel = null;
const modelButtons = new Map();
const projectGeoms = new Map();
let robot = null;                 // null when the loaded model has no drivable robot
let actuators = [];               // slider rows for models that have actuators but no drivable robot (the arm)
let mode = 'manual';
const keys = new Set();
const ARENA_LIMIT = 4.3;          // ignore clicks outside the walls (+-4.5 m)

async function loadModel(name) {
  const request = ++modelRequest;
  const { label } = MODELS[name];
  const draft = name === PROJECT ? builder.snapshot() : null;
  refreshWorkspaceUi();
  status(`Memuat ${label}…`);
  if (draft) builder.setMessage('Menyiapkan adegan…');

  try {
    const bytes = draft ? await compile(toMjcf(draft.shapes)) : await fetchModel(name);
    if (request !== modelRequest) return;
    sim.load(bytes);
  } catch (e) {
    if (request !== modelRequest) return;
    status(lastModel === null ? e.message : `${e.message} Adegan aktif: ${MODELS[lastModel].label}.`, true);
    if (draft) builder.setMessage(e.message);
    else if (lastModel !== null) {
      selectedModel = lastModel;
      workspace = lastModel === PROJECT ? 'build' : 'simulation';
    }
    refreshWorkspaceUi();
    return;
  }

  const unsupported = scene.build(sim);
  projectGeoms.clear();
  if (draft) {
    draft.shapes.forEach((shape, index) => {
      const geom = sim.findGeom(shapeGeomName(index));
      if (geom >= 0) projectGeoms.set(geom, shape);
    });
    builder.didApply(draft);
  }
  const changedModel = name !== lastModel;
  lastModel = name;
  if (changedModel) resetCamera();
  $('scene-title').textContent = label;
  $('reset-camera').disabled = false;
  $('overview-camera').hidden = name !== DEFAULT_MODEL;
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
  $('hw-realistic').checked = false;      // a fresh model starts with ideal sensors and the true pose
  $('hw-odom').checked = false;
  if (robot) sim.setHardware(false, false);
  activateMode('manual');
  refreshWorkspaceUi();

  status(unsupported.length
    ? `${label} dimuat. Geometri yang belum bisa ditampilkan: ${unsupported.join(', ')}.`
    : `${label} siap · ${sim.ngeom} geometri${robot ? ` · ${robot.sensors.length} sensor` : ''}`);
}

async function fetchModel(name) {
  const res = await fetch(`./public/models/${name}.mjb`);
  if (!res.ok) throw new Error(`models/${name}.mjb: HTTP ${res.status} (did you run "zig build web"?)`);
  return new Uint8Array(await res.arrayBuffer());
}

function refreshWorkspaceUi() {
  const canEditLogic = selectedModel === lastModel && sim.supportsLogic;
  const editingLogic = workspace === 'logic';
  $('tab-logic').disabled = !canEditLogic;
  for (const [id, button] of modelButtons) {
    button.setAttribute('aria-current', String(id === selectedModel));
  }
  for (const id of Object.keys(WORKSPACES)) {
    $(`tab-${id}`).setAttribute('aria-pressed', String(id === workspace));
  }
  $('inspector-title').textContent = WORKSPACES[workspace];
  $('scene-heading').textContent = editingLogic ? 'Blok logika' : 'Adegan';
  $('model-list').hidden = editingLogic;
  $('logic-library').hidden = !editingLogic;
  $('scene-viewport').hidden = editingLogic;
  $('logic-workspace').hidden = !editingLogic;
  $('builder').hidden = workspace !== 'build';
  $('project-objects').hidden = workspace !== 'build';
  $('logic').hidden = !editingLogic;
  $('simulation').hidden = workspace !== 'simulation';
  $('controls').hidden = !robot || workspace === 'build';
  highlightProjectShape(builder.selected);
  if (editingLogic) logicEditor.show();
}

function highlightProjectShape(shape) {
  if (workspace === 'build' && lastModel === PROJECT && shape) {
    for (const [geom, projectShape] of projectGeoms) {
      if (projectShape === shape) {
        scene.selectGeom(geom);
        return;
      }
    }
  }
  scene.selectGeom(null);
}

function selectModel(name) {
  if (name === selectedModel && name === lastModel) {
    if (name === PROJECT) setWorkspace('build');
    return;
  }
  selectedModel = name;
  workspace = name === PROJECT ? 'build' : 'simulation';
  loadModel(name).catch((error) => status(error.message, true));
}

function setWorkspace(next) {
  if (next === 'build' && selectedModel !== PROJECT) {
    selectModel(PROJECT);
    return;
  }
  workspace = next;
  refreshWorkspaceUi();
}

function resetCamera() {
  const { position, target } = MODELS[lastModel];
  scene.setView(position, target);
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
  $('tab-logic').toggleAttribute('data-running', mode === 'logic');
  $('auto').hidden = !(robot && mode === 'auto');
  $('help-manual').hidden = mode !== 'manual';
  $('cmd').textContent = mode === 'logic' ? 'Logika mengendalikan robot' : '';
  const maze = sim.autoKind === 1;
  $('help-auto').hidden = mode !== 'auto' || maze;
  $('help-maze').hidden = mode !== 'auto' || !maze;
  if (mode !== 'auto') scene.setGoal(null);
}

function setControlMode(m) {
  if (!robot || m === mode) return;
  if (!sim.setMode(m)) { status('Autopilot tidak tersedia untuk adegan ini.', true); return; }
  if (m === 'auto') mazeStart = sim.time;
  activateMode(m);
  status(m === 'auto'
    ? (sim.autoKind === 1 ? 'Auto aktif · Menyusuri labirin' : 'Auto aktif · Klik lantai untuk menentukan tujuan')
    : 'Manual aktif · Gunakan WASD atau tombol panah');
}

function activateMode(next) {
  mode = next;
  keys.clear();
  refreshModeUi();
}

function runLogic(threshold, near, clear) {
  if (!sim.runLogic(threshold, near, clear)) return false;
  activateMode('logic');
  setPlaying(true);
  status('Logika aktif. Pilih Manual untuk mengambil alih.');
  return true;
}

function setPlaying(value) {
  playing = value;
  $('play-label').textContent = playing ? 'Jeda' : 'Jalankan';
  $('play').toggleAttribute('data-playing', playing);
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
    $('odomerr').textContent = `Selisih odometri ${off.toFixed(2)} m, ${dyaw.toFixed(0)}°`;
  }
  $('pose').textContent = `x ${p.x.toFixed(2)}  y ${p.y.toFixed(2)}  yaw ${(p.yaw * 180 / Math.PI).toFixed(0)}°`;
}

const STATE_LABEL = {
  goto: 'Menuju tujuan', avoid: 'Menghindari halangan', backup: 'Mundur', arrived: 'Tiba',
  look: 'Membaca dinding', turn_left: 'Belok kiri', turn_right: 'Belok kanan',
  turn_around: 'Putar balik', drive: 'Maju satu petak', solved: 'Labirin selesai',
};
let mazeStart = 0;   // simulated time when auto mode was switched on (for the elapsed-time readout)

function updateAutoView() {
  const st = sim.autoState, t = sim.autoTarget();
  $('autostate').textContent = STATE_LABEL[st] ?? st;
  $('autostate').dataset.state = st;
  if (sim.autoKind === 1) {                              // maze solver
    const done = sim.solvedAt;
    $('autotarget').textContent = t ? `Pintu keluar (${t.x.toFixed(1)}, ${t.y.toFixed(1)})` : '';
    $('autocount').textContent = `${((done ?? sim.time) - mazeStart).toFixed(0)} s · ${sim.turns} belokan`;
  } else {
    $('autotarget').textContent = t ? `${t.kind === 'click' ? 'Tujuan pilihan' : 'Titik patroli'} (${t.x.toFixed(1)}, ${t.y.toFixed(1)})` : '';
    $('autocount').textContent = `Tercapai ${sim.reached}` + (sim.skipped ? ` · Dilewati ${sim.skipped}` : '');
  }
  scene.setGoal(t);
  $('cmd').textContent = '';
}

function frame(now) {
  requestAnimationFrame(frame);
  const dt = Math.min((now - last) / 1000, 0.1);   // clamp after tab switches
  last = now;
  if (robot && mode === 'manual') {
    const [v, w] = teleop();
    sim.drive(v, w);
    $('cmd').textContent = `v ${v.toFixed(1)} m/s   ω ${w.toFixed(1)} rad/s`;
  }
  if (playing && sim.ngeom) {
    acc += dt * speed;
    const n = Math.floor(acc / sim.timestep);
    if (n > 0) { sim.step(n); acc -= n * sim.timestep; }
  }
  if (robot) updateRobotView();
  updateActuatorPanel();
  if (workspace === 'logic') {
    logicEditor.update(mode === 'logic', mode === 'logic' ? sim.logicStatus() : null, sim.time);
  } else {
    scene.sync(sim);
    scene.render();
  }
  $('time').textContent = `t = ${sim.time.toFixed(2)} s`;
}

const DRIVE_KEYS = new Set(['w', 'a', 's', 'd', 'arrowup', 'arrowdown', 'arrowleft', 'arrowright']);

async function main() {
  scene = new Scene($('view'));
  sim = await Simbot.create('./public/simbot.wasm');

  const showLoadError = (error) => status(error.message, true);
  builder = mountBuilder($('builder'), $('object-list'), {
    onBuild: () => loadModel(PROJECT).catch(showLoadError),
    onSelect: highlightProjectShape,
  });
  logicEditor = mountLogic($('logic'), $('logic-workspace'), $('logic-library'), { onRun: runLogic });
  for (const [id, { label }] of Object.entries(MODELS)) {
    const button = document.createElement('button');
    button.type = 'button';
    button.className = 'model-button';
    button.textContent = label;
    button.onclick = () => selectModel(id);
    modelButtons.set(id, button);
    $('model-list').append(button);
  }
  for (const id of Object.keys(WORKSPACES)) $(`tab-${id}`).onclick = () => setWorkspace(id);
  $('reset-camera').onclick = resetCamera;
  $('overview-camera').onclick = () => scene.setView([0, -8.5, 6.5], [0, 0, 0]);
  $('play').onclick = () => setPlaying(!playing);
  $('reset').onclick = () => {
    sim.reset();
    acc = 0;
    mazeStart = 0;
    const ctrl = sim.ctrl();
    for (const row of actuators) row.slider.value = ctrl[row.i];
  };
  $('speed').oninput = (e) => { speed = Number(e.target.value); $('speedv').textContent = `${speed}×`; };

  const applyHardware = () => sim.setHardware($('hw-realistic').checked, $('hw-odom').checked);
  $('hw-realistic').onchange = applyHardware;
  $('hw-odom').onchange = applyHardware;
  $('mode-manual').onclick = () => setControlMode('manual');
  $('mode-auto').onclick = () => setControlMode('auto');

  // A short primary click selects a shape or sends an autopilot goal. A drag orbits the camera.
  const canvas = $('view');
  let down = null;
  canvas.addEventListener('pointerdown', (e) => {
    if (e.isPrimary && e.button === 0) down = { id: e.pointerId, x: e.clientX, y: e.clientY, t: performance.now() };
  });
  canvas.addEventListener('pointercancel', (e) => { if (down?.id === e.pointerId) down = null; });
  canvas.addEventListener('pointerup', (e) => {
    if (down?.id !== e.pointerId) return;
    const d = down;
    down = null;
    if (Math.hypot(e.clientX - d.x, e.clientY - d.y) > 5 || performance.now() - d.t > 500) return;
    if (workspace === 'build' && lastModel === PROJECT) {
      builder.select(projectGeoms.get(scene.pickGeom(e.clientX, e.clientY)) ?? null);
      return;
    }
    if (mode !== 'auto' || !robot || sim.autoKind !== 0) return;
    const p = scene.pickFloor(e.clientX, e.clientY);
    if (!p || Math.abs(p.x) > ARENA_LIMIT || Math.abs(p.y) > ARENA_LIMIT) return;
    sim.goto(p.x, p.y);
  });

  addEventListener('keydown', (e) => {
    if (e.target instanceof Element && e.target.closest('input, select, textarea, [contenteditable]')) return;
    const k = e.key.toLowerCase();
    if (k === 'm' && !e.repeat) {
      setControlMode(mode === 'manual' ? 'auto' : 'manual');
      return;
    }
    if (mode !== 'manual' || !DRIVE_KEYS.has(k)) return;
    keys.add(k);
    e.preventDefault();                                  // stop arrows from scrolling / changing the select
  });
  addEventListener('keyup', (e) => keys.delete(e.key.toLowerCase()));
  addEventListener('blur', () => keys.clear());          // don't keep driving after the tab loses focus

  requestAnimationFrame((t) => { last = t; frame(t); });
  await loadModel(DEFAULT_MODEL);
}

main().catch((e) => { console.error(e); status(String(e.message ?? e), true); });
