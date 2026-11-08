import { Simbot } from './simbot.js';
import { Scene } from './scene.js';

const $ = (id) => document.getElementById(id);
const status = (msg, isErr = false) => { $('status').textContent = msg; $('status').className = isErr ? 'err' : ''; };

// view: camera position + look-at target for this model
const MODELS = [
  ['mobile_robot', 'Mobile robot (arena)', { position: [0, -8.5, 6.5], target: [0, 0, 0] }],
  ['playground', 'Playground (box, sphere, capsule, cylinder)', { position: [2.2, -2.6, 1.6], target: [0, 0, 0.5] }],
  ['falling_box', 'Falling box', { position: [2.2, -2.6, 1.6], target: [0, 0, 0.5] }],
];

// Range sensors the HUD/beam code looks for. Names come from models/mobile_robot.xml.
const SENSORS = [
  { sensor: 'range_front', site: 'site_front', label: 'Front' },
  { sensor: 'range_left', site: 'site_left', label: 'Left +45°' },
  { sensor: 'range_right', site: 'site_right', label: 'Right −45°' },
];
const V_MAX = 0.6, W_MAX = 1.8;   // teleop speeds: m/s and rad/s

let sim, scene, playing = true, speed = 1, last = 0, acc = 0;
let robot = null;                 // null when the loaded model has no drivable robot
const keys = new Set();

async function loadModel(name) {
  const entry = MODELS.find((m) => m[0] === name);
  const res = await fetch(`./public/models/${name}.mjb`);
  if (!res.ok) throw new Error(`models/${name}.mjb: HTTP ${res.status} (did you run "zig build web"?)`);
  sim.load(new Uint8Array(await res.arrayBuffer()));
  const unsupported = scene.build(sim);
  scene.setView(entry[2].position, entry[2].target);
  acc = 0;

  // Is there a robot? (a sensor + site per entry, and a drive; pose is read from body "base")
  const found = SENSORS.map((s) => ({ ...s, adr: sim.findSensor(s.sensor), siteId: sim.findSite(s.site) }));
  const ok = found.every((s) => s.adr >= 0 && s.siteId >= 0) && sim.pose2d() !== null;
  robot = ok ? { sensors: found, max: sim.numeric('range_max', 6) } : null;
  scene.buildBeams(robot ? robot.sensors.length : 0);
  $('hud').hidden = !robot;
  if (robot) buildHud();

  status(unsupported.length
    ? `loaded ${name}; geom types not drawn yet: ${unsupported.join(', ')}`
    : `loaded ${name} (${sim.ngeom} geoms, dt=${sim.timestep}s)` + (robot ? ' — drive with WASD / arrow keys' : ''));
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

/** Teleop command from the held keys: [v, omega]. */
function teleop() {
  const f = (keys.has('w') || keys.has('arrowup') ? 1 : 0) - (keys.has('s') || keys.has('arrowdown') ? 1 : 0);
  const t = (keys.has('a') || keys.has('arrowleft') ? 1 : 0) - (keys.has('d') || keys.has('arrowright') ? 1 : 0);
  return [f * V_MAX, t * W_MAX];
}

function updateRobotView() {
  const data = sim.sensorData(), pos = sim.siteXpos(), mat = sim.siteXmat();
  const beams = robot.sensors.map((s) => {
    const dist = data[s.adr] < 0 ? robot.max : data[s.adr];       // -1 would mean "no hit"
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
  const p = sim.pose2d();
  $('pose').textContent = `x ${p.x.toFixed(2)}  y ${p.y.toFixed(2)}  yaw ${(p.yaw * 180 / Math.PI).toFixed(0)}°`;
}

function frame(now) {
  requestAnimationFrame(frame);
  const dt = Math.min((now - last) / 1000, 0.1);   // clamp after tab switches
  last = now;
  if (robot) {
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
  scene.render();
  $('time').textContent = `t = ${sim.time.toFixed(2)} s`;
}

const DRIVE_KEYS = new Set(['w', 'a', 's', 'd', 'arrowup', 'arrowdown', 'arrowleft', 'arrowright']);

async function main() {
  scene = new Scene($('view'));
  status('loading simbot.wasm…');
  sim = await Simbot.create('./public/simbot.wasm');

  const sel = $('model');
  for (const [id, label] of MODELS) sel.add(new Option(label, id));
  sel.onchange = () => { sel.blur(); loadModel(sel.value).catch((e) => status(e.message, true)); };
  $('play').onclick = () => { playing = !playing; $('play').textContent = playing ? 'Pause' : 'Play'; };
  $('reset').onclick = () => { sim.reset(); acc = 0; };
  $('speed').oninput = (e) => { speed = Number(e.target.value); $('speedv').textContent = `${speed}×`; };

  addEventListener('keydown', (e) => {
    const k = e.key.toLowerCase();
    if (!DRIVE_KEYS.has(k) || e.target instanceof HTMLSelectElement) return;
    keys.add(k);
    e.preventDefault();                                  // stop arrows from scrolling / changing the select
  });
  addEventListener('keyup', (e) => keys.delete(e.key.toLowerCase()));
  addEventListener('blur', () => keys.clear());          // don't keep driving after the tab loses focus

  await loadModel(MODELS[0][0]);
  requestAnimationFrame((t) => { last = t; frame(t); });
}

main().catch((e) => { console.error(e); status(String(e.message ?? e), true); });
