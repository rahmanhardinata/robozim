import { Simbot } from './simbot.js';
import { Scene } from './scene.js';

const $ = (id) => document.getElementById(id);
const status = (msg, isErr = false) => { $('status').textContent = msg; $('status').className = isErr ? 'err' : ''; };

const MODELS = [
  ['playground', 'Playground (box, sphere, capsule, cylinder)'],
  ['falling_box', 'Falling box'],
];

let sim, scene, playing = true, speed = 1, last = 0, acc = 0;

async function loadModel(name) {
  const res = await fetch(`./public/models/${name}.mjb`);
  if (!res.ok) throw new Error(`models/${name}.mjb: HTTP ${res.status} (did you run "zig build web"?)`);
  sim.load(new Uint8Array(await res.arrayBuffer()));
  const unsupported = scene.build(sim);
  acc = 0;
  status(unsupported.length
    ? `loaded ${name}; geom types not drawn yet: ${unsupported.join(', ')}`
    : `loaded ${name} (${sim.ngeom} geoms, dt=${sim.timestep}s)`);
}

function frame(now) {
  requestAnimationFrame(frame);
  const dt = Math.min((now - last) / 1000, 0.1);   // clamp after tab switches
  last = now;
  if (playing && sim.ngeom) {
    acc += dt * speed;
    const n = Math.floor(acc / sim.timestep);
    if (n > 0) { sim.step(n); acc -= n * sim.timestep; }
  }
  scene.sync(sim);
  scene.render();
  $('time').textContent = `t = ${sim.time.toFixed(2)} s`;
}

async function main() {
  scene = new Scene($('view'));
  status('loading simbot.wasm…');
  sim = await Simbot.create('./public/simbot.wasm');

  const sel = $('model');
  for (const [id, label] of MODELS) sel.add(new Option(label, id));
  sel.onchange = () => loadModel(sel.value).catch((e) => status(e.message, true));
  $('play').onclick = () => { playing = !playing; $('play').textContent = playing ? 'Pause' : 'Play'; };
  $('reset').onclick = () => { sim.reset(); acc = 0; };
  $('speed').oninput = (e) => { speed = Number(e.target.value); $('speedv').textContent = `${speed}×`; };

  await loadModel(MODELS[0][0]);
  requestAnimationFrame((t) => { last = t; frame(t); });
}

main().catch((e) => { console.error(e); status(String(e.message ?? e), true); });
