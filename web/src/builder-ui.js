// The "New project" panel: add shapes, edit their size / position / colour, build. Pure UI; the model text is
// produced by builder.js and compiled by the dev server.
import { SHAPES, newShape } from './builder.js';

const STORE = 'simbot.project';

function load() {
  try {
    const saved = JSON.parse(localStorage.getItem(STORE));
    if (Array.isArray(saved) && saved.length && saved.every((s) => SHAPES[s.type])) return saved;
  } catch { /* no storage, or not JSON: start fresh */ }
  return null;
}

function save(shapes) {
  try { localStorage.setItem(STORE, JSON.stringify(shapes)); } catch { /* private window: fine */ }
}

function num(label, value, step, onChange, min) {
  const wrap = document.createElement('label');
  wrap.className = 'num';
  const span = document.createElement('span');
  span.textContent = label;
  const input = document.createElement('input');
  input.type = 'number';
  input.step = step;
  if (min !== undefined) input.min = min;
  input.value = value;
  input.onchange = () => onChange(Number(input.value));
  wrap.append(span, input);
  return wrap;
}

/**
 * @param {HTMLElement} root  the panel (it must contain #shapebar, #shapes, #build, #clear, #buildmsg)
 * @param {{onBuild: () => void}} hooks
 * @returns {{shapes: () => object[]}}
 */
export function mountBuilder(root, { onBuild }) {
  let shapes = load() ?? [newShape('box', 0), newShape('sphere', 1)];
  const list = root.querySelector('#shapes');
  const msg = root.querySelector('#buildmsg');
  const dirty = () => { msg.textContent = 'Edited: press "Build & run" to apply.'; save(shapes); };

  function render() {
    list.replaceChildren();
    shapes.forEach((s, i) => {
      const card = document.createElement('div');
      card.className = 'shape';

      const head = document.createElement('div');
      head.className = 'shead';
      const color = document.createElement('input');
      color.type = 'color';
      color.value = s.color;
      color.title = 'Colour';
      color.oninput = () => { s.color = color.value; dirty(); };
      const title = document.createElement('strong');
      title.textContent = `${SHAPES[s.type].label} ${i + 1}`;
      const fixed = document.createElement('label');
      fixed.className = 'fixed';
      const cb = document.createElement('input');
      cb.type = 'checkbox';
      cb.checked = !s.dynamic;
      cb.onchange = () => { s.dynamic = !cb.checked; dirty(); };
      fixed.append(cb, ' fixed');
      fixed.title = 'Fixed shapes stay put (walls, tables, ramps); the others fall and can be pushed';
      const del = document.createElement('button');
      del.textContent = '×';
      del.title = 'Delete';
      del.onclick = () => { shapes.splice(i, 1); dirty(); render(); };
      head.append(color, title, fixed, del);

      const dims = document.createElement('div');
      dims.className = 'grid';
      SHAPES[s.type].dims.forEach(([label], k) => dims.append(num(label, s.dims[k], 0.01, (v) => { s.dims[k] = v; dirty(); }, 0.01)));

      const place = document.createElement('div');
      place.className = 'grid';
      place.append(
        num('x', s.x, 0.05, (v) => { s.x = v; dirty(); }),
        num('y', s.y, 0.05, (v) => { s.y = v; dirty(); }),
        num('z', s.z, 0.05, (v) => { s.z = v; dirty(); }),
        num('turn°', s.yaw, 15, (v) => { s.yaw = v; dirty(); }),
      );

      card.append(head, dims, place);
      list.append(card);
    });
    if (!shapes.length) list.textContent = 'No shapes yet. Add one above.';
  }

  const bar = root.querySelector('#shapebar');
  for (const [type, def] of Object.entries(SHAPES)) {
    const b = document.createElement('button');
    b.textContent = `+ ${def.label}`;
    b.onclick = () => { shapes.push(newShape(type, shapes.length)); dirty(); render(); };
    bar.append(b);
  }
  root.querySelector('#build').onclick = () => { msg.textContent = ''; save(shapes); onBuild(); };
  root.querySelector('#clear').onclick = () => { shapes = []; dirty(); render(); };

  render();
  return { shapes: () => shapes, setMessage: (t) => { msg.textContent = t; } };
}
