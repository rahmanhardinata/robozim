// Editor for project shapes. The compiler and 3D viewport consume snapshots of this draft.
import { MIN_SHAPE_SIZE, SHAPES, newShape } from './builder.js';

const STORE = 'simbot.project';

function isShape(shape) {
  if (!Object.hasOwn(SHAPES, shape?.type)) return false;
  return Array.isArray(shape.dims) && shape.dims.length === SHAPES[shape.type].dims.length
    && shape.dims.every(Number.isFinite) && [shape.x, shape.y, shape.z, shape.yaw].every(Number.isFinite)
    && typeof shape.color === 'string' && /^#[0-9a-f]{6}$/i.test(shape.color) && typeof shape.dynamic === 'boolean';
}

function loadDraft() {
  try {
    const saved = JSON.parse(localStorage.getItem(STORE));
    if (Array.isArray(saved) && saved.every(isShape)) {
      return saved.map((shape) => ({ ...shape, dims: shape.dims.map((size) => Math.max(MIN_SHAPE_SIZE, size)) }));
    }
  } catch {
    // Start with the sample scene when browser storage is blocked or the draft is unreadable.
  }
  return [newShape('box', 0), newShape('sphere', 1)];
}

function numericField(label, values, key, step, onChange, min) {
  const wrap = document.createElement('label');
  wrap.className = 'num';
  const title = document.createElement('span');
  title.textContent = label;
  const input = document.createElement('input');
  input.type = 'number';
  input.step = step;
  if (min !== undefined) input.min = min;
  input.value = values[key];
  input.onchange = () => {
    const value = input.valueAsNumber;
    if (!Number.isFinite(value) || input.validity.rangeUnderflow) {
      input.value = values[key];
      return;
    }
    if (value === values[key]) return;
    values[key] = value;
    onChange();
  };
  wrap.append(title, input);
  return wrap;
}

function propertyGroup(label, ...fields) {
  const group = document.createElement('fieldset');
  group.className = 'property-group';
  const legend = document.createElement('legend');
  legend.textContent = label;
  const grid = document.createElement('div');
  grid.className = 'grid';
  grid.append(...fields);
  group.append(legend, grid);
  return group;
}

export function mountBuilder(root, list, { onBuild, onSelect }) {
  const shapes = loadDraft();
  let selected = shapes[0] ?? null;
  let revision = 0;
  const buttons = new Map();
  const properties = root.querySelector('#shape-properties');
  const msg = root.querySelector('#buildmsg');
  const storageWarning = root.querySelector('#draft-storage');
  const clear = root.querySelector('#clear');

  function saveDraft() {
    try {
      localStorage.setItem(STORE, JSON.stringify(shapes));
      storageWarning.hidden = true;
    } catch {
      storageWarning.hidden = false;
    }
  }

  function markEdited() {
    revision++;
    setMessage('Draf berubah. Tekan Terapkan adegan untuk memperbarui viewport.');
    saveDraft();
  }

  function setMessage(text) {
    msg.textContent = text;
  }

  function shapeLabel(shape, index) {
    return SHAPES[shape.type].label + ' ' + (index + 1);
  }

  function renderList() {
    list.replaceChildren();
    buttons.clear();
    shapes.forEach((shape, index) => {
      const button = document.createElement('button');
      button.type = 'button';
      button.className = 'object-button';
      button.textContent = shapeLabel(shape, index);
      button.onclick = () => select(shape);
      buttons.set(shape, button);
      list.append(button);
    });
    clear.disabled = shapes.length === 0;
  }

  function renderSelection() {
    for (const [shape, button] of buttons) {
      button.setAttribute('aria-pressed', String(shape === selected));
    }
    properties.replaceChildren();
    if (!selected) {
      const hint = document.createElement('p');
      hint.className = 'help';
      hint.textContent = shapes.length ? 'Pilih objek di daftar atau di viewport.' : 'Tambahkan bentuk untuk mulai merakit.';
      properties.append(hint);
      return;
    }
    const shape = selected;
    const index = shapes.indexOf(shape);
    const card = document.createElement('div');
    card.className = 'shape';
    const head = document.createElement('div');
    head.className = 'shead';
    const title = document.createElement('h3');
    title.textContent = shapeLabel(shape, index);
    const color = document.createElement('input');
    color.type = 'color';
    color.value = shape.color;
    color.setAttribute('aria-label', 'Warna');
    color.oninput = () => { shape.color = color.value; markEdited(); };
    const fixed = document.createElement('label');
    fixed.className = 'fixed';
    const checkbox = document.createElement('input');
    checkbox.type = 'checkbox';
    checkbox.checked = !shape.dynamic;
    checkbox.onchange = () => { shape.dynamic = !checkbox.checked; markEdited(); };
    fixed.append(checkbox, ' Statis');

    const remove = document.createElement('button');
    remove.type = 'button';
    remove.textContent = '×';
    remove.setAttribute('aria-label', 'Hapus ' + title.textContent);
    remove.onclick = () => {
      shapes.splice(index, 1);
      commitList(shapes[index] ?? shapes.at(-1) ?? null);
      if (selected) buttons.get(selected).focus();
      else bar.firstElementChild.focus();
    };
    head.append(title, color, fixed, remove);
    const dimensions = SHAPES[shape.type].dims.map(([label], i) =>
      numericField(label, shape.dims, i, 0.01, markEdited, MIN_SHAPE_SIZE));
    const position = ['x', 'y', 'z'].map((axis) => numericField(axis.toUpperCase(), shape, axis, 0.05, markEdited));
    card.append(
      head,
      propertyGroup('Ukuran (m)', ...dimensions),
      propertyGroup('Posisi (m)', ...position),
      propertyGroup('Rotasi', numericField('Z (°)', shape, 'yaw', 15, markEdited)),
    );
    properties.append(card);
  }

  function select(shape) {
    if (shape !== null && !buttons.has(shape)) return;
    if (shape === selected) return;
    selected = shape;
    renderSelection();
    onSelect(selected);
  }

  function commitList(nextSelection) {
    selected = nextSelection;
    markEdited();
    renderList();
    renderSelection();
    onSelect(selected);
  }

  const bar = root.querySelector('#shapebar');
  for (const [type, { label }] of Object.entries(SHAPES)) {
    const button = document.createElement('button');
    button.type = 'button';
    button.textContent = '+ ' + label;
    button.onclick = () => {
      const shape = newShape(type, shapes.length);
      shapes.push(shape);
      commitList(shape);
    };
    bar.append(button);
  }

  root.querySelector('#build').onclick = () => { saveDraft(); onBuild(); };
  clear.onclick = () => {
    shapes.length = 0;
    commitList(null);
    bar.firstElementChild.focus();
  };

  renderList();
  renderSelection();
  return {
    get selected() { return selected; },
    select,
    setMessage,
    snapshot: () => ({ shapes: [...shapes], revision }),
    didApply(snapshot) {
      setMessage(snapshot.revision === revision
        ? 'Adegan diterapkan.'
        : 'Versi sebelumnya diterapkan. Tekan Terapkan adegan untuk memperbarui draf terbaru.');
    },
  };
}
