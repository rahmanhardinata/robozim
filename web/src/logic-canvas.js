export const NODES = {
  sensor: { title: 'Sensor depan', kind: 'sensor', symbol: '≈', position: [48, 208], description: 'Membaca jarak halangan di depan robot.' },
  condition: { title: 'Jika jarak dekat', kind: 'condition', symbol: '◇', position: [304, 192], description: 'Jalur Ya dipilih ketika jarak lebih kecil dari ambang ini.' },
  forward: { title: 'Maju', kind: 'action', symbol: '↑', position: [576, 32], caption: 'Gerak lurus', description: 'Menggerakkan kedua roda ke depan.' },
  left: { title: 'Belok kiri', kind: 'action', symbol: '↶', position: [576, 160], caption: 'Putar kiri', description: 'Memutar robot ke kiri di tempat.' },
  right: { title: 'Belok kanan', kind: 'action', symbol: '↷', position: [576, 288], caption: 'Putar kanan', description: 'Memutar robot ke kanan di tempat.' },
  stop: { title: 'Berhenti', kind: 'action', symbol: '□', position: [576, 416], caption: 'Motor diam', description: 'Menghentikan kedua roda.' },
};

export const BRANCHES = { near: 'Ya', clear: 'Tidak' };
const WIDTH = 800;
const HEIGHT = 544;
const GRID = 16;
const MIN_ZOOM = 0.45;
const MAX_ZOOM = 1.6;
const clamp = (value, lo, hi) => Math.min(hi, Math.max(lo, value));

function trackPointer(element, { begin, move, finish }) {
  let drag = null;
  element.addEventListener('pointerdown', (event) => {
    if (!event.isPrimary || event.button !== 0) return;
    const data = begin(event);
    if (!data) return;
    drag = { id: event.pointerId, data };
    element.setPointerCapture(event.pointerId);
  });
  element.addEventListener('pointermove', (event) => {
    if (drag?.id === event.pointerId) move(event, drag.data);
  });
  function end(event, cancelled) {
    if (!drag || drag.id !== event.pointerId) return;
    const { data } = drag;
    drag = null;
    finish?.(event, data, cancelled);
  }
  element.addEventListener('pointerup', (event) => end(event, false));
  element.addEventListener('pointercancel', (event) => end(event, true));
  element.addEventListener('lostpointercapture', (event) => end(event, true));
}

function makePort(label, side, interactive = false) {
  const port = document.createElement(interactive ? 'button' : 'span');
  if (interactive) port.type = 'button';
  port.className = 'graph-port-row';
  port.dataset.side = side;
  const pin = document.createElement('i');
  pin.className = 'graph-pin';
  pin.setAttribute('aria-hidden', 'true');
  port.append(label, pin);
  return { port, pin };
}

export function mountLogicCanvas(root, library, { onSelect, onBranch, onLink, onCancel }) {
  const board = root.querySelector('#graph-board');
  const paper = root.querySelector('#graph-paper');
  const surface = root.querySelector('#graph-surface');
  const canvas = root.querySelector('#graph-wires');
  const nodeLayer = root.querySelector('#graph-nodes');
  const zoomIn = root.querySelector('#graph-zoom-in');
  const zoomOut = root.querySelector('#graph-zoom-out');
  const zoomOutput = root.querySelector('#graph-zoom');
  const minimap = root.querySelector('#graph-map canvas');
  const mapContext = minimap.getContext('2d');
  const tools = [...root.querySelectorAll('[data-graph-tool]')];
  const ctx = canvas.getContext('2d');
  const pixelRatio = Math.min(window.devicePixelRatio || 1, 2);
  canvas.width = WIDTH * pixelRatio;
  canvas.height = HEIGHT * pixelRatio;
  ctx.setTransform(pixelRatio, 0, 0, pixelRatio, 0, 0);
  surface.style.width = WIDTH + 'px';
  surface.style.height = HEIGHT + 'px';

  const nodes = {};
  const inputs = {};
  const outputs = {};
  let zoom = 1;
  let fitted = false;
  let queued = false;
  let wirePreview = null;
  let state = {};
  let tool = 'select';

  function localPoint(clientX, clientY, bounds) {
    return { x: (clientX - bounds.left) / zoom, y: (clientY - bounds.top) / zoom };
  }

  function portPoint(pin, bounds) {
    const rect = pin.getBoundingClientRect();
    return localPoint(rect.left + rect.width / 2, rect.top + rect.height / 2, bounds);
  }

  function wire(from, to, color, thickness, lane = 0, dashed = false) {
    ctx.beginPath();
    ctx.moveTo(from.x, from.y);
    if (to.x - from.x >= GRID * 3) {
      const x = Math.round(((from.x + to.x) / 2 + lane) / GRID) * GRID;
      ctx.lineTo(x, from.y);
      ctx.lineTo(x, to.y);
    } else {
      const direction = to.y < from.y ? -1 : 1;
      const y = clamp(to.y + direction * (GRID * 2 + Math.abs(lane)), GRID, HEIGHT - GRID);
      ctx.lineTo(from.x + GRID * 2, from.y);
      ctx.lineTo(from.x + GRID * 2, y);
      ctx.lineTo(to.x - GRID, y);
      ctx.lineTo(to.x - GRID, to.y);
    }
    ctx.lineTo(to.x, to.y);
    ctx.strokeStyle = color;
    ctx.lineWidth = thickness;
    ctx.lineJoin = 'round';
    ctx.setLineDash(dashed ? [5, 4] : []);
    ctx.stroke();
  }

  function drawMinimap(bounds) {
    const sx = minimap.width / WIDTH;
    const sy = minimap.height / HEIGHT;
    mapContext.setTransform(sx, 0, 0, sy, 0, 0);
    mapContext.clearRect(0, 0, WIDTH, HEIGHT);
    for (const node of Object.values(nodes)) {
      mapContext.fillStyle = node.element.hasAttribute('data-selected') ? '#58e4cb' : '#486c72';
      mapContext.fillRect(node.x, node.y, node.element.offsetWidth, node.element.offsetHeight);
    }
    const viewport = board.getBoundingClientRect();
    const start = localPoint(viewport.left, viewport.top, bounds);
    const end = localPoint(viewport.left + board.clientWidth, viewport.top + board.clientHeight, bounds);
    const left = clamp(start.x, 4, WIDTH - 4);
    const top = clamp(start.y, 4, HEIGHT - 4);
    mapContext.strokeStyle = '#a1c4c4';
    mapContext.lineWidth = 4;
    mapContext.strokeRect(left, top, clamp(end.x, left, WIDTH - 4) - left, clamp(end.y, top, HEIGHT - 4) - top);
  }

  function draw() {
    queued = false;
    if (root.hidden || !state.links) return;
    const bounds = surface.getBoundingClientRect();
    ctx.clearRect(0, 0, WIDTH, HEIGHT);
    wire(portPoint(outputs.distance.pin, bounds), portPoint(inputs.condition.pin, bounds),
      state.active ? '#58e4cb' : '#6ba299', state.active ? 3 : 2);
    for (const [branch, action] of Object.entries(state.links)) {
      const active = state.active === branch;
      wire(portPoint(outputs[branch].pin, bounds), portPoint(inputs[action].pin, bounds),
        active ? '#58e4cb' : branch === 'near' ? '#d7a665' : '#829ad2', active ? 3 : 2, branch === 'near' ? -GRID : GRID);
    }
    if (wirePreview) {
      const { branch, clientX, clientY } = wirePreview;
      wire(portPoint(outputs[branch].pin, bounds), localPoint(clientX, clientY, bounds), '#ffc776', 2, 0, true);
    }
    drawMinimap(bounds);
  }

  function requestDraw() {
    if (queued) return;
    queued = true;
    requestAnimationFrame(draw);
  }

  function place(node, x, y) {
    node.x = clamp(Math.round(x / GRID), 1, Math.floor((WIDTH - node.element.offsetWidth - GRID) / GRID)) * GRID;
    node.y = clamp(Math.round(y / GRID), 1, Math.floor((HEIGHT - node.element.offsetHeight - GRID) / GRID)) * GRID;
    node.element.style.left = node.x + 'px';
    node.element.style.top = node.y + 'px';
  }

  function installOutput(branch, output) {
    output.port.dataset.branch = branch;
    output.port.setAttribute('aria-label', 'Hubungkan keluaran ' + BRANCHES[branch]);
    output.port.onclick = (event) => { if (event.detail === 0 && tool !== 'pan') onBranch(branch); };
    trackPointer(output.port, {
      begin: (event) => tool === 'pan' ? null : { x: event.clientX, y: event.clientY, moved: false },
      move(event, start) {
        if (!start.moved && Math.hypot(event.clientX - start.x, event.clientY - start.y) < 4) return;
        start.moved = true;
        wirePreview = { branch, clientX: event.clientX, clientY: event.clientY };
        requestDraw();
      },
      finish(event, start, cancelled) {
        wirePreview = null;
        requestDraw();
        if (cancelled) return;
        const target = start.moved
          ? document.elementFromPoint(event.clientX, event.clientY)?.closest('[data-action]')
          : null;
        if (target) onLink(branch, target.dataset.action);
        else onBranch(branch);
      },
    });
  }

  for (const [id, definition] of Object.entries(NODES)) {
    const element = document.createElement('section');
    element.className = 'graph-node';
    element.dataset.node = id;
    element.dataset.kind = definition.kind;
    const header = document.createElement('button');
    header.type = 'button';
    header.className = 'graph-node-header';
    header.onclick = () => { if (tool !== 'pan') onSelect(id); };
    const icon = document.createElement('span');
    icon.className = 'graph-symbol';
    icon.setAttribute('aria-hidden', 'true');
    icon.textContent = definition.symbol;
    header.textContent = definition.title;
    const media = document.createElement('div');
    media.className = 'graph-node-face';
    const glyph = icon.cloneNode(true);
    const summary = document.createElement('span');
    summary.className = 'graph-node-media';
    media.append(glyph, summary);

    const ports = document.createElement('div');
    ports.className = 'graph-ports';
    const inList = document.createElement('div');
    const outList = document.createElement('div');
    inList.className = outList.className = 'graph-port-list';
    ports.append(inList, outList);
    if (id === 'sensor') {
      outputs.distance = makePort('Jarak', 'output');
      outList.append(outputs.distance.port);
    } else if (id === 'condition') {
      inputs[id] = makePort('Jarak', 'input');
      inList.append(inputs[id].port);
      for (const [branch, label] of Object.entries(BRANCHES)) {
        const port = makePort(label, 'output', true);
        outputs[branch] = port;
        installOutput(branch, port);
        outList.append(port.port);
      }
    } else {
      const input = makePort('Pemicu', 'input', true);
      input.port.dataset.action = id;
      input.port.setAttribute('aria-label', 'Input ' + definition.title);
      input.port.onclick = () => { if (tool !== 'pan') onLink(null, id); };
      inputs[id] = input;
      inList.append(input.port);
      summary.textContent = definition.caption;
    }
    element.append(header, media, ports);
    nodeLayer.append(element);

    const libraryItem = document.createElement('button');
    libraryItem.type = 'button';
    libraryItem.className = 'graph-library-item';
    libraryItem.dataset.kind = definition.kind;
    libraryItem.dataset.block = id;
    libraryItem.append(icon.cloneNode(true), definition.title);
    libraryItem.onclick = () => {
      onSelect(id);
      element.scrollIntoView({ block: 'nearest', inline: 'nearest' });
    };
    library.append(libraryItem);

    const [x, y] = definition.position;
    const node = { element, header, libraryItem, summary, x, y };
    nodes[id] = node;
    place(node, x, y);
    trackPointer(header, {
      begin(event) {
        if (tool !== 'select') return null;
        onSelect(id);
        return { left: node.x, top: node.y, x: event.clientX, y: event.clientY };
      },
      move(event, start) {
        place(node, start.left + (event.clientX - start.x) / zoom, start.top + (event.clientY - start.y) / zoom);
        requestDraw();
      },
    });
  }

  trackPointer(board, {
    begin(event) {
      if (event.target === board || (tool !== 'pan' && event.target.closest('.graph-node'))) return null;
      board.toggleAttribute('data-dragging', true);
      return { left: board.scrollLeft, top: board.scrollTop, x: event.clientX, y: event.clientY };
    },
    move(event, start) {
      board.scrollLeft = start.left - (event.clientX - start.x);
      board.scrollTop = start.top - (event.clientY - start.y);
    },
    finish() { board.removeAttribute('data-dragging'); },
  });
  board.addEventListener('scroll', requestDraw, { passive: true });

  function selectTool(next) {
    tool = next;
    board.dataset.tool = tool;
    for (const button of tools) button.setAttribute('aria-pressed', String(button.dataset.graphTool === tool));
    if (tool === 'pan') onCancel();
  }

  for (const button of tools) button.onclick = () => selectTool(button.dataset.graphTool);
  root.querySelector('#graph-map').onclick = (event) => {
    const rect = minimap.getBoundingClientRect();
    const surfaceRect = surface.getBoundingClientRect();
    const boardRect = board.getBoundingClientRect();
    const x = event.detail ? (event.clientX - rect.left) / rect.width : 0.5;
    const y = event.detail ? (event.clientY - rect.top) / rect.height : 0.5;
    board.scrollLeft += surfaceRect.left - boardRect.left + x * WIDTH * zoom - board.clientWidth / 2;
    board.scrollTop += surfaceRect.top - boardRect.top + y * HEIGHT * zoom - board.clientHeight / 2;
  };

  function setZoom(next) {
    const oldScale = zoom;
    zoom = clamp(next, MIN_ZOOM, MAX_ZOOM);
    const centerX = (board.scrollLeft + board.clientWidth / 2) * zoom / oldScale;
    const centerY = (board.scrollTop + board.clientHeight / 2) * zoom / oldScale;
    paper.style.width = WIDTH * zoom + 'px';
    paper.style.height = HEIGHT * zoom + 'px';
    surface.style.transform = 'scale(' + zoom + ')';
    board.scrollLeft = centerX - board.clientWidth / 2;
    board.scrollTop = centerY - board.clientHeight / 2;
    zoomOutput.textContent = Math.round(zoom * 100) + '%';
    zoomIn.disabled = zoom === MAX_ZOOM;
    zoomOut.disabled = zoom === MIN_ZOOM;
    requestDraw();
  }

  function fit() {
    setZoom(Math.min(1, board.clientWidth / WIDTH, board.clientHeight / HEIGHT));
    board.scrollLeft = 0;
    board.scrollTop = 0;
  }

  zoomIn.onclick = () => setZoom(zoom + 0.15);
  zoomOut.onclick = () => setZoom(zoom - 0.15);
  root.querySelector('#graph-fit').onclick = fit;
  root.addEventListener('keydown', (event) => { if (event.key === 'Escape') onCancel(); });
  new ResizeObserver(requestDraw).observe(board);
  setZoom(1);

  return {
    show() {
      if (!fitted) { fit(); fitted = true; }
      requestDraw();
    },
    render(next) {
      if (next.selected !== state.selected) {
        for (const [id, node] of Object.entries(nodes)) {
          const selected = id === next.selected;
          node.element.toggleAttribute('data-selected', selected);
          node.header.setAttribute('aria-pressed', String(selected));
          node.libraryItem.setAttribute('aria-pressed', String(selected));
        }
        requestDraw();
      }
      if (next.pending !== state.pending) {
        board.toggleAttribute('data-connecting', next.pending !== null);
        for (const branch of Object.keys(BRANCHES)) outputs[branch].port.setAttribute('aria-pressed', String(next.pending === branch));
      }
      if (next.links !== state.links || next.active !== state.active) {
        const activeAction = next.active ? next.links[next.active] : null;
        for (const [id, node] of Object.entries(nodes)) {
          node.element.toggleAttribute('data-active', Boolean(next.active) && (id === 'sensor' || id === 'condition' || id === activeAction));
        }
        for (const branch of Object.keys(BRANCHES)) outputs[branch].port.toggleAttribute('data-active', branch === next.active);
        requestDraw();
      }
      if (nodes.condition.summary.textContent !== next.threshold) nodes.condition.summary.textContent = next.threshold;
      if (nodes.sensor.summary.textContent !== next.distance) nodes.sensor.summary.textContent = next.distance;
      state = next;
    },
  };
}
