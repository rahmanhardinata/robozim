import { LOGIC_ACTIONS } from './simbot.js';
import { BRANCHES, NODES, mountLogicCanvas } from './logic-canvas.js';
import { mountDistanceTrace } from './logic-trace.js';

const centimeters = new Intl.NumberFormat('id-ID', { maximumFractionDigits: 1 });

function write(element, value) {
  if (element.textContent !== value) element.textContent = value;
}

export function mountLogic(panel, workspace, library, { onRun }) {
  const form = panel.querySelector('#logic-form');
  const threshold = panel.querySelector('#logic-threshold');
  const status = panel.querySelector('#logic-status');
  const name = panel.querySelector('#logic-node-name');
  const description = panel.querySelector('#logic-node-description');
  const condition = panel.querySelector('#logic-condition-properties');
  const nearRoute = panel.querySelector('#logic-route-near');
  const clearRoute = panel.querySelector('#logic-route-clear');
  const instructions = workspace.querySelector('#graph-connect-status');
  const cancel = workspace.querySelector('#graph-cancel-wire');
  const telemetry = workspace.querySelector('.graph-telemetry');
  const distance = workspace.querySelector('#logic-distance');
  const liveBranch = workspace.querySelector('#logic-active-branch');
  const liveAction = workspace.querySelector('#logic-active-action');
  const trace = mountDistanceTrace(workspace.querySelector('#logic-trace'), workspace.querySelector('#trace-scale'));
  const search = library.querySelector('#logic-search');
  const noResults = library.querySelector('#logic-search-empty');
  const libraryItems = library.querySelector('#logic-library-items');

  let links = { near: 'left', clear: 'forward' };
  let runningLinks = links;
  let selected = 'condition';
  let pending = null;
  let dirty = false;
  let rejected = false;
  let running = false;
  let reading = null;

  const graph = mountLogicCanvas(workspace, libraryItems, {
    onSelect: selectNode,
    onBranch(branch) {
      selected = 'condition';
      pending = pending === branch ? null : branch;
      render();
    },
    onLink(branch, action) {
      const output = branch ?? pending;
      if (output && links[output] !== action) {
        links = { ...links, [output]: action };
        dirty = true;
        rejected = false;
      }
      selected = action;
      pending = null;
      render();
    },
    onCancel: cancelConnection,
  });

  search.oninput = () => {
    const query = search.value.trim().toLowerCase();
    let matches = 0;
    for (const button of libraryItems.children) {
      button.hidden = !NODES[button.dataset.block].title.toLowerCase().includes(query);
      if (!button.hidden) matches++;
    }
    noResults.hidden = matches > 0;
  };

  function selectNode(id) {
    selected = id;
    render();
  }

  function cancelConnection() {
    pending = null;
    render();
  }

  function render() {
    const active = running ? reading?.branch : null;
    const measured = reading ? centimeters.format(reading.distance * 100) + ' cm' : '—';
    const limit = threshold.validity.valid ? '< ' + threshold.value + ' cm' : 'Ambang belum valid';
    graph.render({ selected, pending, links, active: dirty ? null : active, distance: measured, threshold: limit });
    write(name, NODES[selected].title);
    write(description, NODES[selected].description);
    condition.hidden = selected !== 'condition';
    write(nearRoute, NODES[links.near].title);
    write(clearRoute, NODES[links.clear].title);
    write(instructions, pending
      ? 'Pilih input aksi untuk cabang ' + BRANCHES[pending] + '.'
      : 'Geser blok untuk menata graf. Hubungkan pin Ya atau Tidak ke input aksi.');
    cancel.hidden = pending === null;
    telemetry.toggleAttribute('data-running', Boolean(active));
    write(distance, measured);
    write(liveBranch, active ? BRANCHES[active] : '—');
    write(liveAction, active ? NODES[runningLinks[active]].title : '—');

    let message = 'Siap dijalankan.';
    if (rejected) message = 'Graf gagal dijalankan pada model aktif.';
    else if (running) message = dirty ? 'Versi sebelumnya aktif. Jalankan lagi untuk menerapkan perubahan.' : 'Logika mengendalikan robot.';
    else if (dirty) message = 'Jalankan logika untuk menerapkan perubahan.';
    status.toggleAttribute('data-error', rejected);
    write(status, message);
  }

  cancel.onclick = cancelConnection;
  threshold.oninput = () => {
    dirty = true;
    rejected = false;
    render();
  };
  form.onsubmit = (event) => {
    event.preventDefault();
    if (!threshold.checkValidity()) {
      selectNode('condition');
      threshold.reportValidity();
      return;
    }
    const meters = threshold.valueAsNumber / 100;
    const applied = onRun(meters, LOGIC_ACTIONS[links.near], LOGIC_ACTIONS[links.clear]);
    rejected = !applied;
    if (applied) {
      running = true;
      runningLinks = links;
      dirty = false;
      reading = null;
      pending = null;
      trace.start(meters);
    }
    render();
  };

  render();
  return {
    show: graph.show,
    update(isRunning, sample, time) {
      running = isRunning;
      reading = sample;
      trace.update(time, sample);
      render();
    },
  };
}
