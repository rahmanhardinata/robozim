// "New project": a list of simple shapes -> MuJoCo model text (MJCF). No physics here: the text is sent to the
// local dev server (tools/serve.py), which compiles it with the native `mjcompile`; the browser then loads the
// result exactly like any other model. (MuJoCo's compiler cannot run in WebAssembly, see docs/DECISIONS.md.)

/** What can be added. `dims` are [label, default] in metres; `height` says which dim is the vertical size. */
export const SHAPES = {
  box:      { label: 'Kotak',    dims: [['Lebar', 0.20], ['Dalam', 0.20], ['Tinggi', 0.20]], height: (d) => d[2] },
  cylinder: { label: 'Silinder', dims: [['Diameter', 0.20], ['Tinggi', 0.30]],                height: (d) => d[1] },
  sphere:   { label: 'Bola',     dims: [['Diameter', 0.20]],                                  height: (d) => d[0] },
  prism:    { label: 'Prisma',   dims: [['Alas', 0.30], ['Dalam', 0.20], ['Tinggi', 0.20]],   height: (d) => d[2] },
};

const PALETTE = ['#e0573f', '#4c9be8', '#5cc46b', '#f0b840', '#a875e0', '#e87fb0'];
export const MIN_SHAPE_SIZE = 0.01;

// Names identify shapes within one compiled snapshot, even if the draft changes during compilation.
export const shapeGeomName = (index) => `shape_${index}`;

/** A new shape, standing on the floor at a free-ish spot (a little above it, so it visibly drops). */
export function newShape(type, index = 0) {
  const dims = SHAPES[type].dims.map((d) => d[1]);
  const spot = [[0, 0], [0.45, 0.1], [-0.45, -0.1], [0.1, 0.5], [-0.1, -0.5], [0.6, -0.5]][index % 6];
  return {
    type, dims,
    x: spot[0], y: spot[1], z: +(SHAPES[type].height(dims) / 2 + 0.05).toFixed(3), yaw: 0,
    color: PALETTE[index % PALETTE.length],
    dynamic: true,                      // false = fixed in the world (a wall, a ramp, a table)
  };
}

const f = (v) => (+v).toFixed(4);

function rgba(hex) {
  const n = parseInt(hex.slice(1), 16);
  return `${f(((n >> 16) & 255) / 255)} ${f(((n >> 8) & 255) / 255)} ${f((n & 255) / 255)} 1`;
}

/** The vertices of a right-angled triangular prism, centred on its bounding box. */
export function prismVertices(a, b, h) {
  const x = a / 2, y = b / 2, z = h / 2;
  return [-x, -y, -z, x, -y, -z, -x, y, -z, -x, -y, z, x, -y, z, -x, y, z];
}

/** MJCF text for a list of shapes standing on a floor. */
export function toMjcf(shapes) {
  const assets = [];
  const bodies = [];
  shapes.forEach((s, i) => {
    const d = s.dims.map((v) => Math.max(MIN_SHAPE_SIZE, +v || MIN_SHAPE_SIZE));
    let geom;
    switch (s.type) {
      case 'box': geom = `type="box" size="${f(d[0] / 2)} ${f(d[1] / 2)} ${f(d[2] / 2)}"`; break;
      case 'cylinder': geom = `type="cylinder" size="${f(d[0] / 2)} ${f(d[1] / 2)}"`; break;
      case 'sphere': geom = `type="sphere" size="${f(d[0] / 2)}"`; break;
      case 'prism':
        assets.push(`    <mesh name="m${i}" vertex="${prismVertices(d[0], d[1], d[2]).map(f).join(' ')}"/>`);
        geom = `type="mesh" mesh="m${i}"`;
        break;
      default: throw new Error(`unknown shape type "${s.type}"`);
    }
    bodies.push(`    <body name="s${i}_${s.type}" pos="${f(s.x)} ${f(s.y)} ${f(s.z)}" euler="0 0 ${f(s.yaw)}">
${s.dynamic ? '      <freejoint/>\n' : ''}      <geom name="${shapeGeomName(i)}" ${geom} rgba="${rgba(s.color)}" friction="1 0.01 0.001"/>
    </body>`);
  });
  return `<mujoco model="project">
  <compiler angle="degree"/>
  <option timestep="0.002" gravity="0 0 -9.81" integrator="implicitfast" cone="elliptic" impratio="10"/>
${assets.length ? `  <asset>\n${assets.join('\n')}\n  </asset>\n` : ''}  <worldbody>
    <geom name="floor" type="plane" size="6 6 0.1" rgba="0.2 0.23 0.29 1"/>
${bodies.join('\n')}
  </worldbody>
</mujoco>
`;
}

/** Ask the dev server to compile MJCF. Resolves to the MJB bytes; rejects with the compiler's message. */
export async function compile(mjcf) {
  let res;
  try {
    res = await fetch('./compile', { method: 'POST', body: mjcf });
  } catch {
    throw new Error('cannot reach the compile server: start the viewer with "python tools/serve.py" (not "python -m http.server")');
  }
  if (res.status === 404 || res.status === 501) {
    throw new Error('this server cannot compile models: start the viewer with "python tools/serve.py"');
  }
  if (!res.ok) {
    let msg = `HTTP ${res.status}`;
    try { msg = (await res.json()).error || msg; } catch { /* body was not JSON */ }
    throw new Error(msg);
  }
  return new Uint8Array(await res.arrayBuffer());
}
