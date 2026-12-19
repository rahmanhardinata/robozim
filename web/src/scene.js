// Three.js rendering of the simulation state. Z-up, same frame as MuJoCo.
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/OrbitControls.js';
import { GEOM } from './simbot.js';

THREE.Object3D.DEFAULT_UP.set(0, 0, 1);

export class Scene {
  constructor(canvas) {
    this.renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
    this.renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0x141c21);
    this.camera = new THREE.PerspectiveCamera(50, 1, 0.01, 200);
    this.camera.position.set(2.2, -2.6, 1.6);
    this.controls = new OrbitControls(this.camera, canvas);
    this.controls.target.set(0, 0, 0.5);
    this.controls.maxPolarAngle = Math.PI / 2 - 0.02;   // never orbit below the floor (z-up)
    this.controls.update();

    this.scene.add(new THREE.HemisphereLight(0xffffff, 0x303844, 1.1));
    const sun = new THREE.DirectionalLight(0xffffff, 1.6);
    sun.position.set(3, -2, 5);
    this.scene.add(sun);

    this.meshes = [];
    this.group = new THREE.Group();
    this.scene.add(this.group);
    this.selection = null;
    this.selectionMaterial = new THREE.LineBasicMaterial({ color: 0x58e4cb });
    const grid = new THREE.GridHelper(12, 12, 0x71858f, 0x4e606a);
    grid.rotation.x = Math.PI / 2;
    grid.position.z = 0.004;
    grid.material.transparent = true;
    grid.material.opacity = 0.42;
    grid.material.depthWrite = false;
    this.scene.add(grid);

    this.resizeObserver = new ResizeObserver(() => this.resize());
    this.resizeObserver.observe(canvas);
    this.resize();
  }

  setView(position, target) {
    this.camera.position.set(...position);
    this.controls.target.set(...target);
    this.controls.update();
  }

  rayAt(clientX, clientY) {
    const r = this.renderer.domElement.getBoundingClientRect();
    const ndc = new THREE.Vector2(((clientX - r.left) / r.width) * 2 - 1, -((clientY - r.top) / r.height) * 2 + 1);
    const ray = new THREE.Raycaster();
    this.camera.updateMatrixWorld();
    ray.setFromCamera(ndc, this.camera);
    return ray;
  }

  /** Floor point (z = 0) under a screen position, or null if the ray misses the floor. */
  pickFloor(clientX, clientY) {
    const ray = this.rayAt(clientX, clientY);
    const hit = new THREE.Vector3();
    return ray.ray.intersectPlane(new THREE.Plane(new THREE.Vector3(0, 0, 1), 0), hit) ? { x: hit.x, y: hit.y } : null;
  }

  pickGeom(clientX, clientY) {
    this.group.updateMatrixWorld(true);
    const [hit] = this.rayAt(clientX, clientY).intersectObjects(this.group.children, false);
    return hit?.object.userData.geomId ?? null;
  }

  selectGeom(id) {
    const mesh = this.meshes[id];
    if (this.selection?.parent === mesh) return;
    if (this.selection) {
      this.selection.removeFromParent();
      this.selection.geometry.dispose();
      this.selection = null;
    }
    if (!mesh) return;
    mesh.geometry.computeBoundingBox();
    const box = mesh.geometry.boundingBox;
    const size = box.getSize(new THREE.Vector3()).multiplyScalar(1.045);
    const bounds = new THREE.BoxGeometry(size.x, size.y, size.z);
    this.selection = new THREE.LineSegments(new THREE.EdgesGeometry(bounds), this.selectionMaterial);
    bounds.dispose();
    box.getCenter(this.selection.position);
    mesh.add(this.selection);
  }

  /** Ring on the floor marking the autopilot's current target. `target` = {x, y, kind} or null to hide. */
  setGoal(target) {
    if (!this.goal) {
      const mat = new THREE.MeshBasicMaterial({ color: 0x4cc2ff, transparent: true, opacity: 0.9, side: THREE.DoubleSide });
      this.goal = new THREE.Group();
      this.goal.add(new THREE.Mesh(new THREE.RingGeometry(0.17, 0.22, 40), mat));    // 0.22 = arrival tolerance
      this.goal.add(new THREE.Mesh(new THREE.CylinderGeometry(0.012, 0.012, 0.5, 8).rotateX(Math.PI / 2).translate(0, 0, 0.25), mat));
      this.goal.position.z = 0.012;
      this.scene.add(this.goal);
    }
    this.goal.visible = !!target;
    if (!target) return;
    this.goal.position.x = target.x;
    this.goal.position.y = target.y;
    const c = { click: 0xffc83d, exit: 0x3ddc84, patrol: 0x4cc2ff }[target.kind] ?? 0x4cc2ff;   // amber = clicked, green = maze exit, cyan = patrol
    for (const m of this.goal.children) m.material.color.setHex(c);
  }

  /** One ray (line + hit dot) per range sensor. Replaces any previous set. */
  buildBeams(n) {
    for (const b of this.beams ?? []) {
      b.line.geometry.dispose(); b.line.material.dispose();
      b.dot.geometry.dispose(); b.dot.material.dispose();
      this.scene.remove(b.line, b.dot);
    }
    this.beams = [];
    for (let i = 0; i < n; i++) {
      const g = new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(), new THREE.Vector3()]);
      const line = new THREE.Line(g, new THREE.LineBasicMaterial({ color: 0x44ff88 }));
      line.frustumCulled = false;
      const dot = new THREE.Mesh(new THREE.SphereGeometry(0.04, 12, 8), new THREE.MeshBasicMaterial({ color: 0x44ff88 }));
      this.scene.add(line, dot);
      this.beams.push({ line, dot });
    }
  }

  /** beams: [{origin:[x,y,z], dir:[x,y,z], dist, max}] -- green far, red near, dim when nothing is hit. */
  updateBeams(beams) {
    const col = new THREE.Color();
    beams.forEach((b, i) => {
      const { line, dot } = this.beams[i];
      const o = b.origin, d = b.dir, L = b.dist;
      const pos = line.geometry.attributes.position;
      pos.setXYZ(0, o[0], o[1], o[2]);
      pos.setXYZ(1, o[0] + d[0] * L, o[1] + d[1] * L, o[2] + d[2] * L);
      pos.needsUpdate = true;
      const hit = L < b.max - 1e-3;
      col.setHSL(0.33 * Math.min(L / b.max, 1), 0.9, hit ? 0.55 : 0.3);   // 0 = red (near) .. 0.33 = green (far)
      line.material.color.copy(col);
      dot.material.color.copy(col);
      dot.visible = hit;
      dot.position.set(o[0] + d[0] * L, o[1] + d[1] * L, o[2] + d[2] * L);
    });
  }

  resize() {
    const c = this.renderer.domElement;
    const w = c.clientWidth, h = c.clientHeight;
    if (!w || !h) return;
    this.renderer.setSize(w, h, false);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
  }

  /** (Re)build one mesh per MuJoCo geom. Returns the geom types that cannot be drawn yet. */
  build(sim) {
    this.selectGeom(null);
    for (const m of this.meshes) if (m) { m.geometry.dispose(); m.material.dispose(); }
    this.group.clear();
    this.meshes = [];
    const unsupported = new Set();
    const type = sim.geomType(), size = sim.geomSize(), rgba = sim.geomRgba(), dataid = sim.geomDataId();

    for (let i = 0; i < sim.ngeom; i++) {
      const s = [size[3 * i], size[3 * i + 1], size[3 * i + 2]];
      let geo = null;
      switch (type[i]) {
        case GEOM.PLANE: {
          const hx = s[0] > 0 ? s[0] : 50, hy = s[1] > 0 ? s[1] : 50;
          geo = new THREE.PlaneGeometry(2 * hx, 2 * hy);
          break;
        }
        case GEOM.SPHERE: geo = new THREE.SphereGeometry(s[0], 32, 20); break;
        case GEOM.ELLIPSOID:
          geo = new THREE.SphereGeometry(1, 32, 20).scale(s[0], s[1], s[2]); break;
        case GEOM.CAPSULE:   // MuJoCo: axis = local z, size = [radius, half-length]
          geo = new THREE.CapsuleGeometry(s[0], 2 * s[1], 8, 24).rotateX(Math.PI / 2); break;
        case GEOM.CYLINDER:  // size = [radius, half-length], axis = local z
          geo = new THREE.CylinderGeometry(s[0], s[0], 2 * s[1], 32).rotateX(Math.PI / 2); break;
        case GEOM.BOX: geo = new THREE.BoxGeometry(2 * s[0], 2 * s[1], 2 * s[2]); break;
        case GEOM.MESH: {                    // e.g. the triangular prism of the project builder
          const m = sim.meshGeometry(dataid[i]);
          if (!m) { unsupported.add(type[i]); break; }
          geo = new THREE.BufferGeometry();
          geo.setAttribute('position', new THREE.BufferAttribute(m.positions, 3));
          geo.setIndex(new THREE.BufferAttribute(m.indices, 1));
          geo = geo.toNonIndexed();          // flat shading: every face keeps its own normal
          geo.computeVertexNormals();
          break;
        }
        default: unsupported.add(type[i]);
      }
      if (!geo) { this.meshes.push(null); continue; }
      const a = rgba[4 * i + 3];
      const floor = type[i] === GEOM.PLANE;
      const color = new THREE.Color(rgba[4 * i], rgba[4 * i + 1], rgba[4 * i + 2]);
      if (floor) color.multiplyScalar(0.48);
      const mat = new THREE.MeshStandardMaterial({
        color,
        roughness: 0.6, metalness: 0.05,
        side: floor ? THREE.DoubleSide : THREE.FrontSide,
        transparent: a < 1, opacity: a,
      });
      const mesh = new THREE.Mesh(geo, mat);
      mesh.userData.geomId = i;
      mesh.matrixAutoUpdate = false;
      this.group.add(mesh);
      this.meshes.push(mesh);
    }
    this.sync(sim);
    return [...unsupported];
  }

  /** Copy geom poses from the simulation into the meshes. */
  sync(sim) {
    const p = sim.geomXpos(), R = sim.geomXmat();
    for (let i = 0; i < this.meshes.length; i++) {
      const m = this.meshes[i];
      if (!m) continue;
      const r = 9 * i, t = 3 * i;
      m.matrix.set(
        R[r], R[r + 1], R[r + 2], p[t],
        R[r + 3], R[r + 4], R[r + 5], p[t + 1],
        R[r + 6], R[r + 7], R[r + 8], p[t + 2],
        0, 0, 0, 1);
      m.matrixWorldNeedsUpdate = true;
    }
  }

  render() {
    this.controls.update();
    this.renderer.render(this.scene, this.camera);
  }
}
