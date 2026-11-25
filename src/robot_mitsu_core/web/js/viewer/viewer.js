// viewer/viewer.js - OWNER: UI implementer A.
// The 3D view (docs/WEB.md section 3.4): live robot from the actual joints
// (interpolated between the 20 Hz state frames), ghost at the goal, preview
// of a point / step, planned tip path, actual tip trail, taught points with
// labels, limit colouring per link, World / Tool axes, orbit / pan / zoom by
// mouse and touch, view presets.
//
//   createViewer(container, { hello, quality, topInset }) -> ViewerHandle
//     quality   { maxFps, antialias, pixelRatio } - device settings (shell/device.js viewerQuality());
//               antialiasing belongs to the WebGL context: to change it the shell creates the view anew
//     topInset  () => px: the height at the top of the view that the shell's buttons cover - the camera
//               presets fit the robot into the area BELOW it and no point label is placed in it
//
// ViewerHandle (FROZEN names, docs/WEB.md 3.4):
//   setLive(bool) setJoints(deg[6]) setGhost(deg[6]|null) setPreview(deg[6]|null)
//   setPlannedPath(jointsDeg[][]) clearPath() setTrailEnabled(bool) clearTrail()
//   setPoints([{name, pos_mm, kind}]) highlightPoint(name|null) setLimitZones(zone[6])
//   setAxes({world, tool}) fk(deg[6]) -> {pos_mm, rpy_deg}|null  resize() dispose()
// Additive (used by the shell): setModel(hello.robot), setView('iso'|'front'|'side'|'top'),
//   setQuality({ maxFps, pixelRatio }), refreshTheme(), stats().
//
// Design:
//   * The MODEL (the URDF's kinematic chain) and the PICTURE are separate. The
//     chain is all fk() needs, so fk() works without WebGL and before a single
//     mesh has arrived. Without WebGL the view shows a note; without the model
//     (a plain static server) it shows the grid, the axes and a note. Every
//     method keeps working in both cases.
//   * RENDER ON DEMAND: a frame is drawn only when something changed (a new
//     joint value, the camera, the size, a mesh that arrived). An idle robot
//     costs no CPU and no GPU. While the robot moves the view animates at no
//     more than the frame cap (quality.maxFps: 15 on the panel preset, else 30)
//     and stops again when the last interpolation ended.
//     A hidden page draws nothing (no animation frames are delivered).
//   * The URDF is Z-up, metres; the camera uses Z as up. Joint values go into
//     the model as they are (the API's model frame), limits ignored - the view
//     shows what the PLC reports, not what the URDF allows.
import * as THREE from '../../vendor/three/three.module.js';
import { OrbitControls } from '../../vendor/three/addons/OrbitControls.js';
import { STLLoader } from '../../vendor/three/addons/STLLoader.js';
import URDFLoader from '../../vendor/urdf-loader/URDFLoader.js';
import { t } from '../strings.js';
import { buildChain, fkMatrix, fkPose } from './kinematics.js';

export const vendor = { THREE, OrbitControls, STLLoader, URDFLoader };

const DEG = Math.PI / 180;
const DEFAULT_FPS = 30;                // frame cap while animating (quality.maxFps); an idle view draws nothing
const MIN_FPS = 5;
const MAX_FPS = 60;
const SNAP_DEG = 25;                   // a jump larger than this is shown at once (reconnect), not swept
const TRAIL_MIN_M = 0.002;             // a new trail point every 2 mm of tip travel
const TRAIL_MAX = 6000;                // points kept (the oldest are dropped)
const DEFAULT_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6'];
const DEFAULT_TIP = 'link6';
const VIEW_DIRS = { iso: [1, -1, 0.65], front: [1, 0, 0.12], side: [0, -1, 0.12], top: [-0.0015, 0, 1] };

const cssColor = (name, fallback) => {
  const v = getComputedStyle(document.documentElement).getPropertyValue(name).trim();
  try { return new THREE.Color(v || fallback); } catch (e) { return new THREE.Color(fallback); }
};
const same6 = (a, b, eps) => { for (let i = 0; i < 6; i += 1) if (Math.abs(a[i] - b[i]) > eps) return false; return true; };
const clean6 = (deg) => (Array.isArray(deg) && deg.length >= 6 ? deg.slice(0, 6).map((v) => (Number.isFinite(v) ? v : 0)) : null);

function webglContext(canvas, antialias) {
  const attrs = { antialias, alpha: false, depth: true, stencil: false, powerPreference: 'low-power' };
  try { return canvas.getContext('webgl2', attrs) || canvas.getContext('webgl', attrs) || null; } catch (e) { return null; }
}

function makeAxes(length, radius) {
  const g = new THREE.Group();
  const geo = new THREE.CylinderGeometry(radius, radius, length, 8);
  geo.translate(0, length / 2, 0);                       // from the origin along +Y
  const mk = (color, rx, rz) => {
    const m = new THREE.Mesh(geo, new THREE.MeshBasicMaterial({ color }));
    m.rotation.set(rx, 0, rz);
    g.add(m);
  };
  mk(0xe5484d, 0, -Math.PI / 2);                         // X red
  mk(0x2fb35a, 0, 0);                                    // Y green
  mk(0x3d8bfd, Math.PI / 2, 0);                          // Z blue
  return g;
}

function makeGrid(size, minor, major) {
  const g = new THREE.Group();
  const lines = (step, skip) => {
    const pts = [];
    const n = Math.round(size / step);
    for (let i = -n; i <= n; i += 1) {
      if (skip && i % skip === 0) continue;
      const v = i * step;
      pts.push(-size, v, 0, size, v, 0, v, -size, 0, v, size, 0);
    }
    const geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.Float32BufferAttribute(pts, 3));
    return geo;
  };
  g.add(new THREE.LineSegments(lines(0.1, 5), new THREE.LineBasicMaterial({ color: minor })));
  g.add(new THREE.LineSegments(lines(0.5, 0), new THREE.LineBasicMaterial({ color: major })));
  return g;
}

/** createViewer(container, { hello, quality, topInset }) -> ViewerHandle (all methods safe to call any time). */
export function createViewer(container, opts = {}) {
  let disposed = false;
  const q = opts.quality || {};
  const fpsOf = (v) => (Number.isFinite(v) ? Math.max(MIN_FPS, Math.min(MAX_FPS, v)) : DEFAULT_FPS);
  const ratioOf = (v) => (Number.isFinite(v) && v > 0 ? Math.min(v, 2) : Math.min(window.devicePixelRatio || 1, 2));
  const antialias = q.antialias !== false;
  const st = {
    maxFps: fpsOf(q.maxFps), pixelRatio: ratioOf(q.pixelRatio), inset: 0,
    frames: 0, model: 'none', meshes: 0, meshErrors: 0,
    live: true, haveJoints: false,
    from: [0, 0, 0, 0, 0, 0], to: [0, 0, 0, 0, 0, 0], cur: [0, 0, 0, 0, 0, 0], t0: 0, dur: 50, lastArrival: 0, moving: false,
    ghost: null, preview: null, zones: [0, 0, 0, 0, 0, 0],
    path: null, trailOn: true, trailCount: 0, points: [], highlight: null, axes: { world: true, tool: true },
    w: 0, h: 0, needs: false, raf: 0, lastRender: 0,
  };
  let chain = null;                      // the kinematic chain (kinematics.js) once the URDF is parsed
  let modelUrl = '';
  let jointNames = DEFAULT_JOINTS;
  let tipLink = DEFAULT_TIP;

  // ---- DOM ------------------------------------------------------------------
  const canvas = document.createElement('canvas');
  canvas.className = 'viewer__canvas';
  const labels = document.createElement('div');
  labels.className = 'viewer__labels';
  const note = document.createElement('div');
  note.className = 'viewer__note';
  container.appendChild(canvas);
  container.appendChild(labels);
  container.appendChild(note);

  // ---- renderer (may be absent: no WebGL) -------------------------------------
  let renderer = null;
  const gl = webglContext(canvas, antialias);
  if (gl) {
    try {
      renderer = new THREE.WebGLRenderer({ canvas, context: gl, antialias });
      renderer.setPixelRatio(st.pixelRatio);
    } catch (e) {
      renderer = null;
    }
  }
  if (!renderer) canvas.style.display = 'none';

  const colors = {};
  const readColors = () => {
    colors.bg = cssColor('--c-viewer-bg', '#101317');
    colors.grid = cssColor('--c-viewer-grid', '#2c343d');
    colors.gridMajor = cssColor('--c-viewer-grid-major', '#46515e');
    colors.robot = cssColor('--c-robot', '#e6b422');
    colors.stale = cssColor('--c-robot-stale', '#6b7480');
    colors.ghost = cssColor('--c-ghost', '#35c2ff');
    colors.preview = cssColor('--c-preview', '#ff6ad5');
    colors.path = cssColor('--c-path', '#ffffff');
    colors.trail = cssColor('--c-trail', '#ffd166');
    colors.point = cssColor('--c-point', '#9be564');
    colors.die = cssColor('--c-point-die', '#ff9f43');
    colors.zone1 = cssColor('--c-zone-1', '#f0a020');
    colors.zone2 = cssColor('--c-zone-2', '#e5484d');
    colors.accent = cssColor('--c-accent', '#3d8bfd');
  };
  readColors();

  // ---- scene ----------------------------------------------------------------
  const scene = new THREE.Scene();
  const camera = new THREE.PerspectiveCamera(38, 1, 0.05, 60);
  camera.up.set(0, 0, 1);
  scene.add(camera);
  scene.add(new THREE.HemisphereLight(0xffffff, 0x556070, 2.0));
  const headlight = new THREE.DirectionalLight(0xffffff, 2.2);
  headlight.position.set(0.4, 0.6, 1);
  camera.add(headlight);                                   // lit from where the operator looks
  let grid = makeGrid(2, colors.grid, colors.gridMajor);
  scene.add(grid);
  const worldAxes = makeAxes(0.35, 0.006);
  scene.add(worldAxes);
  const toolAxes = makeAxes(0.16, 0.004);
  toolAxes.matrixAutoUpdate = false;
  toolAxes.visible = false;
  scene.add(toolAxes);

  // planned path: a DASHED line + waypoint dots, in a colour of its own (the Z axes are blue, the goal cyan)
  const pathGeo = new THREE.BufferGeometry();
  const pathLine = new THREE.Line(pathGeo, new THREE.LineDashedMaterial({ color: colors.path, dashSize: 0.024, gapSize: 0.012 }));
  const pathDots = new THREE.Points(pathGeo, new THREE.PointsMaterial({ color: colors.path, size: 3, sizeAttenuation: false }));
  pathLine.visible = pathDots.visible = false;
  pathLine.frustumCulled = pathDots.frustumCulled = false;
  scene.add(pathLine, pathDots);
  // actual tip trail
  const trailPos = new Float32Array(TRAIL_MAX * 3);
  const trailGeo = new THREE.BufferGeometry();
  trailGeo.setAttribute('position', new THREE.BufferAttribute(trailPos, 3));
  trailGeo.setDrawRange(0, 0);
  const trailLine = new THREE.Line(trailGeo, new THREE.LineBasicMaterial({ color: colors.trail }));
  trailLine.frustumCulled = false;
  scene.add(trailLine);
  // taught points
  const pointGroup = new THREE.Group();
  scene.add(pointGroup);
  const pointGeo = new THREE.SphereGeometry(0.012, 12, 8);
  const dieGeo = new THREE.OctahedronGeometry(0.02);
  const pointMat = new THREE.MeshBasicMaterial({ color: colors.point });
  const dieMat = new THREE.MeshBasicMaterial({ color: colors.die });
  const hiMat = new THREE.MeshBasicMaterial({ color: colors.accent });

  let controls = null;
  const target = new THREE.Vector3(0.3, 0, 0.85);
  camera.position.set(3.0, -3.0, 2.4);
  camera.lookAt(target);

  // ---- render on demand -------------------------------------------------------
  const shown = () => !!renderer && st.w > 0 && st.h > 0 && !document.hidden;
  const invalidate = () => {
    st.needs = true;
    if (!st.raf && !disposed && shown()) st.raf = requestAnimationFrame(frame);
  };

  if (renderer) {
    controls = new OrbitControls(camera, canvas);
    controls.enableDamping = false;
    controls.target.copy(target);
    controls.minDistance = 0.25;
    controls.maxDistance = 14;
    controls.zoomSpeed = 0.9;
    controls.update();
    controls.addEventListener('change', invalidate);
    renderer.setClearColor(colors.bg, 1);
  }

  // ---- the three robots ---------------------------------------------------------
  // geometry is loaded once per mesh file and shared by live / ghost / preview
  const geometries = new Map();          // url -> Promise<BufferGeometry>
  const stl = new STLLoader();
  const geometryOf = (url) => {
    if (!geometries.has(url)) {
      geometries.set(url, new Promise((resolve, reject) => {
        stl.load(url, (geo) => { geo.computeVertexNormals(); resolve(geo); }, undefined, reject);
      }));
    }
    return geometries.get(url);
  };
  const robots = { live: null, ghost: null, preview: null };   // { root, linkOf: [link name per joint], mats: Map }
  const ghostMat = new THREE.MeshPhongMaterial({ color: colors.ghost, transparent: true, opacity: 0.35, depthWrite: false, shininess: 10 });
  const previewMat = new THREE.MeshPhongMaterial({ color: colors.preview, transparent: true, opacity: 0.4, depthWrite: false, shininess: 10 });
  const liveMats = new Map();            // link name -> material (limit colouring is per link)
  const liveMat = (linkName) => {
    if (!liveMats.has(linkName)) liveMats.set(linkName, new THREE.MeshPhongMaterial({ color: colors.robot, shininess: 25 }));
    return liveMats.get(linkName);
  };

  function paint(view, kind) {
    view.root.traverse((o) => {
      if (!o.isMesh) return;
      let link = o.parent;
      while (link && !link.isURDFLink) link = link.parent;
      o.material = kind === 'live' ? liveMat(link ? link.urdfName || link.name : '') : kind === 'ghost' ? ghostMat : previewMat;
      if (kind !== 'live') o.renderOrder = 2;
    });
  }

  function paintLive() {
    const zoneOfLink = new Map();
    const view = robots.live;
    if (view) view.linkOf.forEach((name, i) => { if (name) zoneOfLink.set(name, st.zones[i] || 0); });
    for (const [name, mat] of liveMats) {
      const z = zoneOfLink.get(name) || 0;
      mat.color.copy(!st.live ? colors.stale : z >= 2 ? colors.zone2 : z === 1 ? colors.zone1 : colors.robot);
      mat.transparent = !st.live;
      mat.opacity = st.live ? 1 : 0.55;
      mat.needsUpdate = true;
    }
  }

  function buildView(text, packages, kind) {
    const loader = new URDFLoader();
    loader.packages = packages || {};
    loader.parseCollision = false;
    loader.loadMeshCb = (path, _manager, done) => {
      geometryOf(path).then((geo) => {
        if (disposed) return;
        done(new THREE.Mesh(geo, kind === 'live' ? liveMat('') : kind === 'ghost' ? ghostMat : previewMat));
        if (robots[kind]) paint(robots[kind], kind);
        if (kind === 'live') { st.meshes += 1; paintLive(); showNote(); }
        invalidate();
      }).catch((e) => {
        if (kind === 'live') { st.meshErrors += 1; console.warn(`viewer: mesh ${path} could not be loaded`, e); showNote(); }
        done(null, null);
      });
    };
    const root = loader.parse(text);
    for (const name of Object.keys(root.joints)) root.joints[name].ignoreLimits = true;
    const linkOf = jointNames.map((jn) => {
      const j = root.joints[jn];
      const child = j && j.children.find((c) => c.isURDFLink);
      return child ? child.urdfName || child.name : '';
    });
    const view = { root, linkOf };
    root.visible = kind === 'live';
    scene.add(root);
    return view;
  }

  const pose = (view, deg) => {
    for (let i = 0; i < jointNames.length; i += 1) {
      const j = view.root.joints[jointNames[i]];
      if (j) j.setJointValue(deg[i] * DEG);
    }
  };

  // ---- notes and the legend -------------------------------------------------------
  function showNote() {
    if (disposed) return;
    note.textContent = '';
    const msg = (text) => {
      const el = document.createElement('span');
      el.className = 'viewer__msg';
      el.textContent = text;
      note.appendChild(el);
    };
    const key = (color, text) => {
      const el = document.createElement('span');
      el.className = 'viewer__key';
      const sw = document.createElement('span');
      sw.className = 'viewer__swatch';
      sw.style.background = `#${color.getHexString()}`;
      el.appendChild(sw);
      el.appendChild(document.createTextNode(text));
      note.appendChild(el);
    };
    if (!renderer) msg(t('viewer.no_webgl'));
    else if (st.model === 'missing') msg(t('viewer.no_model'));
    else if (st.model === 'loading' || (st.model === 'ready' && st.meshes === 0 && st.meshErrors === 0)) msg(t('viewer.loading'));
    else if (st.model === 'ready' && st.meshes === 0) msg(t('viewer.no_model'));
    if (renderer && st.model === 'ready' && !st.live) msg(t('viewer.stale'));
    if (renderer) {
      if (st.ghost) key(colors.ghost, t('viewer.key_goal'));
      if (st.preview) key(colors.preview, t('viewer.key_preview'));
      if (pathLine.visible) key(colors.path, t('viewer.key_path'));
      if (st.trailOn && st.trailCount > 1) key(colors.trail, t('viewer.key_trail'));
    }
  }

  // ---- model ----------------------------------------------------------------------
  let loadSeq = 0;
  async function loadModel(robot) {
    const url = robot && robot.urdf_url;
    if (!url || disposed) return;
    const names = Array.isArray(robot.joint_names) && robot.joint_names.length === 6 ? robot.joint_names.slice() : DEFAULT_JOINTS;
    const tip = robot.tip_link || DEFAULT_TIP;
    if (url === modelUrl && (st.model === 'ready' || st.model === 'loading')) return;
    modelUrl = url;
    jointNames = names;
    tipLink = tip;
    const seq = ++loadSeq;
    st.model = 'loading';
    showNote();
    try {
      const res = await fetch(url, { credentials: 'same-origin' });
      if (!res.ok) throw new Error(`${url}: HTTP ${res.status}`);
      const text = await res.text();
      if (disposed || seq !== loadSeq) return;
      // 1. the kinematic chain: enough for fk(), no WebGL and no mesh needed
      const bare = new URDFLoader();
      bare.parseVisual = false;
      bare.parseCollision = false;
      const c = buildChain(bare.parse(text), names, tip);
      if (!c) throw new Error(`${url}: joints ${names.join(', ')} / link ${tip} not found in the model`);
      chain = c;
      st.model = 'ready';
      // 2. the picture
      if (renderer) {
        for (const kind of ['live', 'ghost', 'preview']) {
          if (robots[kind]) scene.remove(robots[kind].root);
          robots[kind] = buildView(text, robot.packages, kind);
        }
        pose(robots.live, st.cur);
        if (st.ghost) { pose(robots.ghost, st.ghost); robots.ghost.root.visible = true; }
        if (st.preview) { pose(robots.preview, st.preview); robots.preview.root.visible = true; }
        paintLive();
        updateToolAxes();
        if (st.path) drawPath(st.path);
        handle.setView('iso');
      }
    } catch (e) {
      if (disposed || seq !== loadSeq) return;
      // a plain static server has no /robot/urdf: the grid, the axes and a note - not an error for the user
      console.warn('viewer: robot model not available', e);
      st.model = 'missing';
      modelUrl = '';
    }
    showNote();
    invalidate();
  }

  // ---- live robot, trail, tool axes ---------------------------------------------------
  const _m = new THREE.Matrix4();
  const _v = new THREE.Vector3();
  function updateToolAxes() {
    if (!chain) { toolAxes.visible = false; return; }
    fkMatrix(chain, st.cur, toolAxes.matrix);
    toolAxes.matrixWorldNeedsUpdate = true;
    toolAxes.visible = st.axes.tool && st.haveJoints;
  }
  function appendTrail() {
    if (!chain || !st.trailOn || !st.live) return;
    fkMatrix(chain, st.cur, _m);
    _v.setFromMatrixPosition(_m);
    const n = st.trailCount;
    if (n > 0) {
      const dx = trailPos[3 * n - 3] - _v.x, dy = trailPos[3 * n - 2] - _v.y, dz = trailPos[3 * n - 1] - _v.z;
      if (dx * dx + dy * dy + dz * dz < TRAIL_MIN_M * TRAIL_MIN_M) return;
    }
    if (n >= TRAIL_MAX) {                               // full: forget the oldest sixth
      const drop = Math.floor(TRAIL_MAX / 6);
      trailPos.copyWithin(0, drop * 3, n * 3);
      st.trailCount = n - drop;
    }
    trailPos[3 * st.trailCount] = _v.x;
    trailPos[3 * st.trailCount + 1] = _v.y;
    trailPos[3 * st.trailCount + 2] = _v.z;
    st.trailCount += 1;
    trailGeo.attributes.position.needsUpdate = true;
    trailGeo.setDrawRange(0, st.trailCount);
    if (st.trailCount === 2) showNote();
  }
  function applyLive() {
    if (robots.live) pose(robots.live, st.cur);
    updateToolAxes();
    appendTrail();
  }

  function drawPath(list) {
    if (!chain) return;
    const pts = new Float32Array(list.length * 3);
    for (let i = 0; i < list.length; i += 1) {
      fkMatrix(chain, list[i], _m);
      pts[3 * i] = _m.elements[12];
      pts[3 * i + 1] = _m.elements[13];
      pts[3 * i + 2] = _m.elements[14];
    }
    pathGeo.setAttribute('position', new THREE.BufferAttribute(pts, 3));
    pathGeo.setDrawRange(0, list.length);
    pathLine.computeLineDistances();                    // the dashes
    pathLine.visible = pathDots.visible = list.length > 1;
  }

  // ---- labels of the taught points -------------------------------------------------
  // Labels never lie on one another: they are placed greedily - the highlighted point first, then from the
  // nearest to the farthest - above the point, else below, right or left of it; a label that fits nowhere
  // (every place taken, under the view buttons, or outside the view) is not shown. The highlighted point's
  // label is always shown.
  const showLabel = (p, on) => { if (p.on !== on) { p.on = on; p.label.style.display = on ? '' : 'none'; } };
  function updateLabels() {
    const items = [];
    for (const p of st.points) {
      _v.copy(p.mesh.position).project(camera);
      if (!(_v.z > -1 && _v.z < 1 && Math.abs(_v.x) <= 1 && Math.abs(_v.y) <= 1)) { showLabel(p, false); continue; }
      items.push({ p, x: (_v.x * 0.5 + 0.5) * st.w, y: (-_v.y * 0.5 + 0.5) * st.h, z: _v.z, hi: p.name === st.highlight });
    }
    const unmeasured = items.filter((it) => !it.p.w);
    for (const it of unmeasured) showLabel(it.p, true);                       // all writes, then all reads: one layout
    for (const it of unmeasured) { it.p.w = it.p.label.offsetWidth; it.p.h = it.p.label.offsetHeight; }
    items.sort((a, b) => (b.hi - a.hi) || (a.z - b.z));
    const top = st.inset;
    const taken = [];
    for (const it of items) {
      const { p, x, y } = it;
      const w = p.w, h = p.h, off = 0.6 * h, pad = 0.15 * h;
      let spot = null;
      for (const [l, t] of [[x - w / 2, y - h - off], [x - w / 2, y + off], [x + off, y - h / 2], [x - w - off, y - h / 2]]) {
        if (l < 0 || t < top || l + w > st.w || t + h > st.h) continue;
        if (taken.some((r) => l < r[2] + pad && l + w > r[0] - pad && t < r[3] + pad && t + h > r[1] - pad)) continue;
        spot = [l, t];
        break;
      }
      if (!spot && it.hi) spot = [Math.max(0, Math.min(st.w - w, x - w / 2)), Math.max(top, Math.min(st.h - h, y - h - off))];
      if (!spot) { showLabel(p, false); continue; }
      taken.push([spot[0], spot[1], spot[0] + w, spot[1] + h]);
      showLabel(p, true);
      const tr = `translate(${spot[0].toFixed(1)}px, ${spot[1].toFixed(1)}px)`;
      if (p.tr !== tr) { p.tr = tr; p.label.style.transform = tr; }
    }
  }

  // ---- the area the shell's view buttons cover ------------------------------------------
  // The picture is shifted down by half of it (a view offset), so that what the camera looks at stands in
  // the middle of the FREE area; setView() fits the robot into that area.
  function applyInset() {
    let inset = 0;
    try { inset = typeof opts.topInset === 'function' ? Number(opts.topInset()) || 0 : 0; } catch (e) { inset = 0; }
    st.inset = Math.max(0, Math.min(inset, st.h * 0.6));
    if (st.w > 0 && st.h > 0) {
      if (st.inset > 0) camera.setViewOffset(st.w, st.h, 0, -st.inset / 2, st.w, st.h); else camera.clearViewOffset();
    }
  }

  // ---- the frame ----------------------------------------------------------------------
  function frame(now) {
    st.raf = 0;
    if (disposed || !shown()) return;
    if (st.moving && now - st.lastRender < 1000 / st.maxFps - 2) { st.raf = requestAnimationFrame(frame); return; }
    if (st.moving) {
      const a = st.dur > 0 ? Math.min(1, (now - st.t0) / st.dur) : 1;
      for (let i = 0; i < 6; i += 1) st.cur[i] = st.from[i] + (st.to[i] - st.from[i]) * a;
      if (a >= 1) st.moving = false;
      applyLive();
      st.needs = true;
    }
    if (st.needs) {
      st.needs = false;
      st.lastRender = now;
      renderer.render(scene, camera);
      updateLabels();
      st.frames += 1;
    }
    if (st.moving) st.raf = requestAnimationFrame(frame);
  }

  // ---- size ------------------------------------------------------------------------------
  function resize() {
    if (disposed) return;
    const w = container.clientWidth, h = container.clientHeight;
    if (w === st.w && h === st.h) return;
    st.w = w;
    st.h = h;
    for (const p of st.points) p.w = 0;                  // the scale (--mm) may have changed with the size
    applyInset();
    if (!renderer || w === 0 || h === 0) return;
    renderer.setPixelRatio(st.pixelRatio);
    renderer.setSize(w, h, false);
    camera.aspect = w / h;
    camera.updateProjectionMatrix();
    invalidate();
  }
  let observer = null;
  if (typeof ResizeObserver === 'function') {
    // resized in the next frame (not inside the callback: no "ResizeObserver loop" error when the size changes the layout)
    let rszRaf = 0;
    observer = new ResizeObserver(() => { if (!rszRaf) rszRaf = requestAnimationFrame(() => { rszRaf = 0; resize(); }); });
    observer.observe(container);
  }
  window.addEventListener('resize', resize);
  const onVisibility = () => { if (!document.hidden) invalidate(); };
  document.addEventListener('visibilitychange', onVisibility);
  const onLost = (e) => { e.preventDefault(); };
  const onRestored = () => invalidate();
  canvas.addEventListener('webglcontextlost', onLost);
  canvas.addEventListener('webglcontextrestored', onRestored);

  // ---- the handle ---------------------------------------------------------------------------
  const handle = {
    /** SHELL ONLY. false = no actual positions: the robot is drawn greyed out. */
    setLive(valid) {
      const v = !!valid;
      if (v === st.live) return;
      st.live = v;
      paintLive();
      showNote();
      invalidate();
    },
    /** SHELL ONLY (every state frame). Interpolated over one frame interval. */
    setJoints(deg6) {
      const deg = clean6(deg6);
      if (!deg || disposed) return;
      const now = performance.now();
      const gap = now - st.lastArrival;
      st.lastArrival = now;
      if (!st.haveJoints || !same6(st.to, deg, SNAP_DEG) || !shown()) {       // first value, a jump, or not visible: no sweep
        st.haveJoints = true;
        st.from = deg.slice(); st.to = deg.slice(); st.cur = deg.slice();
        st.moving = false;
        applyLive();
        invalidate();
        return;
      }
      if (same6(st.to, deg, 1e-4)) return;                                   // nothing new: nothing to draw
      st.from = st.cur.slice();
      st.to = deg;
      st.t0 = now;
      st.dur = Math.max(30, Math.min(150, gap));
      st.moving = true;
      invalidate();
    },
    /** SHELL ONLY: the ghost at joints.goal_deg (where the motion in flight ends), null = none. */
    setGhost(deg6OrNull) {
      const deg = clean6(deg6OrNull);
      if (!deg && !st.ghost) return;
      if (deg && st.ghost && same6(deg, st.ghost, 1e-4)) return;
      st.ghost = deg;
      if (robots.ghost) { robots.ghost.root.visible = !!deg; if (deg) pose(robots.ghost, deg); }
      showNote();
      invalidate();
    },
    /** PAGES: preview of a point / step in a third colour; null = none. Never touched by the shell. */
    setPreview(deg6OrNull) {
      const deg = clean6(deg6OrNull);
      if (!deg && !st.preview) return;
      if (deg && st.preview && same6(deg, st.preview, 1e-4)) return;
      st.preview = deg;
      if (robots.preview) { robots.preview.root.visible = !!deg; if (deg) pose(robots.preview, deg); }
      showNote();
      invalidate();
    },
    /** SHELL ONLY: tip path of the planned block; FK is done here. */
    setPlannedPath(jointsDegList) {
      const list = Array.isArray(jointsDegList) ? jointsDegList.map(clean6).filter(Boolean) : [];
      st.path = list.length > 1 ? list : null;
      if (st.path) drawPath(st.path); else pathLine.visible = pathDots.visible = false;
      showNote();
      invalidate();
    },
    clearPath() {
      if (!st.path && !pathLine.visible) return;
      st.path = null;
      pathLine.visible = pathDots.visible = false;
      showNote();
      invalidate();
    },
    setTrailEnabled(on) {
      const v = !!on;
      if (v === st.trailOn) return;
      st.trailOn = v;
      trailLine.visible = v;
      showNote();
      invalidate();
    },
    clearTrail() {
      st.trailCount = 0;
      trailGeo.setDrawRange(0, 0);
      showNote();
      invalidate();
    },
    /** [{ name, pos_mm, kind }] - kind 'die' is drawn differently. */
    setPoints(points) {
      for (const p of st.points) { pointGroup.remove(p.mesh); p.label.remove(); }
      st.points = [];
      for (const p of Array.isArray(points) ? points : []) {
        if (!p || !Array.isArray(p.pos_mm) || p.pos_mm.length < 3 || !p.pos_mm.every(Number.isFinite)) continue;
        const die = p.kind === 'die';
        const mesh = new THREE.Mesh(die ? dieGeo : pointGeo, die ? dieMat : pointMat);
        mesh.position.set(p.pos_mm[0] / 1000, p.pos_mm[1] / 1000, p.pos_mm[2] / 1000);
        pointGroup.add(mesh);
        const label = document.createElement('div');
        label.className = 'viewer__label';
        label.textContent = String(p.name);
        label.style.display = 'none';
        labels.appendChild(label);
        st.points.push({ name: String(p.name), die, mesh, label, w: 0, h: 0, on: false, tr: '' });
      }
      handle.highlightPoint(st.highlight);
      invalidate();
    },
    highlightPoint(nameOrNull) {
      st.highlight = nameOrNull === null || nameOrNull === undefined ? null : String(nameOrNull);
      for (const p of st.points) {
        const hi = p.name === st.highlight;
        p.mesh.material = hi ? hiMat : p.die ? dieMat : pointMat;
        p.mesh.scale.setScalar(hi ? 1.8 : 1);
        p.label.classList.toggle('viewer__label--hi', hi);
      }
      invalidate();
    },
    /** zone per joint: 0 inside, 1 near a limit, 2 on the stop - colours the link that joint moves. */
    setLimitZones(zone6) {
      if (!Array.isArray(zone6)) return;
      let changed = false;
      for (let i = 0; i < 6; i += 1) { const z = zone6[i] | 0; if (z !== st.zones[i]) { st.zones[i] = z; changed = true; } }
      if (!changed) return;
      paintLive();
      invalidate();
    },
    setAxes(o) {
      const world = !o || o.world !== false, tool = !o || o.tool !== false;
      if (world === st.axes.world && tool === st.axes.tool) return;
      st.axes = { world, tool };
      worldAxes.visible = world;
      updateToolAxes();
      invalidate();
    },
    /** FK on the loaded model: -> { pos_mm, rpy_deg } or null while the model is not loaded. */
    fk(deg6) {
      const deg = clean6(deg6);
      return chain && deg ? fkPose(chain, deg) : null;
    },
    resize,
    dispose() {
      if (disposed) return;
      disposed = true;
      if (st.raf) cancelAnimationFrame(st.raf);
      if (observer) observer.disconnect();
      window.removeEventListener('resize', resize);
      document.removeEventListener('visibilitychange', onVisibility);
      canvas.removeEventListener('webglcontextlost', onLost);
      canvas.removeEventListener('webglcontextrestored', onRestored);
      if (controls) controls.dispose();
      for (const p of geometries.values()) p.then((g) => g.dispose()).catch(() => {});
      scene.traverse((o) => {
        if (o.geometry && o.geometry.dispose) o.geometry.dispose();
        const m = o.material;
        if (m) (Array.isArray(m) ? m : [m]).forEach((x) => x.dispose && x.dispose());
      });
      if (renderer) {
        renderer.dispose();
        // give the WebGL context back NOW: a browser keeps only a few alive, and the view is created anew
        // each time the layout enters / leaves 'monitor' (a desktop window dragged across 600 px)
        try { renderer.forceContextLoss(); } catch (e) { /* the context is already gone */ }
      }
      canvas.remove();
      labels.remove();
      note.remove();
    },

    // ---- additive (shell) ----
    /** The robot model to show: hello.robot ({ urdf_url, packages, joint_names, tip_link }). */
    setModel(robot) { loadModel(robot); },
    /** 'iso' | 'front' | 'side' | 'top': look at the robot from there, fitted to the view. */
    setView(name) {
      if (!renderer) return;
      const dir = VIEW_DIRS[name] || VIEW_DIRS.iso;
      const sphere = new THREE.Sphere(new THREE.Vector3(0.3, 0, 0.85), 1.25);
      if (robots.live && st.meshes > 0) {
        const box = new THREE.Box3().setFromObject(robots.live.root);
        if (!box.isEmpty()) { box.getBoundingSphere(sphere); sphere.radius = Math.max(0.6, sphere.radius * 1.08); }
      }
      // fitted to the area BELOW the shell's view buttons (applyInset shifts the picture into it)
      applyInset();
      camera.updateProjectionMatrix();
      const tanV = Math.tan(camera.fov * DEG / 2);
      const free = st.h > 0 ? (st.h - st.inset) / st.h : 1;
      const dist = sphere.radius / Math.sin(Math.atan(Math.min(tanV * free, tanV * (camera.aspect || 1))));
      _v.set(dir[0], dir[1], dir[2]).normalize().multiplyScalar(dist);
      camera.position.copy(sphere.center).add(_v);
      controls.target.copy(sphere.center);
      controls.update();
      invalidate();
    },
    /** Device settings that need no new WebGL context: the frame cap while animating and the pixel ratio. */
    setQuality(quality) {
      const o = quality || {};
      st.maxFps = fpsOf(o.maxFps);
      const ratio = ratioOf(o.pixelRatio);
      if (ratio !== st.pixelRatio) {
        st.pixelRatio = ratio;
        if (renderer && st.w > 0 && st.h > 0) { renderer.setPixelRatio(ratio); renderer.setSize(st.w, st.h, false); }
      }
      invalidate();
    },
    /** Re-read the colours from the CSS tokens (after a theme change). */
    refreshTheme() {
      readColors();
      if (!renderer) return;
      renderer.setClearColor(colors.bg, 1);
      scene.remove(grid);
      grid.traverse((o) => { if (o.geometry) o.geometry.dispose(); if (o.material) o.material.dispose(); });
      grid = makeGrid(2, colors.grid, colors.gridMajor);
      scene.add(grid);
      ghostMat.color.copy(colors.ghost);
      previewMat.color.copy(colors.preview);
      pathLine.material.color.copy(colors.path);
      pathDots.material.color.copy(colors.path);
      trailLine.material.color.copy(colors.trail);
      pointMat.color.copy(colors.point);
      dieMat.color.copy(colors.die);
      hiMat.color.copy(colors.accent);
      paintLive();
      showNote();
      invalidate();
    },
    /** For tests and measurements: frames drawn so far, what is loaded. */
    stats() {
      return { frames: st.frames, webgl: !!renderer, model: st.model, meshes: st.meshes, meshErrors: st.meshErrors,
               live: st.live, moving: st.moving, trail: st.trailCount, points: st.points.length, size: [st.w, st.h],
               maxFps: st.maxFps, antialias, pixelRatio: st.pixelRatio, inset: st.inset, path: pathLine.visible,
               labels: st.points.filter((p) => p.on).length };
    },
  };

  resize();
  showNote();
  const hello = opts.hello;
  if (hello && hello.robot) loadModel(hello.robot);
  else if (renderer) handle.setView('iso');
  return handle;
}
