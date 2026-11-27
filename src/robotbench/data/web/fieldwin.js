// The field in its own window, for a second screen or a projector. It shows the 3D field, the
// robot, the drive path, the run and the score box of the project open in the main window.
// It connects to /ws-view as a viewer of the same session: it never takes the project, and
// the server sends it what the main window's field shows, with the main window's playback
// clock (view_clock), so both windows show the same moment. Its camera moves on its own.
// field.js draws the field itself, through the same window.studio it uses in the main page.

import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { GLTFLoader } from "three/addons/loaders/GLTFLoader.js";

const $ = (id) => document.getElementById(id);
const token = new URLSearchParams(location.search).get("p") || "";
window.studioTiming = { fieldShownMs: null };

// --- the 3D view ---------------------------------------------------------------------------

const host = $("fw");
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(window.devicePixelRatio);
host.prepend(renderer.domElement);
const scene = new THREE.Scene();
scene.background = new THREE.Color(0xf4f5f7);
scene.add(new THREE.HemisphereLight(0xffffff, 0x888888, 1.6));
const sun = new THREE.DirectionalLight(0xffffff, 2.2);
sun.position.set(-1, 2, 1.5);
scene.add(sun);
const camera = new THREE.PerspectiveCamera(30, 1, 0.01, 50);
camera.position.set(1.2, 2.2, 1.6);
const controls = new OrbitControls(camera, renderer.domElement);
controls.zoomToCursor = true;
controls.mouseButtons = { LEFT: THREE.MOUSE.ROTATE, MIDDLE: THREE.MOUSE.DOLLY, RIGHT: THREE.MOUSE.PAN };
const loader = new GLTFLoader();
const templates = new Map();
const view = {
  scene, camera, controls, renderer,
  template(key) {
    if (!templates.has(key)) templates.set(key, loader.loadAsync(`/mesh/${key}.glb`).then((g) => g.scene, () => new THREE.Group()));
    return templates.get(key);
  },
};
function resize() {
  const w = host.clientWidth, h = host.clientHeight;
  if (!w || !h) return;
  renderer.setSize(w, h, false);
  camera.aspect = w / h;
  camera.updateProjectionMatrix();
}
new ResizeObserver(resize).observe(host);

// --- the connection ------------------------------------------------------------------------

let ws = null;
const handlers = [];
function send(msg) {
  if (ws && ws.readyState === 1) ws.send(JSON.stringify(msg));
}
const S = (window.studio = { THREE, view, token, send, handlers, viewOnly: true });
function connect() {
  const proto = location.protocol === "https:" ? "wss" : "ws";
  ws = new WebSocket(`${proto}://${location.host}/ws-view?p=${encodeURIComponent(token)}&tab=${Math.random().toString(36).slice(2, 8)}`);
  ws.onopen = () => {
    $("fw-offline").hidden = true;
    send({ type: "view_hello" });
    // field.js asks for the field when it hears "project".
    for (const fn of handlers) fn({ type: "project" });
  };
  ws.onmessage = (e) => {
    const msg = JSON.parse(e.data);
    onMessage(msg);
    for (const fn of handlers) fn(msg);
  };
  ws.onclose = () => {
    $("fw-offline").hidden = false;
    setTimeout(connect, 2000);
  };
}

// --- the robot, its start and its paths ------------------------------------------------------

const field = new THREE.Group();
scene.add(field);
const robot = new THREE.Group();
const ghost = new THREE.Group();
const previewGroup = new THREE.Group();
const realGroup = new THREE.Group();
const ghostPath = new THREE.Group();
field.add(previewGroup, realGroup, ghostPath, robot, ghost);
let objects = new Map(); // instance id -> Object3D
let bases = new Map(); // instance id -> placed matrix
let robotKey = null;
let floorY = 0;
let start = { x: 0, y: 0, heading: 0 };
let ref = null; // {point, forward}: the point between the wheels as placed
let preview = null;
let run = null; // {id, frames, groupOf, base, done, result, field}
let clock = { run: null, t: 0, playing: false, speed: 1, at: performance.now() };
let compare = null; // {frames, groupOf, base, name}
let follow = false;

async function drawRobot(group, instances, faded) {
  const keys = [...new Set(instances.map((i) => i.mesh))];
  const loaded = new Map();
  await Promise.all(keys.map(async (k) => loaded.set(k, await view.template(k))));
  const out = new Map();
  group.clear();
  for (const inst of instances) {
    const o = loaded.get(inst.mesh).clone();
    if (faded) {
      o.traverse((c) => {
        if (c.isMesh) {
          c.material = c.material.clone();
          c.material.transparent = true;
          c.material.opacity = 0.3;
          c.material.depthWrite = false;
        }
      });
    }
    o.matrixAutoUpdate = false;
    o.matrix.fromArray(inst.m);
    group.add(o);
    out.set(inst.id, o);
  }
  return out;
}

function startMatrix(s) {
  const m = new THREE.Matrix4().makeRotationY((s.heading * Math.PI) / 180);
  m.setPosition(s.x / 1000, -floorY, -s.y / 1000);
  return m;
}
function showStart() {
  const s = startMatrix(start);
  for (const [id, o] of objects) {
    const b = bases.get(id);
    if (b) o.matrix.multiplyMatrices(s, b);
  }
}

const tmp = new THREE.Matrix4();
function applyFrame(objs, groupOf, base, frame) {
  const g = frame.g.map((a) => tmp.clone().fromArray(a));
  for (const [id, o] of objs) {
    const gi = groupOf.get(id);
    const b = base.get(id);
    if (gi === undefined || !b || !g[gi]) continue;
    o.matrix.multiplyMatrices(g[gi], b);
  }
}
function frameAt(frames, t) {
  if (!frames.length) return null;
  let lo = 0, hi = frames.length - 1;
  if (t >= frames[hi].t) return frames[hi];
  while (lo < hi) {
    const mid = (lo + hi + 1) >> 1;
    if (frames[mid].t <= t + 1e-9) lo = mid;
    else hi = mid - 1;
  }
  return frames[lo];
}

// Paths in mat millimeters, drawn as flat strips so they show at any zoom (as in program.js).
const PREVIEW_COLOR = 0xd9480f, REAL_COLOR = 0x1d5fbf, GHOST_COLOR = 0x7b5cd6;
function flatMesh(pos, color, opacity) {
  const g = new THREE.BufferGeometry();
  g.setAttribute("position", new THREE.Float32BufferAttribute(pos, 3));
  return new THREE.Mesh(g, new THREE.MeshBasicMaterial({ color, transparent: opacity < 1, opacity, side: THREE.DoubleSide, depthWrite: false }));
}
function ribbon(pts, w, color, opacity, h) {
  const n = pts.length;
  if (n < 2) return null;
  const side = [];
  for (let i = 0; i < n; i++) {
    const a = pts[Math.max(0, i - 1)], b = pts[Math.min(n - 1, i + 1)];
    const dx = b[0] - a[0], dy = b[1] - a[1];
    const l = Math.hypot(dx, dy) || 1;
    side.push([(-dy / l) * w / 2, (dx / l) * w / 2]);
  }
  const pos = [];
  for (let i = 0; i + 1 < n; i++) {
    const p = pts[i], q = pts[i + 1], sp = side[i], sq = side[i + 1];
    for (const [x, y] of [[p[0] + sp[0], p[1] + sp[1]], [p[0] - sp[0], p[1] - sp[1]], [q[0] + sq[0], q[1] + sq[1]],
      [q[0] + sq[0], q[1] + sq[1]], [p[0] - sp[0], p[1] - sp[1]], [q[0] - sq[0], q[1] - sq[1]]]) pos.push(x / 1000, h, -y / 1000);
  }
  return flatMesh(pos, color, opacity);
}
function band(left, right, color, opacity, h) {
  const pos = [];
  for (let i = 0; i + 1 < left.length; i++) {
    for (const [x, y] of [left[i], right[i], left[i + 1], left[i + 1], right[i], right[i + 1]]) pos.push(x / 1000, h, -y / 1000);
  }
  return flatMesh(pos, color, opacity);
}
function arrows(pts, color, h) {
  const pos = [];
  let next = 60, along = 0;
  for (let i = 0; i + 1 < pts.length; i++) {
    const [x0, y0] = pts[i], [x1, y1] = pts[i + 1];
    const l = Math.hypot(x1 - x0, y1 - y0);
    while (l > 0 && along + l >= next) {
      const f = (next - along) / l;
      const x = x0 + (x1 - x0) * f, y = y0 + (y1 - y0) * f;
      const ux = (x1 - x0) / l, uy = (y1 - y0) / l;
      for (const [a, b] of [[x + ux * 14, y + uy * 14], [x - ux * 10 - uy * 11, y - uy * 10 + ux * 11], [x - ux * 10 + uy * 11, y - uy * 10 - ux * 11]]) pos.push(a / 1000, h, -b / 1000);
      next += 120;
    }
    along += l;
  }
  return flatMesh(pos, color, 1);
}
function clearGroup(grp) {
  for (const o of [...grp.children]) {
    grp.remove(o);
    o.geometry?.dispose();
    o.material?.dispose();
  }
}
function drawPreview() {
  clearGroup(previewGroup);
  const d = preview;
  if (!d || d.none || !d.points || d.points.length < 2) return;
  previewGroup.add(band(d.left, d.right, PREVIEW_COLOR, 0.12, 0.0012));
  previewGroup.add(ribbon(d.points, 11, PREVIEW_COLOR, 0.95, 0.0018));
  previewGroup.add(arrows(d.points, PREVIEW_COLOR, 0.0022));
}
// The point between the wheels in each frame, as program.js draws the real path.
function framePath(frames) {
  const pts = [];
  if (!ref) return pts;
  const m = new THREE.Matrix4(), p = new THREE.Vector3();
  for (const f of frames) {
    m.fromArray(f.g[0]);
    p.set(ref.point[0] / 1000, 0, -ref.point[1] / 1000).applyMatrix4(m);
    const q = [p.x * 1000, -p.z * 1000];
    const last = pts[pts.length - 1];
    if (!last || Math.hypot(q[0] - last[0], q[1] - last[1]) > 2) pts.push(q);
  }
  return pts;
}
function drawPath(group, frames, color) {
  clearGroup(group);
  const pts = framePath(frames);
  const r = ribbon(pts, 5, color, 0.95, 0.0024);
  if (r) group.add(r, arrows(pts, color, 0.0026));
}

// --- the score box ---------------------------------------------------------------------------

function line(ul, text, cls) {
  const li = document.createElement("li");
  li.textContent = text;
  if (cls) li.className = cls;
  ul.appendChild(li);
}
function showScore() {
  const total = $("fw-total"), missions = $("fw-missions"), events = $("fw-events"), wrong = $("fw-wrong");
  missions.innerHTML = "";
  events.innerHTML = "";
  const done = run && run.done ? run.result : null;
  const score = done && done.score && done.score.list ? done.score : null;
  total.hidden = !score;
  $("fw-none").hidden = !!score;
  $("fw-none").textContent = run ? (run.done ? "No score for this run" : "Running") : "No score yet";
  if (score) {
    total.textContent = `Score ${score.total}`;
    for (const m of score.list) if (m.points) line(missions, `${m.id} ${m.name} ${m.points}`);
  }
  const causes = (done && done.went_wrong) || [];
  const key = causes.map((c) => c.text).join("|");
  if (wrong.dataset.key !== key) {
    wrong.dataset.key = key;
    wrong.innerHTML = "";
    if (causes.length) {
      const h = document.createElement("div");
      h.className = "wrong-head";
      h.textContent = "What went wrong";
      wrong.appendChild(h);
      for (const c of causes) {
        const d = document.createElement("div");
        d.textContent = c.text;
        wrong.appendChild(d);
      }
    }
  }
  wrong.hidden = !causes.length;
  const t = playT();
  const lines = done && done.events ? done.events : (run && run.events) || [];
  if (!compare) for (const [at, text] of lines) if (at <= t + 1e-9) line(events, text);
  showLegend();
}
function showLegend() {
  const el = $("fw-legend");
  el.innerHTML = "";
  const add = (cls, text) => {
    const s = document.createElement("span");
    const sw = document.createElement("span");
    sw.className = `swatch ${cls}`;
    s.append(sw, text);
    el.append(s);
  };
  if (compare) {
    add("real", run && run.name ? run.name : "This run");
    add("ghost", compare.name);
  } else if (run && run.done) {
    add("real", "Where the robot drove.");
    if (preview && preview.points) add("preview", "Where it would drive with no models in the way.");
  } else if (!run && preview && preview.points) add("preview", "Where the robot will drive");
  const box = $("fw-compare");
  box.hidden = !compare;
  box.innerHTML = "";
  if (compare) {
    const h = document.createElement("div");
    h.className = "fw-compare-head";
    h.textContent = "What changed";
    box.append(h);
    const ul = document.createElement("ul");
    ul.className = "score-missions";
    for (const c of compare.changes) line(ul, c);
    box.append(ul);
  }
}

// --- messages ------------------------------------------------------------------------------

async function onMessage(msg) {
  switch (msg.type) {
    case "view_ready":
      document.title = `${msg.name} field`;
      break;
    case "program_robot":
      robotKey = msg.key;
      floorY = msg.floor_y;
      if (run) break;
      objects = await drawRobot(robot, msg.instances, false);
      bases = new Map(msg.instances.map((i) => [i.id, new THREE.Matrix4().fromArray(i.m)]));
      showStart();
      break;
    case "start_pose":
      start = msg.start;
      if (msg.ref) ref = msg.ref;
      if (!run) showStart();
      break;
    case "path_preview":
      if (!msg.busy) {
        preview = msg;
        drawPreview();
        showLegend();
      }
      break;
    case "run_preparing":
      $("fw-none").textContent = msg.message || "Getting the run ready";
      break;
    case "run_started": {
      run = { id: msg.run, frames: [], done: false, events: [], name: msg.replay || "" };
      floorY = msg.floor_y;
      const same = msg.instances.length === objects.size && msg.instances.every((i) => objects.has(i.id));
      if (!same) objects = await drawRobot(robot, msg.instances, false);
      run.groupOf = new Map(msg.instances.map((i) => [i.id, i.group]));
      run.base = new Map(msg.instances.map((i) => [i.id, new THREE.Matrix4().fromArray(i.m)]));
      if (msg.start) start = msg.start;
      run.field = msg.field || null;
      if (S.fieldView) S.fieldView.setRun(run.field);
      clearGroup(realGroup);
      compare = null;
      clearGroup(ghostPath);
      ghost.clear();
      showScore();
      break;
    }
    case "run_frames":
      if (!run || run.id !== msg.run) break;
      for (const f of msg.frames) {
        if (f.ev) run.events.push(...f.ev);
        run.frames.push(f);
      }
      drawPath(realGroup, run.frames, REAL_COLOR);
      break;
    case "run_done":
      if (!run || run.id !== msg.run) break;
      run.done = true;
      run.result = msg;
      showScore();
      break;
    case "run_compare": {
      const o = msg.older;
      compare = { name: o.name, changes: msg.changes, frames: o.frames };
      compare.groupOf = new Map(o.instances.map((i) => [i.id, i.group]));
      compare.base = new Map(o.instances.map((i) => [i.id, new THREE.Matrix4().fromArray(i.m)]));
      compare.objects = await drawRobot(ghost, o.instances, true);
      drawPath(ghostPath, o.frames, GHOST_COLOR);
      if (run && msg.newer) run.name = msg.newer.name;
      showScore();
      break;
    }
    case "view_clock":
      clock = { ...msg, at: performance.now() };
      if (msg.run === null || msg.run === undefined) {
        // Reset in the main window: the robot goes back to its start.
        run = null;
        compare = null;
        ghost.clear();
        clearGroup(ghostPath);
        clearGroup(realGroup);
        if (S.fieldView) S.fieldView.setRun(null);
        showStart();
        showScore();
      }
      break;
    case "compare_stop":
      compare = null;
      ghost.clear();
      clearGroup(ghostPath);
      showScore();
      break;
  }
}

function playT() {
  if (!run) return 0;
  const last = run.frames.length ? run.frames[run.frames.length - 1].t : 0;
  if (clock.run !== run.id) return last; // no word from the main window about this run yet
  const t = clock.t + (clock.playing ? ((performance.now() - clock.at) / 1000) * (clock.speed || 1) : 0);
  return Math.min(last, Math.max(0, t));
}

// --- camera buttons ------------------------------------------------------------------------

$("fw-whole").onclick = () => S.fieldView && S.fieldView.frame();
$("fw-top").onclick = () => {
  const c = controls.target.clone();
  const d = camera.position.distanceTo(c);
  camera.position.set(c.x, c.y + d, c.z + 0.0001);
  camera.updateProjectionMatrix();
};
$("fw-follow").onclick = () => {
  follow = !follow;
  $("fw-follow").setAttribute("aria-pressed", String(follow));
};

// --- the loop --------------------------------------------------------------------------------

let lastScoreAt = 0;
renderer.setAnimationLoop((now) => {
  if (run && run.frames.length) {
    const t = playT();
    const fr = frameAt(run.frames, t);
    applyFrame(objects, run.groupOf, run.base, fr);
    if (run.field && S.fieldView) S.fieldView.applyRun(fr);
    if (compare && compare.objects) {
      const g = frameAt(compare.frames, t);
      if (g) applyFrame(compare.objects, compare.groupOf, compare.base, g);
    }
    if (follow) {
      const c = new THREE.Vector3(fr.g[0][12], 0, fr.g[0][14]);
      const d = c.sub(controls.target);
      controls.target.add(d);
      camera.position.add(d);
    }
    $("fw-time").textContent = `${t.toFixed(1)} s`;
    if (now - lastScoreAt > 250) {
      lastScoreAt = now;
      showScore();
    }
  } else $("fw-time").textContent = "";
  controls.update();
  renderer.render(scene, camera);
});

// The whole field once it's drawn; field.js tells its listeners.
const waitField = setInterval(() => {
  if (!S.fieldView) return;
  clearInterval(waitField);
  S.fieldView.listeners.push((state) => {
    if (state !== "ready") return;
    S.fieldView.show(true);
    S.fieldView.frame();
  });
}, 50);

// For scripts that check the page.
window.fieldWindow = {
  get state() {
    return { run: run && { id: run.id, frames: run.frames.length, done: run.done }, compare: compare && compare.name, clock, t: playT() };
  },
};

resize();
connect();
