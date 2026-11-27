// Browser side of robotbench studio. The server places the model; this page draws it and edits
// the model text. Message format: docs/build/shell.md.
import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";
import { GLTFLoader } from "three/addons/loaders/GLTFLoader.js";
import { BuildUI } from "./builder.js";

const $ = (id) => document.getElementById(id);
const params = new URLSearchParams(location.search);
const token = params.get("p");
// Server mode: the page is opened from another computer, so it never asks for a folder on
// the server. The server sets data-server on <body>.
const serverMode = document.body.dataset.server === "1";
document.body.classList.toggle("server", serverMode);

// Timing marks for the load and edit measurements (scripts/studio_timing.py reads them).
window.studioTiming = { sceneShownMs: null, partsLoaded: 0, edits: [] };

// --- browser storage ------------------------------------------------------------------

let storageOk = true;
function storeGet(key, fallback) {
  try {
    const v = localStorage.getItem(key);
    return v === null ? fallback : JSON.parse(v);
  } catch (e) {
    storageOk = false;
    return fallback;
  }
}
function storeSet(key, value) {
  try {
    localStorage.setItem(key, JSON.stringify(value));
  } catch (e) {
    storageOk = false;
  }
}
function tabId() {
  try {
    let id = sessionStorage.getItem("studio:tab");
    if (!id) {
      id = Math.random().toString(36).slice(2, 10);
      sessionStorage.setItem("studio:tab", id);
    }
    return id;
  } catch (e) {
    return "tab-" + Math.random().toString(36).slice(2, 10);
  }
}

// --- help panel -----------------------------------------------------------------------

document.querySelectorAll("[data-help]").forEach((b) => (b.onclick = () => ($("help").hidden = !$("help").hidden)));
$("help-close").onclick = () => ($("help").hidden = true);

// --- start screen ---------------------------------------------------------------------

async function startScreen() {
  document.title = "Robot Bench";
  const info = await (await fetch("/api/start")).json();
  // The project given on the command line opens straight away, except after Close project.
  if (info.start && info.library && !params.has("home")) {
    location.replace("/?p=" + info.start);
    return;
  }
  $("start").hidden = false;
  if (!info.library) {
    $("start-body").hidden = true;
    $("no-library").hidden = false;
    return;
  }
  const form = $("new-form");
  form.parent.value = serverMode ? "" : storeGet("studio:parent", info.default_parent);
  const showParent = () => ($("new-parent-text").textContent = form.parent.value);
  showParent();
  form.parent.oninput = showParent;
  $("starters").innerHTML = "";
  info.starters.forEach((s, i) => {
    const l = document.createElement("label");
    l.innerHTML = `<input type="radio" name="robot" value="${s.key}" ${i === 0 ? "checked" : ""}> ${s.label}`;
    $("starters").appendChild(l);
  });
  // Season fields: each starts the Advanced Driving Base on that field.
  if ((info.seasons || []).length) {
    const h = document.createElement("p");
    h.className = "muted";
    h.style.margin = "8px 0 2px";
    h.textContent = "Advanced Driving Base on a season field";
    $("starters").appendChild(h);
    // Two columns, so the panel still fits at 1093x520.
    const grid = document.createElement("div");
    grid.style.cssText = "display: grid; grid-template-columns: 1fr 1fr; column-gap: 8px";
    for (const s of info.seasons) {
      const l = document.createElement("label");
      l.innerHTML = `<input type="radio" name="robot" value="${s.key}"> <span></span>`;
      l.querySelector("span").textContent = s.label;
      grid.appendChild(l);
    }
    $("starters").appendChild(grid);
  }
  form.onsubmit = async (e) => {
    e.preventDefault();
    $("new-error").textContent = "";
    if (!serverMode) storeSet("studio:parent", form.parent.value);
    const res = await post("/api/new", {
      name: form.name.value, parent: form.parent.value, robot: form.robot.value, make_parent: true,
    });
    if (res.error) $("new-error").textContent = res.error;
    else location.href = "/?p=" + res.token;
  };
  const open = $("open-form");
  if (serverMode) open.closest("details").remove();
  else open.onsubmit = async (e) => {
    e.preventDefault();
    $("open-error").textContent = "";
    const res = await post("/api/open", { path: open.path.value });
    if (res.error) $("open-error").textContent = res.error;
    else location.href = "/?p=" + res.token;
  };
  const list = $("recent");
  list.innerHTML = "";
  if (!info.recent.length) {
    list.innerHTML = `<li class="row"><span class="muted">No projects yet. Make one with New project.</span></li>`;
  }
  for (const r of info.recent) {
    const li = document.createElement("li");
    li.className = "row" + (r.found ? " click" : "");
    const when = new Date(r.opened * 1000).toLocaleString();
    li.innerHTML = `<span><b></b><br><span class="muted"></span></span>`;
    li.querySelector("b").textContent = r.name;
    // In server mode the folder path means nothing to the person at the Chromebook.
    li.querySelector(".muted").textContent = serverMode ? `Changed ${when}`
      : r.found ? `${r.path}, opened ${when}` : `${r.path}. Folder not found`;
    if (!serverMode) {
      const rm = document.createElement("button");
      rm.textContent = "Remove";
      rm.title = "Remove from this list. The folder stays.";
      rm.onclick = async (e) => {
        e.stopPropagation();
        await post("/api/forget", { path: r.path });
        startScreen();
      };
      li.appendChild(rm);
    }
    if (r.found) li.onclick = () => (location.href = "/?p=" + r.token);
    list.appendChild(li);
  }
}

async function post(url, body) {
  const r = await fetch(url, { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) });
  return r.json();
}

// --- 3D view --------------------------------------------------------------------------

class View {
  constructor(el) {
    this.el = el;
    this.renderer = new THREE.WebGLRenderer({ antialias: true });
    this.renderer.setPixelRatio(window.devicePixelRatio);
    el.prepend(this.renderer.domElement);
    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0xf4f5f7);
    // Two cameras: with depth (perspective) and flat (orthographic). ``camera`` is the one
    // in use, so code that moves view.camera moves whichever is on screen.
    this.persp = new THREE.PerspectiveCamera(30, 1, 0.001, 100);
    this.persp.position.set(0.4, 0.3, 0.5);
    this.ortho = new THREE.OrthographicCamera(-1, 1, 1, -1, 0.001, 100);
    // The flat camera shows what the depth camera shows at the target's distance, so moving
    // the camera toward or away from the target (framing code does) keeps the same size on
    // screen. Zooming changes ``zoom`` instead.
    const orthoUpdate = this.ortho.updateProjectionMatrix.bind(this.ortho);
    this.ortho.updateProjectionMatrix = () => {
      const d = this.controls ? this.ortho.position.distanceTo(this.controls.target) : 1;
      const half = Math.max(1e-4, d * Math.tan((this.persp.fov * Math.PI) / 360));
      const aspect = this.persp.aspect || 1;
      this.ortho.top = half;
      this.ortho.bottom = -half;
      this.ortho.left = -half * aspect;
      this.ortho.right = half * aspect;
      orthoUpdate();
    };
    this.camera = this.persp;
    this.flat = false;
    this.tab = "";
    this.scene.add(new THREE.HemisphereLight(0xffffff, 0x888888, 1.6));
    const key = new THREE.DirectionalLight(0xffffff, 2.2);
    key.position.set(-1, 2, 1.5);
    this.scene.add(key);
    this.grid = new THREE.GridHelper(1, 20, 0xc4c9cf, 0xdde1e5);
    this.scene.add(this.grid);
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.controls.zoomToCursor = true;
    this.controls.mouseButtons = { LEFT: THREE.MOUSE.ROTATE, MIDDLE: THREE.MOUSE.DOLLY, RIGHT: THREE.MOUSE.PAN };
    this.loader = new GLTFLoader();
    this.templates = new Map(); // mesh key -> Promise<Object3D>
    this.model = null; // THREE.Group of instances
    this.objects = new Map(); // instance id -> Object3D
    this.framed = false;
    this.renderer.domElement.addEventListener("dblclick", (e) => this.centerOn(e));
    new ResizeObserver(() => this.resize()).observe(el);
    document.querySelectorAll("[data-view]").forEach((b) => (b.onclick = () => {
      $("view-list").hidden = true;
      // Top, Front and Side are flat views, and the angled Robot view has depth. The flat
      // choice stays until the student changes it, per tab.
      this.setFlat(b.dataset.view !== "robot", true);
      this.preset(b.dataset.view);
    }));
    const flatButton = $("view-flat");
    if (flatButton) {
      flatButton.onclick = () => {
        $("view-list").hidden = true;
        this.setFlat(!this.flat, true);
      };
    }
    this.renderer.setAnimationLoop(() => {
      this.controls.update();
      this.renderer.render(this.scene, this.camera);
    });
  }

  resize() {
    const w = this.el.clientWidth, h = this.el.clientHeight;
    if (!w || !h) return;
    this.renderer.setSize(w, h, false);
    this.persp.aspect = w / h;
    this.persp.updateProjectionMatrix();
    this.ortho.updateProjectionMatrix();
  }

  // Switch between the depth camera and the flat one, keeping what's on screen: the same
  // target, direction and size. ``remember`` stores the choice for the tab on screen.
  setFlat(on, remember) {
    on = !!on;
    if (remember && this.tab) storeSet("studio:view:flat:" + this.tab, on);
    const b = $("view-flat");
    if (b) b.setAttribute("aria-checked", String(on));
    if (on === this.flat) return;
    const from = this.camera, to = on ? this.ortho : this.persp;
    const target = this.controls.target;
    const dir = from.position.clone().sub(target);
    let dist = dir.length() || 1;
    if (!on) dist /= from.zoom || 1; // the flat zoom becomes distance again
    to.position.copy(target).addScaledVector(dir.normalize(), dist);
    to.up.copy(from.up);
    to.near = from.near;
    to.far = from.far;
    to.zoom = 1;
    to.lookAt(target);
    to.updateProjectionMatrix();
    this.camera = to;
    this.flat = on;
    this.controls.object = to;
    this.controls.update();
  }

  // The tab on screen: each tab remembers whether its view is flat.
  setTab(name) {
    this.tab = name;
    this.setFlat(storeGet("studio:view:flat:" + name, false), false);
  }

  template(key) {
    if (!this.templates.has(key)) {
      const p = this.loader.loadAsync(`/mesh/${key}.glb`).then((g) => g.scene, () => new THREE.Group());
      this.templates.set(key, p);
    }
    return this.templates.get(key);
  }

  // Load every mesh the scene needs, then swap the whole model in one step, so the old
  // model stays on screen until the new one is ready.
  async setScene(instances) {
    const keys = [...new Set(instances.map((i) => i.mesh))];
    const missing = keys.filter((k) => !this.templates.has(k)).length;
    let done = 0;
    const note = $("view-loading");
    if (missing) {
      note.hidden = false;
      note.textContent = `Loading parts, 0 of ${keys.length}`;
    }
    const loaded = new Map();
    await Promise.all(keys.map(async (k) => {
      loaded.set(k, await this.template(k));
      done += 1;
      if (missing) note.textContent = `Loading parts, ${done} of ${keys.length}`;
    }));
    note.hidden = true;
    window.studioTiming.partsLoaded = this.templates.size;
    const group = new THREE.Group();
    const objects = new Map();
    for (const inst of instances) {
      const o = loaded.get(inst.mesh).clone();
      o.matrixAutoUpdate = false;
      o.matrix.fromArray(inst.m);
      o.userData = { id: inst.id, part: inst.part };
      group.add(o);
      objects.set(inst.id, o);
    }
    if (this.model) this.scene.remove(this.model);
    this.scene.add(group);
    this.model = group;
    this.objects = objects;
    this.fitGrid();
    if (!this.framed && instances.length) {
      this.preset("robot");
      this.framed = true;
    }
  }

  setTransforms(map) {
    for (const [id, m] of Object.entries(map)) {
      const o = this.objects.get(id);
      if (o) o.matrix.fromArray(m);
    }
    this.fitGrid();
  }

  box() {
    const box = new THREE.Box3();
    if (this.model) {
      this.model.updateMatrixWorld(true);
      box.setFromObject(this.model);
    }
    return box;
  }

  fitGrid() {
    const box = this.box();
    if (box.isEmpty()) return;
    const size = box.getSize(new THREE.Vector3());
    const c = box.getCenter(new THREE.Vector3());
    const span = Math.max(0.2, Math.ceil(Math.max(size.x, size.z) * 3 * 10) / 10);
    this.grid.scale.setScalar(span);
    this.grid.position.set(c.x, box.min.y - 0.0004, c.z);
  }

  preset(name) {
    const box = this.box();
    if (box.isEmpty()) return;
    const c = box.getCenter(new THREE.Vector3());
    const r = box.getSize(new THREE.Vector3()).length() * 1.6;
    // The robot drives toward glTF +X, with its left on -Z (LDraw +Z left, flipped).
    const dirs = {
      top: new THREE.Vector3(0, 1, 0.0001),
      front: new THREE.Vector3(1, 0.15, 0),
      side: new THREE.Vector3(0, 0.15, -1),
      robot: new THREE.Vector3(-1, 0.8, -0.35),
    };
    const d = (dirs[name] || dirs.robot).clone().normalize();
    this.controls.target.copy(c);
    this.camera.position.copy(c).addScaledVector(d, r);
    this.camera.near = r / 200;
    this.camera.far = r * 50;
    this.camera.zoom = 1;
    this.camera.updateProjectionMatrix();
  }

  centerOn(e) {
    if (!this.model) return;
    const rect = this.renderer.domElement.getBoundingClientRect();
    const p = new THREE.Vector2(((e.clientX - rect.left) / rect.width) * 2 - 1, -((e.clientY - rect.top) / rect.height) * 2 + 1);
    const ray = new THREE.Raycaster();
    ray.setFromCamera(p, this.camera);
    const hit = ray.intersectObject(this.model, true)[0];
    if (!hit) return;
    let o = hit.object;
    while (o.parent && o.parent !== this.model) o = o.parent;
    const c = new THREE.Box3().setFromObject(o).getCenter(new THREE.Vector3());
    this.camera.position.add(c.clone().sub(this.controls.target));
    this.controls.target.copy(c);
  }
}

// --- project screen -------------------------------------------------------------------

const AREAS = ["program", "build", "tests", "match"];

// A menu button and its list: click toggles, a click anywhere else closes it.
function menuButton(button, list, onOpen) {
  button.onclick = (e) => {
    e.stopPropagation();
    list.hidden = !list.hidden;
    button.setAttribute("aria-expanded", String(!list.hidden));
    if (!list.hidden && onOpen) onOpen();
  };
  document.addEventListener("click", (e) => {
    if (list.hidden || list.contains(e.target) && e.target.closest("[aria-pressed]")) return;
    list.hidden = true;
    button.setAttribute("aria-expanded", "false");
  });
}

function projectScreen() {
  $("project").hidden = false;
  const tab = tabId();
  const pendingKey = `studio:pending:${token}`;
  let pending = storeGet(pendingKey, {}); // file -> {id, text, ids: [unconfirmed ids]}
  if (!storageOk) setStatus("This browser can't keep unsaved changes. Changes made while the server is stopped will be lost.");
  let ws = null, connected = false, owner = false, file = null, lastId = 0;
  let placingTimer = null, debounce = null, programmatic = false;
  let editSentAt = null;
  let diagMarks = [];

  $("view3d").hidden = false;
  $("build-view").appendChild($("view3d"));
  const view = new View($("view3d"));

  const editor = CodeMirror($("editor"), {
    mode: "yaml", lineNumbers: true, indentUnit: 2, tabSize: 2,
    extraKeys: { Tab: (cm) => cm.replaceSelection("  ") },
    gutters: ["CodeMirror-linenumbers", "diag-gutter"],
  });

  // program.js and later areas reach the view, the socket and every message through this.
  // The simulator state shows only when it isn't ready, so the top bar stays short.
  function simState(state) {
    const el = $("sim-state");
    el.hidden = state === "ready";
    el.innerHTML = `<span class="filled"></span>${state === "busy" ? "Working" : state === "stopped" ? "Stopped" : "Ready"}`;
  }
  // Event lines ("Hit M07 Humongous Fungus at 12.4 s") in a list: the first ones (three by
  // default), then a "4 more" button that shows the rest. ul.dataset.open keeps the list open.
  function eventList(ul, lines, first = 3) {
    // A contact is reported when it ends, so order the lines by the time they name.
    const when = (s) => parseFloat((s.match(/([\d.]+) s$/) || [])[1] || "0");
    lines = [...lines].sort((a, b) => when(a) - when(b));
    const open = ul.dataset.open === "1";
    const key = `${lines.length}:${open}`;
    if (ul.dataset.key === key) return;
    ul.dataset.key = key;
    ul.innerHTML = "";
    const shown = open || lines.length <= first + 1 ? lines : lines.slice(0, first);
    for (const text of shown) {
      const li = document.createElement("li");
      li.textContent = text;
      ul.appendChild(li);
    }
    if (shown.length < lines.length || (open && lines.length > first + 1)) {
      const li = document.createElement("li");
      const b = document.createElement("button");
      b.type = "button";
      b.className = "event-more";
      b.textContent = open ? "Show fewer" : `${lines.length - shown.length} more`;
      b.setAttribute("aria-expanded", String(open));
      b.onclick = () => {
        ul.dataset.open = open ? "" : "1";
        eventList(ul, lines, first);
      };
      li.appendChild(b);
      ul.appendChild(li);
    }
  }
  const studio = (window.studio = {
    THREE, view, token, serverMode, menuButton, simState, eventList,
    send: (m) => send(m), handlers: [], onTab: [], beforeTab: [], isOwner: () => owner,
  });
  menuButton($("view-button"), $("view-list"));

  // Tabs. The Field tab of earlier versions is part of the Program tab now.
  function showTab(name) {
    if (!AREAS.includes(name)) name = "program";
    // Before the view moves: a tab keeps its camera only if it saves it now, ahead of the
    // other tabs' handlers, which frame their own models.
    for (const fn of studio.beforeTab) fn(name);
    const slot = name === "program" ? $("program-view") : name === "match" ? $("match-view") : $("build-view");
    if (slot && $("view3d").parentElement !== slot) slot.appendChild($("view3d"));
    document.querySelectorAll("[data-tab]").forEach((b) => b.setAttribute("aria-selected", String(b.dataset.tab === name)));
    for (const n of AREAS) $("area-" + n).hidden = n !== name;
    if (name === "build") {
      view.resize();
      editor.refresh();
      document.querySelector('[data-tab="build"] .dot').hidden = true;
    }
    storeSet("studio:tab:" + token, name);
    view.setTab(name);
    view.resize();
    for (const fn of studio.onTab) fn(name);
  }
  studio.showTab = (name) => showTab(name);
  document.querySelectorAll("[data-tab]").forEach((b) => (b.onclick = () => showTab(b.dataset.tab)));
  document.querySelectorAll("[data-ptab]").forEach((b) => (b.onclick = () => {
    document.querySelectorAll("[data-ptab]").forEach((x) => x.setAttribute("aria-selected", String(x === b)));
    document.querySelectorAll("[data-pbody]").forEach((x) => (x.hidden = x.dataset.pbody !== b.dataset.ptab));
  }));
  showTab(storeGet("studio:tab:" + token, "program"));
  menuButton($("tb-more"), $("tb-more-list"));
  studio.file = () => file || "";
  const build = new BuildUI({
    view, editor, setText, setStatus,
    send: (m) => send(m),
    flush: () => flush(),
    file: () => file || "",
    dropPending: (f) => {
      delete pending[f];
      savePending();
    },
  });
  window.studioBuild = build; // for scripts that drive the page in tests

  // Project menu.
  const menu = $("project-menu");
  menuButton($("project-button"), menu);
  menu.onclick = (e) => {
    const go = e.target.dataset.go;
    if (!go) return;
    menu.hidden = true;
    if (go === "folder") setStatus($("project-name").title);
    else if (go === "field") location.href = "/fields?p=" + token;
    // "home" keeps the start screen open when the app started with a project.
    else location.href = "/?home=1";
  };
  if (serverMode) menu.querySelector('[data-go="folder"]').remove();

  // Save state.
  function unsavedCount() {
    return Object.values(pending).reduce((n, p) => n + Math.max(p.ids.length, 1), 0);
  }
  function showSaveState() {
    const n = unsavedCount();
    const el = $("save-state");
    el.classList.toggle("unsaved", n > 0 && !connected);
    if (n === 0) el.textContent = "Saved";
    else if (connected) el.textContent = "Saving";
    else el.textContent = n === 1 ? "1 change not saved" : `${n} changes not saved`;
  }
  function setStatus(text) {
    $("status-msg").textContent = text;
  }
  function savePending() {
    storeSet(pendingKey, pending);
    showSaveState();
  }

  function send(msg) {
    if (ws && ws.readyState === WebSocket.OPEN) {
      ws.send(JSON.stringify(msg));
      return true;
    }
    return false;
  }
  function nextId() {
    lastId = Math.max(Date.now(), lastId + 1);
    return lastId;
  }
  function sendPending() {
    for (const [f, p] of Object.entries(pending)) {
      if (p.dirty || !p.id) {
        p.id = nextId();
        p.ids.push(p.id);
        p.dirty = false;
      }
      if (!p.ids.length) p.ids.push(p.id);
      send({ type: "edit", file: f, text: p.text, id: p.id });
    }
    savePending();
  }

  // Model text edits: kept in browser storage from the first keystroke, sent 500 ms after
  // typing stops.
  editor.on("change", () => {
    if (programmatic || !file) return;
    const p = pending[file] || { id: 0, text: "", ids: [] };
    p.text = editor.getValue();
    p.dirty = true; // typed since the last send
    pending[file] = p;
    savePending();
    clearTimeout(debounce);
    debounce = setTimeout(() => {
      const q = pending[file];
      if (!q) return;
      q.id = nextId();
      q.ids.push(q.id);
      q.dirty = false;
      savePending();
      if (owner && send({ type: "edit", file, text: q.text, id: q.id })) editSentAt = performance.now();
    }, 500);
  });

  // Send the text pane's waiting edit now, so a builder action applies to the newest text.
  function flush() {
    clearTimeout(debounce);
    const q = file && pending[file];
    if (!q || !q.dirty) return;
    q.id = nextId();
    q.ids.push(q.id);
    q.dirty = false;
    savePending();
    if (owner) send({ type: "edit", file, text: q.text, id: q.id });
  }

  function setText(text) {
    programmatic = true;
    const cursor = editor.getCursor();
    editor.setValue(text);
    editor.setCursor(cursor);
    editor.clearHistory();
    programmatic = false;
  }

  // Diagnostics in the Checks tab and in the model text.
  function showDiagnostics(msg) {
    for (const m of diagMarks) m.clear ? m.clear() : editor.removeLineClass(m, "background", "cm-errline");
    diagMarks = [];
    editor.clearGutter("diag-gutter");
    const list = $("checks");
    list.innerHTML = "";
    const diags = msg.diagnostics || [];
    $("checks-label").textContent = diags.length ? `Checks (${diags.length})` : "Checks";
    if (!diags.length) {
      list.innerHTML = `<li class="row"><span class="muted">The model placed with no problems. ${msg.parts} parts.</span></li>`;
    }
    for (const d of diags) {
      const li = document.createElement("li");
      li.className = "row" + (d.line ? " click" : "");
      const word = d.severity === "error" ? "Error" : "Warning";
      li.innerHTML = `<span class="${d.severity === "error" ? "fail" : "warn"}"></span><span></span><span class="fix"></span>`;
      li.children[0].textContent = `${word}${d.line ? ", line " + d.line : ""} (${d.code})`;
      li.children[1].textContent = d.message;
      li.children[2].textContent = d.fix ? "Fix: " + d.fix : "";
      if (d.line) li.onclick = () => {
        editor.setCursor({ line: d.line - 1, ch: 0 });
        editor.scrollIntoView({ line: d.line - 1, ch: 0 }, 80);
        editor.focus();
      };
      list.appendChild(li);
      if (d.line && d.path && !d.path.includes(":")) {
        const ln = d.line - 1;
        if (d.severity === "error") diagMarks.push(editor.addLineClass(ln, "background", "cm-errline"));
        const g = document.createElement("span");
        g.className = "cm-errgutter";
        g.textContent = d.severity === "error" ? "x" : "!";
        g.title = d.message;
        editor.setGutterMarker(ln, "diag-gutter", g);
        const w = document.createElement("div");
        w.className = "cm-diag" + (d.severity === "error" ? "" : " warn");
        w.textContent = d.message + (d.fix ? " Fix: " + d.fix : "");
        diagMarks.push(editor.addLineWidget(ln, w));
      }
    }
    const note = $("view-note");
    note.hidden = !msg.kept_last;
    note.textContent = msg.message || "";
    if (msg.errors && document.querySelector('[data-tab="build"]').getAttribute("aria-selected") !== "true") {
      document.querySelector('[data-tab="build"] .dot').hidden = false;
    }
  }

  function markEdit() {
    if (editSentAt !== null) {
      window.studioTiming.edits.push(performance.now() - editSentAt);
      editSentAt = null;
    }
  }

  async function onMessage(msg) {
    switch (msg.type) {
      case "project": {
        owner = true;
        $("locked").hidden = true;
        $("work").hidden = false;
        $("project-name").textContent = msg.name;
        $("project-name").title = serverMode ? msg.name : msg.root;
        document.title = `${msg.name} - Robot Bench`;
        const pick = $("file-picker");
        pick.innerHTML = "";
        for (const f of msg.files) {
          const o = document.createElement("option");
          o.value = f;
          o.textContent = f === "robot.tdl.yaml" ? "Robot" : f;
          pick.appendChild(o);
        }
        pick.value = msg.file;
        pick.onchange = () => send({ type: "open_file", file: pick.value });
        pick.disabled = false;
        build.onFiles(msg);
        break;
      }
      case "file": {
        file = msg.file;
        $("file-picker").value = file;
        const p = pending[file];
        // Unsaved edits from before take the place of the file on disk.
        setText(p ? p.text : msg.text);
        if (p) sendPending();
        build.onFile(file);
        break;
      }
      case "saved": {
        const p = pending[msg.file];
        if (p) {
          p.ids = p.ids.filter((i) => i > msg.id);
          if (p.id === msg.id && !p.dirty) delete pending[msg.file];
        }
        savePending();
        break;
      }
      case "save_failed":
        setStatus(`Not saved: ${msg.message}`);
        break;
      case "placing":
        clearTimeout(placingTimer);
        placingTimer = setTimeout(() => ($("placing").hidden = false), 300);
        break;
      case "scene":
        await view.setScene(msg.instances);
        placed(msg);
        break;
      case "transforms":
        view.setTransforms(msg.m);
        placed(msg);
        break;
      case "diagnostics":
        placed(msg);
        break;
      case "locked":
        owner = false;
        $("locked-msg").textContent = msg.message;
        $("locked").hidden = false;
        $("work").hidden = true;
        break;
      case "release":
        sendPending();
        send({ type: "released" });
        break;
      case "released":
        owner = false;
        $("locked-msg").textContent = msg.message;
        $("locked").hidden = false;
        $("work").hidden = true;
        break;
      case "error":
        setStatus(msg.message);
        break;
      default:
        build.onMessage(msg);
    }
    for (const fn of studio.handlers) fn(msg);
  }

  function placed(msg) {
    clearTimeout(placingTimer);
    $("placing").hidden = true;
    showDiagnostics(msg);
    requestAnimationFrame(() => {
      if (window.studioTiming.sceneShownMs === null) window.studioTiming.sceneShownMs = performance.now();
      markEdit();
    });
  }

  $("take-over").onclick = () => send({ type: "take_over" });

  // Connection, with automatic retries every 3 s.
  let retry = null;
  function connect() {
    clearTimeout(retry);
    const proto = location.protocol === "https:" ? "wss" : "ws";
    ws = new WebSocket(`${proto}://${location.host}/ws?p=${encodeURIComponent(token)}&tab=${tab}`);
    ws.onopen = () => {
      connected = true;
      $("offline").hidden = true;
      simState("ready");
      showSaveState();
    };
    ws.onmessage = (e) => onMessage(JSON.parse(e.data));
    ws.onclose = () => {
      connected = false;
      owner = false;
      $("offline").hidden = false;
      $("file-picker").disabled = true;
      simState("stopped");
      showSaveState();
      retry = setTimeout(connect, 3000);
    };
  }
  $("reconnect").onclick = connect;
  connect();
}

if (token) projectScreen();
else startScreen();
