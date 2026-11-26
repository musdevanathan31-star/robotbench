// The Build tab: part palette, connector picking, the toolbar, and the Checks, Describe,
// Ports and Try tabs. The server does the work; this file sends actions and draws results.
// Message format: docs/build/builder.md.
import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";

const $ = (id) => document.getElementById(id);
const STUD = 0.008; // meters
const NEAR_PX = 60; // free connectors show this close to the cursor
const SNAP_PX = 12;
const KIND_COLOR = {
  pin_hole: 0x286ee6, axle_hole: 0xdc3c28, pin: 0x14963c, axle: 0xc87800, stud: 0x787878,
  antistud: 0x787878, ball: 0x009696, socket: 0x009696,
};
const HOLES = new Set(["pin_hole", "axle_hole"]);
const FITS = { // (male kind, female kind) pairs that join, as in tdl/assemble.py JOINTS
  pin: ["pin_hole"], axle: ["pin_hole", "axle_hole"], ball: ["socket"], stud: ["antistud", "pin_hole"],
};
const PIN_KINDS = new Set(["pin", "axle_pin", "axle"]);

function compatible(a, b) {
  // a: the new part's connector, b: a free connector on the model.
  if (b.extend) return HOLES.has(a.kind);
  if (HOLES.has(a.kind) && HOLES.has(b.kind)) return true;
  if (a.gender === "M" && b.gender === "F") return (FITS[a.kind] || []).includes(b.kind);
  if (a.gender === "F" && b.gender === "M") return (FITS[b.kind] || []).includes(a.kind);
  return false;
}

function vec(a) { return new THREE.Vector3(a[0], a[1], a[2]); }

function stationAlong(c, mx, my, project) {
  // The station on a male connector nearest the cursor, rounded to half studs.
  const a = project(vec(c.start));
  const end = vec(c.start).add(vec(c.a).multiplyScalar(c.studs * STUD));
  const b = project(end);
  const dx = b.x - a.x, dy = b.y - a.y;
  const len2 = dx * dx + dy * dy || 1;
  const t = Math.min(1, Math.max(0, ((mx - a.x) * dx + (my - a.y) * dy) / len2));
  return Math.round(t * c.studs * 2) / 2;
}

export class BuildUI {
  constructor(ctx) {
    this.ctx = ctx; // {view, editor, send, setText, dropPending, flush, file, setStatus}
    this.view = ctx.view;
    this.free = []; // free connectors on the model
    this.checks = [];
    this.devices = [];
    this.names = {};
    this.seq = 0;
    this.carry = null; // {part, info, conn, holes: []}
    this.selected = null; // instance id
    this.selectedDevice = null;
    this.showAll = false;
    this.tint = new Map(); // object -> original material
    this.labels = [];
    this.markers = new THREE.Group();
    this.view.scene.add(this.markers);
    this.ghost = null;
    this.robotGhost = null;
    this.mouse = null;
    this.snapped = null;
    this.paletteData = null;
    this.files = [];
    this.trying = null;
    this.describeWanted = false;
    this.setupPalette();
    this.setupToolbar();
    this.setupView();
    this.setupPanels();
    this.placeText();
    matchMedia("(min-width: 1900px)").addEventListener("change", () => this.placeText());
    const loop = () => {
      this.drawLabels();
      requestAnimationFrame(loop);
    };
    requestAnimationFrame(loop);
  }

  send(msg) { return this.ctx.send({ type: "build", ...msg }); }

  act(action, args = {}) {
    this.ctx.flush();
    this.send({ op: "act", action, args });
  }

  // --- layout -------------------------------------------------------------------------

  placeText() {
    // At 1920 the model text is its own column. At 1280 it is the right panel's Text tab.
    const wide = matchMedia("(min-width: 1900px)").matches;
    const pane = $("textpane");
    const target = wide ? $("area-build") : $("text-slot");
    if (wide) $("area-build").insertBefore(pane, document.querySelector("#area-build > .rightpanel"));
    else target.appendChild(pane);
    $("ptab-text").hidden = wide;
    if (wide && $("ptab-text").getAttribute("aria-selected") === "true") this.openTab("checks");
    this.ctx.editor.refresh();
  }

  openTab(name) {
    document.querySelectorAll("[data-ptab]").forEach((x) => x.setAttribute("aria-selected", String(x.dataset.ptab === name)));
    document.querySelectorAll("[data-pbody]").forEach((x) => (x.hidden = x.dataset.pbody !== name));
    if (name === "text") this.ctx.editor.refresh();
    if (name === "describe") this.askDescribe();
  }

  // --- palette ------------------------------------------------------------------------

  setupPalette() {
    $("pal-toggle").onclick = () => {
      const area = $("area-build");
      const closed = area.classList.toggle("pal-closed");
      $("pal-toggle").setAttribute("aria-expanded", String(!closed));
      $("pal-toggle").innerHTML = closed ? "&#9654;" : "&#9664;";
      $("pal-toggle").title = closed ? "Show the part list" : "Hide the part list";
    };
    $("pal-search").oninput = () => this.renderPalette();
  }

  renderPalette() {
    const list = $("pal-list");
    if (!this.paletteData) return;
    const q = $("pal-search").value.trim().toLowerCase();
    list.innerHTML = "";
    const used = new Set(this.usedParts || []);
    const groups = [];
    const all = this.paletteData.flatMap((g) => g.parts);
    if (used.size) groups.push({ name: "Used in this model", parts: all.filter((p) => used.has(p.name)) });
    groups.push(...this.paletteData);
    let shown = 0;
    for (const g of groups) {
      const parts = q ? g.parts.filter((p) => match(p, q)) : g.parts;
      if (!parts.length) continue;
      if (q && g.name === "Used in this model") continue;
      const d = document.createElement("details");
      d.open = !!q || g.name === "Used in this model";
      d.innerHTML = `<summary></summary><div class="pal-grid"></div>`;
      d.querySelector("summary").textContent = `${g.name} (${parts.length})`;
      const grid = d.querySelector(".pal-grid");
      d.addEventListener("toggle", () => d.open && fill(), { once: true });
      const fill = () => {
        if (grid.childElementCount) return;
        for (const p of parts) {
          const b = document.createElement("button");
          b.className = "pal-item";
          b.title = `${p.title} (${p.ldraw})`;
          b.setAttribute("aria-pressed", String(this.carry && this.carry.part === p.name));
          b.dataset.part = p.name;
          const img = document.createElement("img");
          img.alt = "";
          img.loading = "lazy";
          img.src = `/sheet/${encodeURIComponent(p.name)}.png`;
          img.onerror = () => img.remove();
          b.appendChild(img);
          b.appendChild(document.createTextNode(p.label));
          b.onclick = () => this.pick(p.name);
          grid.appendChild(b);
        }
      };
      if (d.open) fill();
      list.appendChild(d);
      shown += parts.length;
    }
    if (!shown) {
      const p = document.createElement("p");
      p.className = "muted";
      p.textContent = `No part matches '${$("pal-search").value}'. The catalog doesn't have every SPIKE Prime part yet.`;
      list.appendChild(p);
    }
    function match(p, q) {
      return p.name.includes(q) || p.label.toLowerCase().includes(q) || p.ldraw.toLowerCase().includes(q) ||
        p.title.toLowerCase().includes(q);
    }
  }

  // --- picking a part -----------------------------------------------------------------

  pick(part) {
    this.cancel();
    this.carry = { part, info: null, conn: null, holes: [] };
    this.send({ op: "part", part });
    document.querySelectorAll(".pal-item").forEach((b) => b.setAttribute("aria-pressed", String(b.dataset.part === part)));
    this.hint(this.empty ? "Click in the 3D view to put the first part down." : "Loading the part.");
  }

  cancel() {
    this.carry = null;
    if (this.ghost) this.view.scene.remove(this.ghost);
    this.ghost = null;
    this.snapped = null;
    this.markers.clear();
    $("pick-box").hidden = true;
    if (this.picker) this.picker.stop();
    document.querySelectorAll(".pal-item").forEach((b) => b.setAttribute("aria-pressed", "false"));
    this.hint(this.empty ? this.emptyText() : "");
  }

  emptyText() {
    const attach = this.ctx.file().startsWith("attachments/");
    if (attach && this.robotGhost) return "Pick a part, then click a connector on the robot to attach it.";
    return "Pick a part from the list on the left to start, or click Import to start from a driving base.";
  }

  hint(text, fail = false) {
    const h = $("build-hint");
    h.hidden = !text;
    h.textContent = text || "";
    h.classList.toggle("fail", fail);
  }

  async onPartInfo(msg) {
    if (!this.carry || this.carry.part !== msg.part) return;
    if (msg.error) {
      this.hint(msg.error, true);
      return;
    }
    this.carry.info = msg;
    const group = new THREE.Group();
    for (const b of msg.bodies) {
      const t = (await this.view.template(b.mesh)).clone();
      t.traverse((o) => {
        if (o.isMesh) {
          o.material = o.material.clone();
          o.material.transparent = true;
          o.material.opacity = 0.5;
          o.material.depthWrite = false;
        }
      });
      t.matrixAutoUpdate = false;
      t.matrix.fromArray(b.m);
      group.add(t);
    }
    if (!this.carry || this.carry.part !== msg.part) return;
    this.ghost = group;
    group.visible = false;
    this.view.scene.add(group);
    if (this.empty) {
      this.hint("Click in the 3D view to put the first part down.");
      return;
    }
    this.picker = this.picker || new PartPicker($("pick-canvas"), this.view);
    $("pick-title").textContent = msg.title ? msg.part : msg.part;
    $("pick-box").hidden = false;
    this.picker.show(msg, (c) => this.chooseConn(c));
    const pinLike = PIN_KINDS.has(msg.kind);
    this.hint(pinLike
      ? "Click a connector on the part in the box, or click a hole on the model to put it through the holes that line up there."
      : "Click a connector on the part in the box at the bottom left.");
  }

  chooseConn(c) {
    if (!this.carry) return;
    this.carry.conn = c;
    this.carry.at = c.at ?? null;
    $("pick-label").textContent = `${c.label} picked`;
    this.hint(`Now click a free connector on the model for ${c.label}. Esc puts the part back.`);
  }

  // --- the 3D view --------------------------------------------------------------------

  setupView() {
    const el = this.view.renderer.domElement;
    el.tabIndex = 0;
    el.setAttribute("aria-label", "3D view of the model");
    let down = null;
    el.addEventListener("pointerdown", (e) => (down = { x: e.clientX, y: e.clientY }));
    el.addEventListener("pointerup", (e) => {
      if (!down || Math.hypot(e.clientX - down.x, e.clientY - down.y) > 4 || e.button !== 0) return;
      this.click(e);
    });
    el.addEventListener("pointermove", (e) => {
      this.mouse = this.local(e);
      if (!this.moveQueued) {
        this.moveQueued = true;
        requestAnimationFrame(() => {
          this.moveQueued = false;
          this.updateMarkers();
        });
      }
    });
    el.addEventListener("pointerleave", () => {
      this.mouse = null;
      this.updateMarkers();
    });
    el.addEventListener("keydown", (e) => this.viewKey(e));
    document.addEventListener("keydown", (e) => this.globalKey(e));
  }

  local(e) {
    const r = this.view.renderer.domElement.getBoundingClientRect();
    return { x: e.clientX - r.left, y: e.clientY - r.top, w: r.width, h: r.height, shift: e.shiftKey };
  }

  project(v) {
    const el = this.view.renderer.domElement;
    const p = v.clone().project(this.view.camera);
    return { x: (p.x + 1) / 2 * el.clientWidth, y: (1 - p.y) / 2 * el.clientHeight, z: p.z };
  }

  near(radius) {
    if (!this.mouse) return [];
    const c = this.carry && this.carry.conn;
    const pinning = this.carry && !c && this.carry.info && PIN_KINDS.has(this.carry.info.kind);
    const out = [];
    for (const f of this.free) {
      if (c && !compatible(c, f)) continue;
      if (pinning && !HOLES.has(f.kind)) continue;
      const s = this.project(vec(f.p));
      if (s.z > 1) continue;
      const d = Math.hypot(s.x - this.mouse.x, s.y - this.mouse.y);
      if (this.showAll || d <= radius) out.push({ f, d, s });
    }
    out.sort((a, b) => a.d - b.d);
    return out;
  }

  updateMarkers() {
    this.markers.clear();
    this.snapped = null;
    const carrying = this.carry && this.carry.info && !this.empty;
    if (!carrying && !this.showAll) {
      if (this.ghost) this.ghost.visible = false;
      return;
    }
    const near = this.near(NEAR_PX);
    if (carrying && near.length && near[0].d <= SNAP_PX) this.snapped = near[0];
    for (const n of near.slice(0, 80)) {
      const big = this.snapped && n.f === this.snapped.f;
      const len = (big ? 2.2 : 1.4) * STUD;
      const arrow = new THREE.ArrowHelper(vec(n.f.a).normalize(), vec(n.f.p), len,
        KIND_COLOR[n.f.kind] ?? 0x333333, len * 0.35, len * 0.25);
      this.markers.add(arrow);
    }
    this.placeGhost();
  }

  placeGhost() {
    const g = this.ghost;
    if (!g) return;
    const c = this.carry && this.carry.conn;
    if (!c || !this.mouse) {
      g.visible = false;
      return;
    }
    g.visible = true;
    let target, axis;
    if (this.snapped) {
      target = vec(this.snapped.f.p);
      axis = vec(this.snapped.f.a).normalize();
    } else {
      target = this.cursorPoint();
      axis = null;
    }
    const q = new THREE.Quaternion();
    if (axis) q.setFromUnitVectors(vec(c.a).normalize(), axis);
    const p = vec(c.p).applyQuaternion(q);
    g.position.copy(target.sub(p));
    g.quaternion.copy(q);
  }

  cursorPoint() {
    const ray = new THREE.Raycaster();
    const m = this.mouse;
    ray.setFromCamera(new THREE.Vector2(m.x / m.w * 2 - 1, -(m.y / m.h) * 2 + 1), this.view.camera);
    if (this.view.model) {
      const hit = ray.intersectObject(this.view.model, true)[0];
      if (hit) return hit.point.clone();
    }
    const plane = new THREE.Plane(new THREE.Vector3(0, 1, 0), 0);
    const out = new THREE.Vector3();
    return ray.ray.intersectPlane(plane, out) ? out : this.view.controls.target.clone();
  }

  click(e) {
    const m = this.local(e);
    this.mouse = m;
    this.view.renderer.domElement.focus();
    if (this.carry && this.carry.info) {
      if (this.empty) {
        this.act("add_first", { part: this.carry.part, color: $("pal-color").value || null });
        return;
      }
      const near = this.near(SNAP_PX);
      const hit = near[0];
      const c = this.carry.conn;
      if (!hit) {
        this.hint(c ? "Click closer to a free connector on the model. Its arrow grows when the cursor is on it."
          : "Click a connector on the part in the box at the bottom left first.");
        return;
      }
      if (!c) {
        if (!PIN_KINDS.has(this.carry.info.kind)) {
          this.hint("Click a connector on the part in the box at the bottom left first.");
          return;
        }
        // A pin or axle through holes on the model.
        this.carry.holes.push(hit.f.ref);
        if (m.shift) {
          this.hint(`${this.carry.holes.length} hole(s) picked. Shift-click more holes, then press Enter.`);
          return;
        }
        this.sendPin();
        return;
      }
      const args = { part: this.carry.part, conn: c.name, target: hit.f.ref, color: $("pal-color").value || null };
      if (c.gender === "M" && c.kind === "axle") args.at = this.carry.at ?? null;
      if (hit.f.gender === "M" && hit.f.kind === "axle") args.at = stationAlong(hit.f, m.x, m.y, (v) => this.project(v));
      if (args.at === null) delete args.at;
      this.pending = { target: hit.f };
      this.act("connect", args);
      return;
    }
    // Not carrying: select a part.
    const id = this.pickPart(m);
    this.select(id);
  }

  sendPin() {
    const holes = this.carry.holes;
    this.carry.holes = [];
    this.act("pin", { holes, with_: this.carry.part });
  }

  pickPart(m) {
    if (!this.view.model) return null;
    const ray = new THREE.Raycaster();
    ray.setFromCamera(new THREE.Vector2(m.x / m.w * 2 - 1, -(m.y / m.h) * 2 + 1), this.view.camera);
    const hit = ray.intersectObject(this.view.model, true)[0];
    if (!hit) return null;
    let o = hit.object;
    while (o.parent && o.parent !== this.view.model) o = o.parent;
    return o.userData.id ? o.userData.id.split(".")[0] : null;
  }

  select(id) {
    this.selected = id;
    $("tb-delete").disabled = !id || id.startsWith("_") || id.includes("/");
    const dev = this.devices.find((d) => d.id === id);
    if (dev) this.selectedDevice = id;
    this.renderPorts();
    this.paint();
    if (id) this.ctx.setStatus(`${this.names[id] || id} '${id}' selected.`);
  }

  viewKey(e) {
    if (e.ctrlKey || e.metaKey || e.altKey) return;
    const k = e.key.toLowerCase();
    if (k === "r") this.act("rotate");
    else if (k === "f") this.act("flip");
    else if (k === "s") this.act("spin");
    else if (k === "c") this.toggleConnectors();
    else if (k === "t") this.openTab("try");
    else if (e.key === "Delete") this.deletePart();
    else if (e.key === "Enter" && this.carry && this.carry.holes.length) this.sendPin();
    else return;
    e.preventDefault();
  }

  globalKey(e) {
    if ($("area-build").hidden) return;
    const inText = e.target.closest && e.target.closest(".CodeMirror, input, select, textarea");
    if (e.key === "Escape" && this.carry) {
      this.cancel();
      e.preventDefault();
      return;
    }
    if (inText || !(e.ctrlKey || e.metaKey)) return;
    const k = e.key.toLowerCase();
    if (k === "z" && !e.shiftKey) this.act("undo");
    else if (k === "y" || (k === "z" && e.shiftKey)) this.act("redo");
    else return;
    e.preventDefault();
  }

  toggleConnectors() {
    this.showAll = !this.showAll;
    $("tb-conn").setAttribute("aria-pressed", String(this.showAll));
    this.updateMarkers();
  }

  // --- toolbar ------------------------------------------------------------------------

  setupToolbar() {
    $("tb-undo").onclick = () => this.act("undo");
    $("tb-redo").onclick = () => this.act("redo");
    $("tb-rotate").onclick = () => this.act("rotate");
    $("tb-flip").onclick = () => this.act("flip");
    $("tb-spin").onclick = () => this.act("spin");
    $("tb-prev").onclick = () => this.act("fit", { step: -1 });
    $("tb-next").onclick = () => this.act("fit", { step: 1 });
    $("tb-with").onchange = () => this.act("set_with", { part: $("tb-with").value });
    $("tb-delete").onclick = () => this.deletePart();
    $("tb-conn").onclick = () => this.toggleConnectors();
    $("tb-robot").onclick = () => this.toggleRobot();
    $("tb-import").onclick = () => this.importFile();
    $("pick-cancel").onclick = () => this.cancel();
  }

  deletePart(confirmed = false) {
    if (!this.selected) return;
    this.act("delete_part", { pid: this.selected, confirm: confirmed });
  }

  showFits(f) {
    if (!f) return;
    const axes = new Set(f.axes || []);
    const known = f.of !== null && f.of !== undefined;
    $("tb-rotate").disabled = !axes.has("angle") || (known && f.of < 2);
    $("tb-flip").disabled = !axes.has("side") || (known && f.of < 2);
    $("tb-spin").disabled = !axes.has("spin") || (known && f.of < 2);
    $("tb-prev").disabled = $("tb-next").disabled = !known || f.of < 2;
    $("tb-fit").textContent = !axes.size ? "Fit" : known ? `Fit ${f.n} of ${f.of}` : "Fit 1 of ...";
    this.showRow2();
  }

  showWith(stmtIsJoin) {
    $("tb-with-label").hidden = !stmtIsJoin;
    this.showRow2();
  }

  // The "Last connection" row shows only while it has something to change.
  showRow2() {
    const off = ["tb-rotate", "tb-flip", "tb-spin", "tb-prev"].every((id) => $(id).disabled);
    $("tb-row2").hidden = off && $("tb-with-label").hidden;
  }

  onFiles(msg) {
    this.files = msg.files;
    const pick = $("file-picker");
    for (const [value, label] of [["", "---"], ["@new", "New attachment"], ["@library", "Add from library"]]) {
      const o = document.createElement("option");
      o.value = value;
      o.textContent = label;
      if (!value) o.disabled = true;
      pick.appendChild(o);
    }
    for (const o of pick.options) {
      if (o.value.startsWith("attachments/")) o.textContent = "Attachment: " + o.value.slice(12).replace(".tdl.yaml", "");
      if (o.value.startsWith("pieces/")) o.textContent = "Piece: " + o.value.slice(7).replace(".tdl.yaml", "");
    }
    pick.onchange = () => {
      const v = pick.value;
      if (v === "@new") {
        const name = prompt("Name of the new attachment", "M12 hook");
        pick.value = this.ctx.file();
        if (name) this.send({ op: "new_file", folder: "attachments", name });
      } else if (v === "@library") {
        pick.value = this.ctx.file();
        this.addFromLibrary();
      } else {
        this.ctx.send({ type: "open_file", file: v });
      }
    };
  }

  onFile(file) {
    this.cancel();
    this.selected = null;
    const attach = file !== "robot.tdl.yaml";
    $("tb-robot").disabled = !attach;
    if (!attach && this.robotGhost) this.toggleRobot(false);
    else if (attach && $("tb-robot").getAttribute("aria-pressed") === "true") this.send({ op: "ghost", file: "robot.tdl.yaml" });
  }

  toggleRobot(force) {
    const on = force ?? $("tb-robot").getAttribute("aria-pressed") !== "true";
    $("tb-robot").setAttribute("aria-pressed", String(on));
    if (on) this.send({ op: "ghost", file: "robot.tdl.yaml" });
    else if (this.robotGhost) {
      this.view.scene.remove(this.robotGhost);
      this.robotGhost = null;
    }
  }

  async onGhost(msg) {
    if (this.robotGhost) this.view.scene.remove(this.robotGhost);
    const group = new THREE.Group();
    const mat = new THREE.MeshStandardMaterial({ color: 0x9aa1a9, transparent: true, opacity: 0.25, depthWrite: false });
    for (const inst of msg.instances) {
      const o = (await this.view.template(inst.mesh)).clone();
      o.traverse((x) => { if (x.isMesh) x.material = mat; });
      o.matrixAutoUpdate = false;
      o.matrix.fromArray(inst.m);
      group.add(o);
    }
    this.robotGhost = group;
    this.view.scene.add(group);
  }

  importFile() {
    this.send({ op: "library", kind: "import" });
  }

  addFromLibrary() {
    this.send({ op: "library", kind: "attachment" });
  }

  onLibrary(msg) {
    const dlg = $("chooser");
    const attach = msg.kind === "attachment";
    $("chooser-title").textContent = attach ? "Add an attachment from the library" : "Import a model file";
    $("chooser-note").textContent = attach
      ? "The file is copied into the project's attachments folder and opened."
      : "The model is copied into the project's library folder and added to this file as a subassembly.";
    const list = $("chooser-list");
    list.replaceChildren();
    if (!msg.items.length) {
      const li = document.createElement("li");
      li.textContent = "The library has no models of this kind.";
      list.appendChild(li);
    }
    for (const item of msg.items) {
      const li = document.createElement("li");
      li.className = "row";
      const b = document.createElement("button");
      b.textContent = item.label;
      b.onclick = () => {
        dlg.close();
        this.send({ op: attach ? "add_attachment" : "import", key: item.key });
      };
      li.appendChild(b);
      list.appendChild(li);
    }
    $("chooser-cancel").onclick = () => dlg.close();
    dlg.showModal();
  }

  // --- server messages ----------------------------------------------------------------

  onMessage(msg) {
    switch (msg.type) {
      case "palette":
        this.paletteData = msg.groups;
        this.renderPalette();
        return true;
      case "part_info":
        this.onPartInfo(msg);
        return true;
      case "text":
        this.ctx.dropPending(msg.file);
        if (msg.file === this.ctx.file()) this.ctx.setText(msg.text);
        return true;
      case "act_result":
        this.onResult(msg);
        return true;
      case "fits":
        this.showFits(msg);
        return true;
      case "build_info":
        this.onInfo(msg);
        return true;
      case "build_checks":
        if (msg.seq < this.seq || msg.file !== this.ctx.file()) return true;
        if (msg.checks) this.showChecks(msg.checks, false);
        else $("checks-state").textContent = msg.error || "";
        return true;
      case "build_describe":
        if (msg.seq < this.seq) return true;
        this.showDescribe(msg.describe, msg.error);
        return true;
      case "pose":
        this.view.setTransforms(msg.m);
        return true;
      case "try_state":
        this.onTryState(msg);
        return true;
      case "ghost":
        this.onGhost(msg);
        return true;
      case "library":
        this.onLibrary(msg);
        return true;
    }
    return false;
  }

  onResult(msg) {
    if (msg.history) {
      $("tb-undo").disabled = !msg.history.undo;
      $("tb-redo").disabled = !msg.history.redo;
    }
    if (msg.fits) this.showFits(msg.fits);
    if (msg.confirm) {
      const also = msg.confirm.also.map((id) => `${this.names[id] || id} '${id}'`).join(", ");
      if (confirm(`Deleting '${msg.confirm.part}' also deletes the parts held only by it: ${also}. Delete them all?`)) {
        this.deletePart(true);
      }
      return;
    }
    if (!msg.ok) {
      this.hint(msg.message, true);
      if (this.carry && this.carry.holes) this.carry.holes = [];
      return;
    }
    const placing = ["connect", "pin", "add_first"].includes(msg.action);
    this.showWith(!!msg.join);
    if (placing) {
      this.cancel();
      if (msg.part) this.selected = msg.part;
    }
    if (msg.action === "delete_part") this.select(null);
    this.hint(msg.message || "");
    if (msg.message) setTimeout(() => this.hint(""), 6000);
  }

  onInfo(msg) {
    if (msg.file !== this.ctx.file() || msg.seq < this.seq) return;
    this.seq = msg.seq;
    if (msg.error) {
      $("checks-state").textContent = msg.error;
      return;
    }
    this.free = msg.connectors || [];
    this.devices = msg.devices || [];
    this.names = msg.names || {};
    this.usedParts = msg.used || [];
    this.empty = msg.empty;
    if (msg.history) {
      $("tb-undo").disabled = !msg.history.undo;
      $("tb-redo").disabled = !msg.history.redo;
    }
    this.showFits(msg.fits);
    this.deviceProblems = msg.device_problems || [];
    this.showChecks(msg.checks || [], true);
    this.renderPorts();
    this.renderTry();
    if (!this.paletteData) this.send({ op: "palette" });
    if (this.empty && !this.carry) this.hint(this.emptyText());
    else if (!this.carry && $("build-hint").textContent === this.emptyText()) this.hint("");
    if (!$("area-build").hidden && document.querySelector('[data-ptab="describe"]').getAttribute("aria-selected") === "true") {
      this.askDescribe();
    } else {
      $("describe-summary").textContent = "Working out the summary.";
      this.describeStale = true;
    }
    this.updateMarkers();
  }

  // --- Checks tab ---------------------------------------------------------------------

  showChecks(rows, pending) {
    this.checks = rows;
    const list = $("checks");
    list.innerHTML = "";
    $("checks-label").textContent = rows.length ? `Checks (${rows.length})` : "Checks";
    $("checks-state").textContent = pending ? "Checking overlaps and mechanisms." : "";
    if (!rows.length && !pending) {
      list.innerHTML = `<li class="row"><span class="muted">No problems found.</span></li>`;
    }
    for (const r of rows) {
      const li = document.createElement("li");
      li.className = "row click";
      const word = r.severity === "error" ? "Error" : "Warning";
      const head = document.createElement("span");
      head.className = r.severity === "error" ? "fail" : "warn";
      const names = r.parts.map((id) => `${this.names[id] || id}`).join(", ");
      head.textContent = `${word}${names ? ": " + names : ""}`;
      const text = document.createElement("span");
      text.textContent = r.message;
      li.append(head, text);
      const more = document.createElement("div");
      more.hidden = true;
      more.className = "details-line";
      if (r.fix) {
        const fix = document.createElement("div");
        fix.className = "fix";
        fix.textContent = "Fix: " + r.fix;
        more.appendChild(fix);
      }
      if (r.line && !(r.path || "").includes(":")) {
        const link = document.createElement("button");
        link.className = "link";
        link.textContent = `Show in model text, line ${r.line}`;
        link.onclick = (e) => {
          e.stopPropagation();
          if (!matchMedia("(min-width: 1900px)").matches) this.openTab("text");
          const ed = this.ctx.editor;
          ed.setCursor({ line: r.line - 1, ch: 0 });
          ed.scrollIntoView({ line: r.line - 1, ch: 0 }, 80);
          ed.focus();
        };
        more.appendChild(link);
      }
      li.appendChild(more);
      li.tabIndex = 0;
      li.onclick = () => {
        const open = more.hidden;
        list.querySelectorAll(".row").forEach((x) => x.classList.remove("sel"));
        list.querySelectorAll(".details-line").forEach((x) => (x.hidden = true));
        more.hidden = !open;
        li.classList.toggle("sel", open);
        this.focusRow = open ? r : null;
        this.paint();
      };
      li.onkeydown = (e) => { if (e.key === "Enter") li.onclick(); };
      list.appendChild(li);
    }
    if (rows.some((r) => r.severity === "error") && document.querySelector('[data-tab="build"]').getAttribute("aria-selected") !== "true") {
      document.querySelector('[data-tab="build"] .dot').hidden = false;
    }
    this.focusRow = null;
    this.paint();
  }

  // Colors: overlapping parts and the parts of an open check row are red, the selected part
  // is blue. Every red part also gets a text label, so color is never the only cue.
  paint() {
    for (const [o, mat] of this.tint) o.material = mat;
    this.tint.clear();
    this.labels = [];
    const red = new Set();
    for (const r of this.checks) {
      if (r.code === "E301") {
        r.parts.forEach((p) => red.add(p));
        const [a, b] = r.parts;
        const where = r.at ? vec(r.at) : null;
        this.labels.push({ at: where, ids: r.parts, text: `${this.names[a] || a} '${a}' overlaps ${this.names[b] || b} '${b}'`, cls: "fail" });
      }
    }
    if (this.focusRow) {
      this.focusRow.parts.forEach((p) => red.add(p));
      if (this.focusRow.code !== "E301") {
        for (const p of this.focusRow.parts) this.labels.push({ at: null, ids: [p], text: `${this.names[p] || p} '${p}'`, cls: "fail" });
      }
    }
    const redMat = new THREE.MeshStandardMaterial({ color: 0xd03a30 });
    const selMat = new THREE.MeshStandardMaterial({ color: 0x4a86e8 });
    for (const [id, obj] of this.view.objects) {
      const pid = id.split(".")[0];
      const mat = pid === this.selected ? selMat : red.has(pid) ? redMat : null;
      if (!mat) continue;
      obj.traverse((o) => {
        if (o.isMesh) {
          this.tint.set(o, o.material);
          o.material = mat;
        }
      });
    }
  }

  drawLabels() {
    const box = $("labels3d");
    const want = [...this.labels];
    if (this.carry && this.carry.conn && this.snapped) {
      want.push({ at: vec(this.snapped.f.p), text: `${this.snapped.f.label} of '${this.snapped.f.ref.split(".")[0]}'`, cls: "conn" });
    }
    while (box.childElementCount < want.length) box.appendChild(document.createElement("div"));
    while (box.childElementCount > want.length) box.lastChild.remove();
    want.forEach((l, i) => {
      const el = box.children[i];
      let at = l.at;
      if (!at && l.ids) {
        const o = this.view.objects.get(l.ids[0]);
        if (o) at = new THREE.Box3().setFromObject(o).getCenter(new THREE.Vector3());
      }
      if (!at) {
        el.hidden = true;
        return;
      }
      const s = this.project(at);
      el.hidden = s.z > 1;
      el.className = "label3d " + (l.cls || "");
      el.textContent = l.text;
      el.style.left = `${s.x}px`;
      el.style.top = `${s.y}px`;
    });
  }

  // --- Describe tab -------------------------------------------------------------------

  setupPanels() {
    document.querySelectorAll("[data-ptab]").forEach((b) => (b.onclick = () => this.openTab(b.dataset.ptab)));
    $("describe-more").onclick = () => {
      const open = $("describe-details").hidden;
      $("describe-details").hidden = !open;
      $("describe-more").setAttribute("aria-expanded", String(open));
    };
    $("try-reset").onclick = () => this.send({ op: "try", cmd: "reset" });
  }

  askDescribe() {
    this.describeStale = false;
    $("describe-summary").textContent = "Working out the summary.";
    this.send({ op: "describe" });
  }

  showDescribe(d, error) {
    if (!d) {
      $("describe-summary").textContent = error || "No summary.";
      return;
    }
    $("describe-summary").textContent = d.summary;
    $("describe-details").textContent = d.details.join("\n");
  }

  // --- Ports tab ----------------------------------------------------------------------


  renderPorts() {
    const hub = $("hub-ports");
    hub.innerHTML = "";
    const on = {};
    for (const d of this.devices) if (d.port) on[d.port] = d;
    for (const letter of "ABCDEF") {
      const b = document.createElement("button");
      const d = on[letter];
      b.innerHTML = `<b></b><span class="muted"></span>`;
      b.querySelector("b").textContent = letter;
      b.querySelector(".muted").textContent = d ? d.id : "Empty";
      b.setAttribute("aria-label", `Port ${letter}, ${d ? d.id : "empty"}`);
      b.onclick = () => {
        if (!this.selectedDevice) {
          $("ports-note").textContent = "Click a motor or sensor first, in the 3D view or in the list below.";
          return;
        }
        this.act("set_port", { letter, device: this.selectedDevice });
      };
      hub.appendChild(b);
    }
    const probs = $("ports-problems");
    probs.innerHTML = "";
    for (const p of this.deviceProblems || []) {
      const li = document.createElement("li");
      li.className = "row";
      li.innerHTML = `<span class="warn"></span>`;
      li.firstChild.textContent = p;
      probs.appendChild(li);
    }
    const list = $("ports-devices");
    list.innerHTML = "";
    if (!this.devices.length) list.innerHTML = `<li class="row"><span class="muted">No motors or sensors in this file.</span></li>`;
    const sorted = [...this.devices].sort((a, b) => (a.port || "Z").localeCompare(b.port || "Z"));
    for (const d of sorted) {
      const li = document.createElement("li");
      li.className = "row click" + (d.id === this.selectedDevice ? " sel" : "");
      li.tabIndex = 0;
      const head = document.createElement("span");
      head.textContent = `${d.id}, ${d.kind}`;
      const port = document.createElement("span");
      port.className = "muted";
      port.textContent = d.port ? `Port ${d.port}` : "No port";
      li.append(head, port);
      if (d.port) {
        const off = document.createElement("button");
        off.className = "link";
        off.textContent = "Take off the port";
        off.onclick = (e) => {
          e.stopPropagation();
          this.act("set_port", { letter: null, device: d.id });
        };
        li.appendChild(off);
      }
      li.onclick = () => {
        this.selectedDevice = d.id;
        this.select(d.id);
        $("ports-note").textContent = `Now click a port letter for '${d.id}'.`;
      };
      li.onkeydown = (e) => { if (e.key === "Enter") li.onclick(); };
      list.appendChild(li);
    }
  }

  // --- Try tab ------------------------------------------------------------------------

  renderTry() {
    const list = $("try-motors");
    list.innerHTML = "";
    const motors = this.devices.filter((d) => d.kind === "motor");
    if (!motors.length) list.innerHTML = `<li class="row"><span class="muted">No motors in this file.</span></li>`;
    motors.sort((a, b) => (a.port || "Z").localeCompare(b.port || "Z"));
    for (const d of motors) {
      const li = document.createElement("li");
      li.className = "row";
      const head = document.createElement("span");
      head.textContent = d.port ? `Port ${d.port}, ${d.id}` : `${d.id}, no port`;
      const row = document.createElement("div");
      row.className = "try-row";
      const speed = document.createElement("input");
      speed.type = "number";
      speed.value = "180";
      speed.min = "1";
      speed.max = "1100";
      speed.setAttribute("aria-label", `Speed of ${d.id} in degrees per second`);
      const go = (cmd) => this.send({ op: "try", motor: d.id, cmd, speed: Number(speed.value) || 180 });
      for (const [label, cmd] of [["-90", "-90"], ["+90", "+90"], ["Run", "run"], ["Stop", "stop"]]) {
        const b = document.createElement("button");
        b.textContent = label;
        b.onclick = () => go(cmd);
        row.appendChild(b);
      }
      const unit = document.createElement("span");
      unit.className = "muted";
      unit.textContent = "deg/s";
      row.append(speed, unit);
      li.append(head, row);
      list.appendChild(li);
    }
  }

  onTryState(msg) {
    if (msg.running) $("try-state").textContent = `Turning '${msg.running}'.`;
    else if (msg.message) $("try-state").textContent = msg.message;
    else if (msg.angles) {
      $("try-state").textContent = Object.entries(msg.angles).map(([m, a]) => `'${m}' at ${Math.round(a)} degrees`).join(", ");
    }
    if (msg.locked) {
      this.focusRow = { parts: [msg.locked], code: "lock" };
      this.paint();
    }
  }
}

// The new part in a small view of its own, where the student clicks one of its connectors.
class PartPicker {
  constructor(el, main) {
    this.el = el;
    this.main = main;
    this.renderer = new THREE.WebGLRenderer({ antialias: true });
    this.renderer.setPixelRatio(window.devicePixelRatio);
    el.appendChild(this.renderer.domElement);
    this.scene = new THREE.Scene();
    this.scene.background = new THREE.Color(0xffffff);
    this.scene.add(new THREE.HemisphereLight(0xffffff, 0x888888, 1.8));
    const key = new THREE.DirectionalLight(0xffffff, 2);
    key.position.set(-1, 2, 1.5);
    this.scene.add(key);
    this.camera = new THREE.PerspectiveCamera(30, 1, 0.001, 10);
    this.controls = new OrbitControls(this.camera, this.renderer.domElement);
    this.group = new THREE.Group();
    this.scene.add(this.group);
    this.marks = new THREE.Group();
    this.scene.add(this.marks);
    this.conns = [];
    this.hover = null;
    this.onPick = null;
    this.running = false;
    const dom = this.renderer.domElement;
    dom.tabIndex = 0;
    dom.setAttribute("aria-label", "The new part. Click one of its connectors.");
    let down = null;
    dom.addEventListener("pointerdown", (e) => (down = { x: e.clientX, y: e.clientY }));
    dom.addEventListener("pointermove", (e) => this.move(e));
    dom.addEventListener("pointerup", (e) => {
      if (!down || Math.hypot(e.clientX - down.x, e.clientY - down.y) > 4) return;
      this.move(e);
      if (this.hover && this.hover.kind === "axle" && this.hover.gender === "M") {
        const r = this.renderer.domElement.getBoundingClientRect();
        const proj = (v) => {
          const p = v.clone().project(this.camera);
          return { x: (p.x + 1) / 2 * r.width, y: (1 - p.y) / 2 * r.height };
        };
        this.hover.at = stationAlong(this.hover, e.clientX - r.left, e.clientY - r.top, proj);
      }
      if (this.hover && this.onPick) {
        this.chosen = this.hover;
        this.drawMarks();
        this.onPick(this.hover);
      }
    });
    // Keyboard: Tab into the box, then the arrow keys step through the connectors and Enter picks one.
    dom.addEventListener("keydown", (e) => {
      if (!this.conns.length) return;
      const i = this.conns.indexOf(this.hover);
      if (e.key === "ArrowRight" || e.key === "ArrowDown") this.hover = this.conns[(i + 1) % this.conns.length];
      else if (e.key === "ArrowLeft" || e.key === "ArrowUp") this.hover = this.conns[(i - 1 + this.conns.length) % this.conns.length];
      else if (e.key === "Enter" && this.hover) {
        this.chosen = this.hover;
        this.onPick(this.hover);
      } else return;
      e.preventDefault();
      this.drawMarks();
      $("pick-label").textContent = this.hover ? this.hover.label : "";
    });
  }

  async show(info, onPick) {
    this.onPick = onPick;
    this.conns = info.connectors;
    this.hover = null;
    this.chosen = null;
    this.group.clear();
    for (const b of info.bodies) {
      const t = (await this.main.template(b.mesh)).clone();
      t.matrixAutoUpdate = false;
      t.matrix.fromArray(b.m);
      this.group.add(t);
    }
    const w = this.el.clientWidth || 240, h = this.el.clientHeight || 180;
    this.renderer.setSize(w, h, false);
    this.camera.aspect = w / h;
    this.camera.updateProjectionMatrix();
    this.group.updateMatrixWorld(true);
    const box = new THREE.Box3().setFromObject(this.group);
    for (const c of this.conns) box.expandByPoint(vec(c.p));
    const c = box.getCenter(new THREE.Vector3());
    const r = Math.max(0.01, box.getSize(new THREE.Vector3()).length()) * 1.7;
    this.controls.target.copy(c);
    this.camera.position.copy(c).add(new THREE.Vector3(1, 0.9, 1.2).normalize().multiplyScalar(r));
    this.camera.near = r / 100;
    this.camera.far = r * 20;
    this.camera.updateProjectionMatrix();
    $("pick-label").textContent = "Click a connector, or Tab here and use the arrow keys.";
    this.drawMarks();
    if (!this.running) {
      this.running = true;
      this.renderer.setAnimationLoop(() => {
        this.controls.update();
        this.renderer.render(this.scene, this.camera);
      });
    }
  }

  stop() {
    this.running = false;
    this.renderer.setAnimationLoop(null);
  }

  drawMarks() {
    this.marks.clear();
    for (const c of this.conns) {
      const big = c === this.hover || c === this.chosen;
      const len = (big ? 1.8 : 1.1) * STUD;
      this.marks.add(new THREE.ArrowHelper(vec(c.a).normalize(), vec(c.p), len, KIND_COLOR[c.kind] ?? 0x333333, len * 0.35, len * 0.25));
    }
  }

  move(e) {
    const r = this.renderer.domElement.getBoundingClientRect();
    const x = e.clientX - r.left, y = e.clientY - r.top;
    let best = null, bd = 14;
    for (const c of this.conns) {
      const p = vec(c.p).project(this.camera);
      const sx = (p.x + 1) / 2 * r.width, sy = (1 - p.y) / 2 * r.height;
      const d = Math.hypot(sx - x, sy - y);
      if (d < bd) {
        bd = d;
        best = c;
      }
    }
    if (best !== this.hover) {
      this.hover = best;
      this.drawMarks();
      $("pick-label").textContent = best ? best.label : this.chosen ? `${this.chosen.label} picked` : "";
    }
  }
}
