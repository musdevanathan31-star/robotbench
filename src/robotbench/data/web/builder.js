// The Build tab: part palette, connector picking, the toolbar, and the Checks, Describe,
// Ports and Try tabs. The server does the work; this file sends actions and draws results.
// Message format: docs/build/builder.md.
import * as THREE from "three";
import { OrbitControls } from "three/addons/controls/OrbitControls.js";

const $ = (id) => document.getElementById(id);
const STUD = 0.008; // meters
const NEAR_PX = 60; // free connectors show this close to the cursor
const SNAP_PX = 16;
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
    this.robotConns = []; // the robot's holes and pegs an attachment can hook onto
    this.robotOff = false; // the student turned Show robot off
    this.mount = null; // Put on robot in progress: {conn} once the attachment's hole is picked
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
    // The 3D view is shared by the tabs: the faded robot and the markers show only in Build.
    if (window.studio) window.studio.onTab.push((name) => this.onTabChange(name));
    const loop = () => {
      this.drawLabels();
      // Try draws the robot and attachment in its own group. A model the view swaps in
      // meanwhile (a placement that finished late) stays hidden until Try closes.
      if (this.tryGroup && this.view.model && this.view.model.visible) this.view.model.visible = false;
      requestAnimationFrame(loop);
    };
    requestAnimationFrame(loop);
    setInterval(() => this.checkLow(), 700);
  }

  send(msg) { return this.ctx.send({ type: "build", ...msg }); }

  onTabChange(name) {
    const here = name === "build";
    this.markers.visible = here;
    if (this.robotGhost) this.robotGhost.visible = here;
    if (this.ghost && !here) this.ghost.visible = false;
    if (!here && (this.carry || this.mount)) this.cancel();
    if (!here) this.tryClose();
    else if (this.tryPanelOpen()) this.tryOpen();
    if (here) this.frameWithRobot();
  }

  act(action, args = {}) {
    this.ctx.flush();
    this.send({ op: "act", action, args });
  }

  // --- layout -------------------------------------------------------------------------

  placeText() {
    // The model text is for coaches: it shows only with More > Show the model text. Then at
    // 1920 it is its own column, and at 1280 it is the right panel's Text tab.
    const coach = this.coachText();
    $("tb-text").setAttribute("aria-pressed", String(coach));
    $("area-build").classList.toggle("no-text", !coach);
    const wide = coach && matchMedia("(min-width: 1900px)").matches;
    const pane = $("textpane");
    if (wide) $("area-build").insertBefore(pane, document.querySelector("#area-build > .rightpanel"));
    else $("text-slot").appendChild(pane);
    $("ptab-text").hidden = wide || !coach;
    if ($("ptab-text").hidden && $("ptab-text").getAttribute("aria-selected") === "true") this.openTab("checks");
    this.ctx.editor.refresh();
  }

  coachText() {
    try {
      const v = localStorage.getItem("studio:coach-text");
      if (v !== null) return v === "1";
    } catch (e) { /* no browser storage: the choice made on this page */ }
    return !!this._coach;
  }

  setCoachText(on) {
    try {
      localStorage.setItem("studio:coach-text", on ? "1" : "0");
    } catch (e) { /* the setting lasts until the page reloads */ }
    this._coach = on;
    this.placeText();
    if (on && !matchMedia("(min-width: 1900px)").matches) this.openTab("text");
  }

  openTab(name) {
    document.querySelectorAll("[data-ptab]").forEach((x) => x.setAttribute("aria-selected", String(x.dataset.ptab === name)));
    document.querySelectorAll("[data-pbody]").forEach((x) => (x.hidden = x.dataset.pbody !== name));
    if (name === "text") this.ctx.editor.refresh();
    if (name === "describe") this.askDescribe();
    if (name === "try") this.tryOpen();
    else this.tryClose();
  }

  tryPanelOpen() {
    return document.querySelector('[data-ptab="try"]').getAttribute("aria-selected") === "true";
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
          b.title = p.label;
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

  label(part) {
    // The part list's name for a part, such as "Beam 9".
    for (const g of this.paletteData || []) {
      const p = g.parts.find((x) => x.name === part);
      if (p) return p.label;
    }
    return part;
  }

  isAttachment() {
    return this.ctx.file().startsWith("attachments/");
  }

  // The first part of an empty attachment goes straight onto the robot when it shows.
  onRobotFirst() {
    return this.empty && this.isAttachment() && !!this.robotGhost;
  }

  pick(part) {
    this.cancel();
    this.carry = { part, info: null, conn: null, holes: [] };
    this.send({ op: "part", part });
    document.querySelectorAll(".pal-item").forEach((b) => b.setAttribute("aria-pressed", String(b.dataset.part === part)));
    this.hint(this.empty && !this.onRobotFirst() ? "Click in the 3D view to put the first part down." : "Getting the part.");
  }

  cancel() {
    this.carry = null;
    this.mount = null;
    $("tb-mount").setAttribute("aria-pressed", "false");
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
    if (this.isAttachment() && this.robotGhost) return "Pick a part, then click a hole on the robot to join it.";
    return "Pick a part from the list on the left to start. To start from a driving base, click More, then Copy a robot or attachment from a file.";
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
    if (this.empty && !this.onRobotFirst()) {
      this.hint("Click in the 3D view to put the first part down.");
      return;
    }
    this.picker = this.picker || new PartPicker($("pick-canvas"), this.view);
    $("pick-title").textContent = this.label(msg.part);
    $("pick-box").hidden = false;
    const pinLike = PIN_KINDS.has(msg.kind) && !this.onRobotFirst();
    // Start with the end hole picked, so the student can click straight on the model.
    const first = pinLike ? null
      : msg.connectors.find((c) => c.name === "hole[1]") || msg.connectors.find((c) => c.gender === "F") || msg.connectors[0];
    await this.picker.show(msg, (c) => this.chooseConn(c), first);
    if (first) this.chooseConn(first, true);
    else this.hint("Click a hole on your model. The pin goes through the holes that line up there. To pick which end goes in, click it in the box.");
  }

  chooseConn(c, auto = false) {
    if (!this.carry) return;
    this.carry.conn = c;
    this.carry.at = c.at ?? null;
    $("pick-label").textContent = `${c.label} picked. Click another hole in this box to change it.`;
    const where = this.onRobotFirst() ? "on the robot" : "on your model";
    this.hint(`Now click the hole ${where} where ${c.label} goes.` +
      (auto ? " To join by another hole, click it in the box first." : " Esc puts the part back."));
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

  // The connectors a click can land on now: the attachment's own while Put on robot waits
  // for its hole, the robot's once it has one or while the first part goes on the robot,
  // and the model's otherwise. Each with whether it fits the connector in hand.
  targets() {
    if (this.mount) {
      return this.mount.conn ? { list: this.robotConns, c: this.mount.conn } : { list: this.free.filter((f) => !f.extend), c: null };
    }
    const c = this.carry && this.carry.conn;
    if (this.carry && this.onRobotFirst()) return { list: c ? this.robotConns : [], c };
    return { list: this.free, c };
  }

  near(radius) {
    if (!this.mouse) return [];
    const { list, c } = this.targets();
    const pinning = this.carry && !c && this.carry.info && PIN_KINDS.has(this.carry.info.kind);
    const out = [];
    for (const f of list) {
      if (c && !compatible(c, f)) continue;
      if (pinning && !HOLES.has(f.kind)) continue;
      const s = this.project(vec(f.p));
      if (s.z > 1) continue;
      const d = Math.hypot(s.x - this.mouse.x, s.y - this.mouse.y);
      if ((this.showAll && !this.mount && !this.onRobotFirst()) || d <= radius) out.push({ f, d, s });
    }
    out.sort((a, b) => a.d - b.d);
    return out;
  }

  updateMarkers() {
    this.markers.clear();
    this.snapped = null;
    const carrying = (this.carry && this.carry.info && (!this.empty || this.onRobotFirst())) || this.mount;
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
    if (this.mount) {
      this.mountClick();
      return;
    }
    if (this.tryGroup && !this.carry) {
      this.tipClick(m);
      return;
    }
    if (this.carry && this.carry.info) {
      const c = this.carry.conn;
      if (this.onRobotFirst()) {
        const hit = this.near(SNAP_PX)[0];
        if (!c) this.hint("Click the hole or peg on the new part in the box first.");
        else if (!hit) this.hint("Click right on an open hole on the robot. Its arrow gets bigger when you're on it.");
        else this.act("put_on_robot", { part: this.carry.part, conn: c.name, target: hit.f.ref, color: $("pal-color").value || null });
        return;
      }
      if (this.empty) {
        this.act("add_first", { part: this.carry.part, color: $("pal-color").value || null });
        return;
      }
      const near = this.near(SNAP_PX);
      const hit = near[0];
      if (!hit) {
        this.hint(c ? "Click right on an open hole. Its arrow gets bigger when you're on it."
          : "Click the hole or peg on the new part in the box first.");
        return;
      }
      if (!c) {
        if (!PIN_KINDS.has(this.carry.info.kind)) {
          this.hint("Click the hole or peg on the new part in the box first.");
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

  // --- Put on robot -------------------------------------------------------------------

  startMount() {
    if (!this.isAttachment()) return;
    if (this.mount) {
      this.cancel();
      return;
    }
    this.cancel();
    if (!this.robotGhost) this.toggleRobot(true);
    if (this.empty) {
      this.hint("Pick the first part from the list on the left, then click the hole on the robot where it goes.");
      return;
    }
    this.mount = { conn: null };
    $("tb-mount").setAttribute("aria-pressed", "true");
    this.hint("Click the hole or peg on the attachment that goes on the robot. Esc stops.");
    this.updateMarkers();
  }

  mountClick() {
    const hit = this.near(SNAP_PX)[0];
    if (!hit) {
      this.hint(this.mount.conn ? "Click right on an open hole on the robot. Its arrow gets bigger when you're on it."
        : "Click right on a hole or peg on the attachment. Its arrow gets bigger when you're on it.");
      return;
    }
    if (!this.mount.conn) {
      if (!this.robotConns.length) {
        this.hint("The robot is still loading. Try again in a moment.");
        return;
      }
      this.mount.conn = hit.f;
      this.hint(`Now click the hole on the robot where ${hit.f.label} goes. Esc stops.`);
      this.updateMarkers();
      return;
    }
    this.hint("Putting it on the robot.");
    this.act("put_on_robot", { conn: this.mount.conn.ref, target: hit.f.ref });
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
    const dname = dev && dev.label;
    if (id) this.ctx.setStatus(`${dname ? dname[0].toUpperCase() + dname.slice(1) : this.names[id] || "Part"} selected.`);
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
    if (e.key === "Escape" && (this.carry || this.mount)) {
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
    $("tb-robot").onclick = () => {
      this.toggleRobot();
      this.robotOff = $("tb-robot").getAttribute("aria-pressed") !== "true";
    };
    $("tb-mount").onclick = () => this.startMount();
    $("tb-unmount").onclick = () => this.act("take_off_robot");
    $("tb-import").onclick = () => this.importFile();
    $("tb-text").onclick = () => this.setCoachText(!this.coachText());
    $("tb-try").onclick = () => this.tryOnField();
    $("tb-useat").onclick = () => {
      this.runAfterPlan = false;
      this.send({ op: "field_plan", file: this.ctx.file(), choose: true });
    };
    $("pick-cancel").onclick = () => this.cancel();
    // A pick in the More menu closes it.
    $("tb-more-list").addEventListener("click", (e) => {
      if (!e.target.closest("button")) return;
      $("tb-more-list").hidden = true;
      $("tb-more").setAttribute("aria-expanded", "false");
    });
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
    const h = $("build-hint");
    if (known && f.of < 2 && h.textContent.includes("Press ▶")) {
      this.hint(h.textContent.replace(/\s*Press ▶ to try another way it fits\./, ""));
    }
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
    // Attachments and pieces in groups of their own, each named by its file name.
    const groups = { "attachments/": "Attachments", "pieces/": "Pieces", "jigs/": "Jigs" };
    for (const [prefix, label] of Object.entries(groups)) {
      const opts = [...pick.options].filter((o) => o.value.startsWith(prefix));
      if (!opts.length) continue;
      const g = document.createElement("optgroup");
      g.label = label;
      for (const o of opts) {
        // "m01-drone-survey.tdl.yaml" shows as "M01 drone survey".
        const words = o.value.slice(prefix.length).replace(".tdl.yaml", "").replace(/[-_]+/g, " ");
        o.textContent = words.replace(/^m(\d)/i, "M$1").replace(/^./, (c) => c.toUpperCase());
        g.appendChild(o);
      }
      pick.insertBefore(g, [...pick.children].find((c) => c.value === "") || null);
    }
    pick.value = this.ctx.file() || msg.file;
    pick.onchange = () => {
      const v = pick.value;
      if (v === "@new") {
        pick.value = this.ctx.file();
        this.askName();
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
    this.usedParts = [];
    this.renderPalette();
    const attach = this.isAttachment();
    for (const id of ["tb-robot", "tb-mount", "tb-unmount", "tb-useat"]) $(id).hidden = !attach;
    // An attachment opens on the robot, drawn lighter, unless the student turned that off.
    if (attach && !this.robotOff) this.toggleRobot(true);
    else if (this.robotGhost || $("tb-robot").getAttribute("aria-pressed") === "true") this.toggleRobot(false);
  }

  toggleRobot(force) {
    const on = force ?? $("tb-robot").getAttribute("aria-pressed") !== "true";
    $("tb-robot").setAttribute("aria-pressed", String(on));
    this.ghostWanted = on;
    if (on) this.send({ op: "ghost", file: "robot.tdl.yaml" });
    else {
      if (this.robotGhost) this.view.scene.remove(this.robotGhost);
      this.robotGhost = null;
      this.robotConns = [];
      if (this.mount) this.cancel();
    }
  }

  async onGhost(msg) {
    if (!this.ghostWanted || !this.isAttachment()) return;
    const group = new THREE.Group();
    // The robot in its own colors made lighter, so the attachment in full color stands out.
    const mats = new Map();
    const white = new THREE.Color(0xffffff);
    for (const inst of msg.instances) {
      const o = (await this.view.template(inst.mesh)).clone();
      o.traverse((x) => {
        if (!x.isMesh) return;
        let m = mats.get(x.material);
        if (!m) {
          m = x.material.clone();
          if (m.color) m.color.lerp(white, 0.55);
          m.transparent = true;
          m.opacity = 0.55;
          m.depthWrite = false;
          mats.set(x.material, m);
        }
        x.material = m;
        x.raycast = () => {};
      });
      o.matrixAutoUpdate = false;
      o.matrix.fromArray(inst.m);
      group.add(o);
    }
    if (!this.ghostWanted || !this.isAttachment()) return;
    if (this.robotGhost) this.view.scene.remove(this.robotGhost);
    this.robotGhost = group;
    this.robotConns = msg.connectors || [];
    group.visible = !$("area-build").hidden;
    this.view.scene.add(group);
    if (this.empty && !this.carry) this.hint(this.emptyText());
    this.frameWithRobot();
  }

  // Once per attachment file, frame the view on the robot and attachment together.
  frameWithRobot() {
    const file = this.ctx.file();
    if (this.framedFile === file || !this.robotGhost || $("area-build").hidden) return;
    this.framedFile = file;
    const box = new THREE.Box3().setFromObject(this.robotGhost);
    if (this.view.model) box.union(new THREE.Box3().setFromObject(this.view.model));
    if (box.isEmpty()) return;
    const c = box.getCenter(new THREE.Vector3());
    const r = box.getSize(new THREE.Vector3()).length() * 1.4;
    const d = this.view.camera.position.clone().sub(this.view.controls.target).normalize();
    this.view.controls.target.copy(c);
    this.view.camera.position.copy(c).addScaledVector(d.lengthSq() ? d : new THREE.Vector3(-1, 0.8, -0.35).normalize(), r);
    this.view.camera.near = r / 200;
    this.view.camera.far = r * 50;
    this.view.camera.updateProjectionMatrix();
  }

  // "New attachment": a name, then the new file opens on the robot.
  askName() {
    const dlg = $("chooser");
    $("chooser-title").textContent = "New attachment";
    $("chooser-note").textContent = "Give it a name, such as the mission it's for.";
    const list = $("chooser-list");
    list.replaceChildren();
    const li = document.createElement("li");
    li.className = "row";
    const form = document.createElement("form");
    form.className = "name-form";
    form.innerHTML = `<input aria-label="Name of the new attachment" placeholder="M12 hook" maxlength="40"><button class="primary">Make it</button>`;
    const input = form.querySelector("input");
    form.onsubmit = (e) => {
      e.preventDefault();
      const name = input.value.trim();
      if (!name) {
        input.focus();
        return;
      }
      dlg.close();
      this.send({ op: "new_file", folder: "attachments", name });
    };
    li.appendChild(form);
    list.appendChild(li);
    $("chooser-cancel").onclick = () => dlg.close();
    dlg.showModal();
    input.focus();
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
    $("chooser-title").textContent = attach ? "Add an attachment from the library" : "Copy a robot or attachment from a file";
    $("chooser-note").textContent = attach
      ? "It's copied into your project and opened."
      : "It's copied into your project and added to what you're building.";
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

  // --- Try it on the field --------------------------------------------------------------
  // The server picks the start position (docs/build/builder.md, field_plan). The page then
  // goes to the Program tab, picks that position the way the Start list does, waits until
  // the robot is there with its program open, and presses Run.

  tryOnField() {
    this.cancel();
    this.ctx.flush();
    this.runAfterPlan = true;
    this.send({ op: "field_plan", file: this.ctx.file() });
  }

  onFieldPlan(msg) {
    if (msg.file !== this.ctx.file()) return;
    if (msg.message) {
      this.hint(msg.message, true);
      return;
    }
    if (!msg.position && this.isAttachment()) {
      if (!msg.choices.length) {
        this.hint("There are no start positions yet. Save one on the Program tab, then come back.", true);
        return;
      }
      this.choosePosition(msg);
      return;
    }
    if (!this.runAfterPlan) {
      this.hint(`The start position ${msg.position} uses this attachment now.`);
      return;
    }
    this.runOnField(msg.position, msg.program);
  }

  choosePosition(msg) {
    const dlg = $("chooser");
    $("chooser-title").textContent = this.runAfterPlan ? "Try it from which start position?" : "Use it at which start position?";
    $("chooser-note").textContent = (msg.choose ? "" : "No start position uses this attachment yet. ") +
      "The one you pick uses it from now on, in place of the attachment it had.";
    const list = $("chooser-list");
    list.replaceChildren();
    for (const c of msg.choices) {
      const li = document.createElement("li");
      li.className = "row";
      const b = document.createElement("button");
      b.textContent = c.name;
      const uses = document.createElement("span");
      uses.className = "muted";
      uses.textContent = c.has ? "Uses this one now" : c.uses.length ? `Has ${c.uses.join(", ")} now` : "No attachment now";
      b.onclick = () => {
        dlg.close();
        this.send({ op: "use_at_position", file: this.ctx.file(), name: c.name });
      };
      li.append(b, uses);
      list.appendChild(li);
    }
    $("chooser-cancel").onclick = () => dlg.close();
    dlg.showModal();
  }

  runOnField(name, program) {
    const S = window.studio;
    if (!S) return;
    S.showTab("program");
    const started = performance.now();
    let picked = !name;
    const tick = () => {
      if (performance.now() - started > 45000) {
        this.ctx.setStatus("The run didn't start. Check the start position on the Program tab.");
        return;
      }
      if ($("area-program").hidden) return; // the student went to another tab
      const ps = $("pg-start"), go = $("run-go");
      if (!$("run-stop").hidden) $("run-stop").click(); // a run still going
      if (!picked) {
        if (ps.disabled || ![...ps.options].some((o) => o.value === name)) return setTimeout(tick, 200);
        ps.value = name;
        ps.dispatchEvent(new Event("change"));
        picked = true;
        return setTimeout(tick, 300);
      }
      const progOk = !program || $("pg-program").value === "file:" + program;
      const atStart = !name || $("start-label").textContent === `At ${name}`;
      if (!progOk || !atStart || go.hidden || go.disabled) return setTimeout(tick, 200);
      go.click();
    };
    setTimeout(tick, 100);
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
      case "try_scene":
        this.onTryScene(msg);
        return true;
      case "try_pose":
        this.onTryPose(msg);
        return true;
      case "try_wobble":
        this.onTryWobble(msg);
        return true;
      case "ghost":
        this.onGhost(msg);
        return true;
      case "library":
        this.onLibrary(msg);
        return true;
      case "field_plan":
        this.onFieldPlan(msg);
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
      const also = msg.confirm.also.map((id) => this.names[id] || "part");
      const what = this.names[msg.confirm.part] || "This part";
      if (confirm(`${what} holds ${also.length} other part${also.length === 1 ? "" : "s"} (${also.join(", ")}). Delete them all?`)) {
        this.deletePart(true);
      }
      return;
    }
    if (!msg.ok) {
      this.hint(msg.message, true);
      if (this.carry && this.carry.holes) this.carry.holes = [];
      return;
    }
    const placing = ["connect", "pin", "add_first", "put_on_robot"].includes(msg.action);
    this.showWith(!!msg.join);
    if (placing) {
      this.cancel();
      if (msg.part) this.selected = msg.part;
    }
    if (msg.action === "delete_part") this.select(null);
    let text = msg.message || "";
    const f = msg.fits;
    if (["connect", "pin"].includes(msg.action) && f && f.axes && f.axes.length && (f.of === null || f.of > 1)) {
      text = (text ? text + " " : "") + "Press ▶ to try another way it fits.";
    }
    this.hint(text);
    clearTimeout(this.hintTimer);
    if (text) this.hintTimer = setTimeout(() => this.hint(this.empty ? this.emptyText() : ""), msg.action === "put_on_robot" ? 12000 : 8000);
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
    const used = (msg.used || []).join(",");
    if (used !== (this.usedParts || []).join(",")) {
      this.usedParts = msg.used || [];
      this.renderPalette();
    }
    this.empty = msg.empty;
    this.mounted = !!msg.mounted;
    $("tb-unmount").disabled = !this.mounted;
    if (msg.history) {
      $("tb-undo").disabled = !msg.history.undo;
      $("tb-redo").disabled = !msg.history.redo;
    }
    this.showFits(msg.fits);
    this.deviceProblems = msg.device_problems || [];
    this.showChecks(msg.checks || [], true);
    this.renderPorts();
    this.renderTry();
    // A new placement of the attachment: put it on the robot again for Try.
    if (this.tryPanelOpen() && !$("area-build").hidden) this.tryOpen();
    else this.tryClose();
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

  // An attachment part lower than the robot's wheels lifts the robot off the mat in a run
  // (live.load_robot sets the robot on its lowest point). The server's checks don't know
  // the robot, so the page compares the attachment with the faded robot and adds a row.
  checkLow() {
    let cm = 0;
    if (this.isAttachment() && this.robotGhost && this.view.model && !$("area-build").hidden) {
      const robot = new THREE.Box3().setFromObject(this.robotGhost);
      const model = new THREE.Box3().setFromObject(this.view.model);
      const onRobot = !robot.isEmpty() && !model.isEmpty() &&
        model.min.x < robot.max.x && model.max.x > robot.min.x && model.min.z < robot.max.z && model.max.z > robot.min.z;
      const below = onRobot ? (robot.min.y - model.min.y) * 1000 : 0;
      if (below >= 3) cm = Math.max(1, Math.round(below / 10));
    }
    if (cm === (this.lowCm || 0)) return;
    this.lowCm = cm;
    let lowest = null, lowY = Infinity;
    if (cm) {
      for (const [id, obj] of this.view.objects) {
        const y = new THREE.Box3().setFromObject(obj).min.y;
        if (y < lowY) [lowY, lowest] = [y, id.split(".")[0]];
      }
    }
    this.lowRow = cm ? {
      parts: lowest ? [lowest] : [],
      severity: "warning",
      message: `${(lowest && this.names[lowest]) || "Part of the attachment"} hangs ${cm} cm below the wheels.`,
      fix: "On the mat the robot would sit on that part, and the wheels couldn't grip. Move the part up, or press ▶ next to Fit to try another way it fits.",
    } : null;
    if (this.serverChecks) this.showChecks(this.serverChecks, this.checksPending);
  }

  showChecks(rows, pending) {
    this.serverChecks = rows;
    this.checksPending = pending;
    if (this.lowRow) rows = [...rows, this.lowRow];
    this.checks = rows;
    const list = $("checks");
    list.innerHTML = "";
    $("checks-label").textContent = rows.length ? `Checks (${rows.length})` : "Checks";
    $("checks-state").textContent = pending ? "Checking that the parts fit and move." : "";
    if (!rows.length && !pending) {
      list.innerHTML = `<li class="row"><span class="muted">No problems found.</span></li>`;
    }
    for (const r of rows) {
      const li = document.createElement("li");
      li.className = "row click";
      const text = document.createElement("span");
      text.className = r.severity === "error" ? "fail" : "warn";
      text.textContent = r.message;
      li.append(text);
      const more = document.createElement("div");
      more.hidden = true;
      more.className = "details-line";
      if (r.fix) {
        const fix = document.createElement("div");
        fix.className = "fix";
        fix.textContent = r.fix;
        more.appendChild(fix);
      }
      if (this.coachText() && r.line && !(r.path || "").includes(":")) {
        const link = document.createElement("button");
        link.className = "link";
        link.textContent = `Show line ${r.line} of the model text`;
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
    // One label per part that goes through others, naming them all, so labels don't pile up.
    // The server lists the newer part of each pair first.
    const through = new Map();
    for (const r of this.checks) {
      if (r.code !== "E301") continue;
      r.parts.forEach((p) => red.add(p));
      const [a, b] = r.parts;
      if (!through.has(a)) through.set(a, { at: r.at ? vec(r.at) : null, others: [] });
      const n = this.names[b] || "another part";
      if (!through.get(a).others.includes(n)) through.get(a).others.push(n);
    }
    for (const [a, t] of through) {
      const others = t.others.length > 1 ? t.others.slice(0, -1).join(", ") + " and " + t.others.at(-1) : t.others[0];
      this.labels.push({ at: t.at, ids: [a], text: `${this.names[a] || "This part"} goes through ${others}`, cls: "fail" });
    }
    if (this.focusRow) {
      this.focusRow.parts.forEach((p) => red.add(p));
      if (this.focusRow.code !== "E301") {
        for (const p of this.focusRow.parts) {
          const dev = this.devices.find((d) => d.id === p);
          this.labels.push({ at: null, ids: [p], text: (dev && dev.label) || this.names[p] || "This part", cls: "fail" });
        }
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
    if (this.snapped && ((this.carry && this.carry.conn) || this.mount)) {
      const f = this.snapped.f;
      const on = f.part && this.names[f.part];
      want.push({ at: vec(f.p), text: on && !(this.mount && this.mount.conn) ? `${f.label} of ${on}` : f.label, cls: "conn" });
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
    const ul = $("describe-details");
    ul.replaceChildren();
    for (const line of d.details) {
      const li = document.createElement("li");
      li.className = "row";
      li.textContent = line;
      ul.appendChild(li);
    }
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
      b.querySelector(".muted").textContent = d ? d.label : "Empty";
      b.setAttribute("aria-label", `Port ${letter}, ${d ? d.label : "empty"}`);
      b.onclick = () => {
        if (!this.selectedDevice) {
          $("ports-note").textContent = "Click a motor or sensor first, in the list below or on the model.";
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
      head.textContent = d.label[0].toUpperCase() + d.label.slice(1);
      const port = document.createElement("span");
      port.className = "muted";
      port.textContent = d.port ? `Port ${d.port}` : "Not plugged in";
      li.append(head, port);
      if (d.port) {
        const off = document.createElement("button");
        off.className = "link";
        off.textContent = "Unplug";
        off.onclick = (e) => {
          e.stopPropagation();
          this.act("set_port", { letter: null, device: d.id });
        };
        li.appendChild(off);
      }
      li.onclick = () => {
        this.selectedDevice = d.id;
        this.select(d.id);
        $("ports-note").textContent = `Now click a port letter for the ${d.label}.`;
      };
      li.onkeydown = (e) => { if (e.key === "Enter") li.onclick(); };
      list.appendChild(li);
    }
  }

  // --- Try tab ------------------------------------------------------------------------

  renderTry() {
    const list = $("try-motors");
    list.innerHTML = "";
    $("try-reset").hidden = this.isAttachment();
    $("try-tip").hidden = !this.isAttachment();
    if (this.isAttachment()) {
      this.renderTryArm(list);
      return;
    }
    $("try-wobble").hidden = true;
    const motors = this.devices.filter((d) => d.kind === "motor");
    if (!motors.length) list.innerHTML = `<li class="row"><span class="muted">No motors in this file.</span></li>`;
    motors.sort((a, b) => (a.port || "Z").localeCompare(b.port || "Z"));
    for (const d of motors) {
      const li = document.createElement("li");
      li.className = "row";
      const head = document.createElement("span");
      const name = d.label[0].toUpperCase() + d.label.slice(1);
      head.textContent = d.port ? `${name}, port ${d.port}` : `${name}, not plugged in`;
      const row = document.createElement("div");
      row.className = "try-row";
      const speed = document.createElement("input");
      speed.type = "number";
      speed.value = "180";
      speed.min = "1";
      speed.max = "1100";
      speed.setAttribute("aria-label", `Speed of the ${d.label}`);
      speed.title = "Degrees each second";
      const go = (cmd) => this.send({ op: "try", motor: d.id, cmd, speed: Number(speed.value) || 180 });
      for (const [label, cmd, tip] of [["-90°", "-90", "Turn back a quarter turn"], ["+90°", "+90", "Turn a quarter turn"],
        ["Run", "run", "Keep turning"], ["Stop", "stop", "Stop turning"]]) {
        const b = document.createElement("button");
        b.textContent = label;
        b.title = tip;
        b.onclick = () => go(cmd);
        row.appendChild(b);
      }
      const unit = document.createElement("label");
      unit.className = "muted try-speed";
      unit.textContent = "Speed";
      unit.appendChild(speed);
      row.append(unit);
      li.append(head, row);
      list.appendChild(li);
    }
  }

  // With an attachment open, Try turns the robot's motors with the attachment on the robot.
  // The server sends the robot and attachment as one model (try_scene). It's drawn in its
  // own group in place of the attachment and the faded robot until Try closes.
  renderTryArm(list) {
    const motors = this.tryMotors || [];
    if (!this.tryLoaded) {
      list.innerHTML = `<li class="row"><span class="muted">Putting the attachment on the robot.</span></li>`;
      return;
    }
    if (!motors.length) {
      list.innerHTML = `<li class="row"><span class="muted">No robot motor turns this attachment.</span></li>`;
      return;
    }
    if (!motors.some((d) => d.id === this.tryMotor)) this.tryMotor = motors[0].id;
    for (const d of motors) {
      const li = document.createElement("li");
      li.className = "row try-arm";
      const head = document.createElement("label");
      head.className = "try-pick";
      const pick = document.createElement("input");
      pick.type = "radio";
      pick.name = "try-motor";
      pick.checked = d.id === this.tryMotor;
      pick.onchange = () => {
        this.tryMotor = d.id;
        this.send({ op: "try", motor: d.id, cmd: "start" });
        this.renderTry();
      };
      const name = d.label[0].toUpperCase() + d.label.slice(1);
      head.append(pick, document.createTextNode(d.port ? ` ${name}, port ${d.port}` : ` ${name}, not plugged in`));
      li.append(head);
      if (d.id === this.tryMotor) {
        const slide = document.createElement("label");
        slide.className = "try-slide";
        const angle = document.createElement("input");
        angle.type = "range";
        angle.min = "-180";
        angle.max = "180";
        angle.step = "5";
        angle.value = String(Math.round((this.tryAngles || {})[d.id] || 0));
        angle.id = "try-angle";
        angle.setAttribute("aria-label", `Turn the ${d.label}`);
        const deg = document.createElement("span");
        deg.className = "try-deg";
        deg.textContent = `${angle.value}°`;
        let last = 0;
        const go = (force) => {
          deg.textContent = `${angle.value}°`;
          const now = performance.now();
          if (!force && now - last < 120) return;
          last = now;
          this.send({ op: "try", motor: d.id, cmd: "to", angle: Number(angle.value) });
        };
        angle.oninput = () => go(false);
        angle.onchange = () => go(true);
        slide.append(document.createTextNode("Turn "), angle, deg);
        const row = document.createElement("div");
        row.className = "try-row";
        for (const [label, cmd, tip] of [["Go to start", "start", "Put the motor back where it started"],
          ["Sweep", "sweep", "Turn the motor a quarter turn and back"]]) {
          const b = document.createElement("button");
          b.textContent = label;
          b.title = tip;
          b.onclick = () => this.send({ op: "try", motor: d.id, cmd, speed: 180 });
          row.appendChild(b);
        }
        li.append(slide, row);
      }
      list.appendChild(li);
    }
  }

  tryOpen() {
    if (!this.isAttachment()) {
      this.tryClose();
      return;
    }
    if (this.tryFile !== this.ctx.file()) {
      this.tryLoaded = false;
      this.tryMotors = [];
      this.renderTry();
    }
    this.send({ op: "try", cmd: "open", motor: this.tryMotor || "" });
  }

  tryClose() {
    if (this.tryGroup) this.view.scene.remove(this.tryGroup);
    this.tryGroup = null;
    this.tryObjects = null;
    this.pendingWobble = null;
    this.clearWobble();
    if (this.view.model) this.view.model.visible = true;
    const here = !$("area-build").hidden;
    if (this.robotGhost) this.robotGhost.visible = here;
    this.markers.visible = here;
  }

  clearWobble() {
    if (this.wobbleGroup) this.view.scene.remove(this.wobbleGroup);
    this.wobbleGroup = null;
    $("try-wobble").hidden = true;
  }

  async onTryScene(msg) {
    if (msg.file !== this.ctx.file() || !this.tryPanelOpen()) return;
    this.tryFile = msg.file;
    this.tryLoaded = true;
    this.pendingWobble = null;
    this.tryMotors = msg.motors || [];
    this.tryAngles = {};
    this.renderTry();
    $("try-state").textContent = msg.message || "";
    if (!msg.instances.length) {
      this.tryClose();
      return;
    }
    const group = new THREE.Group();
    const objects = new Map();
    const faded = new Map();
    const white = new THREE.Color(0xffffff);
    for (const inst of msg.instances) {
      const o = (await this.view.template(inst.mesh)).clone();
      if (!inst.att) {
        // The robot made lighter, as Show robot draws it, so the attachment stands out.
        o.traverse((x) => {
          if (!x.isMesh) return;
          let m = faded.get(x.material);
          if (!m) {
            m = x.material.clone();
            if (m.color) m.color.lerp(white, 0.45);
            faded.set(x.material, m);
          }
          x.material = m;
          x.raycast = () => {};
        });
      }
      o.matrixAutoUpdate = false;
      o.matrix.fromArray(inst.m);
      o.userData = { id: inst.id, mesh: inst.mesh, att: inst.att };
      group.add(o);
      objects.set(inst.id, o);
    }
    if (msg.file !== this.ctx.file() || !this.tryPanelOpen() || $("area-build").hidden) return;
    if (this.tryGroup) this.view.scene.remove(this.tryGroup);
    this.tryGroup = group;
    this.tryObjects = objects;
    this.view.scene.add(group);
    if (this.view.model) this.view.model.visible = false;
    if (this.robotGhost) this.robotGhost.visible = false;
    this.markers.visible = false;
    if (this.pendingWobble) this.onTryWobble(this.pendingWobble);
  }

  onTryPose(msg) {
    if (!this.tryObjects) return;
    for (const [id, m] of Object.entries(msg.m)) {
      const o = this.tryObjects.get(id);
      if (o) o.matrix.fromArray(m);
    }
  }

  async onTryWobble(msg) {
    if (msg.file !== this.ctx.file() || msg.motor !== this.tryMotor) return;
    if (!this.tryObjects) {
      this.pendingWobble = msg; // drawn once the parts of try_scene have loaded
      return;
    }
    this.pendingWobble = null;
    $("try-wobble-text").textContent = msg.text;
    $("try-wobble-hint").textContent = msg.hint || "";
    $("try-wobble-hint").hidden = !msg.hint;
    $("try-wobble-note").textContent = msg.note || "";
    $("try-wobble-note").hidden = !msg.note;
    $("try-wobble").hidden = false;
    // Faint copies of the moving parts at both ends of the wobble, and a dot on the tip.
    const group = new THREE.Group();
    const mats = new Map();
    for (const [ends, color] of [[msg.lo, 0x1f6feb], [msg.hi, 0xd9480f]]) {
      for (const [id, m] of Object.entries(ends || {})) {
        const src = this.tryObjects.get(id);
        if (!src) continue;
        const o = (await this.view.template(src.userData.mesh)).clone();
        o.traverse((x) => {
          if (!x.isMesh) return;
          const key = color;
          let mat = mats.get(key);
          if (!mat) {
            mat = new THREE.MeshBasicMaterial({ color, transparent: true, opacity: 0.14, depthWrite: false });
            mats.set(key, mat);
          }
          x.material = mat;
          x.raycast = () => {};
        });
        o.matrixAutoUpdate = false;
        o.matrix.fromArray(m);
        group.add(o);
      }
    }
    const dot = new THREE.Mesh(new THREE.SphereGeometry(0.0035, 16, 12),
      new THREE.MeshBasicMaterial({ color: 0xe03131, depthTest: false }));
    dot.position.set(msg.tip[0], msg.tip[1], msg.tip[2]);
    dot.renderOrder = 10;
    dot.raycast = () => {};
    group.add(dot);
    if (!this.tryObjects || msg.motor !== this.tryMotor) return;
    if (this.wobbleGroup) this.view.scene.remove(this.wobbleGroup);
    this.wobbleGroup = group;
    this.view.scene.add(group);
  }

  tipClick(m) {
    const ray = new THREE.Raycaster();
    ray.setFromCamera(new THREE.Vector2(m.x / m.w * 2 - 1, -(m.y / m.h) * 2 + 1), this.view.camera);
    const hit = ray.intersectObject(this.tryGroup, true)[0];
    if (!hit) return;
    let o = hit.object;
    while (o.parent && o.parent !== this.tryGroup) o = o.parent;
    if (!o.userData.att) {
      $("try-state").textContent = "Click a part of the attachment to see how much it wobbles there.";
      return;
    }
    const p = hit.point;
    this.send({ op: "try", motor: this.tryMotor || "", cmd: "tip", id: o.userData.id, point: [p.x, p.y, p.z] });
  }

  onTryState(msg) {
    if (this.isAttachment()) {
      if (msg.angles) this.tryAngles = msg.angles;
      if (msg.running) {
        $("try-state").textContent = "Turning the motor.";
        if (this.wobbleGroup) this.view.scene.remove(this.wobbleGroup);
        this.wobbleGroup = null;
      } else if (msg.message) $("try-state").textContent = msg.message;
      else if (msg.angles && this.tryMotor in msg.angles) {
        const a = Math.round(msg.angles[this.tryMotor]);
        $("try-state").textContent = `The motor is at ${a}°.`;
        const s = $("try-angle");
        if (s && document.activeElement !== s) {
          s.value = String(a);
          s.nextSibling.textContent = `${a}°`;
        }
      }
      return;
    }
    const name = (id) => (this.devices.find((d) => d.id === id) || {}).label || "motor";
    if (msg.running) $("try-state").textContent = `Turning the ${name(msg.running)}.`;
    else if (msg.message) $("try-state").textContent = msg.message;
    else if (msg.angles) {
      const parts = Object.entries(msg.angles).map(([m, a]) => `${name(m)} at ${Math.round(a)}°`);
      $("try-state").textContent = parts.length ? parts.join(", ").replace(/^./, (c) => c.toUpperCase()) + "." : "";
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
    dom.setAttribute("aria-label", "The new part. Click the hole or peg you want to join.");
    let down = null;
    dom.addEventListener("pointerdown", (e) => (down = { x: e.clientX, y: e.clientY }));
    dom.addEventListener("pointermove", (e) => this.move(e));
    dom.addEventListener("pointerup", (e) => {
      if (!down || Math.hypot(e.clientX - down.x, e.clientY - down.y) > 6) return;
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

  async show(info, onPick, first = null) {
    this.onPick = onPick;
    this.conns = info.connectors;
    this.hover = null;
    this.chosen = first;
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
    $("pick-label").textContent = "Click the hole you want to join, or press Tab and use the arrow keys.";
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
      const len = (big ? 2.2 : 1.4) * STUD;
      const color = c === this.chosen ? 0xf0a000 : KIND_COLOR[c.kind] ?? 0x333333;
      this.marks.add(new THREE.ArrowHelper(vec(c.a).normalize(), vec(c.p), len, color, len * 0.4, len * 0.3));
    }
  }

  move(e) {
    const r = this.renderer.domElement.getBoundingClientRect();
    const x = e.clientX - r.left, y = e.clientY - r.top;
    // A click anywhere near a hole picks it: the nearest hole within 28 px of the cursor,
    // measured to the hole and to the tip of its arrow.
    let best = null, bd = 28;
    const screen = (v) => {
      const p = v.project(this.camera);
      return [(p.x + 1) / 2 * r.width, (1 - p.y) / 2 * r.height];
    };
    for (const c of this.conns) {
      const [ax, ay] = screen(vec(c.p));
      const [bx, by] = screen(vec(c.p).addScaledVector(vec(c.a).normalize(), 1.6 * STUD));
      // Distance to the arrow from the hole to its tip.
      const dx = bx - ax, dy = by - ay;
      const t = Math.min(1, Math.max(0, ((x - ax) * dx + (y - ay) * dy) / (dx * dx + dy * dy || 1)));
      const d = Math.hypot(ax + t * dx - x, ay + t * dy - y);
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
