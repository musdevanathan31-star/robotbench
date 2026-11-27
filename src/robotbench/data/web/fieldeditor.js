// The field editor page (/fields). A coach picks a season field, places mission models on
// the mat, draws home and launch areas, sets the main rules and checks the scoring.
// The server side is robotbench.studio.field_editor. Everything here is in mat millimeters:
// x along the bottom wall from the mat's left corner, y away from it, heading
// counterclockwise. A model's outline comes in its own millimeters (x along its heading,
// y to its left).

const params = new URLSearchParams(location.search);
const project = params.get("p");
const root = document.getElementById("fe");
if (document.body.dataset.server) document.body.classList.add("server");

const h = (tag, attrs = {}, ...kids) => {
  const el = document.createElement(tag);
  for (const [k, v] of Object.entries(attrs)) {
    if (k === "on") for (const [ev, fn] of Object.entries(v)) el.addEventListener(ev, fn);
    else if (k === "text") el.textContent = v;
    else if (v !== false && v != null) el.setAttribute(k, v === true ? "" : v);
  }
  for (const c of kids.flat()) if (c != null) el.append(c);
  return el;
};

async function get(url) {
  return (await fetch(url)).json();
}
async function post(url, body) {
  const r = await fetch(url, { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) });
  return r.json();
}

const round1 = (v) => Math.round(v * 10) / 10;
const fmt = (v) => (Math.round(v * 10) / 10).toString();

// --- choosing a field -----------------------------------------------------------------

async function home() {
  document.title = "Season fields";
  const info = await get("/api/fields" + (project ? "?p=" + project : ""));
  root.innerHTML = "";
  const back = project ? h("a", { href: "/?p=" + project, text: "Back to the project" }) : h("a", { href: "/?home=1", text: "Back to the start" });
  root.append(h("header", { class: "topbar" }, h("span", { class: "appname", text: "Robot Bench" }),
    h("span", { class: "fe-title", text: "Season fields" }), h("span", { class: "spacer" }), back));
  const body = h("div", { class: "fe-home" });
  root.append(body);
  if (info.error) body.append(h("p", { class: "error", text: info.error }));

  if (info.project) {
    const f = info.project.field;
    if (!f) {
      body.append(h("section", { class: "panel" }, h("h1", { text: info.project.name }),
        h("p", { text: "This project has no season field. Make a copy of one below for it." })));
    } else if (!f.built_in) {
      openField(f.id);
      return;
    } else {
      const err = h("p", { class: "error", role: "alert" });
      body.append(h("section", { class: "panel" }, h("h1", { text: info.project.name }),
        h("p", { text: "This project's season field came with the app. To change it, make a copy for this project. The copy goes in the project folder." }),
        h("p", {}, h("button", { class: "primary", text: "Make a copy for this project", on: { click: async () => {
          const r = await post("/api/fields/copy", { f: f.id, p: project });
          if (r.error) err.textContent = r.error; else openField(r.id);
        } } }), " ", h("button", { text: "Look without changing", on: { click: () => openField(f.id) } })), err));
      return;
    }
  }

  const list = (rows, mine) => h("ul", { class: "rows", role: "list" }, rows.map((r) => {
    const err = h("span", { class: "error" });
    return h("li", { class: "row" },
      h("span", {}, h("b", { text: r.name }), h("br"), h("span", { class: "muted", text: `${r.models} mission models` })),
      h("span", { class: "spacer" }), err,
      mine ? h("button", { text: "Change", on: { click: () => openField(r.id) } })
        : h("button", { text: "Look", on: { click: () => openField(r.id) } }),
      h("button", { text: project ? "Use a copy in this project" : "Make a copy", on: { click: async () => {
        const res = await post("/api/fields/copy", { f: r.id, p: project, name: r.name });
        if (res.error) err.textContent = res.error; else openField(res.id);
      } } }));
  }));
  body.append(h("section", { class: "panel" }, h("h1", { text: "Season fields that came with the app" }),
    h("p", { class: "muted", text: "These can't be changed. Make a copy to change one." }), list(info.seasons, false)));
  const mine = h("section", { class: "panel" }, h("h2", { text: "Your season fields" }));
  if (!info.project) {
    mine.append(info.mine.length ? list(info.mine, true) : h("p", { class: "muted", text: "None yet. Make a copy of a season field, or start an empty one." }));
    const name = h("input", { name: "name", autocomplete: "off", placeholder: "Our practice field" });
    const err = h("p", { class: "error", role: "alert" });
    mine.append(h("form", { class: "fe-new", on: { submit: async (e) => {
      e.preventDefault();
      const r = await post("/api/fields/new", { name: name.value });
      if (r.error) err.textContent = r.error; else openField(r.id);
    } } }, h("label", {}, "Name of a new empty field", name), h("button", { type: "submit", text: "Make an empty field" }), err));
    body.append(mine);
  }
}

// --- the editor -----------------------------------------------------------------------

const S = {
  field: null, // data from /api/fields/data
  outlines: {}, // model id -> outline from /api/fields/footprint
  sel: null, // selected model id
  mode: "move", // move, marks, area, check
  tab: "model",
  changes: { models: {}, areas: {}, rules: {}, mat: {} },
  dirty: false,
  marks: [], // two marks: model A, model B, mat A, mat B
  draft: [], // corners of an area being drawn
  check: null, // check scoring state: moves, joints, contacts, tokens, result
  img: null,
  fade: 0.7,
};

async function openField(id) {
  const d = await get("/api/fields/data?f=" + id);
  if (d.error) {
    await home();
    root.querySelector(".fe-home")?.prepend(h("p", { class: "error", role: "alert", text: d.error }));
    return;
  }
  Object.assign(S, { field: d, outlines: {}, sel: null, mode: "move", tab: "model", dirty: false,
    changes: { models: {}, areas: {}, rules: {}, mat: {} }, marks: [], draft: [], check: null, img: null });
  history.replaceState(null, "", "/fields?" + (project ? "p=" + project + "&" : "") + "f=" + id);
  document.title = d.name;
  buildEditor();
  loadMat();
  loadOutlines();
}

function loadMat() {
  if (!S.field.mat.image) { S.img = null; draw(); return; }
  const img = new Image();
  img.onload = () => { S.img = img; draw(); };
  img.src = "/api/fields/mat?f=" + S.field.id + "&t=" + Date.now();
}

async function loadOutlines() {
  const queue = S.field.models.filter((m) => m.has_file).map((m) => m.id);
  const worker = async () => {
    while (queue.length) {
      const mid = queue.shift();
      S.outlines[mid] = await get(`/api/fields/footprint?f=${S.field.id}&m=${encodeURIComponent(mid)}`);
      draw();
      if (mid === S.sel) panel();
    }
  };
  await Promise.all([worker(), worker(), worker()]);
}

const els = {};

function buildEditor() {
  const d = S.field;
  root.innerHTML = "";
  const back = project ? h("a", { href: "/?p=" + project, text: "Back to the project" }) : h("a", { href: "/fields", text: "All season fields" });
  els.save = h("button", { class: "primary", text: "Saved", disabled: true, on: { click: save } });
  els.saveMsg = h("span", { class: "muted", role: "status" });
  root.append(h("header", { class: "topbar" }, h("span", { class: "appname", text: "Robot Bench" }),
    h("span", { class: "fe-title", text: d.name }), d.editable ? null : h("span", { class: "muted", text: "Look only. Make a copy to change it." }),
    h("span", { class: "spacer" }), els.saveMsg, d.editable ? els.save : null, back));

  const modes = [["move", "Move"], ["marks", "Place with two marks"], ["area", "Draw an area"], ["check", "Check scoring"]];
  els.modes = h("div", { class: "fe-modes", role: "group", "aria-label": "What clicks on the mat do" },
    modes.map(([k, label]) => h("button", { "data-mode": k, text: label, on: { click: () => setMode(k) } })));
  els.fade = h("input", { type: "range", min: 0, max: 100, value: S.fade * 100, "aria-label": "Mat picture strength",
    on: { input: () => { S.fade = els.fade.value / 100; draw(); } } });
  const matBtn = d.editable ? h("button", { text: "Mat picture", on: { click: matDialog } }) : null;
  els.hint = h("p", { class: "fe-hint muted", role: "status" });
  els.canvas = h("canvas", { class: "fe-canvas", tabindex: 0, "aria-label": "The field seen from above" });
  els.list = h("div", { class: "fe-list" });
  els.count = h("p", { class: "muted fe-count" });
  els.tabs = h("div", { class: "ptabs fe-tabs", role: "tablist" },
    [["model", "Model"], ["areas", "Areas"], ["rules", "Rules"], ["scoring", "Scoring"]].map(([k, label]) =>
      h("button", { role: "tab", "data-tab": k, text: label, on: { click: () => { S.tab = k; if (k === "scoring") setMode("check"); else panel(); } } })));
  els.panel = h("div", { class: "fe-panel-body" });
  root.append(h("div", { class: "fe-work" },
    h("aside", { class: "fe-left" }, h("h2", { text: "Mission models" }), els.count, els.list),
    h("section", { class: "fe-center" }, h("div", { class: "fe-toolbar" }, els.modes, h("label", { class: "fe-fade" }, "Mat picture", els.fade), matBtn), els.canvas, els.hint),
    h("aside", { class: "fe-right" }, els.tabs, els.panel)));
  canvasEvents();
  new ResizeObserver(() => draw()).observe(els.canvas);
  modelList();
  setMode("move");
}

function markDirty() {
  S.dirty = true;
  if (els.save) { els.save.disabled = false; els.save.textContent = "Save changes"; }
  els.saveMsg.textContent = "";
}

async function save() {
  const r = await post("/api/fields/save", { f: S.field.id, changes: S.changes });
  if (r.error) { els.saveMsg.textContent = r.error; return; }
  // The page's copy of the field takes the saved changes.
  S.field.areas = areas();
  Object.assign(S.field.rules, S.changes.rules);
  S.changes = { models: {}, areas: {}, rules: {}, mat: {} };
  S.check = null; // the next check measures the saved field
  S.dirty = false;
  els.save.disabled = true;
  els.save.textContent = "Saved";
}

window.addEventListener("beforeunload", (e) => { if (S.dirty) { e.preventDefault(); e.returnValue = ""; } });

function model(id) {
  return S.field.models.find((m) => m.id === id);
}

function modelList() {
  const ms = S.field.models;
  const placed = ms.filter((m) => m.at || m.dock).length;
  els.count.textContent = `${placed} placed, ${ms.length - placed} not placed`;
  els.list.innerHTML = "";
  if (!ms.length) els.list.append(h("p", { class: "muted", text: "This field has no mission models yet. Put model files in its models folder." }));
  for (const m of ms) {
    const b = h("button", { class: "fe-item" + (m.id === S.sel ? " sel" : ""), "aria-pressed": m.id === S.sel ? "true" : "false",
      on: { click: () => select(m.id) } }, h("span", { text: m.name }));
    if (!m.at && !m.dock) b.append(h("span", { class: "fe-warn", text: "Not placed" }));
    if (!m.has_file) b.append(h("span", { class: "fe-warn", text: "No model file" }));
    els.list.append(b);
  }
}

function select(id) {
  S.sel = id;
  if (S.mode === "marks") S.marks = [];
  if (S.tab !== "scoring") S.tab = "model";
  modelList();
  panel();
  draw();
  els.canvas.focus();
}

function setMode(k) {
  if (k !== "move" && k !== "check" && !S.field.editable) k = "move";
  S.mode = k;
  S.marks = [];
  S.draft = [];
  if (k === "check") { S.tab = "scoring"; if (!S.check) startCheck(); }
  else if (S.tab === "scoring") S.tab = "model";
  if (k === "area") S.tab = "areas";
  for (const b of els.modes.children) b.setAttribute("aria-pressed", b.dataset.mode === k ? "true" : "false");
  for (const b of els.modes.children) if (!S.field.editable && (b.dataset.mode === "marks" || b.dataset.mode === "area")) b.disabled = true;
  hint();
  panel();
  draw();
}

const MARK_STEPS = ["Click mark A on the model.", "Click mark B on the model.", "Click mark A on the mat.", "Click mark B on the mat."];

function hint() {
  let t = "";
  if (S.mode === "move") t = S.field.editable ? "Pick a model, then drag it. Arrows move it 1 mm (10 mm with Shift). Q and E turn it 1 degree (10 with Shift)." : "Pick a model to see where it is.";
  else if (S.mode === "marks") t = S.sel ? MARK_STEPS[Math.min(S.marks.length, 3)] + " Pick two marks you can find on the mat, such as two corners of the model's base." : "Pick a model in the list first.";
  else if (S.mode === "area") t = "Click the corners of the area on the mat. Double-click or press Enter to finish. Esc starts again.";
  else t = "Drag a model to move it by hand. The score updates as you go. Nothing here changes the field.";
  els.hint.textContent = t;
}

// --- drawing ----------------------------------------------------------------------------

const view = { k: 1, ox: 0, oy: 0 };

function layout() {
  const c = els.canvas;
  const r = c.getBoundingClientRect();
  const dpr = window.devicePixelRatio || 1;
  c.width = Math.max(1, r.width * dpr);
  c.height = Math.max(1, r.height * dpr);
  const [W, H] = S.field.table.inside_mm;
  const pad = 12;
  view.k = Math.min((r.width - 2 * pad) / W, (r.height - 2 * pad) / H);
  view.ox = (r.width - W * view.k) / 2;
  view.oy = (r.height - H * view.k) / 2;
  view.dpr = dpr;
}

// mat mm -> canvas css px, and back
function toPx(x, y) {
  const [ox, oy] = S.field.table.offset;
  const H = S.field.table.inside_mm[1];
  return [view.ox + (x + ox) * view.k, view.oy + (H - (y + oy)) * view.k];
}
function toMm(px, py) {
  const [ox, oy] = S.field.table.offset;
  const H = S.field.table.inside_mm[1];
  return [(px - view.ox) / view.k - ox, H - (py - view.oy) / view.k - oy];
}

function poseOf(m) {
  if (S.mode === "check" && S.check) {
    const mv = S.check.moves[m.id];
    if (mv && m.at) return [m.at[0] + mv[0], m.at[1] + mv[1], m.at[2] + mv[2]];
  }
  return m.at;
}

function transform(pts, at) {
  const c = Math.cos((at[2] * Math.PI) / 180), s = Math.sin((at[2] * Math.PI) / 180);
  return pts.map(([x, y]) => [at[0] + c * x - s * y, at[1] + s * x + c * y]);
}

function path(ctx, pts) {
  ctx.beginPath();
  pts.forEach(([x, y], i) => { const [px, py] = toPx(x, y); if (i) ctx.lineTo(px, py); else ctx.moveTo(px, py); });
  ctx.closePath();
}

const KIND_COLORS = { home: "rgba(29,95,191,0.10)", launch: "rgba(29,95,191,0.22)", scoring: "rgba(161,74,8,0.18)" };

function draw() {
  if (!S.field || !els.canvas) return;
  layout();
  const ctx = els.canvas.getContext("2d");
  ctx.setTransform(view.dpr, 0, 0, view.dpr, 0, 0);
  const r = els.canvas.getBoundingClientRect();
  ctx.clearRect(0, 0, r.width, r.height);
  const [W, H] = S.field.table.inside_mm;
  const [mw, mh] = S.field.mat.size_mm;
  // table and walls
  ctx.fillStyle = "#d9cdb8";
  ctx.fillRect(view.ox, view.oy, W * view.k, H * view.k);
  ctx.strokeStyle = "#6b5a3e";
  ctx.lineWidth = 6;
  ctx.strokeRect(view.ox - 3, view.oy - 3, W * view.k + 6, H * view.k + 6);
  // mat
  const [mx, my] = toPx(0, mh);
  ctx.fillStyle = "#c9ccd1";
  ctx.fillRect(mx, my, mw * view.k, mh * view.k);
  if (S.img) {
    ctx.globalAlpha = S.fade;
    ctx.drawImage(S.img, mx, my, mw * view.k, mh * view.k);
    ctx.globalAlpha = 1;
  } else {
    ctx.fillStyle = "#59636e";
    ctx.font = "13px system-ui, sans-serif";
    ctx.fillText(S.field.editable ? "No mat picture. Click Mat picture to add one." : "No mat picture.", mx + 10, my + 20);
  }
  // areas
  for (const [name, a] of Object.entries(areas())) {
    if (!a.points) continue;
    path(ctx, a.points);
    ctx.fillStyle = KIND_COLORS[a.kind] || KIND_COLORS.scoring;
    ctx.fill();
    ctx.strokeStyle = a.kind === "scoring" ? "#a14a08" : "#1d5fbf";
    ctx.lineWidth = name === S.selArea ? 3 : 1.5;
    ctx.stroke();
  }
  // models
  for (const m of S.field.models) {
    const at = poseOf(m);
    if (!at) continue;
    const o = S.outlines[m.id];
    const sel = m.id === S.sel;
    ctx.lineWidth = sel ? 2 : 1;
    ctx.strokeStyle = sel ? "#1d5fbf" : "rgba(29,33,37,0.8)";
    ctx.fillStyle = sel ? "rgba(29,95,191,0.25)" : m.loose ? "rgba(255,200,0,0.35)" : "rgba(255,255,255,0.45)";
    if (o && o.parts && o.parts.length) {
      for (const p of o.parts) { path(ctx, transform(p, at)); ctx.fill(); }
      ctx.lineWidth = sel ? 2.5 : 1;
      path(ctx, transform(o.outline, at));
      ctx.stroke();
    } else {
      const [px, py] = toPx(at[0], at[1]);
      ctx.beginPath();
      ctx.arc(px, py, 6, 0, 2 * Math.PI);
      ctx.fill();
      ctx.stroke();
    }
    // heading tick
    const [ax, ay] = toPx(at[0], at[1]);
    const [bx, by] = toPx(at[0] + 30 * Math.cos((at[2] * Math.PI) / 180), at[1] + 30 * Math.sin((at[2] * Math.PI) / 180));
    ctx.beginPath(); ctx.moveTo(ax, ay); ctx.lineTo(bx, by); ctx.strokeStyle = sel ? "#1d5fbf" : "#333"; ctx.stroke();
    if (sel || S.mode === "check") {
      ctx.fillStyle = "#1d2125";
      ctx.font = "12px system-ui, sans-serif";
      ctx.fillText(m.id.toUpperCase(), ax + 6, ay - 6);
    }
  }
  // marks and area being drawn
  ctx.fillStyle = "#b3261e";
  S.marks.slice(2).forEach(([x, y], i) => {
    const [px, py] = toPx(x, y);
    ctx.beginPath(); ctx.arc(px, py, 5, 0, 2 * Math.PI); ctx.fill();
    ctx.font = "bold 13px system-ui, sans-serif"; ctx.fillText(i ? "B" : "A", px + 7, py - 7);
  });
  if (S.draft.length) {
    ctx.beginPath();
    S.draft.forEach(([x, y], i) => { const [px, py] = toPx(x, y); if (i) ctx.lineTo(px, py); else ctx.moveTo(px, py); });
    if (S.hover) { const [px, py] = toPx(...S.hover); ctx.lineTo(px, py); }
    ctx.strokeStyle = "#b3261e"; ctx.lineWidth = 2; ctx.stroke();
    for (const [x, y] of S.draft) { const [px, py] = toPx(x, y); ctx.fillRect(px - 3, py - 3, 6, 6); }
  }
  if (S.mode === "marks") drawMarksPad();
}

function areas() {
  const out = { ...S.field.areas };
  for (const [k, v] of Object.entries(S.changes.areas)) { if (v === null) delete out[k]; else out[k] = v; }
  return out;
}

// --- mouse and keys -----------------------------------------------------------------------

function hitModel(x, y) {
  let best = null;
  for (const m of S.field.models) {
    const at = poseOf(m);
    if (!at) continue;
    const o = S.outlines[m.id];
    let inside = false;
    if (o && o.outline && o.outline.length > 2) inside = pointIn(transform(o.outline, at), x, y);
    else inside = Math.hypot(x - at[0], y - at[1]) < 20;
    if (inside) {
      const d = Math.hypot(x - at[0], y - at[1]);
      if (!best || d < best.d) best = { id: m.id, d };
    }
  }
  return best && best.id;
}

function pointIn(poly, x, y) {
  let c = false;
  for (let i = 0, j = poly.length - 1; i < poly.length; j = i++) {
    const [xi, yi] = poly[i], [xj, yj] = poly[j];
    if ((yi > y) !== (yj > y) && x < ((xj - xi) * (y - yi)) / (yj - yi) + xi) c = !c;
  }
  return c;
}

function canvasEvents() {
  const c = els.canvas;
  let drag = null;
  const mm = (e) => { const r = c.getBoundingClientRect(); return toMm(e.clientX - r.left, e.clientY - r.top); };
  c.addEventListener("pointerdown", (e) => {
    const [x, y] = mm(e);
    c.focus();
    if (S.mode === "marks") {
      if (!S.sel || S.marks.length < 2) return; // model marks come from the pad
      if (S.marks.length < 4) S.marks.push([round1(x), round1(y)]);
      if (S.marks.length === 4) placeByMarks();
      hint(); draw();
      return;
    }
    if (S.mode === "area") {
      if (e.detail >= 2) { finishArea(); return; }
      S.draft.push([round1(x), round1(y)]);
      draw();
      return;
    }
    const id = hitModel(x, y);
    if (id && id !== S.sel) select(id);
    if (!id) return;
    const m = model(id);
    if (S.mode === "check") {
      const mv = S.check.moves[id] || [0, 0, 0, false];
      drag = { id, x, y, base: mv.slice() };
    } else if (S.field.editable && m.at) {
      drag = { id, x, y, base: m.at.slice() };
    }
    if (drag) c.setPointerCapture(e.pointerId);
  });
  c.addEventListener("pointermove", (e) => {
    const [x, y] = mm(e);
    if (S.mode === "area" && S.draft.length) { S.hover = [x, y]; draw(); }
    if (!drag) return;
    const m = model(drag.id);
    const nx = drag.base[0] + x - drag.x, ny = drag.base[1] + y - drag.y;
    if (S.mode === "check") {
      S.check.moves[drag.id] = [round1(nx), round1(ny), drag.base[2], drag.base[3]];
      draw();
    } else {
      setAt(m, [round1(nx), round1(ny), m.at[2]]);
    }
  });
  c.addEventListener("pointerup", () => {
    if (drag && S.mode === "check") rescore();
    drag = null;
  });
  c.addEventListener("keydown", (e) => {
    if (S.mode === "area") {
      if (e.key === "Enter") { finishArea(); e.preventDefault(); }
      else if (e.key === "Escape") { S.draft = []; draw(); }
      return;
    }
    if (!S.sel) return;
    const m = model(S.sel);
    const step = e.shiftKey ? 10 : 1;
    let d = null;
    if (e.key === "ArrowLeft") d = [-step, 0, 0];
    else if (e.key === "ArrowRight") d = [step, 0, 0];
    else if (e.key === "ArrowUp") d = [0, step, 0];
    else if (e.key === "ArrowDown") d = [0, -step, 0];
    else if (e.key === "q" || e.key === "Q" || e.key === "[") d = [0, 0, step];
    else if (e.key === "e" || e.key === "E" || e.key === "]") d = [0, 0, -step];
    if (!d) return;
    e.preventDefault();
    if (S.mode === "check") {
      const mv = S.check.moves[m.id] || [0, 0, 0, false];
      S.check.moves[m.id] = [mv[0] + d[0], mv[1] + d[1], mv[2] + d[2], mv[3]];
      draw();
      rescoreSoon();
    } else if (S.field.editable && m.at) {
      setAt(m, [round1(m.at[0] + d[0]), round1(m.at[1] + d[1]), round1((((m.at[2] + d[2]) % 360) + 360) % 360)]);
    }
  });
}

function setAt(m, at) {
  m.at = at;
  S.changes.models[m.id] = at;
  markDirty();
  draw();
  if (S.tab === "model") fillModelInputs();
}

// --- two marks ------------------------------------------------------------------------------

function drawMarksPad() {
  if (!els.pad) return;
  const c = els.pad;
  const o = S.outlines[S.sel];
  const r = c.getBoundingClientRect();
  const dpr = window.devicePixelRatio || 1;
  c.width = r.width * dpr; c.height = r.height * dpr;
  const ctx = c.getContext("2d");
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, r.width, r.height);
  if (!o || !o.parts) { ctx.fillText("Loading the model...", 10, 20); return; }
  const [x0, y0, x1, y1] = o.box;
  const k = Math.min((r.width - 20) / Math.max(x1 - x0, 1), (r.height - 20) / Math.max(y1 - y0, 1));
  const ox = (r.width - (x1 - x0) * k) / 2 - x0 * k, oy = (r.height + (y1 - y0) * k) / 2 + y0 * k;
  els.padView = { k, ox, oy };
  const P = ([x, y]) => [ox + x * k, oy - y * k];
  ctx.fillStyle = "rgba(29,95,191,0.15)"; ctx.strokeStyle = "rgba(29,33,37,0.7)";
  for (const p of o.parts) {
    ctx.beginPath(); p.forEach((q, i) => { const [a, b] = P(q); if (i) ctx.lineTo(a, b); else ctx.moveTo(a, b); }); ctx.closePath(); ctx.fill(); ctx.stroke();
  }
  ctx.fillStyle = "#b3261e"; ctx.font = "bold 13px system-ui, sans-serif";
  S.marks.slice(0, 2).forEach((q, i) => { const [a, b] = P(q); ctx.beginPath(); ctx.arc(a, b, 5, 0, 2 * Math.PI); ctx.fill(); ctx.fillText(i ? "B" : "A", a + 7, b - 7); });
}

function padClick(e) {
  if (S.marks.length >= 2 || !els.padView) return;
  const r = els.pad.getBoundingClientRect();
  const { k, ox, oy } = els.padView;
  let x = (e.clientX - r.left - ox) / k, y = (oy - (e.clientY - r.top)) / k;
  // Snap to the nearest part corner within 8 px.
  const o = S.outlines[S.sel];
  let best = null;
  for (const p of o.parts) for (const q of p) {
    const d = Math.hypot((q[0] - x) * k, (q[1] - y) * k);
    if (d < 8 && (!best || d < best.d)) best = { q, d };
  }
  if (best) [x, y] = best.q;
  S.marks.push([round1(x), round1(y)]);
  hint();
  draw();
}

async function placeByMarks() {
  const [a, b, c, d] = S.marks;
  const r = await post("/api/fields/twopoint", { model_a: a, model_b: b, mat_a: c, mat_b: d });
  const m = model(S.sel);
  if (r.error) { els.markMsg.textContent = r.error; return; }
  setAt(m, r.at);
  modelList();
  els.markMsg.textContent = r.warning || `Placed. The marks are ${Math.round(r.mat_mm)} mm apart on the mat.`;
}

// --- areas ------------------------------------------------------------------------------------

function finishArea() {
  if (S.draft.length < 3) { els.hint.textContent = "An area needs at least 3 corners."; return; }
  const pts = S.draft.slice();
  S.draft = []; S.hover = null;
  S.pendingArea = pts;
  S.tab = "areas";
  panel();
  draw();
}

function areaName(base) {
  const all = areas();
  let n = 1;
  while (all[`${base}-${n}`]) n++;
  return `${base}-${n}`;
}

// --- check scoring -----------------------------------------------------------------------------

async function startCheck() {
  S.check = { moves: {}, joints: {}, contacts: null, tokens: S.field.rules.tokens_start, result: null, busy: true };
  panel();
  await rescore();
}

let scoreTimer = null;
function rescoreSoon() {
  clearTimeout(scoreTimer);
  scoreTimer = setTimeout(rescore, 250);
}

async function rescore() {
  if (!S.check) return;
  S.check.busy = true;
  if (S.tab === "scoring") panel();
  const r = await post("/api/fields/score", { f: S.field.id, moves: S.check.moves, joints: S.check.joints,
    contacts: S.check.contacts, tokens: S.check.tokens });
  S.check.busy = false;
  if (r.error) { S.check.error = r.error; } else {
    S.check.result = r;
    S.check.error = null;
    if (S.check.contacts === null) S.check.contacts = r.contacts;
  }
  if (S.tab === "scoring") panel();
}

// --- right panel ---------------------------------------------------------------------------------

function num(label, value, onchange, attrs = {}) {
  const i = h("input", { type: "number", value: value ?? "", ...attrs, disabled: !S.field.editable,
    on: { change: () => onchange(i.value === "" ? null : Number(i.value)) } });
  return h("label", {}, label, i);
}

function fillModelInputs() {
  if (!els.mx) return;
  const m = model(S.sel);
  if (!m || !m.at) return;
  els.mx.value = fmt(m.at[0]); els.my.value = fmt(m.at[1]); els.mh.value = fmt(m.at[2]);
}

function panel() {
  if (!els.panel) return;
  for (const b of els.tabs.children) b.setAttribute("aria-selected", b.dataset.tab === S.tab ? "true" : "false");
  const p = els.panel;
  p.innerHTML = "";
  els.pad = null; els.mx = null;
  if (S.tab === "model") modelPanel(p);
  else if (S.tab === "areas") areasPanel(p);
  else if (S.tab === "rules") rulesPanel(p);
  else scoringPanel(p);
}

function modelPanel(p) {
  const m = model(S.sel);
  if (!m) { p.append(h("p", { class: "muted", text: "Pick a mission model in the list or on the mat." })); return; }
  p.append(h("h2", { text: m.name }));
  if (m.dock) { p.append(h("p", { class: "muted", text: "This model sits on a dock. The team picks the dock before each match." })); return; }
  if (!m.at) {
    p.append(h("p", { text: "Not placed yet." }));
    if (S.field.editable) p.append(h("button", { text: "Put it in the middle of the mat", on: { click: () => {
      const [w, hh] = S.field.mat.size_mm; setAt(m, [round1(w / 2), round1(hh / 2), 0]); modelList(); panel();
    } } }));
    if (S.field.editable) p.append(h("p", { class: "muted", text: "Or click Place with two marks." }));
  } else {
    const set = (i) => (v) => { if (v == null) return; const at = m.at.slice(); at[i] = v; setAt(m, at); };
    const a = num("x (mm from the left edge of the mat)", fmt(m.at[0]), set(0), { step: 1 });
    const b = num("y (mm from the bottom edge of the mat)", fmt(m.at[1]), set(1), { step: 1 });
    const c = num("Turn (degrees)", fmt(m.at[2]), set(2), { step: 1 });
    [els.mx, els.my, els.mh] = [a, b, c].map((l) => l.querySelector("input"));
    p.append(a, b, c);
  }
  if (S.mode === "marks" && S.field.editable) {
    els.pad = h("canvas", { class: "fe-pad", "aria-label": "The model seen from above. Click two marks on it.", on: { click: padClick } });
    els.markMsg = h("p", { class: "fe-markmsg", role: "status" });
    p.append(h("h2", { text: "Place with two marks" }), h("p", { class: "muted", text: "Click two marks on this outline of the model, then the same two marks on the mat. Corners snap." }),
      els.pad, h("button", { text: "Start the marks again", on: { click: () => { S.marks = []; hint(); draw(); els.markMsg.textContent = ""; } } }), els.markMsg);
    requestAnimationFrame(drawMarksPad);
  }
  const o = S.outlines[m.id];
  if (o && o.error) p.append(h("p", { class: "error", text: o.error }));
}

const KIND_WORDS = { home: "Home", launch: "Launch area", scoring: "Scoring area" };

function areasPanel(p) {
  const all = areas();
  if (S.pendingArea) {
    const name = h("input", { value: areaName("area"), autocomplete: "off" });
    const kind = h("select", {}, Object.entries(KIND_WORDS).map(([k, v]) => h("option", { value: k, text: v, selected: k === "scoring" })));
    const homes = Object.entries(all).filter(([, a]) => a.kind === "home").map(([k]) => k);
    const home = h("select", {}, homes.map((k) => h("option", { value: k, text: k })));
    const homeLabel = h("label", { hidden: true }, "Part of home", home);
    kind.onchange = () => (homeLabel.hidden = kind.value !== "launch" || !homes.length);
    p.append(h("h2", { text: "New area" }), h("p", { class: "muted", text: `${S.pendingArea.length} corners` }),
      h("label", {}, "Name", name), h("label", {}, "Kind", kind), homeLabel,
      h("button", { class: "primary", text: "Keep this area", on: { click: () => {
        const key = name.value.trim().toLowerCase().replace(/[^a-z0-9-]+/g, "-") || areaName("area");
        S.changes.areas[key] = { kind: kind.value, name: name.value.trim(), points: S.pendingArea,
          home: kind.value === "launch" ? home.value : null };
        S.pendingArea = null; S.selArea = key; markDirty(); panel(); draw();
      } } }), " ",
      h("button", { text: "Throw it away", on: { click: () => { S.pendingArea = null; panel(); } } }));
    return;
  }
  p.append(h("h2", { text: "Areas" }));
  if (S.field.editable) p.append(h("p", { class: "muted", text: "Click Draw an area above the mat to add one." }));
  const ul = h("ul", { class: "rows fe-areas", role: "list" });
  for (const [k, a] of Object.entries(all)) {
    const li = h("li", { class: "row click" + (k === S.selArea ? " sel" : ""), on: { click: () => { S.selArea = k; panel(); draw(); } } },
      h("span", {}, h("b", { text: a.name || k }), h("br"), h("span", { class: "muted", text: (KIND_WORDS[a.kind] || a.kind) + (a.home ? `, in ${a.home}` : "") + (a.points ? "" : ", moves with its model") })));
    if (S.field.editable) li.append(h("span", { class: "spacer" }), h("button", { text: "Remove", on: { click: (e) => {
      e.stopPropagation(); S.changes.areas[k] = null; markDirty(); panel(); draw();
    } } }));
    ul.append(li);
  }
  if (!Object.keys(all).length) ul.append(h("li", { class: "row muted", text: "No areas yet." }));
  p.append(ul);
}

function rulesPanel(p) {
  const r = { ...S.field.rules, ...S.changes.rules };
  const ch = (k) => (v) => { S.changes.rules[k] = v; markDirty(); };
  p.append(h("h2", { text: "Rules" }),
    num("Match time (seconds)", r.match_seconds, ch("match_seconds"), { min: 1 }),
    num("Height limit (mm)", r.height_limit_mm, ch("height_limit_mm"), { min: 1 }),
    num("Precision tokens at the start", r.tokens_start, (v) => { ch("tokens_start")(v); panel(); }, { min: 0, max: 12 }));
  const start = r.tokens_start ?? 0;
  if (start > 0) {
    const pts = { ...(r.token_points || {}) };
    const table = h("table", { class: "fe-table" }, h("tr", {}, h("th", { text: "Tokens left" }), h("th", { text: "Points" })));
    for (let n = 0; n <= start; n++) {
      const i = h("input", { type: "number", value: pts[n] ?? 0, min: 0, disabled: !S.field.editable, "aria-label": `Points for ${n} tokens left`,
        on: { change: () => { pts[n] = Number(i.value); S.changes.rules.token_points = { ...pts }; markDirty(); } } });
      table.append(h("tr", {}, h("td", { text: String(n) }), h("td", {}, i)));
    }
    p.append(table);
  }
}

function scoringPanel(p) {
  const c = S.check;
  if (!c) return;
  const res = c.result;
  const total = h("p", { class: "fe-total" }, h("b", { text: res ? `Score: ${res.total}` : "Working out the score..." }));
  p.append(total);
  if (c.busy && !res) p.append(h("p", { class: "muted", text: "The first check measures every model. It can take a minute." }));
  if (c.error) p.append(h("p", { class: "error", text: c.error }));
  const row = h("div", { class: "fe-row" });
  if (S.field.rules.tokens_start) {
    const sel = h("select", { "aria-label": "Precision tokens left", on: { change: () => { c.tokens = Number(sel.value); rescore(); } } });
    for (let n = S.field.rules.tokens_start; n >= 0; n--) sel.append(h("option", { value: n, text: String(n), selected: n === c.tokens }));
    row.append(h("label", { class: "inline" }, "Tokens left ", sel));
  }
  row.append(h("button", { text: "Put everything back", on: { click: () => { S.check = null; startCheck(); draw(); } } }));
  p.append(row);

  const m = model(S.sel);
  if (m && res) {
    const box = h("div", { class: "fe-hand" }, h("h2", { text: m.name }));
    const mv = c.moves[m.id] || [0, 0, 0, false];
    box.append(h("button", { text: mv[3] ? "Turn it right side up" : "Flip it over", on: { click: () => {
      c.moves[m.id] = [mv[0], mv[1], mv[2], !mv[3]]; rescore();
    } } }));
    for (const j of m.joints) {
      const key = `${m.id}.${j}`;
      const val = c.joints[key] ?? 0;
      const out = h("span", { text: ` ${val}` });
      const sl = h("input", { type: "range", min: -180, max: 180, value: val, "aria-label": `Move ${j}`, on: {
        input: () => { out.textContent = ` ${sl.value}`; c.joints[key] = Number(sl.value); rescoreSoon(); } } });
      box.append(h("label", {}, `Move ${j}`, out, sl));
    }
    const mine = (res.bodies || []).filter((b) => b.split(".")[0] === m.id);
    const touching = (c.contacts || []).filter(([a, b]) => mine.includes(a) || mine.includes(b));
    if (mine.length) {
      box.append(h("p", { class: "muted", text: "Touching. Clear a box when a piece no longer touches something." }));
      for (const pair of touching) {
        const cb = h("input", { type: "checkbox", checked: true, on: { change: () => {
          c.contacts = c.contacts.filter((q) => q.join() !== pair.join()); rescore();
        } } });
        box.append(h("label", { class: "check" }, cb, ` ${pair.join(" and ")}`));
      }
      const other = h("select", { "aria-label": "Something it touches" }, h("option", { value: "mat", text: "the mat" }),
        (res.bodies || []).filter((b) => !mine.includes(b)).map((b) => h("option", { value: b, text: b })));
      const part = h("select", { "aria-label": "Part of this model" }, mine.map((b) => h("option", { value: b, text: b })));
      box.append(h("div", { class: "fe-row" }, part, h("span", { text: "touches" }), other,
        h("button", { text: "Add", on: { click: () => { c.contacts = [...(c.contacts || []), [part.value, other.value]]; rescore(); } } })));
    }
    p.append(box);
  } else {
    p.append(h("p", { class: "muted", text: "Pick a model to move it, flip it or turn its moving parts." }));
  }

  if (res) {
    const ul = h("ul", { class: "fe-missions", role: "list" });
    for (const ms of res.list) {
      const li = h("li", {}, h("div", { class: "fe-mhead" }, h("b", { text: `${ms.id} ${ms.name}` }), h("span", { class: "spacer" }), h("b", { text: String(ms.points) })));
      if (ms.not_scored) li.append(h("p", { class: "muted", text: ms.not_scored }));
      if (ms.zeroed) li.append(h("p", { class: "fe-warn", text: ms.zeroed }));
      for (const cond of ms.conditions) {
        li.append(h("p", { class: "fe-cond " + (cond.passed ? "pass" : "fail") },
          h("span", { text: cond.passed ? "Passes" : cond.scored ? "Fails" : "Not checked" }), " ", cond.text || "",
          cond.points ? ` (${cond.points})` : ""));
      }
      ul.append(li);
    }
    p.append(ul);
  }
}

// --- mat picture --------------------------------------------------------------------------------

function matDialog() {
  const dlg = h("div", { class: "fe-dialog", role: "dialog", "aria-label": "Mat picture" });
  const err = h("p", { class: "error", role: "alert" });
  const file = h("input", { type: "file", accept: "image/*" });
  const body = h("div");
  const close = () => dlg.remove();
  dlg.append(h("div", { class: "panel fe-dialog-box" }, h("h1", { text: "Mat picture" }),
    h("p", { text: "Add a picture of your mat. Use a scan or a photo of your own printed mat." }),
    h("label", {}, "Choose a picture", file), body, err, h("p", {}, h("button", { text: "Close", on: { click: close } }))));
  document.body.append(dlg);
  file.onchange = () => {
    const f = file.files[0];
    if (!f) return;
    const rd = new FileReader();
    rd.onload = () => {
      const data = rd.result;
      body.innerHTML = "";
      const send = async (kind, corners) => {
        err.textContent = "Saving the picture...";
        const r = await post("/api/fields/mat", { f: S.field.id, kind, data, corners });
        if (r.error) { err.textContent = r.error; return; }
        S.field.mat.image = true;
        close();
        loadMat();
      };
      body.append(h("p", {}, h("button", { text: "Scan or flat picture (its edges are the mat edges)", on: { click: () => send("flat") } })),
        h("p", {}, h("button", { text: "Photo (click the mat corners)", on: { click: () => photo(data, send, body) } })));
    };
    rd.readAsDataURL(f);
  };
}

function photo(data, send, body) {
  body.innerHTML = "";
  const names = ["bottom left", "bottom right", "top right", "top left"];
  const corners = [];
  const say = h("p", { role: "status", text: "Click the bottom left corner of the mat (the corner in the left home)." });
  const cv = h("canvas", { class: "fe-photo" });
  const img = new Image();
  const use = h("button", { class: "primary", text: "Use this picture", disabled: true, on: { click: () => send("photo", corners) } });
  const redo = h("button", { text: "Start the corners again", on: { click: () => { corners.length = 0; use.disabled = true; say.textContent = "Click the bottom left corner of the mat (the corner in the left home)."; paint(); } } });
  body.append(say, cv, h("p", {}, use, " ", redo));
  let k = 1;
  const paint = () => {
    const w = Math.min(820, window.innerWidth - 80), hh = Math.min(420, window.innerHeight - 260);
    k = Math.min(w / img.width, hh / img.height);
    cv.width = img.width * k; cv.height = img.height * k;
    const ctx = cv.getContext("2d");
    ctx.drawImage(img, 0, 0, cv.width, cv.height);
    ctx.strokeStyle = "#b3261e"; ctx.fillStyle = "#b3261e"; ctx.lineWidth = 2;
    ctx.beginPath();
    corners.forEach(([x, y], i) => { if (i) ctx.lineTo(x * k, y * k); else ctx.moveTo(x * k, y * k); });
    if (corners.length === 4) ctx.closePath();
    ctx.stroke();
    corners.forEach(([x, y]) => ctx.fillRect(x * k - 4, y * k - 4, 8, 8));
  };
  img.onload = paint;
  img.src = data;
  cv.onclick = (e) => {
    if (corners.length >= 4) return;
    const r = cv.getBoundingClientRect();
    corners.push([(e.clientX - r.left) / k, (e.clientY - r.top) / k]);
    say.textContent = corners.length < 4 ? `Click the ${names[corners.length]} corner of the mat.` : "All four corners are set.";
    use.disabled = corners.length < 4;
    paint();
  };
}

// --- start ---------------------------------------------------------------------------------------

if (params.get("f")) openField(params.get("f")).catch(() => home());
else home();
window.fieldEditor = S; // for scripts that drive the page in tests
