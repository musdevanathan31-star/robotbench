// The FLL field in the 3D view (board, walls, mat, launch and home areas, mission models) and
// the Field tab's launch area and start position list. The server sends the field as its own
// message, so robot updates never touch it. Message format: docs/build/shell.md.
// program.js places the robot at the start position in both the Program and Field tabs.

const S = window.studio;
const $ = (id) => document.getElementById(id);

if (S) setup();

function setup() {
  const { THREE, view } = S;
  const send = (m) => S.send(m);
  const MM = 0.001;

  // The field's own group, drawn only when a tab asks for it.
  const group = new THREE.Group();
  group.visible = false;
  view.scene.add(group);

  const fv = (S.fieldView = {
    group,
    info: null, // the field message
    state: "idle", // idle, loading, ready, none (no environment), error
    listeners: [],
    show(on) {
      group.visible = !!on && fv.state === "ready";
    },
    // The whole table, seen from the south, a little above.
    frame() {
      if (!fv.info) return;
      const [x0, y0, x1, y1] = walls(fv.info.table);
      const c = new THREE.Vector3(((x0 + x1) / 2) * MM, 0, (-(y0 + y1) / 2) * MM);
      const span = (x1 - x0) * MM;
      view.controls.target.copy(c);
      view.camera.position.set(c.x, c.y + 1.05 * span, c.z + 0.75 * span);
      view.camera.near = 0.01;
      view.camera.far = 50;
      view.camera.updateProjectionMatrix();
    },
  });

  // Mission models in a run. run_started's `field` names each model's field groups, and a
  // frame's `f` (model index) and `fg` (field group) hold glTF transforms from where the
  // model is drawn to where it is now. Models a frame leaves out are where they're drawn.
  fv.models = [];
  fv.runField = null;
  fv.setRun = (info) => {
    fv.runField = info || null;
    const byName = new Map((info?.models || []).map((m, k) => [m.model, [k, m]]));
    for (const o of fv.models) {
      const u = o.userData;
      const hit = byName.get(u.model);
      if (!hit) {
        u.owner = u.fgroup = undefined;
        continue;
      }
      const [k, m] = hit;
      const bid = u.id.slice(u.model.length + 1);
      u.owner = String(k);
      u.fgroup = String(m.parts[bid] ?? m.main);
    }
    fv.applyRun(null);
  };
  const fm = new THREE.Matrix4();
  fv.applyRun = (frame) => {
    const f = (fv.runField && frame && frame.f) || {};
    const fg = (fv.runField && frame && frame.fg) || {};
    for (const o of fv.models) {
      const u = o.userData;
      const a = u.fgroup !== undefined ? fg[u.fgroup] || f[u.owner] : undefined;
      if (a) o.matrix.multiplyMatrices(fm.fromArray(a), u.base);
      else o.matrix.copy(u.base);
    }
  };

  function walls(t) {
    const [ox, oy] = t.mat_offset_mm;
    return [-ox, -oy, t.inside_mm[0] - ox, t.inside_mm[1] - oy];
  }

  // Mat millimeters (x east, y north) to glTF meters (x east, y up, -z north).
  const at = (x, y, h = 0) => new THREE.Vector3(x * MM, h, -y * MM);

  function box(w, h, d, color, center) {
    const m = new THREE.Mesh(new THREE.BoxGeometry(w, h, d), new THREE.MeshStandardMaterial({ color, roughness: 0.9 }));
    m.position.copy(center);
    return m;
  }

  function tableMeshes(msg) {
    const out = [];
    const t = msg.table;
    const [x0, y0, x1, y1] = walls(t);
    const wt = t.wall_thickness_mm, wh = t.wall_height_mm;
    const [sw, sh] = t.surface_mm;
    const cx = (x0 + x1) / 2, cy = (y0 + y1) / 2;
    // Board: the plywood top, 19 mm thick, just under the mat.
    out.push(box(sw * MM, 0.019, sh * MM, 0xd9c9a8, at(cx, cy, -0.0095 - 0.0006)));
    // Walls: south and north run the full length, west and east fit between them.
    const len = x1 - x0 + 2 * wt, wid = y1 - y0;
    const wood = 0xb88a55;
    out.push(box(len * MM, wh * MM, wt * MM, wood, at(cx, y0 - wt / 2, (wh / 2) * MM)));
    out.push(box(len * MM, wh * MM, wt * MM, wood, at(cx, y1 + wt / 2, (wh / 2) * MM)));
    out.push(box(wt * MM, wh * MM, wid * MM, wood, at(x0 - wt / 2, cy, (wh / 2) * MM)));
    out.push(box(wt * MM, wh * MM, wid * MM, wood, at(x1 + wt / 2, cy, (wh / 2) * MM)));
    // Mat: the image on a plane, south-west corner at the origin.
    const [mw, mh] = msg.mat.size_mm;
    const matMat = new THREE.MeshBasicMaterial({ color: 0xf2f2ee });
    if (msg.mat.image) {
      const tex = new THREE.TextureLoader().load(`/mat/field.png?p=${encodeURIComponent(S.token)}`);
      tex.colorSpace = THREE.SRGBColorSpace;
      tex.anisotropy = 8;
      matMat.map = tex;
      matMat.color.set(0xffffff);
    }
    const mat = new THREE.Mesh(new THREE.PlaneGeometry(mw * MM, mh * MM), matMat);
    mat.rotation.x = -Math.PI / 2;
    mat.position.copy(at(mw / 2, mh / 2, 0));
    mat.name = "mat";
    out.push(mat);
    // Launch and home area outlines, a little above the mat.
    for (const a of msg.areas) {
      const material = new THREE.LineBasicMaterial({ color: a.color, transparent: true, opacity: a.name.startsWith("launch") ? 0.9 : 0.45 });
      for (const line of a.lines) {
        const geo = new THREE.BufferGeometry().setFromPoints(line.map(([x, y]) => at(x, y, 0.0008)));
        out.push(new THREE.LineLoop(geo, material));
      }
    }
    return out;
  }

  async function build(msg) {
    const note = $("field-loading");
    const keys = [...new Set(msg.instances.map((i) => i.mesh))];
    let done = 0;
    note.hidden = false;
    note.textContent = `Loading the field, 0 of ${keys.length} parts`;
    const loaded = new Map();
    await Promise.all(keys.map(async (k) => {
      loaded.set(k, await view.template(k));
      done += 1;
      if (done % 20 === 0 || done === keys.length) note.textContent = `Loading the field, ${done} of ${keys.length} parts`;
    }));
    group.clear();
    for (const m of tableMeshes(msg)) group.add(m);
    const models = new THREE.Group();
    models.name = "models";
    fv.models = [];
    for (const inst of msg.instances) {
      const o = loaded.get(inst.mesh).clone();
      o.matrixAutoUpdate = false;
      o.matrix.fromArray(inst.m);
      o.userData = { id: inst.id, part: inst.part, model: inst.model, base: o.matrix.clone() };
      models.add(o);
      fv.models.push(o);
    }
    group.add(models);
    fv.runField = null;
    note.hidden = true;
    fv.info = msg;
    fv.state = "ready";
    window.studioTiming.fieldShownMs = performance.now();
    for (const fn of fv.listeners) fn("ready");
  }

  // --- Field tab panel ------------------------------------------------------------------------

  let active = false;
  let positions = [];
  let current = null; // the position name the robot is at
  let area = null;

  function renderPanel() {
    const none = fv.state === "none" || fv.state === "error";
    $("fd-none").hidden = !none;
    $("fd-body").hidden = none;
    // Mission models block the robot in runs with physics on (FieldWorld), the default.
    $("fd-note").hidden = true;
    if (fv.state === "error") $("fd-none").querySelector("p").textContent = fv.error;
    if (!area) {
      const cur = positions.find((p) => p.name === current);
      area = cur ? cur.area : "launch-left";
    }
    document.querySelectorAll("[data-area]").forEach((b) => b.setAttribute("aria-pressed", String(b.dataset.area === area)));
    const list = $("fd-positions");
    list.innerHTML = "";
    const rows = positions.filter((p) => p.area === area);
    if (!rows.length) {
      list.innerHTML = `<li class="row"><span class="muted">No start positions in this launch area.</span></li>`;
    }
    for (const p of rows) {
      const li = document.createElement("li");
      li.className = "row click" + (p.name === current ? " sel" : "");
      li.innerHTML = `<span></span><span class="muted"></span>`;
      li.children[0].textContent = p.name;
      const atts = (p.attachments || []).map((a) => (a.file || a).split("/").pop().replace(".tdl.yaml", ""));
      li.children[1].textContent = `x ${p.x}, y ${p.y}, heading ${p.heading}` + (atts.length ? `. ${atts.join(", ")}` : "");
      li.onclick = () => send({ type: "position_pick", name: p.name });
      list.appendChild(li);
    }
    const cur = positions.find((p) => p.name === current);
    $("fd-where").textContent = cur
      ? `The robot is at ${cur.name}${cur.program ? `. Program ${cur.program}` : ""}.`
      : "The robot is where you left it. Pick a start position to move it.";
  }

  document.querySelectorAll("[data-area]").forEach((b) => (b.onclick = () => {
    area = b.dataset.area;
    // Move the robot to the first position in that area unless it's already there.
    const cur = positions.find((p) => p.name === current);
    const first = positions.find((p) => p.area === area);
    if ((!cur || cur.area !== area) && first) send({ type: "position_pick", name: first.name });
    renderPanel();
  }));

  function showEnvName() {
    const sel = $("context").querySelector("select option");
    if (sel && fv.info) sel.textContent = fv.info.name;
  }
  function onTab(name) {
    active = name === "field";
    if (active) {
      send({ type: "positions_list" });
      renderPanel();
      showEnvName();
    }
  }
  S.onTab.push(onTab);

  S.handlers.push((msg) => {
    switch (msg.type) {
      case "project":
        if (fv.state === "idle" || fv.state === "error") send({ type: "field_get" });
        send({ type: "positions_list" });
        break;
      case "field_loading":
        fv.state = "loading";
        $("field-loading").hidden = false;
        $("field-loading").textContent = "Loading the field";
        break;
      case "field":
        build(msg);
        break;
      case "field_none":
        fv.state = "none";
        $("field-loading").hidden = true;
        if (active) renderPanel();
        break;
      case "field_error":
        fv.state = "error";
        fv.error = msg.message;
        $("field-loading").hidden = true;
        if (active) renderPanel();
        for (const fn of fv.listeners) fn("error");
        break;
      case "positions":
        positions = msg.positions || [];
        current = msg.position;
        if (active) renderPanel();
        break;
      case "start_pose":
        if (msg.position !== undefined) current = msg.position;
        if (current) {
          const cur = positions.find((p) => p.name === current);
          if (cur) area = cur.area;
        }
        if (active) renderPanel();
        break;
    }
  });
  fv.listeners.push(() => {
    if (!active) return;
    renderPanel();
    showEnvName();
  });
  if (document.querySelector('[data-tab="field"]')?.getAttribute("aria-selected") === "true") onTab("field");
}
