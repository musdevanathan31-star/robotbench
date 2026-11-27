// The FLL field in the 3D view (board, walls, mat, launch and home areas, mission models) and
// the field message. The server sends the field as its own
// message, so robot updates never touch it. Message format: docs/build/shell.md.
// program.js places the robot at the start position and lists the start positions.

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
      // A narrow view (the Program tab beside a field window) backs off so the table fits.
      const aspect = (view.persp || view.camera).aspect || 1.7;
      const span = (x1 - x0) * MM * Math.max(1, 1.7 / aspect);
      view.controls.target.copy(c);
      view.camera.position.set(c.x, c.y + 1.05 * span, c.z + 0.75 * span);
      view.camera.near = 0.01;
      view.camera.far = 50;
      view.camera.zoom = 1;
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

  // --- messages -------------------------------------------------------------------------------
  // Start positions are picked in the Program tab's run bar (program.js).

  function showEnvName() {
    const el = $("menu-env");
    if (!el) return;
    el.textContent = fv.state === "ready" ? `${fv.info.name} field` : fv.state === "none" ? "This project has no FLL field." : fv.state === "error" ? fv.error : "";
    el.hidden = !el.textContent;
  }

  S.handlers.push((msg) => {
    switch (msg.type) {
      case "project":
        if (fv.state === "idle" || fv.state === "error") send({ type: "field_get" });
        break;
      case "field_loading":
        fv.state = "loading";
        $("field-loading").hidden = false;
        $("field-loading").textContent = "Loading the field";
        break;
      case "field":
        build(msg).then(showEnvName);
        break;
      case "field_none":
        fv.state = "none";
        $("field-loading").hidden = true;
        showEnvName();
        break;
      case "field_error":
        fv.state = "error";
        fv.error = msg.message;
        $("field-loading").hidden = true;
        showEnvName();
        for (const fn of fv.listeners) fn("error");
        break;
    }
  });
}
