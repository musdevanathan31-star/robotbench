// Program tab: the block and Python editors, live runs, the hub panel and the timeline.
// The server runs the program and sends frames; this page plays them at the chosen speed.
// Message format: docs/build/liveruns.md.

const S = window.studio;
const $ = (id) => document.getElementById(id);

if (S) setup();

function setup() {
  const { THREE, view, token } = S;
  const send = (m) => S.send(m);
  const area = $("area-program");

  // --- browser storage, for per-viewer choices only --------------------------------------

  function storeGet(key, fallback) {
    try {
      const v = localStorage.getItem(key);
      return v === null ? fallback : JSON.parse(v);
    } catch (e) {
      return fallback;
    }
  }
  function storeSet(key, value) {
    try {
      localStorage.setItem(key, JSON.stringify(value));
    } catch (e) {
      /* the page works without storage */
    }
  }
  const key = (k) => `studio:program:${token}:${k}`;

  // --- state ------------------------------------------------------------------------------

  let active = false; // the Program tab is on screen
  let files = [], examples = [];
  let prog = null; // {name, kind}
  let saveTimer = null, saveId = 0, programmatic = false;
  let checkError = null; // Python syntax error {line, message}
  let ws = null; // Blockly workspace
  let blocklyReady = null;
  let cm = null, cmView = null; // CodeMirror editors
  let start = { x: 0, y: 0, heading: 0 };
  let mat = "plain";
  let bases = new Map(); // instance id -> base Matrix4 (placed, glTF)
  let floorY = 0;
  let run = null; // the run on screen
  let lastDoneRun = null;
  const play = { t: 0, playing: false, paused: false, waiting: true, speed: 1, wall: 0, sentAt: 0 };
  let runLineMark = null, errorMark = null, stepping = false;
  let lastShown = -1;
  let follow = false, showPath = false;
  let devices = {}; // port letter -> {name, id}
  let onField = false; // the Field tab is on screen; it shows the robot at its start too
  let ref = null; // {point: [x, y] mm, forward: degrees}: the robot's start point as placed
  let position = null; // the named start position the robot is at
  let positions = [];
  let blocked = []; // messages: the robot is inside a wall or a mission model at the start
  const fv = S.fieldView;

  // --- the field: mat, floor grid, start outline, path ------------------------------------

  const field = new THREE.Group();
  field.visible = false;
  view.scene.add(field);
  const floorGrid = new THREE.GridHelper(2.4, 24, 0xc4c9cf, 0xdde1e5);
  field.add(floorGrid);
  const matTex = new THREE.TextureLoader().load("/mat/line-oval.png");
  matTex.colorSpace = THREE.SRGBColorSpace;
  const matMesh = new THREE.Mesh(new THREE.PlaneGeometry(1.2, 0.9), new THREE.MeshBasicMaterial({ map: matTex }));
  matMesh.rotation.x = -Math.PI / 2;
  matMesh.position.y = 0.0002;
  field.add(matMesh);
  const outline = new THREE.LineLoop(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color: 0x59636e, transparent: true, opacity: 0.5 }));
  field.add(outline);
  const pathLine = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({ color: 0x1d5fbf }));
  pathLine.visible = false;
  field.add(pathLine);

  const viewButtons = $("view-list");
  const followBtn = document.createElement("button");
  followBtn.setAttribute("role", "menuitem");
  followBtn.textContent = "Follow robot";
  followBtn.setAttribute("aria-pressed", "false");
  followBtn.hidden = true;
  const pathBtn = document.createElement("button");
  pathBtn.setAttribute("role", "menuitem");
  pathBtn.textContent = "Show path";
  pathBtn.setAttribute("aria-pressed", "false");
  pathBtn.hidden = true;
  viewButtons.append(followBtn, pathBtn);
  followBtn.onclick = () => {
    follow = !follow;
    followBtn.setAttribute("aria-pressed", String(follow));
  };
  pathBtn.onclick = () => {
    showPath = !showPath;
    pathBtn.setAttribute("aria-pressed", String(showPath));
    pathLine.visible = showPath;
  };

  function startMatrix(s) {
    const m = new THREE.Matrix4().makeRotationY((s.heading * Math.PI) / 180);
    m.setPosition(s.x / 1000, -floorY, -s.y / 1000);
    return m;
  }

  // A start position in mat millimeters is the point between the drive wheels and the way
  // the robot faces. The server's start moves the robot as placed in its model file.
  function matPose(s) {
    const a = (s.heading * Math.PI) / 180;
    const [px, py] = ref.point;
    return {
      x: s.x + Math.cos(a) * px - Math.sin(a) * py,
      y: s.y + Math.sin(a) * px + Math.cos(a) * py,
      heading: (((s.heading + ref.forward) % 360) + 360) % 360,
    };
  }
  function startFromMat(m) {
    const h = m.heading - ref.forward;
    const a = (h * Math.PI) / 180;
    const [px, py] = ref.point;
    return { x: m.x - (Math.cos(a) * px - Math.sin(a) * py), y: m.y - (Math.sin(a) * px + Math.cos(a) * py), heading: h };
  }
  const onEnvMat = () => mat === "field" && fv && fv.state === "ready";

  // --- tab switching ------------------------------------------------------------------------

  let savedCams = { other: null, program: null, field: null };
  function camState() {
    return { p: view.camera.position.clone(), t: view.controls.target.clone(), zoom: view.camera.zoom };
  }
  function setCam(c) {
    view.camera.position.copy(c.p);
    view.controls.target.copy(c.t);
    view.camera.zoom = c.zoom || 1;
    view.camera.updateProjectionMatrix();
  }

  function onTab(name) {
    const was = active, wasField = onField;
    const before = was ? "program" : wasField ? "field" : null;
    active = name === "program";
    onField = false; // the Field tab is part of the Program tab now
    if (before && before !== name) savedCams[before] = camState();
    if ((active || onField) && !before) {
      savedCams.other = camState();
      captureBases();
      view.grid.visible = false;
    }
    if (active && !was) {
      field.visible = true;
      followBtn.hidden = pathBtn.hidden = false;
      renderContext();
      layoutEditors();
      if (savedCams.program) setCam(savedCams.program);
      else frameField();
      if (!run) showStart();
      else showFrame(true);
      send({ type: "programs_list" });
      send({ type: "positions_list" });
      send({ type: "start_get", robot: true });
    } else if (!active && was) {
      field.visible = false;
      followBtn.hidden = pathBtn.hidden = true;
    }
    if (onField && !wasField) {
      // The Field tab shows the robot at its start position on the environment's field.
      if (savedCams.field) setCam(savedCams.field);
      else if (fv && fv.state === "ready") fv.frame();
      showStart();
      send({ type: "start_get", robot: true });
    }
    showEnvField();
    if (!active && !onField && before) {
      restoreBases();
      view.grid.visible = true;
      if (savedCams.other) setCam(savedCams.other);
    }
  }

  // The environment's field is drawn in the Field tab, and in the Program tab when the mat
  // is the environment's.
  function showEnvField() {
    if (!fv) return;
    const on = onField || (active && mat === "field");
    fv.show(on);
    floorGrid.visible = !(active && mat === "field");
    // With physics on, runs on the field use FieldWorld, and mission models block the robot.
    const note = $("pg-field-note");
    note.textContent = "With physics off, mission models don't block the robot.";
    note.hidden = !(mat === "field" && fv.state === "ready" && !$("set-physics").checked);
  }
  if (fv) {
    fv.listeners.push((state) => {
      if (state !== "ready") return;
      const o = $("mat-field");
      o.hidden = false;
      o.textContent = `${fv.info.name} mat`;
      if (mat === "field") $("set-mat").value = "field";
      if ($("score-total").hidden) S.score.clear();
      showEnvField();
      if (onField && !savedCams.field) fv.frame();
      if (active && mat === "field" && !savedCams.program) frameField();
      renderContext();
    });
  }
  S.onTab.push(onTab);

  function frameField() {
    // The whole mat when there is one, otherwise the robot's start position.
    if (onEnvMat()) return fv.frame();
    const onMat = mat === "line-oval";
    const c = onMat ? new THREE.Vector3(0, 0, 0) : new THREE.Vector3(start.x / 1000, 0, -start.y / 1000);
    const r = onMat ? 1.0 : 0.45;
    view.controls.target.copy(c);
    view.camera.position.set(c.x, c.y + 1.1 * r, c.z + 0.75 * r);
    view.camera.near = 0.005;
    view.camera.far = 50;
    view.camera.zoom = 1;
    view.camera.updateProjectionMatrix();
  }

  // --- start position and program pickers ---------------------------------------------------
  // The run bar's Start list holds the start positions by launch area. Picking one moves the
  // robot there and opens the program the position names, so a student picks a start and
  // presses Run.

  const AREA_LABELS = { "launch-left": "Left launch area (red)", "launch-right": "Right launch area (blue)" };
  function renderContext() {
    const ps = $("pg-start");
    ps.innerHTML = "";
    const add = (parent, value, text) => {
      const o = document.createElement("option");
      o.value = value;
      o.textContent = text;
      parent.appendChild(o);
    };
    if (!position || !positions.some((p) => p.name === position)) add(ps, "", positions.length ? "Where you left it" : "Where you left it (no saved positions)");
    const groups = new Map();
    for (const p of positions) {
      const label = AREA_LABELS[p.area] || p.area || "Other";
      if (!groups.has(label)) {
        const g = document.createElement("optgroup");
        g.label = label;
        groups.set(label, g);
        ps.appendChild(g);
      }
      add(groups.get(label), p.name, p.name);
    }
    ps.value = position && positions.some((p) => p.name === position) ? position : "";
    ps.disabled = !positions.length || !!(run && !run.done);
    ps.onchange = () => {
      const pos = positions.find((p) => p.name === ps.value);
      if (!pos) return;
      if (run) resetRun();
      send({ type: "position_pick", name: pos.name });
      if (pos.program && files.some((f) => f.name === pos.program) && (!prog || prog.name !== pos.program)) openProgram(pos.program);
    };

    const sel = $("pg-program");
    sel.innerHTML = "";
    if (!files.length) add(sel, "", "No program");
    for (const f of files) add(sel, "file:" + f.name, f.name);
    sel.value = prog ? "file:" + prog.name : "";
    sel.onchange = () => {
      const v = sel.value;
      sel.value = prog ? "file:" + prog.name : "";
      if (v.startsWith("file:")) openProgram(v.slice(5));
    };
    const ex = $("pg-more-examples");
    ex.innerHTML = "";
    for (const e of examples) {
      const btn = document.createElement("button");
      btn.setAttribute("role", "menuitem");
      btn.textContent = `Copy example ${e.name}`;
      btn.onclick = () => {
        $("pg-more-list").hidden = true;
        send({ type: "program_copy_example", name: e.name });
      };
      ex.appendChild(btn);
    }
    $("pg-rename").disabled = !prog;
  }
  S.menuButton($("pg-more"), $("pg-more-list"));
  $("pg-more-list").addEventListener("click", (e) => {
    if (e.target.closest("button")) $("pg-more-list").hidden = true;
  });
  $("pg-rename").onclick = () => renameProgram();

  function newProgram(kind) {
    const name = prompt(kind === "python" ? "Name of the new Python program" : "Name of the new block program", "Program");
    if (name) send({ type: "program_new", kind, name });
  }
  function renameProgram() {
    if (!prog) return;
    const stem = prog.name.replace(/\.(py|llsp3)$/i, "");
    const to = prompt("New name", stem);
    if (to && to !== stem) send({ type: "program_rename", name: prog.name, to });
  }
  function openProgram(name) {
    flushSave();
    send({ type: "program_open", name });
  }
  function importDialog() {
    const input = document.createElement("input");
    input.type = "file";
    input.accept = ".llsp3";
    input.onchange = async () => {
      const f = input.files[0];
      if (!f) return;
      const r = await fetch(`/api/program-import?p=${encodeURIComponent(token)}&name=${encodeURIComponent(f.name)}`, { method: "POST", body: f });
      const res = await r.json();
      if (res.error) setFieldMsg(res.error);
      else {
        send({ type: "programs_list" });
        openProgram(res.name);
      }
    };
    input.click();
  }
  document.querySelectorAll("[data-new]").forEach((b) => (b.onclick = () => newProgram(b.dataset.new)));
  document.querySelectorAll("[data-import]").forEach((b) => (b.onclick = importDialog));
  $("pg-export").onclick = () => {
    if (!prog) return;
    flushSave();
    setTimeout(() => {
      location.href = `/api/program-export?p=${encodeURIComponent(token)}&name=${encodeURIComponent(prog.name)}`;
    }, 300);
  };

  // --- editors ------------------------------------------------------------------------------

  const SPIKE_WORDS = [
    "from hub import port", "import motor", "import motor_pair", "import runloop", "import color_sensor",
    "import distance_sensor", "import force_sensor", "import color",
    "hub.light_matrix.write", "hub.light_matrix.show_image", "hub.light_matrix.set_pixel", "hub.light_matrix.clear",
    "hub.sound.beep", "hub.button.pressed", "hub.motion_sensor.tilt_angles", "hub.motion_sensor.reset_yaw",
    "motor.run", "motor.run_for_degrees", "motor.run_for_time", "motor.run_to_absolute_position",
    "motor.run_to_relative_position", "motor.stop", "motor.relative_position", "motor.absolute_position",
    "motor.velocity", "motor.reset_relative_position", "motor.set_duty_cycle",
    "motor_pair.pair", "motor_pair.move", "motor_pair.move_for_degrees", "motor_pair.move_for_time",
    "motor_pair.move_tank", "motor_pair.move_tank_for_degrees", "motor_pair.move_tank_for_time",
    "motor_pair.stop", "motor_pair.PAIR_1",
    "color_sensor.color", "color_sensor.reflection", "color_sensor.rgbi",
    "distance_sensor.distance", "force_sensor.force", "force_sensor.pressed",
    "runloop.run", "runloop.sleep_ms", "runloop.until", "port.A", "port.B", "port.C", "port.D", "port.E", "port.F",
    "async def main():", "await",
  ];
  function spikeHint(editor) {
    const cur = editor.getCursor();
    const line = editor.getLine(cur.line);
    let s = cur.ch;
    while (s > 0 && /[\w.]/.test(line[s - 1])) s--;
    const word = line.slice(s, cur.ch);
    const list = SPIKE_WORDS.filter((w) => w.startsWith(word) || w.split(".").pop().startsWith(word)).slice(0, 40);
    return { list, from: CodeMirror.Pos(cur.line, s), to: CodeMirror.Pos(cur.line, cur.ch) };
  }

  function makePython() {
    if (cm) return;
    cm = CodeMirror($("pg-python"), {
      mode: "python", lineNumbers: true, indentUnit: 4, tabSize: 4,
      extraKeys: {
        Tab: (c) => c.replaceSelection("    "),
        "Ctrl-Space": (c) => c.showHint({ hint: spikeHint, completeSingle: false }),
      },
      gutters: ["CodeMirror-linenumbers", "diag-gutter"],
    });
    cm.on("change", () => {
      if (programmatic || !prog || prog.kind !== "python") return;
      scheduleSave();
    });
    cm.on("inputRead", (c, ch) => {
      if (/[\w.]/.test(ch.text.join(""))) c.showHint({ hint: spikeHint, completeSingle: false });
    });
    cmView = CodeMirror($("pg-python-view"), { mode: "python", lineNumbers: true, readOnly: true });
  }

  async function makeBlockly() {
    if (blocklyReady) return blocklyReady;
    blocklyReady = (async () => {
      const setup = await (await fetch("/api/blockly")).json();
      Blockly.defineBlocksWithJsonArray(setup.definitions);
      $("pg-blockly").hidden = false;
      ws = Blockly.inject("pg-blockly", {
        toolbox: setup.toolbox, trashcan: true, zoom: { controls: true, startScale: innerWidth < 1200 ? 0.7 : 0.8 },
        media: "https://unpkg.com/blockly@10.4.3/media/",
        move: { scrollbars: true, drag: true, wheel: true },
      });
      ws.addChangeListener((e) => {
        if (programmatic || e.isUiEvent || !prog || prog.kind !== "blocks") return;
        scheduleSave();
      });
      ws.addChangeListener((e) => {
        if (e.type === Blockly.Events.BLOCK_DRAG && !e.isStart && ws.getToolbox()) ws.getToolbox().clearSelection();
      });
      return ws;
    })();
    return blocklyReady;
  }

  function layoutEditors() {
    const kind = prog ? prog.kind : null;
    const showPy = $("pg-show-python").getAttribute("aria-pressed") === "true";
    $("pg-empty").hidden = !!prog;
    $("pg-blockly").hidden = kind !== "blocks" || showPy;
    $("pg-python").hidden = kind !== "python";
    $("pg-python-view").hidden = !(kind === "blocks" && showPy);
    $("pg-show-python").hidden = kind !== "blocks";
    $("pg-back").hidden = !(kind === "blocks" && showPy);
    $("pg-export").disabled = !prog;
    if (kind === "blocks" && ws && !showPy) Blockly.svgResize(ws);
    if (kind === "python" && cm) cm.refresh();
    if (kind === "blocks" && showPy && cmView) cmView.refresh();
    updateButtons();
  }

  async function showProgram(msg) {
    prog = { name: msg.name, kind: msg.kind };
    storeSet(key("last"), msg.name);
    $("pg-show-python").setAttribute("aria-pressed", "false");
    $("pg-back").hidden = true;
    clearMarks();
    if (msg.kind === "python") {
      makePython();
      programmatic = true;
      cm.setValue(msg.text || "");
      cm.clearHistory();
      programmatic = false;
      setCheck(msg.check || null);
    } else {
      await makeBlockly();
      programmatic = true;
      ws.clear();
      if (msg.workspace) Blockly.serialization.workspaces.load(msg.workspace, ws);
      ws.clearUndo();
      programmatic = false;
      setCheck(null);
    }
    layoutEditors();
    renderContext();
  }

  function currentProgram() {
    if (!prog) return null;
    if (prog.kind === "python") return { name: prog.name, kind: "python", text: cm.getValue() };
    return { name: prog.name, kind: "blocks", workspace: Blockly.serialization.workspaces.save(ws) };
  }

  function scheduleSave() {
    $("save-state").textContent = "Saving";
    clearTimeout(saveTimer);
    saveTimer = setTimeout(flushSave, 700);
  }
  function flushSave() {
    if (!saveTimer) return;
    clearTimeout(saveTimer);
    saveTimer = null;
    const p = currentProgram();
    if (!p) return;
    saveId += 1;
    storeSet(key("unsaved:" + p.name), p);
    send({ type: "program_save", id: saveId, ...p });
  }

  $("pg-undo").onclick = () => (prog?.kind === "python" ? cm.undo() : ws && ws.undo(false));
  $("pg-redo").onclick = () => (prog?.kind === "python" ? cm.redo() : ws && ws.undo(true));
  $("pg-show-python").onclick = () => {
    const b = $("pg-show-python");
    const on = b.getAttribute("aria-pressed") !== "true";
    b.setAttribute("aria-pressed", String(on));
    if (on) {
      makePython();
      cmView.setValue("Converting the blocks");
      send({ type: "program_python", workspace: Blockly.serialization.workspaces.save(ws) });
    }
    layoutEditors();
  };
  $("pg-back").onclick = () => $("pg-show-python").onclick();
  $("pg-goto").onclick = () => {
    const ids = currentFrame()?.blocks || [];
    if (ws && ids.length) ws.centerOnBlock(ids[0]);
  };

  function setCheck(check) {
    checkError = check;
    if (errorMark !== null && cm) {
      cm.removeLineClass(errorMark, "background", "cm-errline");
      cm.clearGutter("diag-gutter");
      errorMark = null;
    }
    const el = $("pg-check");
    el.hidden = !check;
    el.textContent = check ? check.message + ". Run is off until it's fixed." : "";
    if (check && cm) {
      errorMark = check.line - 1;
      cm.addLineClass(errorMark, "background", "cm-errline");
      const g = document.createElement("span");
      g.className = "cm-errgutter";
      g.textContent = "x";
      cm.setGutterMarker(errorMark, "diag-gutter", g);
    }
    updateButtons();
  }

  function clearMarks() {
    if (runLineMark !== null && cm) cm.removeLineClass(runLineMark, "background", "cm-runline");
    runLineMark = null;
    if (ws) {
      ws.highlightBlock(null);
      for (const b of ws.getAllBlocks(false)) if (b.warning) b.setWarningText(null);
    }
    $("pg-running-label").hidden = true;
  }

  // --- messages -----------------------------------------------------------------------------

  S.handlers.push(async (msg) => {
    switch (msg.type) {
      case "project":
        send({ type: "programs_list" });
        send({ type: "positions_list" });
        // A tab restored at page load asked before the socket was open, so ask again.
        send({ type: "start_get", robot: active || onField });
        break;
      case "scene":
      case "transforms":
        captureBases(msg);
        if (active) run ? showFrame(true) : showStart();
        break;
      case "programs": {
        files = msg.files;
        examples = msg.examples;
        renderExamples();
        if (!prog && files.length) {
          const last = storeGet(key("last"), null);
          openProgram(files.some((f) => f.name === last) ? last : files[0].name);
        }
        renderContext();
        layoutEditors();
        break;
      }
      case "program":
        await showProgram(msg);
        break;
      case "program_saved":
        if (msg.id === saveId) {
          $("save-state").textContent = "Saved";
          try {
            localStorage.removeItem(key("unsaved:" + msg.name));
          } catch (e) {
            /* nothing kept */
          }
        }
        if (prog && msg.name === prog.name && prog.kind === "python") setCheck(msg.check || null);
        break;
      case "program_save_failed":
        $("save-state").textContent = "Not saved";
        setFieldMsg("The program wasn't saved: " + msg.message);
        break;
      case "program_python":
        if (cmView) cmView.setValue(msg.text);
        break;
      case "program_error":
        setFieldMsg(msg.message);
        break;
      case "start_pose":
        start = msg.start;
        mat = msg.mat;
        if (msg.ref) ref = msg.ref;
        if (msg.position !== undefined) position = msg.position;
        blocked = msg.blocked || [];
        if (msg.drag) dragReply();
        $("set-mat").value = mat;
        showStartInputs();
        showBlocked();
        updateButtons();
        showEnvField();
        if (!run) showStart();
        renderContext();
        break;
      case "positions":
        positions = msg.positions || [];
        position = msg.position;
        renderContext();
        break;
      case "robot_info":
        devices = msg.devices || {};
        if (!run) buildPortCells();
        break;
      case "run_preparing":
        if (!run || run.id !== msg.run) beginRun(msg.run);
        // Such as "Building the field", shown in the score box while the run waits.
        if (msg.message) $("score-none").textContent = msg.message;
        break;
      case "run_refused":
        endRunUi();
        run = null;
        setState("Ready");
        if (msg.line && cm) setCheck({ line: msg.line, message: msg.message });
        else setFieldMsg(msg.message);
        break;
      case "run_started":
        runStarted(msg);
        break;
      case "run_frames":
        runFrames(msg);
        break;
      case "run_done":
        runDone(msg);
        break;
      case "run_saved":
        setFieldMsg(`Saved in runs/${msg.folder}`, true);
        break;
      case "runs":
        renderRuns(msg.saved);
        break;
    }
  });

  function renderExamples() {
    const list = $("pg-examples");
    list.innerHTML = "";
    for (const e of examples) {
      const li = document.createElement("li");
      li.className = "row click";
      li.textContent = e.name;
      li.onclick = () => send({ type: "program_copy_example", name: e.name });
      list.appendChild(li);
    }
  }

  function setFieldMsg(text, ok) {
    const el = $("field-msg");
    el.textContent = text;
    el.classList.toggle("ok", !!ok);
    el.hidden = !text;
    clearTimeout(setFieldMsg.timer);
    setFieldMsg.timer = setTimeout(() => (el.hidden = true), ok ? 4000 : 10000);
  }

  // --- robot poses ------------------------------------------------------------------------

  function captureBases(msg) {
    if (msg && msg.type === "scene") {
      bases = new Map(msg.instances.map((i) => [i.id, new THREE.Matrix4().fromArray(i.m)]));
    } else if (msg && msg.type === "transforms") {
      for (const [id, m] of Object.entries(msg.m)) bases.set(id, new THREE.Matrix4().fromArray(m));
    } else if (!bases.size) {
      for (const [id, o] of view.objects) bases.set(id, o.matrix.clone());
    }
    let low = Infinity;
    if (view.model) {
      restoreBases();
      view.model.updateMatrixWorld(true);
      const box = new THREE.Box3().setFromObject(view.model);
      if (!box.isEmpty()) low = box.min.y;
    }
    if (Number.isFinite(low)) floorY = low;
  }
  function restoreBases() {
    for (const [id, o] of view.objects) {
      const b = bases.get(id);
      if (b) o.matrix.copy(b);
    }
  }

  function applyStart() {
    const s = startMatrix(start);
    for (const [id, o] of view.objects) {
      const b = bases.get(id);
      if (b) o.matrix.multiplyMatrices(s, b);
    }
  }

  function showStart() {
    if (!active && !onField) return;
    matMesh.visible = active && mat === "line-oval";
    outline.visible = active;
    drawOutline();
  }

  function drawOutline() {
    // The robot's footprint at the start position, as a faint rectangle on the mat.
    if (!view.model) return;
    restoreBases();
    view.model.updateMatrixWorld(true);
    const box = new THREE.Box3().setFromObject(view.model);
    if (run && run.groupOf) showFrame(true);
    else applyStart();
    if (box.isEmpty()) return;
    const turn = new THREE.Matrix4().makeRotationY((start.heading * Math.PI) / 180);
    const move = new THREE.Vector3(start.x / 1000, 0, -start.y / 1000);
    const corners = [[box.min.x, box.min.z], [box.max.x, box.min.z], [box.max.x, box.max.z], [box.min.x, box.max.z]];
    const pts = corners.map(([x, z]) => new THREE.Vector3(x, 0.0006, z).applyMatrix4(turn).add(move));
    outline.geometry.dispose();
    outline.geometry = new THREE.BufferGeometry().setFromPoints(pts);
  }

  function showStartInputs() {
    // On the environment mat the numbers are the point between the wheels in mat millimeters,
    // the way start positions and the mission pages give them.
    const p = mat === "field" && ref ? matPose(start) : start;
    $("start-x").value = Math.round(p.x);
    $("start-y").value = Math.round(p.y);
    $("start-h").value = Math.round(p.heading);
    $("start-line").hidden = mat !== "line-oval";
    $("start-wall").hidden = !onEnvMat();
    $("start-label").textContent = position ? `At ${position}` : "Where you left it";
  }
  function startFromInputs() {
    const typed = { x: +$("start-x").value || 0, y: +$("start-y").value || 0, heading: +$("start-h").value || 0 };
    start = mat === "field" && ref ? startFromMat(typed) : typed;
    position = null;
    send({ type: "start_set", start, mat });
    if (!run) showStart();
  }
  ["start-x", "start-y", "start-h"].forEach((id) => ($(id).onchange = startFromInputs));
  $("start-wall").onclick = () => send({ type: "start_push_wall" });

  // The server checks the start against the walls and the mission models. While the robot
  // is inside one, the messages show in red and Run waits.
  function showBlocked() {
    $("start-blocked").textContent = blocked.join(" ");
    $("start-blocked").hidden = !blocked.length;
    $("run-blocked").textContent = blocked[0] || "";
    $("run-blocked").hidden = !blocked.length || !!run;
    for (const id of ["start-x", "start-y", "start-h"]) $(id).classList.toggle("blocked", blocked.length > 0);
  }
  $("start-line").onclick = () => send({ type: "start_line" });
  $("set-mat").onchange = () => {
    mat = $("set-mat").value;
    storeSet(key("mat"), mat);
    showEnvField();
    frameField();
    send({ type: "start_set", start, mat });
    showStartInputs();
    if (mat === "line-oval" && !storeGet(key("placed-on-line"), false)) {
      storeSet(key("placed-on-line"), true);
      send({ type: "start_line" });
    }
    if (!run) showStart();
  };

  // Dragging the robot sets its start position, while no run is on screen.
  const canvas = view.renderer.domElement;
  const ray = new THREE.Raycaster();
  const floor = new THREE.Plane(new THREE.Vector3(0, 1, 0), 0);
  let drag = null;
  function floorPoint(e) {
    const r = canvas.getBoundingClientRect();
    const p = new THREE.Vector2(((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1);
    ray.setFromCamera(p, view.camera);
    const hit = new THREE.Vector3();
    return ray.ray.intersectPlane(floor, hit) ? hit : null;
  }
  canvas.addEventListener("pointerdown", (e) => {
    if (!(active || onField) || run || e.button !== 0 || e.shiftKey || !view.model) return;
    const r = canvas.getBoundingClientRect();
    ray.setFromCamera(new THREE.Vector2(((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1), view.camera);
    if (!ray.intersectObject(view.model, true).length) return;
    const p = floorPoint(e);
    if (!p) return;
    drag = { from: p, x: start.x, y: start.y, heading: start.heading, field: false, last: null };
    view.controls.enabled = false;
    canvas.setPointerCapture(e.pointerId);
    e.stopImmediatePropagation();
  }, { capture: true });
  canvas.addEventListener("pointermove", (e) => {
    if (!drag) return;
    const p = floorPoint(e);
    if (!p) return;
    dragTo({ x: drag.x + (p.x - drag.from.x) * 1000, y: drag.y - (p.z - drag.from.z) * 1000, heading: drag.heading });
  });
  canvas.addEventListener("pointerup", () => {
    if (!drag) return;
    const onServer = drag.field;
    drag = null;
    view.controls.enabled = true;
    if (!onServer) send({ type: "start_set", start, mat });
  });
  canvas.addEventListener("wheel", (e) => {
    if (!drag) return;
    drag.heading += e.deltaY > 0 ? 5 : -5;
    dragTo({ x: drag.last ? drag.last.x : start.x, y: drag.last ? drag.last.y : start.y, heading: drag.heading });
    e.preventDefault();
    e.stopImmediatePropagation();
  }, { capture: true, passive: false });

  // On the environment mat the server moves the robot, and it stops the drag where the robot
  // first touches a wall or a mission model. One step is on its way at a time.
  let moveOut = null; // {next}: the drag step waiting for the server's reply
  function dragTo(s) {
    drag.last = s;
    position = null;
    if (!(onEnvMat() && ref)) {
      start = { ...start, ...s };
      showStartInputs();
      showStart();
      return;
    }
    drag.field = true;
    if (moveOut) {
      moveOut.next = s;
      return;
    }
    moveOut = { next: null };
    send({ type: "start_move", to: matPose(s) });
  }
  function dragReply() {
    const next = moveOut && moveOut.next;
    moveOut = null;
    if (next) {
      moveOut = { next: null };
      send({ type: "start_move", to: matPose(next) });
    }
  }

  // --- run controls -------------------------------------------------------------------------

  function settings() {
    return {
      physics: $("set-physics").checked,
      seconds: +$("set-seconds").value || 30,
      mat: $("set-mat").value,
      random_changes: $("set-random").checked,
      speed: play.speed,
    };
  }
  function loadSettings() {
    const s = storeGet(key("settings"), null);
    if (s) {
      $("set-physics").checked = s.physics !== false;
      $("set-seconds").value = s.seconds || 30;
      $("set-mat").value = s.mat || "plain";
      $("set-random").checked = !!s.random_changes;
      mat = $("set-mat").value;
    }
    play.speed = +storeGet(key("speed"), 1);
    $("run-speed").value = String(play.speed);
  }
  loadSettings();
  for (const id of ["set-physics", "set-seconds", "set-mat", "set-random"]) {
    $(id).addEventListener("change", () => {
      storeSet(key("settings"), settings());
      $("score-conditions").textContent = $("set-random").checked ? "Random changes on" : "Perfect conditions";
      showEnvField();
    });
  }

  function popover(button, panel, onOpen) {
    button.onclick = (e) => {
      e.stopPropagation();
      panel.hidden = !panel.hidden;
      button.setAttribute("aria-expanded", String(!panel.hidden));
      if (!panel.hidden && onOpen) onOpen();
    };
    panel.addEventListener("click", (e) => e.stopPropagation());
    document.addEventListener("click", () => {
      panel.hidden = true;
      button.setAttribute("aria-expanded", "false");
    });
  }
  popover($("run-step-menu"), $("run-step-list"));

  function renderRuns(rows) {
    const el = $("runs-list");
    el.innerHTML = "";
    if (!rows.length) {
      el.innerHTML = `<p class="muted">No saved runs yet.</p>`;
      return;
    }
    for (const r of rows) {
      const b = document.createElement("button");
      b.textContent = `Replay ${r.folder}`;
      b.onclick = () => send({ type: "run_replay", folder: r.folder });
      el.appendChild(b);
    }
  }

  function updateButtons() {
    const live = run && !run.done;
    $("run-go").hidden = !!live;
    $("run-pause").hidden = !live;
    $("run-pause").textContent = play.paused ? "Continue" : "Pause";
    $("run-go").disabled = !prog || !!checkError || !S.isOwner() || (!run && blocked.length > 0);
    $("run-step-wrap").hidden = !live || !play.paused;
    $("run-step-menu").disabled = !live || !play.paused || prog?.kind !== "blocks";
    $("run-stop").hidden = !live;
    $("run-reset").hidden = !run || live;
    $("run-save").disabled = !(run && run.done && !run.replay);
    $("pg-goto").hidden = !(live && prog?.kind === "blocks");
    $("pg-start").disabled = !positions.length || !!live;
  }

  function startRun() {
    if (!prog || checkError || (run && !run.done)) return;
    flushSave();
    const p = currentProgram();
    clearMarks();
    send({ type: "run_start", ...p, settings: settings(), start });
  }
  $("run-go").onclick = startRun;
  $("run-pause").onclick = togglePause;
  $("run-stop").onclick = stopRun;
  $("run-reset").onclick = resetRun;
  $("run-step").onclick = () => stepRun(false);
  $("run-step-block").onclick = () => {
    $("run-step-list").hidden = true;
    stepRun(true);
  };
  $("run-save").onclick = () => run && send({ type: "run_save", run: run.id });
  $("run-speed").onchange = () => {
    play.speed = +$("run-speed").value;
    storeSet(key("speed"), play.speed);
    if (run && !run.done) send({ type: "run_speed", run: run.id, speed: play.speed });
    play.wall = performance.now();
  };

  function togglePause() {
    if (!run || run.done) return;
    play.paused = !play.paused;
    send({ type: play.paused ? "run_pause" : "run_continue", run: run.id });
    play.wall = performance.now();
    if (!play.paused) stepping = false;
    updateButtons();
    showState();
  }
  function stopRun() {
    if (!run || run.done) return;
    send({ type: "run_stop", run: run.id, t: play.t });
    run.stopping = true;
    showState();
  }
  function resetRun() {
    run = null;
    endRunUi();
    if (fv) fv.setRun(null); // the mission models go back where they're drawn
    showBlocked();
    play.t = 0;
    lastShown = -1;
    pathLine.geometry.dispose();
    pathLine.geometry = new THREE.BufferGeometry();
    setState("Ready");
    showStart();
    updateTimeline();
    updateButtons();
  }
  function stepRun(untilBlock) {
    if (!run || run.done || !play.paused) return;
    const f = run.frames;
    if (untilBlock) {
      const now = JSON.stringify(currentFrame()?.blocks || []);
      const i = f.findIndex((x) => x.t > play.t + 1e-9 && JSON.stringify(x.blocks || []) !== now);
      if (i >= 0) {
        play.t = f[i].t;
        showFrame();
        return;
      }
      stepping = true;
      send({ type: "run_step", run: run.id, until_block: true });
      return;
    }
    if (f.length && f[f.length - 1].t >= play.t + 0.01 - 1e-9) {
      play.t = Math.round((play.t + 0.01) * 100) / 100;
      showFrame();
      return;
    }
    stepping = true;
    send({ type: "run_step", run: run.id });
  }

  document.addEventListener("keydown", (e) => {
    if (!active) return;
    if (e.key === "Enter" && e.ctrlKey && e.shiftKey) {
      e.preventDefault();
      togglePause();
    } else if (e.key === "Enter" && e.ctrlKey) {
      e.preventDefault();
      startRun();
    } else if (e.key === "Escape" && run && !run.done) {
      e.preventDefault();
      stopRun();
    }
  }, true);

  // --- a run on screen ----------------------------------------------------------------------

  function beginRun(id) {
    run = { id, frames: [], simT: 0, rate: 0, throttled: false, done: false, groups: null, instances: [], started: false };
    S.score.clear();
    play.t = 0;
    play.playing = false;
    play.paused = false;
    play.waiting = true;
    lastShown = -1;
    stepping = false;
    $("output").innerHTML = "";
    if ($("score-events")) {
      $("score-events").innerHTML = "";
      $("score-events").dataset.key = "";
      $("score-events").dataset.open = "";
    }
    $("hub-write").textContent = "";
    plotSeries.clear();
    setState("Preparing the run");
    showBlocked();
    S.simState("busy");
    updateButtons();
  }

  async function runStarted(msg) {
    if (!run || run.id !== msg.run) beginRun(msg.run);
    run.started = true;
    run.replay = msg.replay || null;
    run.instances = msg.instances;
    devices = msg.devices || devices;
    run.seconds = msg.settings.seconds;
    run.kind = msg.kind;
    floorY = msg.floor_y;
    // The robot as the run placed it. A different layout (another file on screen in Build)
    // gets the run's own scene.
    const same = msg.instances.every((i) => view.objects.has(i.id)) && msg.instances.length === view.objects.size;
    if (!same) await view.setScene(msg.instances.map((i) => ({ id: i.id, part: i.part, mesh: i.mesh, m: i.m })));
    run.groupOf = new Map(msg.instances.map((i) => [i.id, i.group]));
    run.base = new Map(msg.instances.map((i) => [i.id, new THREE.Matrix4().fromArray(i.m)]));
    bases = new Map([...run.base].map(([id, m]) => [id, m.clone()]));
    $("score-conditions").textContent = msg.conditions;
    $("tl-range").max = String(msg.settings.seconds + 0.3);
    if (msg.problems) addOutput(0, `The robot has ${msg.problems} problems. Results may be wrong. Open Build to see them.`, "app");
    if (msg.replay) addOutput(0, `Replaying the saved run ${msg.replay}`, "app");
    matMesh.visible = msg.settings.mat === "line-oval";
    if (msg.settings.mat !== mat) {
      mat = msg.settings.mat;
      showEnvField();
    }
    if (msg.start) start = msg.start;
    run.field = msg.field || null;
    if (fv) fv.setRun(run.field);
    S.score.clear(); // drops "Building the field" from the score box
    drawOutline();
    buildPortCells();
    play.wall = performance.now();
    setState("Running 0.0 s");
  }

  function runFrames(msg) {
    if (!run || run.id !== msg.run) return;
    for (const f of msg.frames) {
      if (f.out) for (const [t, text, kind] of f.out) addOutput(t, text, kind);
      if (f.ev) (run.events ||= []).push(...f.ev);
      run.frames.push(f);
      addPlotPoints(f);
    }
    run.simT = msg.sim_t;
    run.rate = msg.rate;
    run.throttled = msg.throttled;
    run.lead = msg.lead || 2.5;
    if (stepping && msg.frames.length) {
      play.t = run.frames[run.frames.length - 1].t;
      stepping = false;
      showFrame();
    }
    updatePath();
  }

  function runDone(msg) {
    if (!run || run.id !== msg.run) return;
    run.done = true;
    run.result = msg;
    const last = run.frames.length ? run.frames[run.frames.length - 1].t : 0;
    if (play.t > last) play.t = last;
    if (msg.reason === "stopped" && run.stopping) run.frames = run.frames.filter((f) => f.t <= play.t + 1e-9);
    if (msg.reason === "error" || msg.reason === "no-wait") {
      addOutput(play.t, msg.message, "error", msg.line);
      showDetails(true);
      showHubTab("output");
      markError(msg);
      play.t = last;
    }
    run.wallPerSim = msg.t ? msg.wall / msg.t : 0;
    showScore(msg.score);
    lastDoneRun = run;
    S.simState("ready");
    showState();
    updateButtons();
    updateTimeline();
  }

  function markError(msg) {
    if (msg.line && cm && prog?.kind === "python") {
      cm.addLineClass(msg.line - 1, "background", "cm-errline");
      cm.scrollIntoView({ line: msg.line - 1, ch: 0 }, 80);
      runLineMark = null;
    }
    if (msg.block && ws) {
      const b = ws.getBlockById(msg.block);
      if (b) {
        b.setWarningText(msg.message);
        ws.centerOnBlock(msg.block);
      }
    }
  }

  function endRunUi() {
    clearMarks();
    S.simState("ready");
  }

  function currentFrame() {
    if (!run || !run.frames.length) return null;
    const f = run.frames;
    let lo = 0, hi = f.length - 1;
    if (play.t >= f[hi].t) return f[hi];
    while (lo < hi) {
      const mid = (lo + hi + 1) >> 1;
      if (f[mid].t <= play.t + 1e-9) lo = mid;
      else hi = mid - 1;
    }
    return f[lo];
  }

  const tmp = new THREE.Matrix4();
  function applyPoses(frame) {
    // runStarted is still loading a scene with other parts, such as an attachment.
    if (!run.groupOf || !run.base) return;
    const g = frame.g.map((a) => tmp.clone().fromArray(a));
    for (const [id, o] of view.objects) {
      const gi = run.groupOf.get(id);
      const b = run.base.get(id);
      if (gi === undefined || !b) continue;
      o.matrix.multiplyMatrices(g[gi], b);
    }
    if (run.field && fv) fv.applyRun(frame);
  }

  function robotCenter(frame) {
    const g = frame.g[0];
    return new THREE.Vector3(g[12], 0, g[14]);
  }

  function showFrame(force) {
    if (!active || !run) return;
    const fr = currentFrame();
    if (!fr) return;
    const i = run.frames.indexOf(fr);
    if (i === lastShown && !force) return;
    lastShown = i;
    applyPoses(fr);
    if (follow) {
      const c = robotCenter(fr);
      const d = c.clone().sub(view.controls.target);
      view.controls.target.add(d);
      view.camera.position.add(d);
    }
    showHub(fr);
    showRunning(fr);
    showEvents();
    plotMarker();
  }

  // FieldWorld events, such as "Hit M07 Humongous Fungus at 12.4 s", in the score box up to
  // the time on screen: the first three and a button for the rest.
  function showEvents() {
    let ul = $("score-events");
    if (!ul) {
      ul = document.createElement("ul");
      ul.id = "score-events";
      ul.className = "score-missions score-events";
      $("score-panel").insertBefore(ul, $("score-conditions"));
    }
    const lines = (run?.events || []).filter(([t]) => t <= play.t + 1e-9).map(([, text]) => text);
    S.eventList(ul, lines);
  }

  function showRunning(fr) {
    if (run.done && run.result && run.result.reason !== "stopped" && play.t >= (run.frames.at(-1)?.t || 0)) {
      if (ws) ws.highlightBlock(null);
      $("pg-running-label").hidden = true;
      return;
    }
    if (fr.blocks && ws) {
      ws.highlightBlock(null);
      for (const id of fr.blocks) ws.highlightBlock(id, true);
      const first = fr.blocks[0] && ws.getBlockById(fr.blocks[0]);
      const label = $("pg-running-label");
      if (first && !$("pg-blockly").hidden) {
        const r = first.getSvgRoot().getBoundingClientRect();
        const host = $("pg-editor").getBoundingClientRect();
        label.style.left = `${r.right - host.left + 6}px`;
        label.style.top = `${r.top - host.top}px`;
        label.hidden = r.bottom < host.top || r.top > host.bottom;
      } else label.hidden = true;
    }
    if (fr.line !== undefined && cm && prog?.kind === "python") {
      if (runLineMark !== null) cm.removeLineClass(runLineMark, "background", "cm-runline");
      runLineMark = fr.line ? fr.line - 1 : null;
      if (runLineMark !== null) cm.addLineClass(runLineMark, "background", "cm-runline");
    }
  }

  // --- playback ---------------------------------------------------------------------------

  function tickPlayback(now) {
    requestAnimationFrame(tickPlayback);
    if (!run || !run.started) return;
    const frames = run.frames;
    const last = frames.length ? frames[frames.length - 1].t : 0;
    const dt = (now - play.wall) / 1000;
    play.wall = now;
    if (!run.done && !play.paused) {
      // At 1x and slower, hold 2 s of frames before playing, or less when the run is
      // already as far ahead as the server lets it get.
      const ready = run.throttled || last - play.t >= Math.min(2.0, 0.8 * (run.lead || 2.5)) || run.done;
      if (play.speed === 0) {
        play.t = last;
        play.waiting = false;
      } else if (play.waiting) {
        if (ready) play.waiting = false;
      } else {
        play.t = Math.min(last, play.t + dt * play.speed);
        if (play.t >= last - 1e-9 && !run.throttled) play.waiting = true;
      }
    } else if (run.done && !play.paused && play.t < last && !scrubbing) {
      play.t = play.speed === 0 ? last : Math.min(last, play.t + dt * play.speed);
    }
    if (!run.done && now - play.sentAt > 200) {
      play.sentAt = now;
      send({ type: "run_played", run: run.id, t: play.t });
    }
    showFrame();
    showState();
    updateTimeline();
  }
  requestAnimationFrame(tickPlayback);

  function setState(text) {
    $("run-state-text").textContent = text;
  }
  function showState() {
    if (!run) return;
    const t = play.t.toFixed(1);
    if (!run.started) setState("Preparing the run");
    else if (run.done) {
      const r = run.result.reason;
      const playing = play.t < (run.frames.at(-1)?.t || 0) - 1e-6;
      if (playing) setState(`Playing ${t} s`);
      else if (r === "stopped") setState(`Stopped ${t} s`);
      else if (r === "error" || r === "no-wait") setState(`Stopped by an error at ${t} s`);
      else setState(`Finished ${t} s`);
    } else if (run.stopping) setState(`Stopping ${t} s`);
    else if (play.paused) setState(`Paused ${t} s`);
    else setState(`Running ${t} s`);
    const waitNote = $("wait-note");
    waitNote.hidden = !(run.started && !run.done && !play.paused && play.waiting && play.speed !== 0 && play.t > 0);
    const real = $("run-real");
    if (run.rate > 0 && play.speed !== 0 && run.rate < play.speed && !run.done) {
      real.textContent = `running at ${run.rate.toFixed(1)}x`;
    } else if (run.rate > 0 && play.speed === 0) {
      real.textContent = `running at ${run.rate.toFixed(1)}x`;
    } else real.textContent = "";
  }

  let scrubbing = false;
  function updateTimeline() {
    const max = run ? (run.seconds || 30) + 0.3 : +$("set-seconds").value || 30;
    const sim = run ? run.frames.at(-1)?.t || 0 : 0;
    $("tl-sim").style.width = `${Math.min(100, (sim / max) * 100)}%`;
    $("tl-played").style.width = `${Math.min(100, (play.t / max) * 100)}%`;
    if (!scrubbing) $("tl-range").value = String(play.t);
    $("tl-played-text").textContent = `Played ${play.t.toFixed(1)} s`;
    $("tl-sim-text").textContent = `Simulated ${sim.toFixed(1)} s`;
    $("tl-legend").hidden = !run || sim - play.t < 0.05;
    $("tl-range").disabled = !run || !(run.done || play.paused);
  }
  $("tl-range").addEventListener("input", () => {
    if (!run) return;
    scrubbing = true;
    const last = run.frames.at(-1)?.t || 0;
    play.t = Math.min(last, +$("tl-range").value);
    showFrame();
  });
  $("tl-range").addEventListener("change", () => (scrubbing = false));

  function updatePath() {
    if (!run || !run.frames.length) return;
    const pts = run.frames.map((f) => new THREE.Vector3(f.g[0][12], 0.001, f.g[0][14]));
    pathLine.geometry.dispose();
    pathLine.geometry = new THREE.BufferGeometry().setFromPoints(pts);
  }

  // --- hub panel ----------------------------------------------------------------------------

  function showHubTab(name) {
    document.querySelectorAll("[data-htab]").forEach((b) => b.setAttribute("aria-selected", String(b.dataset.htab === name)));
    document.querySelectorAll("[data-hbody]").forEach((x) => (x.hidden = x.dataset.hbody !== name));
    storeSet(key("htab"), name);
    if (name === "plots") drawPlot();
    if (name === "runs") send({ type: "runs_list" });
  }
  document.querySelectorAll("[data-htab]").forEach((b) => (b.onclick = () => showHubTab(b.dataset.htab)));
  showHubTab(storeGet(key("htab"), "ports"));
  // Details: the hub, ports, output, plots, run settings and saved runs, in a panel beside
  // the 3D view that stays closed until a student opens it or the program stops on an error.
  function showDetails(open) {
    $("hubpanel").hidden = !open;
    $("pg-details-btn").setAttribute("aria-expanded", String(open));
    $("pg-details-btn").setAttribute("aria-pressed", String(open));
    storeSet(key("details"), open);
    view.resize();
    setTimeout(drawPlot, 0);
  }
  $("pg-details-btn").onclick = () => showDetails($("hubpanel").hidden);
  showDetails(!!storeGet(key("details"), false));

  const matrix = $("hub-matrix");
  for (let i = 0; i < 25; i++) matrix.appendChild(document.createElement("span"));
  let lastLight = null;

  function showHub(fr) {
    // The light matrix and the text being written are the latest values at or before t.
    let light = null, write = null;
    const i = run.frames.indexOf(fr);
    for (let k = i; k >= 0 && (light === null || write === null); k--) {
      const f = run.frames[k];
      if (light === null && f.light) light = f.light;
      if (write === null && f.write !== undefined) write = f.write;
    }
    if (light && JSON.stringify(light) !== lastLight) {
      lastLight = JSON.stringify(light);
      light.flat().forEach((v, j) => (matrix.children[j].style.opacity = String(0.12 + (Math.min(100, v) / 100) * 0.88)));
    }
    $("hub-write").textContent = write ? `Writing "${write}" on the light matrix` : "";
    showPorts(fr.ports || {});
  }

  const COLOR_NAMES = { "-1": "none", 0: "black", 1: "magenta", 3: "blue", 4: "azure", 6: "green", 7: "yellow", 9: "red", 10: "white" };
  function portMain(d) {
    if (!d) return "";
    if (d.kind === "motor") return `${Math.round(d.angle)}°`;
    if (d.kind === "color") return `${COLOR_NAMES[d.color] ?? d.color}, ${d.reflection}%`;
    if (d.kind === "distance") return d.distance < 0 ? "nothing seen" : `${d.distance} mm`;
    if (d.kind === "force") return `${(d.force / 10).toFixed(1)} N`;
    return "";
  }
  function portMore(d) {
    if (!d) return "";
    if (d.kind === "motor") return `Angle ${Math.round(d.angle)}°, speed ${d.speed}°/s, position ${d.abs}°`;
    if (d.kind === "color") return `Color ${COLOR_NAMES[d.color] ?? d.color}, reflected light ${d.reflection}%`;
    if (d.kind === "distance") return d.distance < 0 ? "No distance, nothing in range" : `Distance ${d.distance} mm`;
    if (d.kind === "force") return `Force ${(d.force / 10).toFixed(1)} N`;
    return "";
  }
  function buildPortCells() {
    const el = $("ports");
    el.innerHTML = "";
    for (const p of "ABCDEF") {
      const dev = devices[p];
      const cell = document.createElement("div");
      cell.className = "port";
      cell.dataset.port = p;
      cell.innerHTML = `<b>${p}</b> <span class="pshort"></span> <span class="pval"></span><div class="pname"></div><div class="pmore muted"></div>`;
      cell.querySelector(".pshort").textContent = dev ? (/motor/i.test(dev.name) ? "Motor" : dev.name.split(" ")[0]) : "Empty";
      cell.querySelector(".pname").textContent = dev ? `${dev.name}, ${dev.id}` : "Nothing on this port";
      cell.title = dev ? `${dev.name}, ${dev.id}` : "Nothing on this port";
      if (dev && /force/i.test(dev.name)) {
        const b = document.createElement("button");
        b.textContent = "Press";
        const press = (down) => run && !run.done && send({ type: "run_force", run: run.id, port: p, down });
        b.onpointerdown = () => press(true);
        b.onpointerup = b.onpointerleave = () => press(false);
        cell.appendChild(b);
      }
      el.appendChild(cell);
    }
  }
  buildPortCells();
  function showPorts(ports) {
    for (const cell of $("ports").children) {
      const d = ports[cell.dataset.port];
      cell.querySelector(".pval").textContent = portMain(d);
      cell.querySelector(".pmore").textContent = portMore(d);
    }
  }

  document.querySelectorAll("[data-button]").forEach((b) => {
    const press = (down) => run && !run.done && send({ type: "run_button", run: run.id, button: b.dataset.button, down });
    b.onpointerdown = () => press(true);
    b.onpointerup = b.onpointerleave = () => press(false);
  });

  function addOutput(t, text, kind, line) {
    const el = $("output");
    const row = document.createElement("div");
    row.className = "out " + (kind || "print");
    const time = document.createElement("span");
    time.className = "out-t";
    time.textContent = `${Number(t).toFixed(2)} s`;
    const body = document.createElement("span");
    body.className = "out-text";
    // A traceback line names the program line; clicking it goes there.
    const parts = String(text).split(/(line \d+)/i);
    for (const part of parts) {
      const m = /^line (\d+)$/i.exec(part);
      if (m && cm && prog?.kind === "python") {
        const a = document.createElement("a");
        a.href = "#";
        a.textContent = part;
        a.onclick = (e) => {
          e.preventDefault();
          cm.setCursor({ line: +m[1] - 1, ch: 0 });
          cm.scrollIntoView({ line: +m[1] - 1, ch: 0 }, 80);
          cm.focus();
        };
        body.appendChild(a);
      } else body.appendChild(document.createTextNode(part));
    }
    row.append(time, body);
    el.appendChild(row);
    el.scrollTop = el.scrollHeight;
    void line;
  }

  // --- plots ------------------------------------------------------------------------------

  const plotSeries = new Map(); // label -> [[t, v]]
  let plotChoice = storeGet(key("plots"), []);
  const PLOT_COLORS = ["#1d5fbf", "#b3261e", "#3fa34d", "#7b5cd6"];
  function addPlotPoints(f) {
    for (const [p, d] of Object.entries(f.ports || {})) {
      const vals = d.kind === "motor" ? { [`Motor ${p} angle`]: d.angle, [`Motor ${p} speed`]: d.speed }
        : d.kind === "color" ? { [`Color sensor ${p} reflection`]: d.reflection }
        : d.kind === "distance" ? { [`Distance sensor ${p} distance`]: d.distance }
        : d.kind === "force" ? { [`Force sensor ${p} force`]: d.force } : {};
      for (const [label, v] of Object.entries(vals)) {
        if (!plotSeries.has(label)) {
          plotSeries.set(label, []);
          renderPlotPick();
        }
        plotSeries.get(label).push([f.t, v]);
      }
    }
  }
  function renderPlotPick() {
    const el = $("plot-pick");
    el.innerHTML = "";
    for (const label of plotSeries.keys()) {
      const l = document.createElement("label");
      l.className = "check";
      const i = document.createElement("input");
      i.type = "checkbox";
      i.checked = plotChoice.includes(label);
      i.onchange = () => {
        if (i.checked && plotChoice.length >= 4) {
          i.checked = false;
          return;
        }
        plotChoice = i.checked ? [...plotChoice, label] : plotChoice.filter((x) => x !== label);
        storeSet(key("plots"), plotChoice);
        drawPlot();
      };
      l.append(i, document.createTextNode(" " + label));
      el.appendChild(l);
    }
  }
  function drawPlot() {
    const c = $("plot");
    if (c.offsetParent === null) return;
    c.width = c.clientWidth * devicePixelRatio;
    c.height = c.clientHeight * devicePixelRatio;
    const g = c.getContext("2d");
    g.setTransform(devicePixelRatio, 0, 0, devicePixelRatio, 0, 0);
    const w = c.clientWidth, h = c.clientHeight;
    g.clearRect(0, 0, w, h);
    const tmax = run ? Math.max(1, run.frames.at(-1)?.t || 1) : 1;
    g.strokeStyle = "#d8dce1";
    g.strokeRect(0.5, 0.5, w - 1, h - 1);
    g.font = "13px Inter, system-ui, sans-serif";
    plotChoice.forEach((label, k) => {
      const pts = plotSeries.get(label);
      if (!pts || !pts.length) return;
      let lo = Infinity, hi = -Infinity;
      for (const [, v] of pts) { if (v < lo) lo = v; if (v > hi) hi = v; }
      if (hi - lo < 1e-9) { hi += 1; lo -= 1; }
      g.strokeStyle = PLOT_COLORS[k];
      g.lineWidth = 1.5;
      g.beginPath();
      pts.forEach(([t, v], j) => {
        const x = (t / tmax) * (w - 8) + 4, y = h - 6 - ((v - lo) / (hi - lo)) * (h - 24);
        j ? g.lineTo(x, y) : g.moveTo(x, y);
      });
      g.stroke();
      g.fillStyle = PLOT_COLORS[k];
      g.fillText(`${label} (${Math.round(lo)} to ${Math.round(hi)})`, 8, 16 + k * 16);
    });
    if (run) {
      const x = (play.t / tmax) * (w - 8) + 4;
      g.strokeStyle = "#59636e";
      g.beginPath();
      g.moveTo(x, 0);
      g.lineTo(x, h);
      g.stroke();
    }
  }
  let plotDrawn = 0;
  function plotMarker() {
    const now = performance.now();
    if (now - plotDrawn > 100 && !$("plot").closest("[hidden]")) {
      plotDrawn = now;
      drawPlot();
    }
  }

  // --- score panel, for the environment package --------------------------------------------

  S.score = {
    // missions: [{name, points}], with missions at 0 left out by the caller or here.
    set(total, missions) {
      $("score-none").hidden = true;
      $("score-total").hidden = false;
      $("score-total").textContent = `Score ${total}`;
      const ul = $("score-missions");
      ul.innerHTML = "";
      for (const m of missions || []) {
        if (!m.points) continue;
        const li = document.createElement("li");
        li.textContent = `${m.name} ${m.points}`;
        ul.appendChild(li);
      }
    },
    clear() {
      $("score-none").hidden = false;
      $("score-none").textContent = fv && fv.info ? "No score yet" : "No environment, so there's no score.";
      $("score-total").hidden = true;
      $("score-missions").innerHTML = "";
    },
  };

  // The score from robotbench.environment.scoring, sent with run_done when the project has an
  // environment. Missions are listed with their id, such as "M04 Lucky leaves 20".
  function showScore(score) {
    if (!score || score.error || !score.list) {
      S.score.clear();
      if (score && score.error) $("score-none").textContent = score.error;
      return;
    }
    S.score.set(score.total, score.list.map((m) => ({ name: `${m.id} ${m.name}`, points: m.points })));
  }

  // --- divider between the editor and the right column -----------------------------------

  const divider = $("pg-divider");
  const savedWidth = storeGet(key("editor-width"), null);
  if (savedWidth) area.style.setProperty("--pg-editor", savedWidth + "px");
  divider.addEventListener("pointerdown", (e) => {
    divider.setPointerCapture(e.pointerId);
    const move = (ev) => {
      const w = Math.max(280, Math.min(window.innerWidth - 480, ev.clientX - area.getBoundingClientRect().left));
      area.style.setProperty("--pg-editor", w + "px");
      area.classList.remove("wide");
    };
    const up = () => {
      divider.removeEventListener("pointermove", move);
      divider.removeEventListener("pointerup", up);
      const w = parseInt(getComputedStyle(area).getPropertyValue("--pg-editor"), 10);
      if (w) storeSet(key("editor-width"), w);
      layoutEditors();
      view.resize();
    };
    divider.addEventListener("pointermove", move);
    divider.addEventListener("pointerup", up);
  });
  divider.addEventListener("dblclick", () => {
    area.classList.toggle("wide");
    layoutEditors();
    view.resize();
  });
  new ResizeObserver(() => {
    if (!active) return;
    if (ws && prog?.kind === "blocks") Blockly.svgResize(ws);
    view.resize();
  }).observe(area);

  // Timing marks for scripts/liveruns_timing.py.
  window.liveTiming = {
    get run() {
      return run && { id: run.id, done: run.done, frames: run.frames.length, simT: run.simT, rate: run.rate, played: play.t, result: run.result || null };
    },
  };

  // The tab may already be on screen when this module loads.
  for (const t of ["program", "field"]) {
    if (document.querySelector(`[data-tab="${t}"]`)?.getAttribute("aria-selected") === "true") onTab(t);
  }
  layoutEditors();
}
