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
  // ``hold`` keeps a finished run at the moment a "What went wrong" line jumped to.
  const play = { t: 0, playing: false, paused: false, waiting: true, speed: 1, wall: 0, sentAt: 0, hold: false };
  let recentRuns = [], savedRuns = []; // the Runs list: {key, name}, newest first
  let compare = null; // the older run drawn faded beside the run on screen (run_compare)
  let viewWindows = 0; // field windows open on this project
  // With a field window open, the field here is "small" (a narrow view beside the blocks) or
  // "hidden". It's "normal" while no field window is open.
  let awayMode = "normal";
  let runLineMark = null, errorMark = null, stepping = false;
  let lastShown = -1;
  let follow = false;
  let devices = {}; // port letter -> {name, id}
  let onField = false; // the Field tab is on screen; it shows the robot at its start too
  let ref = null; // {point: [x, y] mm, forward: degrees}: the robot's start point as placed
  let position = null; // the named start position the robot is at
  let positions = [];
  let blocked = []; // messages: the robot is inside a wall or a mission model at the start
  // Where the robot is in its launch area: placement.Measure.message() from the server,
  // such as {text: "5 cm from the bottom wall, 10 cm from the red line", facing, wall_cm,
  // line_cm, turn, rulers, outside}. Null off the environment mat.
  let measure = null;
  let startArea = null, startAreas = [], startKit = [], startProgram = null;
  // The start position's attachment files. Going to the Build tab opens the first one, once
  // for each attachment, so the student's own pick in Build stays until the start changes.
  let startFiles = [], openedForStart = null;
  let replayBlocks = false, wsView = null; // a replay's block program, shown read-only
  let ranOnce = false; // the first-steps line under "No score yet" goes once a run starts
  let moving = false; // "Move robot" is on: flat top view, rulers, the turn handle
  const fv = S.fieldView;
  // Draw a route: the drawn points and the server's plan for them (see "Draw a route" below).
  const route = {
    on: false,
    points: [], // {x, y, back, facing, arm: {port, degrees, speed}}, mat mm
    sel: -1,
    steer: "middle",
    spot: null, // [ahead, left] mm from the wheel center, for "Pick a spot on the robot"
    picking: false,
    plan: null, // the last route_plan message
    made: null, // the last route_made message, until the route changes; stale after a block edit
    handle: null, // the chosen point's ghost turn handle {i, x, y}, mat mm
    making: false,
    out: false, // a route_plan request is on its way
    again: false,
    id: 0,
    drag: null,
    down: null,
  };

  // The robot the Program tab draws, from the server's program_robot message: robot.tdl.yaml
  // with the start position's attachments, never the file open in the Build tab. A run puts
  // its own robot here.
  const progModel = new THREE.Group();
  let progObjects = new Map(); // instance id -> Object3D
  let progKey = null; // the key of the robot drawn, or null for a run's robot
  let progMsg = null; // the last program_robot message
  let progLoading = null;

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
  // The drive path: the preview of where the program will drive (orange) and, after a run,
  // where the robot drove (blue).
  const previewGroup = new THREE.Group();
  const realGroup = new THREE.Group();
  // A compare: the older run's robot, faded, and the path it drove in purple.
  const ghostModel = new THREE.Group();
  const ghostGroup = new THREE.Group();
  field.add(previewGroup, realGroup, ghostGroup);
  field.add(progModel, ghostModel);

  // Build the drawn robot from instances {id, part, mesh, m}. The old robot stays on screen
  // until every mesh is loaded.
  async function setRobot(instances, floor, key) {
    const keys = [...new Set(instances.map((i) => i.mesh))];
    const loaded = new Map();
    await Promise.all(keys.map(async (k) => loaded.set(k, await view.template(k))));
    const objects = new Map();
    const next = new THREE.Group();
    for (const inst of instances) {
      const o = loaded.get(inst.mesh).clone();
      o.matrixAutoUpdate = false;
      o.matrix.fromArray(inst.m);
      o.userData = { id: inst.id, part: inst.part };
      next.add(o);
      objects.set(inst.id, o);
    }
    progModel.clear();
    for (const o of [...next.children]) progModel.add(o);
    progObjects = objects;
    progKey = key;
    bases = new Map(instances.map((i) => [i.id, new THREE.Matrix4().fromArray(i.m)]));
    floorY = floor;
  }
  function showProgramRobot() {
    if (!progMsg || (run && run.groupOf) || progKey === progMsg.key) return;
    const msg = progMsg;
    progLoading = setRobot(msg.instances, msg.floor_y, msg.key).then(() => {
      progLoading = null;
      if (!run) showStart();
      showPlacement();
    });
  }
  // The Build tab's model shares the 3D view. The Program tab hides it and draws its own.
  function hideBuildModel() {
    if (view.model) view.model.visible = !active;
  }

  const viewButtons = $("view-list");
  const followBtn = document.createElement("button");
  followBtn.setAttribute("role", "menuitem");
  followBtn.textContent = "Follow robot";
  followBtn.setAttribute("aria-pressed", "false");
  followBtn.hidden = true;
  const pathBtn = document.createElement("button");
  pathBtn.setAttribute("role", "menuitem");
  pathBtn.textContent = "Show the drive path";
  let showDrive = storeGet(key("drive-path"), true) !== false;
  pathBtn.setAttribute("aria-pressed", String(showDrive));
  pathBtn.hidden = true;
  const windowBtn = document.createElement("button");
  windowBtn.setAttribute("role", "menuitem");
  windowBtn.textContent = "Field in its own window";
  windowBtn.title = "Open the field in a second window, for a second screen or a projector";
  windowBtn.hidden = true;
  viewButtons.append(followBtn, pathBtn, windowBtn);
  followBtn.onclick = () => {
    follow = !follow;
    followBtn.setAttribute("aria-pressed", String(follow));
  };
  pathBtn.onclick = () => {
    showDrive = !showDrive;
    storeSet(key("drive-path"), showDrive);
    pathBtn.setAttribute("aria-pressed", String(showDrive));
    drawPreview();
    updatePath();
    drawGhostPath();
    showPlacement();
    requestPreview();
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
    if (name === "build" && startFiles.length && openedForStart !== startFiles[0]) {
      openedForStart = startFiles[0];
      if (S.file && S.file() !== startFiles[0]) send({ type: "open_file", file: startFiles[0] });
    }
    const was = active, wasField = onField;
    const before = was ? "program" : wasField ? "field" : null;
    active = name === "program";
    onField = false; // the Field tab is part of the Program tab now
    // The Program tab's camera was saved in beforeTab, before the Build tab framed its model.
    if (before && before !== name && before !== "program") savedCams[before] = camState();
    if ((active || onField) && !before) {
      savedCams.other = camState();
      view.grid.visible = false;
    }
    if (active && !was) {
      field.visible = true;
      followBtn.hidden = pathBtn.hidden = windowBtn.hidden = false;
      renderContext();
      layoutEditors();
      if (savedCams.program) setCam(savedCams.program);
      else frameField();
      if (!run) showStart();
      else showFrame(true);
      send({ type: "programs_list" });
      send({ type: "positions_list" });
      send({ type: "start_get", robot: true, have: progKey });
      requestPreview();
    } else if (!active && was) {
      field.visible = false;
      followBtn.hidden = pathBtn.hidden = windowBtn.hidden = true;
      if (moving) setMoving(false);
    }
    hideBuildModel();
    if (onField && !wasField) {
      // The Field tab shows the robot at its start position on the environment's field.
      if (savedCams.field) setCam(savedCams.field);
      else if (fv && fv.state === "ready") fv.frame();
      showStart();
      send({ type: "start_get", robot: true });
    }
    showEnvField();
    if (!active && !onField && before) {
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
    note.textContent = "With Mission models push back off, the robot drives through the mission models.";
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
      showPlacement();
    });
  }
  S.onTab.push(onTab);
  S.beforeTab.push((name) => {
    if (active && name !== "program") {
      savedCams.program = moving && savedCams.beforeMove ? savedCams.beforeMove.cam : camState();
    }
  });

  let fieldFramed = false; // the view has shown the whole FLL field once
  function frameField() {
    // The whole mat when there is one, otherwise the robot's start position.
    fieldFramed = onEnvMat();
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
      add(groups.get(label), p.name, p.warning ? `${p.name} (sticks out of the launch area)` : p.name);
      const o = groups.get(label).lastChild;
      o.title = [p.place, p.warning].filter(Boolean).join(". ");
    }
    ps.value = position && positions.some((p) => p.name === position) ? position : "";
    ps.disabled = !positions.length || !!(run && !run.done);
    const cur = positions.find((p) => p.name === ps.value);
    ps.title = cur ? [cur.place, cur.warning].filter(Boolean).join(". ") : "";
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
    // Show "m01" for m01.llsp3 and "m01 (Python)" for m01.py: no file endings.
    for (const f of files) add(sel, "file:" + f.name, f.name.replace(/\.llsp3$/i, "").replace(/\.py$/i, " (Python)"));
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
      btn.textContent = `Example: ${(e.label || e.name).replace(/^./, (c) => c.toLowerCase())}`;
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
    $("pg-blockly-view").hidden = !replayBlocks;
    if (replayBlocks) {
      for (const id of ["pg-empty", "pg-blockly", "pg-python", "pg-python-view"]) $(id).hidden = true;
      $("pg-back").hidden = false;
      if (wsView) Blockly.svgResize(wsView);
      updateButtons();
      return;
    }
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
    replayBlocks = false;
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
    requestPreview();
    if (route.made && route.made.name !== msg.name) checkRouteStale();
  }

  function currentProgram() {
    if (!prog) return null;
    if (prog.kind === "python") return { name: prog.name, kind: "python", text: cm.getValue() };
    return { name: prog.name, kind: "blocks", workspace: Blockly.serialization.workspaces.save(ws) };
  }

  function scheduleSave() {
    checkRouteStale();
    requestPreview(150);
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
  $("pg-back").onclick = () => {
    if ($("pg-back").textContent !== "Back to blocks") {
      // Leaving a replay's program: show the student's own program again.
      replayBlocks = false;
      $("pg-back").textContent = "Back to blocks";
      $("pg-show-python").setAttribute("aria-pressed", "false");
      layoutEditors();
      return;
    }
    $("pg-show-python").onclick();
  };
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
        send({ type: "runs_list" });
        // A tab restored at page load asked before the socket was open, so ask again.
        send({ type: "start_get", robot: active || onField, have: progKey });
        break;
      case "scene":
        // The Build tab drew its file. The Program tab keeps drawing its own robot.
        hideBuildModel();
        break;
      case "program_robot":
        progMsg = msg;
        startKit = msg.attachments || [];
        showProgramRobot();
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
        if (route.making) {
          route.making = false;
          showRoutePanel();
        }
        setFieldMsg(msg.message);
        break;
      case "start_pose":
        start = msg.start;
        mat = msg.mat;
        if (msg.ref) ref = msg.ref;
        if (msg.position !== undefined) position = msg.position;
        blocked = msg.blocked || [];
        measure = msg.measure || null;
        startArea = msg.area || null;
        startAreas = msg.areas || startAreas;
        startKit = msg.attachments || startKit;
        if (msg.attachment_files) startFiles = msg.attachment_files;
        startProgram = msg.program || null;
        if (msg.drag) dragReply();
        $("set-mat").value = mat;
        // The server put the robot on the FLL mat after the view was framed for a plain floor.
        if (active && !run && onEnvMat() && !fieldFramed && !moving) frameField();
        showStartInputs();
        showBlocked();
        updateButtons();
        showEnvField();
        if (!run) showStart();
        if (msg.nudge) nudgeReply(msg);
        else refusedText = "";
        renderContext();
        showPlacement();
        if (!run) requestPreview(msg.nudge ? 0 : 30);
        if (route.on) {
          route.made = null;
          requestRoutePlan();
        }
        break;
      case "route_plan":
        routePlanReply(msg);
        break;
      case "route_made":
        routeMade(msg);
        break;
      case "path_preview":
        previewReply(msg);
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
        setFieldMsg(`Saved the run ${msg.name || ""}`.trim(), true);
        break;
      case "runs":
        savedRuns = msg.saved || [];
        recentRuns = msg.recent || [];
        renderRuns();
        showCompareLast();
        break;
      case "run_kept":
        if (run && run.id === msg.run) run.key = msg.key;
        showCompareLast();
        break;
      case "run_compare":
        showCompare(msg);
        break;
      case "view_windows":
        // A new field window shrinks the field here to a small view.
        if (msg.count && !viewWindows) awayMode = "small";
        viewWindows = msg.count || 0;
        if (!viewWindows) awayMode = "normal";
        showAway();
        sendClock(true);
        break;
    }
  });

  function renderExamples() {
    const list = $("pg-examples");
    list.innerHTML = "";
    for (const e of examples) {
      const li = document.createElement("li");
      li.className = "row click";
      li.textContent = e.label || e.name;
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

  function restoreBases() {
    for (const [id, o] of progObjects) {
      const b = bases.get(id);
      if (b) o.matrix.copy(b);
    }
  }

  function applyStart() {
    const s = startMatrix(start);
    for (const [id, o] of progObjects) {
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
    if (!progObjects.size) return;
    restoreBases();
    progModel.updateMatrixWorld(true);
    const box = new THREE.Box3().setFromObject(progModel);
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
    $("start-line").hidden = mat !== "line-oval";
    $("start-label").textContent = position ? `At ${position}` : "Where you left it";
  }

  // --- placing the robot: the placement bar, rulers and the turn handle --------------------
  // While no run is on screen, a bar on the field says where the robot is, in the words of
  // the mission handouts ("5 cm from the bottom wall, 10 cm from the red line"). Move robot
  // turns on the flat top view, the dashed rulers, the turn handle and the typed numbers.

  const rulers = new THREE.Group();
  field.add(rulers);
  const rulerMat = new THREE.LineDashedMaterial({ color: 0x123f80, dashSize: 0.012, gapSize: 0.008 });
  const faceMat = new THREE.LineBasicMaterial({ color: 0x123f80 });
  const turnHandle = new THREE.Mesh(
    new THREE.CircleGeometry(0.022, 32),
    new THREE.MeshBasicMaterial({ color: 0x1d5fbf, transparent: true, opacity: 0.85, depthTest: false })
  );
  turnHandle.rotation.x = -Math.PI / 2;
  turnHandle.renderOrder = 5;
  const handleRing = new THREE.Mesh(
    new THREE.RingGeometry(0.012, 0.016, 32),
    new THREE.MeshBasicMaterial({ color: 0xffffff, depthTest: false })
  );
  handleRing.position.z = 0.0005;
  handleRing.renderOrder = 6;
  turnHandle.add(handleRing);
  turnHandle.visible = false;
  field.add(turnHandle);
  const labelBox = $("ruler-labels");
  let labels = []; // [{el, at: Vector3}]
  const at3 = (x, y, h = 0.003) => new THREE.Vector3(x / 1000, h, -y / 1000);

  // The robot's reach from the point between its wheels, for placing the turn handle.
  function robotReach() {
    if (!progObjects.size) return 0.15;
    restoreBases();
    progModel.updateMatrixWorld(true);
    const box = new THREE.Box3().setFromObject(progModel);
    applyStart();
    progModel.updateMatrixWorld(true);
    if (box.isEmpty()) return 0.15;
    const c = ref ? new THREE.Vector3(ref.point[0] / 1000, 0, -ref.point[1] / 1000) : new THREE.Vector3();
    let r = 0;
    for (const x of [box.min.x, box.max.x]) for (const z of [box.min.z, box.max.z]) r = Math.max(r, Math.hypot(x - c.x, z - c.z));
    return r;
  }

  function drawRulers() {
    rulers.clear();
    labels = [];
    labelBox.innerHTML = "";
    const show = active && !run && (moving || drag) && onEnvMat() && measure && ref;
    turnHandle.visible = !!(active && !run && moving && ref);
    if (turnHandle.visible) {
      const m = matPose(start);
      const a = (m.heading * Math.PI) / 180;
      const r = robotReach() * 1000 + 40;
      turnHandle.position.copy(at3(m.x + Math.cos(a) * r, m.y + Math.sin(a) * r, 0.004));
      const face = [at3(m.x, m.y), at3(m.x + Math.cos(a) * (r - 22), m.y + Math.sin(a) * (r - 22))];
      rulers.add(new THREE.Line(new THREE.BufferGeometry().setFromPoints(face), faceMat));
    }
    if (!show) return;
    for (const r of measure.rulers) {
      const line = new THREE.Line(new THREE.BufferGeometry().setFromPoints([at3(...r.from), at3(...r.to)]), rulerMat);
      line.computeLineDistances();
      rulers.add(line);
      const el = document.createElement("span");
      el.className = "ruler-label";
      el.textContent = `${r.cm} cm`;
      labelBox.appendChild(el);
      labels.push({ el, at: at3((r.from[0] + r.to[0]) / 2, (r.from[1] + r.to[1]) / 2) });
    }
  }
  function placeLabels() {
    if (!labels.length) return;
    const host = labelBox.getBoundingClientRect();
    const r = canvas.getBoundingClientRect();
    for (const l of labels) {
      const p = l.at.clone().project(view.camera);
      l.el.style.left = `${((p.x + 1) / 2) * r.width + r.left - host.left}px`;
      l.el.style.top = `${((1 - p.y) / 2) * r.height + r.top - host.top}px`;
      l.el.hidden = p.z > 1;
    }
  }

  function areaLabel(name) {
    const a = startAreas.find((x) => x.name === name);
    const side = /right/.test(name) ? "Right" : /left/.test(name) ? "Left" : "";
    return a ? `${side} launch area (${a.line.replace(" line", "")})` : name;
  }

  function showPlacement() {
    const bar = $("place-bar");
    // After a run the bar stays above the timeline, so Move robot is one click away.
    const after = !!(run && run.done && !run.replay);
    const on = active && (!run || after) && !!progObjects.size && (onEnvMat() || mat !== "field");
    bar.hidden = !on;
    bar.classList.toggle("after-run", after);
    $("timeline").hidden = !run;
    if (!on) {
      showBlocked();
      drawRulers();
      return;
    }
    const m = onEnvMat() ? measure : null;
    const txt = $("place-text");
    if (m && after) txt.textContent = `The run started ${m.text}. ${m.facing}.`;
    else if (m) txt.textContent = `${m.text[0].toUpperCase()}${m.text.slice(1)}. ${m.facing}.`;
    else if (onEnvMat()) txt.textContent = "Measuring where the robot is";
    else txt.textContent = "Drag the robot to move it.";
    $("place-move").setAttribute("aria-pressed", String(moving));
    $("place-move").hidden = moving;
    $("place-edit").hidden = !moving;
    $("place-hint").hidden = !moving || route.on;
    $("place-done").hidden = route.on;
    for (const id of ["place-wall-group", "place-line-group", "place-push-wall", "place-push-line", "place-save"]) $(id).hidden = !m;
    if (m) {
      const typing = document.activeElement;
      if (typing !== $("place-wall")) $("place-wall").value = m.wall_cm;
      if (typing !== $("place-line")) $("place-line").value = m.line_cm;
      $("place-line-label").textContent = m.line.replace(/^./, (c) => c.toUpperCase());
      $("place-push-line").textContent = `Push back to the ${m.line}`;
      // The arrows point the way the robot moves in the top view: in the left area the red
      // line is on the left, in the right area the blue line is on the right.
      const right = /right/.test(m.area);
      const near = `1 cm closer to the ${m.line}`, far = `1 cm farther from the ${m.line}`;
      $("place-line-left").dataset.by = right ? "1" : "-1";
      $("place-line-right").dataset.by = right ? "-1" : "1";
      $("place-line-left").title = right ? far : near;
      $("place-line-right").title = right ? near : far;
      $("place-line-left").setAttribute("aria-label", $("place-line-left").title);
      $("place-line-right").setAttribute("aria-label", $("place-line-right").title);
    }
    if (document.activeElement !== $("place-turn")) $("place-turn").value = m ? m.turn : Math.round(start.heading);
    const warn = [...(refusedText ? [refusedText] : []), ...blocked, ...(m && m.outside ? [m.outside] : [])];
    // An attachment lower than the wheels lifts them off the mat (live.load_robot).
    const below = progMsg && progMsg.attachments && progMsg.attachments.length ? progMsg.hangs_below_mm || 0 : 0;
    if (below >= 3) {
      const cm = Math.max(1, Math.round(below / 10));
      warn.push(`The attachment hangs ${cm} cm below the wheels, so the robot sits on it and the wheels can't grip the mat. Move that part up in Build.`);
    }
    $("place-outside").textContent = warn.join(" ");
    $("place-outside").hidden = !warn.length;
    $("place-wall").classList.toggle("blocked", blocked.length > 0);
    showPathNote();
    showBlocked();
    drawRulers();
    showRoutePanel();
    drawRoute();
    if (moving) keepInFrame();
  }

  function setMoving(on) {
    if (on === moving) return;
    moving = on;
    refusedText = "";
    // The score box would cover the launch area in the top view.
    $("score-panel").classList.toggle("while-placing", on);
    if (on) {
      savedCams.beforeMove = { cam: camState(), flat: view.flat };
      view.setFlat(true, false);
      view.controls.enableRotate = false;
      view.controls.zoomToCursor = false;
      showPlacement();
      frameTop();
      canvas.focus({ preventScroll: true });
      requestPreview();
    } else {
      route.on = false;
      $("route-btn").setAttribute("aria-pressed", "false");
      drawPreview();
      view.controls.enableRotate = true;
      view.controls.zoomToCursor = true;
      $("place-save-form").hidden = true;
      const b = savedCams.beforeMove;
      if (b && active) {
        view.setFlat(b.flat, false);
        setCam(b.cam);
      }
    }
    showPlacement();
  }
  $("place-move").onclick = () => {
    // After a run, moving the robot puts it back at its start first.
    if (run && run.done) resetRun();
    setMoving(true);
  };
  $("place-done").onclick = () => setMoving(false);

  // The flat top view of the launch area: the bottom wall, the edge line and the robot.
  function frameTop() {
    const pts = [];
    if (progObjects.size) {
      progModel.updateMatrixWorld(true);
      const box = new THREE.Box3().setFromObject(progModel);
      if (!box.isEmpty()) pts.push([box.min.x * 1000, -box.min.z * 1000], [box.max.x * 1000, -box.max.z * 1000]);
    }
    const area = onEnvMat() && measure ? (fv.info.areas || []).find((a) => a.name === measure.area) : null;
    if (area) {
      for (const line of area.lines) for (const p of line) pts.push(p);
      pts.push([measure.rulers[1].to[0], -40]);
    }
    // In Draw a route, the whole mat, so there's room to click points anywhere on it.
    if (route.on) {
      if (onEnvMat()) pts.push([0, 0], [2362, 1143]);
      for (const p of route.points) pts.push([p.x, p.y]);
    }
    // The start of the drive path too, up to 60 cm from the robot, so the student sees where
    // it heads while placing it without the robot getting too small to place.
    if (pts.length && showDrive && previewData && previewData.points && ref) {
      const c = matPose(start);
      for (const p of previewData.points) if (Math.hypot(p[0] - c.x, p[1] - c.y) < 600) pts.push(p);
    }
    if (!pts.length) return frameField();
    let x0 = Infinity, y0 = Infinity, x1 = -Infinity, y1 = -Infinity;
    for (const [x, y] of pts) {
      x0 = Math.min(x0, x);
      x1 = Math.max(x1, x);
      y0 = Math.min(y0, y);
      y1 = Math.max(y1, y);
    }
    const pad = 80;
    const c = new THREE.Vector3((x0 + x1) / 2000, 0, -(y0 + y1) / 2000);
    // Room at the bottom for the placement bar, and at the top left for the score box.
    const r = canvas.getBoundingClientRect();
    const aspect = r.width / Math.max(1, r.height);
    const w = (x1 - x0 + 2 * pad) / 1000, h = (y1 - y0 + 2 * pad) / 1000;
    const barShare = Math.min(0.5, ($("place-bar").offsetHeight || 0) / Math.max(1, r.height));
    const half = Math.max(h / 2 / (1 - barShare), w / 2 / aspect);
    c.z += half * barShare; // the area sits above the bar
    const d = half / Math.tan((view.persp.fov * Math.PI) / 360);
    view.controls.target.copy(c);
    view.camera.position.set(c.x, d, c.z + 0.0001);
    view.camera.near = d / 200;
    view.camera.far = d * 50;
    view.camera.zoom = 1;
    view.camera.updateProjectionMatrix();
  }
  // Keep the robot on screen after a move: frame the area again when it leaves the view.
  function keepInFrame() {
    if (drag || !progObjects.size) return;
    progModel.updateMatrixWorld(true);
    const box = new THREE.Box3().setFromObject(progModel);
    if (box.isEmpty()) return;
    const barTop = 1 - 2 * (($("place-bar").offsetHeight || 0) / Math.max(1, canvas.clientHeight));
    for (const x of [box.min.x, box.max.x]) {
      for (const z of [box.min.z, box.max.z]) {
        const p = new THREE.Vector3(x, 0, z).project(view.camera);
        if (Math.abs(p.x) > 0.97 || p.y > 0.97 || p.y < barTop) return frameTop();
      }
    }
  }
  // View > Top in the Program tab frames the launch area, and the other views frame the
  // Program tab's robot, not the Build tab's model.
  const preset = view.preset.bind(view);
  view.preset = (name) => {
    if (active && name === "top" && onEnvMat()) return frameTop();
    if (active && ["robot", "front", "side", "top"].includes(name)) return frameRobot(name);
    return preset(name);
  };
  function frameRobot(name) {
    if (!progObjects.size) return frameField();
    progModel.updateMatrixWorld(true);
    const box = new THREE.Box3().setFromObject(progModel);
    const c = box.getCenter(new THREE.Vector3());
    const r = Math.max(0.25, box.getSize(new THREE.Vector3()).length() * 1.6);
    const dirs = {
      top: new THREE.Vector3(0, 1, 0.0001),
      front: new THREE.Vector3(0, 0.25, 1),
      side: new THREE.Vector3(1, 0.25, 0),
      robot: new THREE.Vector3(-0.6, 0.9, 0.8),
    };
    const d = dirs[name].clone().normalize();
    view.controls.target.copy(c);
    view.camera.position.copy(c).addScaledVector(d, r);
    view.camera.near = r / 200;
    view.camera.far = r * 50;
    view.camera.zoom = 1;
    view.camera.updateProjectionMatrix();
  }

  function sendMeasure(m) {
    position = null;
    send({ type: "start_measure", ...m });
  }
  $("place-wall").onchange = () => sendMeasure({ wall_cm: +$("place-wall").value || 0 });
  $("place-line").onchange = () => sendMeasure({ line_cm: +$("place-line").value || 0 });
  $("place-turn").onchange = () => turnTo(+$("place-turn").value || 0);
  for (const b of document.querySelectorAll("[data-nudge]")) {
    b.onclick = () => {
      if (!measure) return;
      const by = +b.dataset.by;
      if (b.dataset.nudge === "wall") sendMeasure({ wall_cm: measure.wall_cm + by });
      else sendMeasure({ line_cm: measure.line_cm + by });
    };
  }
  for (const b of document.querySelectorAll("[data-turn]")) {
    b.onclick = () => turnTo((measure && onEnvMat() ? measure.turn : Math.round(start.heading)) + +b.dataset.turn);
  }
  function turnTo(t) {
    if (onEnvMat() && measure) return sendMeasure({ turn: t });
    // Off the FLL mat the robot turns about the point between its wheels.
    if (ref) {
      const m = matPose(start);
      start = startFromMat({ x: m.x, y: m.y, heading: t + ref.forward });
    } else start = { ...start, heading: t };
    position = null;
    send({ type: "start_set", start, mat });
    showStart();
    showPlacement();
  }
  $("place-push-wall").onclick = () => send({ type: "start_push_wall", to: "bottom" });
  $("place-push-line").onclick = () => send({ type: "start_push_wall", to: "line" });

  // Save as start position: a name, the launch area and the program. The attachments on the
  // robot are kept.
  $("place-save").onclick = () => {
    const f = $("place-save-form");
    if (!f.hidden) {
      f.hidden = true;
      return;
    }
    $("ps-name").value = position || "";
    const area = $("ps-area");
    area.innerHTML = "";
    for (const a of startAreas) area.append(new Option(areaLabel(a.name), a.name));
    area.value = measure ? measure.area : startArea || "";
    const pick = $("ps-program");
    pick.innerHTML = "";
    pick.append(new Option("No program", ""));
    for (const x of files) pick.append(new Option(x.name.replace(/\.(llsp3|py)$/i, ""), x.name));
    pick.value = prog ? prog.name : startProgram || "";
    $("ps-kit").textContent = startKit.length ? `Attachments: ${startKit.join(", ")}` : "No attachments";
    f.hidden = false;
    checkReplace();
    $("ps-name").focus();
  };
  function checkReplace() {
    $("ps-replace").hidden = !positions.some((p) => p.name === $("ps-name").value.trim());
  }
  $("ps-name").oninput = checkReplace;
  $("ps-area").onchange = () => sendMeasure({ area: $("ps-area").value });
  $("ps-cancel").onclick = () => ($("place-save-form").hidden = true);
  $("place-save-form").onsubmit = (e) => {
    e.preventDefault();
    const name = $("ps-name").value.trim();
    if (!name) return;
    send({ type: "position_save", name, area: $("ps-area").value, program: $("ps-program").value });
    $("place-save-form").hidden = true;
    setFieldMsg(`Saved the start position ${name}`, true);
  };

  // The server checks the start against the walls and the mission models. While the robot
  // is inside one, the messages show in red and Run waits.
  function showBlocked() {
    $("start-blocked").textContent = blocked.join(" ");
    $("start-blocked").hidden = !blocked.length;
    $("run-blocked").textContent = blocked[0] || "";
    $("run-blocked").title = blocked[0] || "";
    // The placement bar under the field says the same thing, so the run bar stays short.
    $("run-blocked").hidden = !blocked.length || !!run || !$("place-bar").hidden;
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
    // A click on the field gives it the keys for Move robot.
    if (active) canvas.focus({ preventScroll: true });
    if (routePointerDown(e)) return;
    if (!(active || onField) || run || e.button !== 0 || e.shiftKey || !progObjects.size) return;
    const r = canvas.getBoundingClientRect();
    ray.setFromCamera(new THREE.Vector2(((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1), view.camera);
    if (moving && ray.intersectObject(turnHandle, true).length) {
      startTurnDrag(e);
      return;
    }
    if (!ray.intersectObject(progModel, true).length) return;
    const p = floorPoint(e);
    if (!p) return;
    // A click without a drag (under 4 px) starts Move robot.
    drag = { from: p, x: start.x, y: start.y, heading: start.heading, field: false, last: null, px: [e.clientX, e.clientY], still: true };
    view.controls.enabled = false;
    canvas.setPointerCapture(e.pointerId);
    e.stopImmediatePropagation();
  }, { capture: true });
  // The turn handle: the robot turns about the point between its wheels to face the pointer.
  function startTurnDrag(e) {
    const c = matPose(start);
    drag = { turn: true, center: c, x: start.x, y: start.y, heading: start.heading, field: false, last: null };
    view.controls.enabled = false;
    canvas.setPointerCapture(e.pointerId);
    e.stopImmediatePropagation();
  }
  canvas.addEventListener("pointermove", (e) => {
    if (!drag) return;
    if (drag.still && drag.px) {
      if (Math.hypot(e.clientX - drag.px[0], e.clientY - drag.px[1]) < 4) return;
      drag.still = false;
    }
    const p = floorPoint(e);
    if (!p) return;
    if (drag.turn) {
      const c = drag.center;
      const h = Math.round((Math.atan2(-p.z * 1000 - c.y, p.x * 1000 - c.x) * 180) / Math.PI);
      dragTo(startFromMat({ x: c.x, y: c.y, heading: h }));
      return;
    }
    dragTo({ x: drag.x + (p.x - drag.from.x) * 1000, y: drag.y - (p.z - drag.from.z) * 1000, heading: drag.heading });
  });
  canvas.addEventListener("pointerup", () => {
    if (!drag) return;
    const onServer = drag.field;
    const click = drag.still && drag.px && active;
    drag = null;
    view.controls.enabled = true;
    if (click) {
      if (!moving) setMoving(true);
      return;
    }
    if (!onServer) send({ type: "start_set", start, mat });
    showPlacement();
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
      showPlacement();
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


  // --- the drive path preview ---------------------------------------------------------------
  // The server runs the program on a robot that only drives (studio/preview.py): no mission
  // models, no walls. The path comes back in mat mm: the point between the wheels, the
  // robot's leftmost and rightmost points, and its outline at the end. It's asked for again
  // a moment after each move, turn or program change, with one request out at a time.

  const PREVIEW_COLOR = 0xd9480f, REAL_COLOR = 0x1d5fbf;
  let previewData = null; // the last path_preview message
  const pv = { timer: null, out: null, dirty: false, id: 0, sentAt: 0 };
  function previewWanted() {
    return active && showDrive && !!prog && !replayBlocks && !(run && !run.done);
  }
  function requestPreview(delay = 30) {
    if (!previewWanted()) return;
    clearTimeout(pv.timer);
    pv.timer = setTimeout(sendPreview, delay);
  }
  function sendPreview() {
    if (!previewWanted()) return;
    // A reply that never came (the socket closed) blocks the next request for 5 s at most.
    if (pv.out && performance.now() - pv.sentAt < 5000) {
      pv.dirty = true;
      return;
    }
    // The block editor is still loading.
    if (prog.kind === "blocks" && !ws) return requestPreview(300);
    const p = currentProgram();
    if (!p) return;
    pv.id += 1;
    pv.out = pv.id;
    pv.dirty = false;
    pv.sentAt = performance.now();
    send({ type: "path_preview", id: pv.id, ...p, settings: { seconds: +$("set-seconds").value || 30 } });
  }
  function previewReply(msg) {
    if (msg.id === pv.out) pv.out = null;
    if (msg.busy) pv.dirty = true;
    else {
      previewData = msg;
      drawPreview();
      showPlacement();
    }
    if (pv.dirty) requestPreview(msg.busy ? 500 : 0);
  }

  const lift = (h) => (pt) => new THREE.Vector3(pt[0] / 1000, h, -pt[1] / 1000);
  function flatMesh(pos, color, opacity) {
    const g = new THREE.BufferGeometry();
    g.setAttribute("position", new THREE.Float32BufferAttribute(pos, 3));
    const m = new THREE.MeshBasicMaterial({ color, transparent: opacity < 1, opacity, side: THREE.DoubleSide, depthWrite: false });
    return new THREE.Mesh(g, m);
  }
  // A flat strip w mm wide along a path of mat points, so the path shows at any zoom.
  function ribbon(pts, w, color, opacity, h) {
    const n = pts.length;
    if (n < 2) return null;
    const half = w / 2;
    const side = [];
    for (let i = 0; i < n; i++) {
      const a = pts[Math.max(0, i - 1)], b = pts[Math.min(n - 1, i + 1)];
      const dx = b[0] - a[0], dy = b[1] - a[1];
      const l = Math.hypot(dx, dy) || 1;
      side.push([(-dy / l) * half, (dx / l) * half]);
    }
    const pos = [];
    for (let i = 0; i + 1 < n; i++) {
      const p = pts[i], q = pts[i + 1], sp = side[i], sq = side[i + 1];
      const quad = [
        [p[0] + sp[0], p[1] + sp[1]], [p[0] - sp[0], p[1] - sp[1]], [q[0] + sq[0], q[1] + sq[1]],
        [q[0] + sq[0], q[1] + sq[1]], [p[0] - sp[0], p[1] - sp[1]], [q[0] - sq[0], q[1] - sq[1]],
      ];
      for (const [x, y] of quad) pos.push(x / 1000, h, -y / 1000);
    }
    return flatMesh(pos, color, opacity);
  }
  // The band the robot sweeps: between its leftmost and rightmost points at each sample.
  function band(left, right, color, opacity, h) {
    const pos = [];
    for (let i = 0; i + 1 < left.length; i++) {
      for (const [x, y] of [left[i], right[i], left[i + 1], left[i + 1], right[i], right[i + 1]]) pos.push(x / 1000, h, -y / 1000);
    }
    return flatMesh(pos, color, opacity);
  }
  // Small arrow heads along the path, one every 12 cm, pointing the way the robot moves.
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
        const tri = [
          [x + ux * 14, y + uy * 14],
          [x - ux * 10 - uy * 11, y - uy * 10 + ux * 11],
          [x - ux * 10 + uy * 11, y - uy * 10 - ux * 11],
        ];
        for (const [a, b] of tri) pos.push(a / 1000, h, -b / 1000);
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
    const d = previewData;
    // Draw a route shows where the steering spot goes instead (drawRoute).
    previewGroup.visible = showDrive && !route.on;
    if (!showDrive || !d || d.none || !d.points || !d.points.length) return;
    if (d.points.length > 1) {
      previewGroup.add(band(d.left, d.right, PREVIEW_COLOR, 0.12, 0.0012));
      const edge = new THREE.LineBasicMaterial({ color: PREVIEW_COLOR, transparent: true, opacity: 0.45 });
      for (const side of [d.left, d.right]) previewGroup.add(new THREE.Line(new THREE.BufferGeometry().setFromPoints(side.map(lift(0.0014))), edge));
      previewGroup.add(ribbon(d.points, 11, PREVIEW_COLOR, 0.95, 0.0018));
      previewGroup.add(arrows(d.points, PREVIEW_COLOR, 0.0022));
    }
    if (d.end && d.end.length > 2) {
      const m = new THREE.LineDashedMaterial({ color: PREVIEW_COLOR, dashSize: 0.012, gapSize: 0.007, transparent: true, opacity: 0.8 });
      const loop = new THREE.LineLoop(new THREE.BufferGeometry().setFromPoints(d.end.map(lift(0.0016))), m);
      loop.computeLineDistances();
      previewGroup.add(loop);
    }
  }
  // The words under the path: what the orange line is, or after a run, both lines.
  function showPathNote() {
    const note = $("path-note");
    const d = previewData || {};
    note.innerHTML = "";
    note.hidden = !((showDrive && (previewData || compare)) || (route.on && !run)) || !active;
    if (note.hidden) return;
    const add = (cls, text) => {
      const span = document.createElement("span");
      if (cls) {
        const sw = document.createElement("span");
        sw.className = `swatch ${cls}`;
        span.append(sw);
      }
      span.append(text);
      note.append(span);
    };
    if (route.on && !run) return routeNote(add);
    if (compare) {
      // Two runs: the one on screen in blue, the older one in purple.
      add("real", compare.newer && compare.newer.name ? compare.newer.name : "This run");
      add("ghost", `${compare.name} (faded robot)`);
      return;
    }
    if (d.none) return add(null, d.none);
    const after = !!(run && run.done && !run.replay && realGroup.children.length);
    if (after) {
      add("real", "Where the robot drove.");
      add("preview", "Where it would drive with no models in the way.");
    } else add("preview", "Where the robot will drive (it drives through models in this preview)");
    if (d.reason === "error" || d.reason === "no-wait") add(null, `The program stopped at ${d.seconds.toFixed(1)} s with a problem, so the path ends there.`);
  }

  // --- Draw a route -------------------------------------------------------------------------
  // The student places the robot (Move robot stays on, with its drag and turn handle), picks
  // the spot on the robot to steer by, and clicks points on the mat. Each point is where that
  // spot has to go. The server works out the turns and drives (route_plan, studio/routes.py)
  // and writes the word blocks as a new program (route_make). Drawn here: the drawn route
  // (green), the wheel center's route (gray dashes), a faint ghost outline of the robot at
  // each point and, after "Make the program", where the steering spot really goes in the flat
  // drive preview (orange) with the miss at each point.

  const ROUTE_COLOR = 0x2b8a3e, WHEEL_COLOR = 0x59636e;
  const SNAP_DEG = 15, SNAP_MM = 10;
  const routeGroup = new THREE.Group();
  field.add(routeGroup);
  const routeLabelBox = $("route-labels");
  let routeLabels = []; // [{el, at: Vector3}]

  function routeMsg() {
    return { steer: route.steer, spot: route.spot, points: route.points };
  }
  function requestRoutePlan() {
    if (!route.on) return;
    if (route.out) {
      route.again = true;
      return;
    }
    route.out = true;
    route.again = false;
    route.id += 1;
    send({ type: "route_plan", id: route.id, ...routeMsg() });
  }
  function routePlanReply(msg) {
    route.out = false;
    if (msg.id === route.id && !msg.none) route.plan = msg;
    if (msg.none) setFieldMsg(msg.none);
    if (route.again) requestRoutePlan();
    drawRoute();
    showRoutePanel();
    showPathNote();
  }
  function routeChanged() {
    route.made = null;
    drawRoute();
    showRoutePanel();
    requestRoutePlan();
  }

  function setRoute(on) {
    if (on === route.on) return;
    if (on && run && run.done) resetRun();
    route.on = on;
    route.picking = false;
    route.drag = null;
    $("route-btn").setAttribute("aria-pressed", String(on));
    if (on) {
      setMoving(true);
      frameTop();
      requestRoutePlan();
    }
    drawPreview();
    drawRoute();
    showPlacement();
  }
  $("route-btn").onclick = () => setRoute(!route.on);
  $("route-done").onclick = () => {
    setRoute(false);
    setMoving(false);
  };

  // Where the steering spot is before point i, and the way the robot faces there.
  function routeFrom(i) {
    const c = matPose(start);
    if (i === 0) {
      const s = route.plan && route.plan.start_ref;
      return { x: s ? s[0] : c.x, y: s ? s[1] : c.y, h: c.heading };
    }
    const p = route.points[i - 1];
    const leg = route.plan && route.plan.legs && route.plan.legs[i - 1];
    let h = leg ? leg.heading : c.heading;
    if (!leg) {
      const q = i > 1 ? route.points[i - 2] : c;
      h = (Math.atan2(p.y - q.y, p.x - q.x) * 180) / Math.PI;
    }
    return { x: p.x, y: p.y, h };
  }
  // Steps of 15 degrees from the way the robot faces and 1 cm along the leg, unless Shift.
  function snapPoint(i, x, y, snap) {
    if (!snap) return { x: Math.round(x), y: Math.round(y) };
    const f = routeFrom(i);
    const d = Math.round(Math.hypot(x - f.x, y - f.y) / SNAP_MM) * SNAP_MM;
    const rel = (Math.atan2(y - f.y, x - f.x) * 180) / Math.PI - f.h;
    const a = ((f.h + Math.round(rel / SNAP_DEG) * SNAP_DEG) * Math.PI) / 180;
    return { x: Math.round(f.x + Math.cos(a) * d), y: Math.round(f.y + Math.sin(a) * d) };
  }
  function screenOf(x, y) {
    const r = canvas.getBoundingClientRect();
    const p = at3(x, y).project(view.camera);
    return [((p.x + 1) / 2) * r.width + r.left, ((1 - p.y) / 2) * r.height + r.top];
  }
  function routePointAt(cx, cy) {
    // A point's number label grabs the point too.
    for (let i = routeLabels.length - 1; i >= 0; i--) {
      const b = routeLabels[i].el.getBoundingClientRect();
      if (b.width && cx >= b.left && cx <= b.right && cy >= b.top && cy <= b.bottom) return i;
    }
    let best = -1, bestD = 14;
    route.points.forEach((p, i) => {
      const [sx, sy] = screenOf(p.x, p.y);
      const d = Math.hypot(sx - cx, sy - cy);
      if (d < bestD) {
        best = i;
        bestD = d;
      }
    });
    return best;
  }
  // Called first by the field's pointerdown: picking a spot on the robot, or grabbing a point.
  function routePointerDown(e) {
    if (!route.on || !active || run || e.button !== 0) return false;
    if (route.picking) {
      const r = canvas.getBoundingClientRect();
      ray.setFromCamera(new THREE.Vector2(((e.clientX - r.left) / r.width) * 2 - 1, -((e.clientY - r.top) / r.height) * 2 + 1), view.camera);
      const hit = ray.intersectObject(progModel, true)[0];
      if (!hit) return false;
      const c = matPose(start);
      const a = (c.heading * Math.PI) / 180;
      const dx = hit.point.x * 1000 - c.x, dy = -hit.point.z * 1000 - c.y;
      route.spot = [Math.round(dx * Math.cos(a) + dy * Math.sin(a)), Math.round(-dx * Math.sin(a) + dy * Math.cos(a))];
      route.picking = false;
      e.stopImmediatePropagation();
      routeChanged();
      return true;
    }
    const hd = route.handle;
    if (hd) {
      const [hx, hy] = screenOf(hd.x, hd.y);
      if (Math.hypot(hx - e.clientX, hy - e.clientY) < 16) {
        route.drag = { i: hd.i, turn: true, cx: hd.cx, cy: hd.cy };
        view.controls.enabled = false;
        canvas.setPointerCapture(e.pointerId);
        e.stopImmediatePropagation();
        return true;
      }
    }
    const i = routePointAt(e.clientX, e.clientY);
    if (i < 0) return false;
    route.sel = i;
    route.drag = { i, moved: false };
    view.controls.enabled = false;
    canvas.setPointerCapture(e.pointerId);
    e.stopImmediatePropagation();
    drawRoute();
    showRoutePanel();
    return true;
  }
  canvas.addEventListener("pointerdown", (e) => {
    route.down = route.on && !route.drag && e.button === 0 ? [e.clientX, e.clientY] : null;
  });
  canvas.addEventListener("pointermove", (e) => {
    if (!route.drag) return;
    const p = floorPoint(e);
    if (!p) return;
    const pt = route.points[route.drag.i];
    if (route.drag.turn) {
      // The ghost faces the pointer from its wheels as they were when the drag started, in 15
      // degree steps unless Shift. The plan keeps the steering spot on the point.
      let a = (Math.atan2(-p.z * 1000 - route.drag.cy, p.x * 1000 - route.drag.cx) * 180) / Math.PI;
      a = e.shiftKey ? Math.round(a) : Math.round(a / SNAP_DEG) * SNAP_DEG;
      pt.facing = ((a % 360) + 360) % 360;
      route.made = null;
      drawRoute();
      showRoutePanel();
      requestRoutePlan();
      return;
    }
    const q = snapPoint(route.drag.i, p.x * 1000, -p.z * 1000, !e.shiftKey);
    Object.assign(pt, q);
    route.drag.moved = true;
    route.made = null;
    drawRoute();
    requestRoutePlan();
  });
  canvas.addEventListener("pointerup", (e) => {
    if (route.drag) {
      route.drag = null;
      view.controls.enabled = true;
      routeChanged();
      return;
    }
    const down = route.down;
    route.down = null;
    if (!down || !route.on || route.picking || run || Math.hypot(e.clientX - down[0], e.clientY - down[1]) > 4) return;
    const p = floorPoint(e);
    if (!p) return;
    const i = route.points.length;
    route.points.push({ ...snapPoint(i, p.x * 1000, -p.z * 1000, !e.shiftKey), back: false, facing: null, arm: null });
    route.sel = i;
    routeChanged();
  });

  function routeDisc(x, y, r, color, h, opacity = 1) {
    const m = new THREE.Mesh(
      new THREE.CircleGeometry(r / 1000, 24),
      new THREE.MeshBasicMaterial({ color, transparent: true, opacity, depthTest: false })
    );
    m.rotation.x = -Math.PI / 2;
    m.position.copy(at3(x, y, h));
    m.renderOrder = 4;
    return m;
  }
  function routeLabel(x, y, text, sel) {
    const el = document.createElement("span");
    el.className = "route-label" + (sel ? " sel" : "");
    el.textContent = text;
    routeLabelBox.appendChild(el);
    routeLabels.push({ el, at: at3(x, y) });
  }
  function placeRouteLabels() {
    if (!routeLabels.length) return;
    const host = routeLabelBox.getBoundingClientRect();
    for (const l of routeLabels) {
      const p = l.at.clone().project(view.camera);
      const [sx, sy] = screenOf(l.at.x * 1000, -l.at.z * 1000);
      l.el.style.left = `${sx - host.left}px`;
      l.el.style.top = `${sy - host.top}px`;
      l.el.hidden = p.z > 1;
    }
  }
  function drawRoute() {
    clearGroup(routeGroup);
    routeLabels = [];
    routeLabelBox.innerHTML = "";
    routeGroup.visible = route.on && active && !run;
    if (!routeGroup.visible || !ref) return;
    const plan = route.plan;
    const c = matPose(start);
    const s0 = plan && plan.start_ref ? plan.start_ref : [c.x, c.y];
    const legs = (plan && plan.legs) || [];
    // The ghost robots, then the wheel center's route under the drawn one.
    legs.forEach((leg, i) => {
      if (!leg.ghost || i >= route.points.length) return;
      // The outline is convex, so a fan of triangles fills it.
      const g = leg.ghost, pos = [];
      for (let k = 1; k + 1 < g.length; k++) for (const q of [g[0], g[k], g[k + 1]]) pos.push(q[0] / 1000, 0.0015, -q[1] / 1000);
      routeGroup.add(flatMesh(pos, 0xffffff, i === route.sel ? 0.45 : 0.3));
      const m = new THREE.LineDashedMaterial({ color: 0x343a40, dashSize: 0.01, gapSize: 0.006, transparent: true, opacity: i === route.sel ? 1 : 0.7 });
      const loop = new THREE.LineLoop(new THREE.BufferGeometry().setFromPoints(g.map(lift(0.0016))), m);
      loop.computeLineDistances();
      routeGroup.add(loop);
    });
    if (legs.length) {
      const w = [[plan.start.x, plan.start.y], ...legs.slice(0, route.points.length).map((l) => l.center)];
      for (let k = 0; k + 1 < w.length; k++) {
        const rb = ribbon([w[k], w[k + 1]], 14, WHEEL_COLOR, 0.55, 0.002);
        if (rb) routeGroup.add(rb);
      }
      for (const p of w.slice(1)) routeGroup.add(routeDisc(p[0], p[1], 5, WHEEL_COLOR, 0.0021));
    }
    const pts = route.points.map((p) => [p.x, p.y]);
    if (pts.length) {
      const rb = ribbon([s0, ...pts], 7, ROUTE_COLOR, 0.95, 0.0024);
      if (rb) routeGroup.add(rb);
    }
    const made = route.made && !route.made.stale ? route.made : null;
    if (made && made.ref_path && made.ref_path.length > 1) {
      const rb = ribbon(made.ref_path, 5, PREVIEW_COLOR, 0.95, 0.0028);
      if (rb) routeGroup.add(rb);
    }
    // The steering spot on the robot at its start: a green ring.
    const ring = new THREE.Mesh(new THREE.RingGeometry(0.007, 0.011, 24), new THREE.MeshBasicMaterial({ color: ROUTE_COLOR, depthTest: false }));
    ring.rotation.x = -Math.PI / 2;
    ring.position.copy(at3(s0[0], s0[1], 0.003));
    ring.renderOrder = 5;
    routeGroup.add(ring);
    // The turn handle of the chosen point's ghost, ahead of the ghost like the start robot's.
    route.handle = null;
    const sp = route.points[route.sel], sl = legs[route.sel];
    if (sp && sl && sl.ghost) {
      const h = sp.facing !== null && sp.facing !== undefined ? sp.facing : sl.heading;
      const a = (h * Math.PI) / 180;
      // Ahead of the ghost's wheels, past its outline.
      const [cx, cy] = sl.center;
      let r = 0;
      for (const q of sl.ghost) r = Math.max(r, Math.hypot(q[0] - cx, q[1] - cy));
      r += 40;
      route.handle = { i: route.sel, x: cx + Math.cos(a) * r, y: cy + Math.sin(a) * r, cx, cy };
      const face = [at3(cx, cy, 0.0026), at3(cx + Math.cos(a) * (r - 22), cy + Math.sin(a) * (r - 22), 0.0026)];
      routeGroup.add(new THREE.Line(new THREE.BufferGeometry().setFromPoints(face), faceMat));
      routeGroup.add(routeDisc(route.handle.x, route.handle.y, 22, 0x1d5fbf, 0.004, 0.85));
      const hr = new THREE.Mesh(new THREE.RingGeometry(0.012, 0.016, 32), new THREE.MeshBasicMaterial({ color: 0xffffff, depthTest: false }));
      hr.rotation.x = -Math.PI / 2;
      hr.position.copy(at3(route.handle.x, route.handle.y, 0.0042));
      hr.renderOrder = 6;
      routeGroup.add(hr);
    }
    route.points.forEach((p, i) => {
      const sel = i === route.sel;
      routeGroup.add(routeDisc(p.x, p.y, sel ? 13 : 10, sel ? 0x1b5e2a : ROUTE_COLOR, 0.003));
      routeGroup.add(routeDisc(p.x, p.y, 4, 0xffffff, 0.0032));
      let text = String(i + 1);
      const miss = made && made.misses ? made.misses[i] : null;
      if (miss !== null && miss !== undefined) text += `: ${Math.round(miss)} mm off`;
      routeLabel(p.x, p.y, text, sel);
    });
    placeRouteLabels();
  }

  // The panel under Move robot: the steering spot, the chosen point's settings and the buttons.
  function armPorts() {
    const drive = new Set((route.plan && route.plan.ports) || []);
    return Object.entries(devices)
      .filter(([p, d]) => !drive.has(p) && /motor/i.test(d.name) && !/wheel/i.test(d.label || ""))
      .map(([p, d]) => [p, d.label || d.name]);
  }
  function showRoutePanel() {
    const on = route.on;
    $("route-edit").hidden = !on;
    $("route-hint").hidden = !on;
    if (!on) {
      $("route-notes").hidden = true;
      return;
    }
    $("route-steer").value = route.steer;
    $("route-hint").textContent = route.picking
      ? "Click the spot on the robot or attachment that should follow the route."
      : route.points.length
        ? "Click the mat to add a point. Drag a point to move it, or the robot to change the Robot's start. Hold Shift for no 15° and 1 cm steps."
        : "Click the mat where the robot should go first. Drag the robot or its blue handle to change the Robot's start.";
    const p = route.points[route.sel];
    $("route-point-group").hidden = !p;
    $("route-arm-group").hidden = !p;
    if (p) {
      $("route-point-name").textContent = `Point ${route.sel + 1}`;
      $("route-back").checked = !!p.back;
      $("route-no-turn").disabled = p.facing === null || p.facing === undefined;
      const sel = $("route-arm-port");
      const ports = armPorts();
      sel.innerHTML = "";
      for (const [v, t] of [["", "No arm move"], ...ports.map(([q, label]) => [q, `${q}: ${label}`])]) {
        const o = document.createElement("option");
        o.value = v;
        o.textContent = t;
        sel.append(o);
      }
      sel.value = p.arm ? p.arm.port : "";
      const typing = document.activeElement;
      if (typing !== $("route-arm-deg")) $("route-arm-deg").value = p.arm ? p.arm.degrees : "";
      if (typing !== $("route-arm-speed")) $("route-arm-speed").value = p.arm ? p.arm.speed : 30;
      $("route-arm-deg").disabled = $("route-arm-speed").disabled = !p.arm;
    }
    $("route-make").disabled = !route.points.length || route.making;
    $("route-clear").disabled = !route.points.length;
    const notes = ((route.plan && route.plan.legs) || []).slice(0, route.points.length).map((l) => l.note).filter(Boolean);
    $("route-notes").textContent = notes.join(" ");
    $("route-notes").hidden = !notes.length;
  }
  $("route-steer").onchange = () => {
    route.steer = $("route-steer").value;
    route.picking = route.steer === "spot";
    if (route.picking) route.spot = null;
    routeChanged();
  };
  $("route-back").onchange = () => {
    const p = route.points[route.sel];
    if (p) p.back = $("route-back").checked;
    routeChanged();
  };
  for (const b of document.querySelectorAll("[data-route-turn]")) {
    b.onclick = () => {
      const p = route.points[route.sel];
      if (!p) return;
      const leg = route.plan && route.plan.legs && route.plan.legs[route.sel];
      const now = p.facing !== null && p.facing !== undefined ? p.facing : leg ? leg.heading : matPose(start).heading;
      p.facing = Math.round(now / 15) * 15 + Number(b.dataset.routeTurn);
      routeChanged();
    };
  }
  $("route-no-turn").onclick = () => {
    const p = route.points[route.sel];
    if (p) p.facing = null;
    routeChanged();
  };
  function readArm() {
    const p = route.points[route.sel];
    if (!p) return;
    const port = $("route-arm-port").value;
    if (!port) p.arm = null;
    else {
      const deg = Number($("route-arm-deg").value);
      const speed = Math.max(1, Math.min(100, Number($("route-arm-speed").value) || 30));
      p.arm = { port, degrees: Number.isFinite(deg) && $("route-arm-deg").value !== "" ? deg : 90, speed };
    }
    routeChanged();
  }
  $("route-arm-port").onchange = readArm;
  $("route-arm-deg").onchange = readArm;
  $("route-arm-speed").onchange = readArm;
  function deleteRoutePoint() {
    if (route.sel < 0 || route.sel >= route.points.length) return;
    route.points.splice(route.sel, 1);
    route.sel = Math.min(route.sel, route.points.length - 1);
    routeChanged();
  }
  $("route-delete").onclick = deleteRoutePoint;
  $("route-clear").onclick = () => {
    route.points = [];
    route.sel = -1;
    routeChanged();
  };
  $("route-make").onclick = () => {
    if (!route.points.length) return;
    flushSave();
    route.making = true;
    showRoutePanel();
    send({ type: "route_make", ...routeMsg() });
  };
  // The made program as the editor holds it, without block places, to tell an edit from a load.
  function blocksKey() {
    if (!ws || !prog || prog.kind !== "blocks") return null;
    return JSON.stringify(Blockly.serialization.workspaces.save(ws), (k, v) => (k === "x" || k === "y" ? undefined : v));
  }
  function checkRouteStale() {
    const m = route.made;
    if (!m || m.stale) return;
    if (!prog || prog.name !== m.name || (m.blocks && blocksKey() !== m.blocks)) {
      m.stale = true;
      drawRoute();
      showPathNote();
    }
  }
  function routeMade(msg) {
    route.making = false;
    route.made = msg;
    msg.blocks = prog && prog.name === msg.name ? blocksKey() : null;
    route.plan = { ...msg, type: "route_plan" };
    drawRoute();
    showRoutePanel();
    showPathNote();
    setFieldMsg(`Made the program ${msg.name.replace(/\.llsp3$/, "")}. Press Run to try it.`, true);
  }
  // The words under the field in Draw a route: what each line is, and how far off the end is.
  function routeNote(add) {
    add("route", "Your drawn route");
    if (route.plan && route.plan.legs && route.plan.legs.length) add("wheels", "Where the wheels go");
    const m = route.made;
    if (!m) return;
    if (m.stale) return add(null, "The program changed. Make it again to see where it drives.");
    add("preview", "Where the program drives");
    const misses = (m.misses || []).filter((x) => x !== null && x !== undefined);
    if (misses.length) add(null, `The program ends ${Math.round(misses[misses.length - 1])} mm from your last point.`);
  }

  // --- keys in Move robot -----------------------------------------------------------------------
  // The arrows move the robot along the mat as the top view shows it: up is away from the
  // bottom wall, left and right are along it, the same directions as the numbers in the bar
  // (cm from the bottom wall and from the line). Q and E turn it. Keys work only while the
  // field has focus, so they never reach the block or Python editor.
  canvas.tabIndex = 0;
  let nudgeOut = false, nudgeNext = null, refusedText = "";
  // One move is on its way to the server and at most one waits. A held arrow key repeats
  // faster than the server answers, and the presses past that are dropped, so the robot
  // stops when the key is let go.
  function nudge(n) {
    position = null;
    if (nudgeOut) {
      if (!nudgeNext) nudgeNext = n;
      return;
    }
    nudgeOut = true;
    send({ type: "start_nudge", ...n });
  }
  function nudgeReply(msg) {
    refusedText = msg.refused || "";
    nudgeOut = false;
    if (nudgeNext) {
      const n = nudgeNext;
      nudgeNext = null;
      if (!msg.refused) nudge(n);
    }
  }
  function openSaveForm() {
    if ($("place-save").hidden) return;
    if ($("place-save-form").hidden) $("place-save").onclick();
    else $("ps-name").focus();
  }
  $("program-view").addEventListener("keydown", (e) => {
    if (!active || !moving || (run && !run.done)) return;
    const t = e.target;
    if (t.closest && t.closest("input, select, textarea, [contenteditable], #place-save-form")) return;
    if (e.ctrlKey || e.altKey || e.metaKey) return;
    const k = e.key;
    if (route.on && (k === "Delete" || k === "Backspace") && route.sel >= 0) {
      e.preventDefault();
      e.stopPropagation();
      deleteRoutePoint();
      return;
    }
    if (k === "Escape") {
      e.preventDefault();
      e.stopPropagation();
      setMoving(false);
      return;
    }
    if (k === "Enter") {
      if (t.tagName === "BUTTON") return;
      e.preventDefault();
      openSaveForm();
      return;
    }
    const step = e.shiftKey ? 50 : 10; // mm
    const turn = e.shiftKey ? 15 : 1;
    const moves = {
      ArrowUp: { dx: 0, dy: step, turn: 0 },
      ArrowDown: { dx: 0, dy: -step, turn: 0 },
      ArrowLeft: { dx: -step, dy: 0, turn: 0 },
      ArrowRight: { dx: step, dy: 0, turn: 0 },
      q: { dx: 0, dy: 0, turn },
      e: { dx: 0, dy: 0, turn: -turn },
    };
    const n = moves[k.length === 1 ? k.toLowerCase() : k];
    if (!n) return;
    e.preventDefault();
    e.stopPropagation();
    nudge(n);
  });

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
      $("score-conditions").textContent = $("set-random").checked ? "Random changes on" : "No random changes";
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
  $("score-conditions").onclick = () => {
    showDetails(true);
    showHubTab("settings");
    $("set-random").focus();
  };
  $("run-back-match").onclick = () => S.showTab("match");

  // The Runs tab: the last runs the app kept and the saved runs, each by its plain name ("M03
  // push frame, 7:04 PM, score 20"), with Replay and a box to check two for a compare.
  const picked = new Set();
  function renderRuns() {
    const el = $("runs-list");
    el.innerHTML = "";
    const keys = new Set([...recentRuns, ...savedRuns].map((r) => r.key));
    for (const k of [...picked]) if (!keys.has(k)) picked.delete(k);
    const section = (title, rows, empty) => {
      const h = document.createElement("h2");
      h.className = "runs-head";
      h.textContent = title;
      el.appendChild(h);
      if (!rows.length) {
        const p = document.createElement("p");
        p.className = "muted";
        p.textContent = empty;
        el.appendChild(p);
      }
      for (const r of rows) {
        const row = document.createElement("div");
        row.className = "run-row";
        const label = document.createElement("label");
        label.className = "check";
        const box = document.createElement("input");
        box.type = "checkbox";
        box.checked = picked.has(r.key);
        box.onchange = () => {
          if (box.checked) {
            // Two at a time: checking a third unchecks the first one checked.
            if (picked.size >= 2) picked.delete([...picked][0]);
            picked.add(r.key);
          } else picked.delete(r.key);
          renderRuns();
        };
        label.append(box, document.createTextNode(" " + r.name + (run && run.key === r.key ? " (on screen)" : "")));
        const b = document.createElement("button");
        b.textContent = "Replay";
        b.title = `Replay ${r.name}`;
        b.onclick = () => send({ type: "run_replay", folder: r.key });
        row.append(label, b);
        el.appendChild(row);
      }
    };
    section("Last runs", recentRuns, "No runs yet.");
    section("Saved runs", savedRuns, "No saved runs yet.");
    $("runs-compare").disabled = picked.size !== 2;
  }
  $("runs-compare").onclick = () => {
    if (picked.size !== 2) return;
    const [a, b] = [...picked];
    send({ type: "run_compare", a, b, shown: run && run.key ? run.key : null });
  };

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
    clearCompare(false);
    showWentWrong([]);
    $("score-fold").hidden = true;
    $("score-panel").classList.remove("folded");
    $("score-compare-last").hidden = true;
    $("run-real").textContent = "";
    sendClock(true);
    $("run-back-match").hidden = true;
    endRunUi();
    showProgramRobot();
    if (fv) fv.setRun(null); // the mission models go back where they're drawn
    showBlocked();
    play.t = 0;
    lastShown = -1;
    clearGroup(realGroup);
    setState("Ready");
    showStart();
    showPlacement();
    updateTimeline();
    updateButtons();
    requestPreview();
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
    ranOnce = true;
    run = { id, frames: [], simT: 0, rate: 0, throttled: false, done: false, groups: null, instances: [], started: false };
    S.score.clear();
    showWhy(false);
    play.t = 0;
    play.playing = false;
    play.paused = false;
    play.waiting = true;
    play.hold = false;
    lastShown = -1;
    stepping = false;
    clearCompare(false);
    showWentWrong([]);
    $("output").innerHTML = "";
    if ($("score-events")) {
      $("score-events").innerHTML = "";
      $("score-events").dataset.key = "";
      $("score-events").dataset.open = "";
    }
    $("hub-write").textContent = "";
    plotSeries.clear();
    setState("Preparing the run");
    if (moving) setMoving(false);
    showPlacement();
    showBlocked();
    S.simState("busy");
    updateButtons();
  }

  async function runStarted(msg) {
    if (!run || run.id !== msg.run) beginRun(msg.run);
    run.started = true;
    run.replay = msg.replay || null;
    run.key = msg.key || null; // a replay of a run in the Runs list
    if (!msg.replay && replayBlocks) {
      // A new run uses the student's own program, so the editor shows it again.
      replayBlocks = false;
      $("pg-back").textContent = "Back to blocks";
      $("pg-show-python").setAttribute("aria-pressed", "false");
      layoutEditors();
    }
    run.instances = msg.instances;
    devices = msg.devices || devices;
    run.seconds = msg.settings.seconds;
    run.kind = msg.kind;
    floorY = msg.floor_y;
    // The robot as the run placed it, drawn in place of the start position's robot when its
    // parts differ (a run without physics has no attachments).
    if (progLoading) await progLoading;
    const same = msg.instances.every((i) => progObjects.has(i.id)) && msg.instances.length === progObjects.size;
    if (!same) await setRobot(msg.instances, msg.floor_y, null);
    run.groupOf = new Map(msg.instances.map((i) => [i.id, i.group]));
    run.base = new Map(msg.instances.map((i) => [i.id, new THREE.Matrix4().fromArray(i.m)]));
    bases = new Map([...run.base].map(([id, m]) => [id, m.clone()]));
    $("score-conditions").textContent = msg.conditions;
    $("tl-range").max = String(msg.settings.seconds + 0.3);
    if (msg.problems) addOutput(0, `The robot has ${msg.problems} problems. Results may be wrong. Open Build to see them.`, "app");
    if (msg.replay) addOutput(0, `Replaying the saved run ${msg.replay}`, "app");
    run.match = msg.replay_match || null;
    $("run-back-match").hidden = !run.match;
    if (msg.replay) showReplaySource(msg.source);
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
    // Every event of the run, repeats grouped ("Hit M01 Drone Survey 14 times, 1.3 to 6.4 s").
    if (msg.events) {
      run.grouped = msg.events;
      groupedOutput(msg.events);
    }
    showScore(msg.score);
    if (run.match && !(msg.score && msg.score.list)) showLaunchScore(run.match);
    showWentWrong(msg.went_wrong || []);
    lastDoneRun = run;
    foldScore(true);
    showCompareLast();
    S.simState("ready");
    showState();
    updateButtons();
    updateTimeline();
    showPlacement();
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
    for (const [id, o] of progObjects) {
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
    showGhost();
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
  // the time on screen: the first two and a button for the rest, so the box stays small.
  function showEvents() {
    let ul = $("score-events");
    if (!ul) {
      ul = document.createElement("ul");
      ul.id = "score-events";
      ul.className = "score-missions score-events";
      $("score-panel").insertBefore(ul, $("score-conditions"));
    }
    // After the run, the grouped list in the order the events first happened.
    const src = run?.grouped || run?.events || [];
    const lines = src.filter(([t]) => t <= play.t + 1e-9).map(([, text]) => text);
    if (!run?.grouped) return S.eventList(ul, lines, 2);
    eventsInOrder(ul, lines, 2);
  }
  // S.eventList without its sort by the line's last time, which would put "Hit M01 Drone
  // Survey 14 times, 1.3 to 6.4 s" at 6.4 s.
  function eventsInOrder(ul, lines, first) {
    const open = ul.dataset.open === "1";
    const k = `g:${lines.length}:${open}`;
    if (ul.dataset.key === k) return;
    ul.dataset.key = k;
    ul.innerHTML = "";
    const shown = open || lines.length <= first + 1 ? lines : lines.slice(0, first);
    for (const text of shown) {
      const li = document.createElement("li");
      li.textContent = text;
      ul.appendChild(li);
    }
    if (lines.length > first + 1) {
      const li = document.createElement("li");
      const b = document.createElement("button");
      b.type = "button";
      b.className = "event-more";
      b.textContent = open ? "Show fewer" : `${lines.length - shown.length} more`;
      b.setAttribute("aria-expanded", String(open));
      b.onclick = () => {
        ul.dataset.open = open ? "" : "1";
        eventsInOrder(ul, lines, first);
      };
      li.appendChild(b);
      ul.appendChild(li);
    }
  }

  // --- What went wrong -------------------------------------------------------------------
  // After a run that missed its missions or ended badly, the server names one or two causes
  // ("The robot got stuck on M03 Flip the Rock at 1.5 s, during the block 'move forward for
  // 42 cm'."). Clicking one jumps the timeline to that moment and shows the running block.

  function showWentWrong(causes) {
    const box = $("score-wrong");
    box.innerHTML = "";
    if (run) run.wentWrong = causes;
    box.hidden = !causes.length;
    if (!causes.length) return;
    const head = document.createElement("div");
    head.className = "wrong-head";
    head.textContent = "What went wrong";
    box.appendChild(head);
    for (const c of causes) {
      const b = document.createElement("button");
      b.type = "button";
      b.className = "wrong-line";
      b.textContent = c.text;
      b.title = `Go to ${c.t.toFixed(1)} s in the run`;
      b.onclick = () => jumpTo(c.t);
      box.appendChild(b);
    }
  }
  function jumpTo(t) {
    if (!run || !run.frames.length) return;
    const last = run.frames.at(-1).t;
    play.t = Math.min(last, Math.max(0, t));
    play.hold = true;
    showFrame(true);
    updateTimeline();
    showState();
    sendClock(true);
    // The block running at that moment, in the editor.
    const fr = currentFrame();
    if (fr && fr.blocks && fr.blocks.length && ws && !replayBlocks) {
      ws.highlightBlock(null);
      for (const id of fr.blocks) ws.highlightBlock(id, true);
      ws.centerOnBlock(fr.blocks[fr.blocks.length - 1]);
      // The "Running" label goes next to the block where centering put it.
      setTimeout(() => run && fr && showRunning(fr), 80);
    } else if (fr && fr.blocks && fr.blocks.length && wsView && replayBlocks) {
      wsView.centerOnBlock(fr.blocks[fr.blocks.length - 1]);
    } else if (fr && fr.line && cm && prog?.kind === "python") {
      if (runLineMark !== null) cm.removeLineClass(runLineMark, "background", "cm-runline");
      runLineMark = fr.line - 1;
      cm.addLineClass(runLineMark, "background", "cm-runline");
      cm.scrollIntoView({ line: runLineMark, ch: 0 }, 80);
    }
  }

  // On a short field (under 500 px, such as 1093x520) the score box after a run folds to one
  // line, "Score 20. What went wrong: stuck on M03 at 1.5 s", so it doesn't cover the paths.
  // Clicking the line opens the box and closes it again.
  function foldScore(auto) {
    const panel = $("score-panel");
    const btn = $("score-fold");
    const causes = (run && run.wentWrong) || [];
    const total = $("score-total").hidden ? "" : $("score-total").textContent;
    const parts = [];
    if (total) parts.push(`${total}.`);
    if (causes.length) parts.push(`What went wrong: ${causes[0].short}`);
    const text = parts.join(" ");
    const short = $("program-view").clientHeight < 500;
    btn.hidden = !(run && run.done && text && short);
    btn.textContent = text;
    if (btn.hidden) {
      panel.classList.remove("folded");
      return;
    }
    if (auto) panel.classList.add("folded");
    btn.setAttribute("aria-expanded", String(!panel.classList.contains("folded")));
  }
  $("score-fold").onclick = () => {
    $("score-panel").classList.toggle("folded");
    foldScore(false);
  };

  // --- Compare two runs ------------------------------------------------------------------
  // The older run's robot shows faded on the field and its path in purple, beside the run on
  // screen in blue. Both play on the same timeline. "What changed" lists the program, start,
  // attachment, random changes and score differences from the older run to the newer one.

  const GHOST_COLOR = 0x7b5cd6;
  let ghostObjects = new Map();
  async function showCompare(msg) {
    clearCompare(false);
    const o = msg.older;
    const c = (compare = { key: o.key, name: o.name, newer: msg.newer, frames: o.frames, changes: msg.changes });
    c.groupOf = new Map(o.instances.map((i) => [i.id, i.group]));
    c.base = new Map(o.instances.map((i) => [i.id, new THREE.Matrix4().fromArray(i.m)]));
    const keys = [...new Set(o.instances.map((i) => i.mesh))];
    const loaded = new Map();
    await Promise.all(keys.map(async (k) => loaded.set(k, await view.template(k))));
    if (compare !== c) return;
    ghostModel.clear();
    ghostObjects = new Map();
    for (const inst of o.instances) {
      const obj = loaded.get(inst.mesh).clone();
      obj.traverse((m) => {
        if (!m.isMesh) return;
        m.material = m.material.clone();
        m.material.transparent = true;
        m.material.opacity = 0.3;
        m.material.depthWrite = false;
      });
      obj.matrixAutoUpdate = false;
      obj.matrix.fromArray(inst.m);
      ghostModel.add(obj);
      ghostObjects.set(inst.id, obj);
    }
    drawGhostPath();
    // The legend: which path and robot is which run.
    const head = $("compare-head");
    head.innerHTML = "";
    for (const [cls, text] of [["real", msg.newer.name], ["ghost", `${o.name}, faded robot`]]) {
      const row = document.createElement("div");
      const sw = document.createElement("span");
      sw.className = `swatch ${cls}`;
      row.append(sw, text);
      head.appendChild(row);
    }
    const ul = $("compare-changes");
    ul.innerHTML = "";
    for (const line of msg.changes) {
      const li = document.createElement("li");
      li.textContent = line;
      ul.appendChild(li);
    }
    $("score-compare").hidden = false;
    $("score-compare-last").hidden = true;
    $("score-panel").classList.remove("folded");
    $("score-panel").classList.add("comparing");
    showGhost();
    showPathNote();
    sendClock(true);
  }
  function clearCompare(tell) {
    const had = !!compare;
    compare = null;
    ghostModel.clear();
    ghostObjects = new Map();
    clearGroup(ghostGroup);
    $("score-compare").hidden = true;
    $("score-panel").classList.remove("comparing");
    if (had) showPathNote();
    if (had && tell) send({ type: "compare_stop" });
  }
  function drawGhostPath() {
    clearGroup(ghostGroup);
    ghostGroup.visible = showDrive;
    if (!compare || !ref) return;
    const m = new THREE.Matrix4(), p0 = new THREE.Vector3();
    const pts = [];
    for (const f of compare.frames) {
      m.fromArray(f.g[0]);
      p0.set(ref.point[0] / 1000, 0, -ref.point[1] / 1000).applyMatrix4(m);
      pts.push([p0.x * 1000, -p0.z * 1000]);
    }
    const r = ribbon(pts, 5, GHOST_COLOR, 0.9, 0.0023);
    if (r) ghostGroup.add(r, arrows(pts, GHOST_COLOR, 0.0025));
  }
  function showGhost() {
    if (!compare || !compare.frames.length || !ghostObjects.size) return;
    const f = compare.frames;
    let k = 0;
    while (k + 1 < f.length && f[k + 1].t <= play.t + 1e-9) k++;
    const g = f[k].g.map((a) => tmp.clone().fromArray(a));
    for (const [id, o] of ghostObjects) {
      const gi = compare.groupOf.get(id);
      const b = compare.base.get(id);
      if (gi === undefined || !b || !g[gi]) continue;
      o.matrix.multiplyMatrices(g[gi], b);
    }
  }
  $("compare-play").onclick = () => {
    if (!run || !run.done) return;
    play.t = 0;
    play.hold = false;
    play.paused = false;
    play.wall = performance.now();
    lastShown = -1;
    sendClock(true);
  };
  $("compare-stop").onclick = () => {
    clearCompare(true);
    showCompareLast();
  };
  // "Compare with last run": the run on screen against the run kept before it.
  function lastPair() {
    if (!run || !run.done || !run.key || compare) return null;
    const i = recentRuns.findIndex((r) => r.key === run.key);
    if (i < 0 || i + 1 >= recentRuns.length) return null;
    return [run.key, recentRuns[i + 1].key];
  }
  function showCompareLast() {
    $("score-compare-last").hidden = !lastPair();
  }
  $("score-compare-last").onclick = () => {
    const p = lastPair();
    if (p) send({ type: "run_compare", a: p[0], b: p[1], shown: run.key });
  };

  // --- the field in its own window -------------------------------------------------------
  // "Field in its own window" opens /field-window, which joins this project's session as a
  // viewer (it never takes the project). The server sends it the robot, the start, the paths
  // and the run; this window sends its playback clock, so both show the same moment. While a
  // field window is open, the field here shrinks to a small view or hides, so the blocks get
  // the room; closing the field window brings it back.

  function openFieldWindow() {
    $("view-list").hidden = true;
    const w = window.open(`/field-window?p=${encodeURIComponent(token)}`, `robotbench-field-${token}`, "popup,width=1280,height=720");
    if (!w) setFieldMsg("The browser blocked the new window. Allow pop-ups for this page, then try again.");
    else w.focus();
  }
  windowBtn.onclick = openFieldWindow;
  $("pg-field-window").onclick = openFieldWindow;
  function showAway() {
    const away = viewWindows > 0 && awayMode !== "normal";
    area.classList.toggle("field-away", away);
    area.classList.toggle("field-hidden", viewWindows > 0 && awayMode === "hidden");
    $("pg-away").hidden = !(viewWindows > 0);
    $("pg-away-text").textContent = awayMode === "hidden" ? "The field is in its own window." : "The field is also in its own window.";
    // One button: it hides the field here, or shows it again as the small view.
    $("pg-away-toggle").textContent = awayMode === "hidden" ? "Show the field here" : "Hide the field here";
    const mode = `${viewWindows > 0}:${awayMode}`;
    if (mode === showAway.mode) return;
    showAway.mode = mode;
    layoutEditors();
    view.resize();
    // The field view changed size: show the whole field in it again.
    if (active && !moving) setTimeout(frameField, 60);
  }
  $("pg-away-toggle").onclick = () => {
    awayMode = awayMode === "hidden" ? "small" : "hidden";
    showAway();
  };
  // The playback clock for field windows: the run on screen, the time and whether it plays.
  let clockSentAt = 0;
  function sendClock(force) {
    if (!viewWindows) return;
    const now = performance.now();
    if (!force && now - clockSentAt < 250) return;
    clockSentAt = now;
    const last = run && run.frames.length ? run.frames.at(-1).t : 0;
    const moving = !!(run && run.started && !play.paused && !play.hold && !scrubbing && play.speed > 0 &&
      (run.done ? play.t < last - 1e-6 : !play.waiting));
    send({ type: "view_clock", run: run ? run.id : null, t: play.t, playing: moving, speed: play.speed || 1 });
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
        label.hidden = r.bottom < host.top || r.top > host.bottom || r.right + 60 > host.right;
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
    placeLabels();
    placeRouteLabels();
    // Another tab may show the Build tab's model as it closes; the Program tab draws its own.
    if (active && view.model && view.model.visible) view.model.visible = false;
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
    } else if (run.done && !play.paused && !play.hold && play.t < last && !scrubbing) {
      play.t = play.speed === 0 ? last : Math.min(last, play.t + dt * play.speed);
    }
    if (!run.done && now - play.sentAt > 200) {
      play.sentAt = now;
      send({ type: "run_played", run: run.id, t: play.t });
    }
    sendClock(false);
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
      if (playing && play.hold) setState(`Paused ${t} s`);
      else if (playing) setState(`Playing ${t} s`);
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
    $("tl-sim-text").textContent = `Ready up to ${sim.toFixed(1)} s`;
    $("tl-legend").hidden = !run || sim - play.t < 0.05;
    $("tl-range").disabled = !run || !(run.done || play.paused);
  }
  $("tl-range").addEventListener("input", () => {
    if (!run) return;
    scrubbing = true;
    const last = run.frames.at(-1)?.t || 0;
    play.t = Math.min(last, +$("tl-range").value);
    showFrame();
    sendClock(false);
  });
  $("tl-range").addEventListener("change", () => {
    scrubbing = false;
    sendClock(true);
  });

  // Where the robot drove: the point between its wheels in each frame, in blue.
  function updatePath() {
    clearGroup(realGroup);
    realGroup.visible = showDrive;
    if (!showDrive || !run || !run.frames.length || !ref) return;
    const m = new THREE.Matrix4();
    const p0 = new THREE.Vector3();
    const pts = [];
    for (const f of run.frames) {
      m.fromArray(f.g[0]);
      p0.set(ref.point[0] / 1000, 0, -ref.point[1] / 1000).applyMatrix4(m);
      const q = [p0.x * 1000, -p0.z * 1000];
      const last = pts[pts.length - 1];
      if (!last || Math.hypot(q[0] - last[0], q[1] - last[1]) > 2) pts.push(q);
    }
    const r = ribbon(pts, 5, REAL_COLOR, 0.95, 0.0024);
    if (r) realGroup.add(r);
    if (pts.length > 1) realGroup.add(arrows(pts, REAL_COLOR, 0.0026));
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
    if (d.kind === "distance") return d.distance < 0 ? "nothing seen" : `${(d.distance / 10).toFixed(1)} cm`;
    if (d.kind === "force") return `${(d.force / 10).toFixed(1)} N`;
    return "";
  }
  function portMore(d) {
    if (!d) return "";
    if (d.kind === "motor") return `Angle ${Math.round(d.angle)}°, speed ${d.speed}° each second, position ${d.abs}°`;
    if (d.kind === "color") return `Color ${COLOR_NAMES[d.color] ?? d.color}, reflected light ${d.reflection}%`;
    if (d.kind === "distance") return d.distance < 0 ? "No distance, nothing in range" : `Distance ${(d.distance / 10).toFixed(1)} cm`;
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
      const said = dev ? dev.label || dev.name : "";
      cell.querySelector(".pname").textContent = dev ? said[0].toUpperCase() + said.slice(1) : "Nothing on this port";
      cell.title = dev ? `${dev.name} on port ${p}` : "Nothing on this port";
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

  // Event lines from the field ("Hit M01 Drone Survey at 1.3 s") show their first time in the
  // time column. At the end of a run they're replaced by the grouped list, in time order
  // with the program's own lines: "Hit M01 Drone Survey 14 times, 1.3 to 6.4 s".
  function addOutput(t, text, kind, line, at) {
    const el = $("output");
    const row = document.createElement("div");
    row.className = "out " + (kind || "print");
    const when = kind === "app" || kind === "event" ? /^(.*) (?:at|from) ([\d.]+) s$/.exec(String(text)) : null;
    if (when) {
      text = when[1];
      t = +when[2];
    }
    row.dataset.t = String(t);
    const time = document.createElement("span");
    time.className = "out-t";
    time.textContent = `${Number(t).toFixed(when || kind === "event" ? 1 : 2)} s`;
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
    if (at) el.insertBefore(row, at);
    else el.appendChild(row);
    el.scrollTop = el.scrollHeight;
    void line;
  }
  function groupedOutput(lines) {
    const el = $("output");
    for (const r of [...el.querySelectorAll(".out.event")]) r.remove();
    for (const [t, text] of lines) {
      const at = [...el.children].find((r) => +r.dataset.t > t + 1e-9) || null;
      addOutput(t, text, "event", null, at);
    }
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
      $("first-steps").hidden = true;
      $("score-total").hidden = false;
      $("score-total").textContent = `Score ${total}`;
      const ul = $("score-missions");
      ul.innerHTML = "";
      $("score-why").hidden = true;
      for (const m of missions || []) {
        if (!m.points) continue;
        const li = document.createElement("li");
        li.textContent = `${m.name} ${m.points}`;
        ul.appendChild(li);
      }
    },
    clear() {
      $("score-none").hidden = false;
      $("score-none").textContent = fv && fv.info ? "No score yet" : "This project has no FLL field, so there's no score.";
      $("first-steps").hidden = !(fv && fv.info) || ranOnce;
      $("score-total").hidden = true;
      $("score-missions").innerHTML = "";
      $("score-why").hidden = true;
    },
  };

  function showWhy(open) {
    $("score-panel").classList.toggle("why-open", open);
    $("score-why").textContent = open ? "Hide why" : "Show why";
    $("score-why").setAttribute("aria-expanded", String(open));
  }
  $("score-why").onclick = () => showWhy(!$("score-panel").classList.contains("why-open"));

  // The score from robotbench.environment.scoring, sent with run_done when the project has an
  // environment. Missions are listed with their id, such as "M04 Lucky leaves 20".
  function showScore(score) {
    if (!score || score.error || !score.list) {
      S.score.clear();
      if (score && score.error) $("score-none").textContent = score.error;
      return;
    }
    S.score.set(score.total, score.list.map((m) => ({ name: `${m.id} ${m.name}`, points: m.points })));
    showMissionChecks(score.list);
  }

  // The missions this start position is for (its name starts with them, such as "M01 push
  // bar"), each with what it needs and whether the run did it, so a 0 says why. These lines
  // stay closed behind "Show why", so the box doesn't cover the mat.
  function showMissionChecks(list) {
    const ul = $("score-missions");
    const ids = new Set((position || startProgram || "").toUpperCase().match(/M\d\d/g) || []);
    const mine = list.filter((m) => ids.has(m.id));
    for (const m of mine) {
      if (m.points) continue;
      const li = document.createElement("li");
      li.className = "score-zero";
      li.textContent = `${m.id} ${m.name} 0`;
      ul.prepend(li);
    }
    for (const m of mine) {
      const head = [...ul.children].find((li) => li.textContent.startsWith(`${m.id} `));
      const sub = document.createElement("ul");
      sub.className = "score-checks";
      const conds = (m.conditions || []).filter((c) => c.scored !== false);
      if (m.not_scored) conds.length = 0;
      for (const c of conds) {
        const li = document.createElement("li");
        li.className = c.passed ? "ok" : "no";
        li.textContent = `${c.passed ? "Done" : "Not done"}: ${c.text}`;
        sub.appendChild(li);
      }
      if (m.zeroed) {
        const li = document.createElement("li");
        li.className = "no";
        // The rule's words without the model and body names in brackets.
        li.textContent = m.zeroed.replace(/\s*\([^)]*\)/g, "").replace(/your equipment/g, "the robot or an attachment");
        sub.appendChild(li);
      }
      if (m.not_scored) {
        const li = document.createElement("li");
        li.textContent = m.not_scored;
        sub.appendChild(li);
      }
      if (head && sub.children.length) head.appendChild(sub);
    }
    $("score-why").hidden = !ul.querySelector(".score-checks");
    showWhy($("score-panel").classList.contains("why-open"));
  }

  // A launch of a saved match: the missions it scored, from the match result.
  function showLaunchScore(m) {
    const pts = m.missions.reduce((a, x) => a + x.points, 0);
    S.score.set(pts, m.missions.map((x) => ({ name: `${x.id} ${x.name}`, points: x.points })));
    $("score-total").textContent = `Launch ${m.launch} scored ${pts}`;
    if (!m.missions.length) $("score-missions").innerHTML = "<li>No missions scored in this launch.</li>";
  }
  // The program as it ran in a replay, shown read-only so the student's own program is safe.
  async function showReplayBlocks(workspace) {
    await makeBlockly();
    replayBlocks = true;
    $("pg-blockly-view").hidden = false;
    if (!wsView) {
      wsView = Blockly.inject("pg-blockly-view", {
        readOnly: true, zoom: { controls: true, startScale: innerWidth < 1200 ? 0.7 : 0.8 },
        move: { scrollbars: true, drag: true, wheel: true },
        media: "https://unpkg.com/blockly@10.4.3/media/",
      });
    }
    wsView.clear();
    Blockly.serialization.workspaces.load(workspace, wsView);
    layoutEditors();
  }

  function showReplaySource(src) {
    if (!src) {
      setFieldMsg("This saved run doesn't have its program, so the program shown is the one you have now.");
      return;
    }
    $("pg-back").textContent = "My program";
    $("pg-back").title = "Back to my program";
    if (src.kind !== "python") {
      // A block program shows as blocks that can't be changed, as it was when it ran.
      showReplayBlocks(src.workspace || {});
      return;
    }
    makePython();
    $("pg-show-python").setAttribute("aria-pressed", "true");
    cmView.setValue(src.text || "");
    $("pg-empty").hidden = true;
    $("pg-blockly").hidden = true;
    $("pg-python").hidden = true;
    $("pg-python-view").hidden = false;
    $("pg-back").hidden = false;
    $("pg-back").textContent = "My program";
    $("pg-back").title = "Back to my program";
    cmView.refresh();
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
  let wasShort = false;
  new ResizeObserver(() => {
    if (!active) return;
    // The field became short (a smaller window or zoom): fold the score box again.
    const short = $("program-view").clientHeight < 500;
    if (run && run.done && short !== wasShort) foldScore(short);
    wasShort = short;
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
