// Match tab: the match planner, a whole match playing on the field, and the match result.
// Message format: docs/build/match.md. The server side is src/robotbench/studio/match_tab.py.

const S = window.studio;
const $ = (id) => document.getElementById(id);

if (S) setup();

function setup() {
  const { THREE, view } = S;
  const send = (m) => S.send(m);
  const fv = S.fieldView;
  const storeKey = `studio:match:${S.token}`;

  let active = false;
  let screen = "plan"; // plan, running, result
  let plans = [];
  let results = [];
  let file = null;
  let plan = null;
  let info = null;
  let sel = 0; // selected launch, 0-based
  let undo = null; // {row, index}
  let saveTimer = null;
  let m = null; // the match on screen
  let shown = null; // {folder, result} on the result screen
  let savedCam = null;
  let showNumbers = false;
  let loaded = false; // the first plan list has come
  let expectNew = false; // a new plan was asked for, so the next match_plan opens it

  // --- small helpers -------------------------------------------------------------------------

  const el = (tag, attrs = {}, ...kids) => {
    const e = document.createElement(tag);
    for (const [k, v] of Object.entries(attrs)) {
      if (v === undefined || v === null || v === false) continue;
      if (k === "class") e.className = v;
      else if (k === "text") e.textContent = v;
      else if (k.startsWith("on")) e[k] = v;
      else e.setAttribute(k, v === true ? "" : v);
    }
    for (const c of kids) if (c !== null && c !== undefined) e.append(c);
    return e;
  };
  const secs = (s) => `${Math.round(s)} s`;
  const homeName = (h) => (h === "stop" ? "Stops in place" : (info?.homes || []).find((x) => x.id === h)?.name || h);
  const storeGet = () => {
    try {
      return localStorage.getItem(storeKey);
    } catch {
      return null;
    }
  };
  const storeSet = (v) => {
    try {
      localStorage.setItem(storeKey, v);
    } catch {
      /* the plan just isn't remembered */
    }
  };
  function status(text) {
    const s = $("status-msg");
    if (!s) return;
    s.textContent = text || "";
    clearTimeout(status.timer);
    if (text) status.timer = setTimeout(() => (s.textContent = ""), 8000);
  }

  function showScreen(name) {
    screen = name;
    $("mt-plan").hidden = name !== "plan";
    $("mt-running").hidden = name !== "running";
    $("mt-result").hidden = name !== "result";
    $("rc-panel").hidden = true;
    if (name === "running") {
      view.resize();
      if (fv && fv.state === "ready") fv.frame();
    }
    showField();
  }

  // --- the 3D view during a match ------------------------------------------------------------
  // The robot of each launch is drawn in a group of its own, so the Program and Build tabs'
  // models stay as they are.

  const robotGroup = new THREE.Group();
  robotGroup.visible = false;
  robotGroup.matrixAutoUpdate = false;
  view.scene.add(robotGroup);
  const tmp = new THREE.Matrix4();

  function showField() {
    const on = active && screen === "running";
    robotGroup.visible = on;
    if (view.model) view.model.visible = !on;
    if (on) {
      view.grid.visible = false;
      if (fv) fv.show(true);
    }
  }

  function onTab(name) {
    const was = active;
    active = name === "match";
    if (active && !was) {
      if (savedCam) {
        view.camera.position.copy(savedCam.p);
        view.controls.target.copy(savedCam.t);
        view.camera.updateProjectionMatrix();
      }
      send({ type: "match_list" });
      showField();
    } else if (!active && was) {
      savedCam = { p: view.camera.position.clone(), t: view.controls.target.clone() };
      robotGroup.visible = false;
      if (view.model) view.model.visible = true;
      if (fv) fv.setRun(null);
      // The Program tab sets the grid and the field for itself when it opens.
      if (name !== "program") {
        view.grid.visible = true;
        if (fv) fv.show(false);
      }
    }
  }
  S.onTab.push(onTab);

  // On a short screen the setup panel starts with its two lists folded, so every setting
  // shows without scrolling.
  if (window.innerHeight < 600) for (const id of ["mt-eq-box", "mt-docks-box"]) $(id).open = false;

  // --- plans ---------------------------------------------------------------------------------

  function renderPicker() {
    const pick = $("mt-plan-pick");
    pick.innerHTML = "";
    if (!plans.length) pick.append(el("option", { value: "", text: "No match plans" }));
    for (const p of plans) pick.append(el("option", { value: p.file, text: p.name }));
    pick.value = file || "";
    pick.disabled = !plans.length;
    const rl = $("mt-results-list");
    rl.innerHTML = "";
    if (!results.length) rl.append(el("p", { class: "menu-note muted", text: "No saved results yet." }));
    for (const r of results) {
      rl.append(
        el("button", {
          role: "menuitem",
          text: `${r.heading}, total ${r.total}`,
          onclick: () => {
            rl.hidden = true;
            send({ type: "match_result", folder: r.folder });
          },
        })
      );
    }
    $("mt-rename").disabled = $("mt-delete-plan").disabled = !file;
  }

  $("mt-plan-pick").onchange = () => openPlan($("mt-plan-pick").value);
  S.menuButton($("mt-more"), $("mt-more-list"));
  S.menuButton($("mt-results-btn"), $("mt-results-list"));
  $("mt-new").onclick = () => {
    $("mt-more-list").hidden = true;
    const name = window.prompt("Name of the new plan", "New match");
    if (name === null) return;
    flushSave();
    expectNew = true;
    send({ type: "match_new", name: name.trim() || "New match" });
  };
  $("mt-rename").onclick = () => {
    $("mt-more-list").hidden = true;
    if (!plan) return;
    const name = window.prompt("New name for the plan", plan.name);
    if (name === null || !name.trim()) return;
    plan.name = name.trim();
    saveNow();
  };
  $("mt-delete-plan").onclick = () => {
    $("mt-more-list").hidden = true;
    if (!file || !window.confirm(`Delete the plan "${plan?.name || file}"? It goes to the project's .trash folder.`)) return;
    send({ type: "match_delete", file });
    file = plan = info = null;
    storeSet("");
    render();
  };

  function openPlan(f) {
    if (!f) return;
    flushSave();
    file = f;
    storeSet(f);
    sel = 0;
    undo = null;
    send({ type: "match_open", file: f });
  }

  function scheduleSave() {
    clearTimeout(saveTimer);
    saveTimer = setTimeout(saveNow, 300);
  }
  function saveNow() {
    clearTimeout(saveTimer);
    saveTimer = null;
    if (file && plan) send({ type: "match_save", file, plan });
  }
  function flushSave() {
    if (saveTimer) saveNow();
  }

  // Each change is drawn at once from the plan in the page, and drawn again with the
  // problems and the timeline when the server answers.
  function changed() {
    render();
    scheduleSave();
  }

  function render() {
    renderPicker();
    renderTable();
    renderTimeline($("mt-timeline"), planBlocks(), info?.length || 150, false);
    renderProblems();
    renderSetup();
    renderRunButton();
  }

  // --- the launches table --------------------------------------------------------------------

  const AREA_GROUPS = { "launch-left": "Left launch area", "launch-right": "Right launch area" };
  const STARTS = [
    ["right-away", "Right away"],
    ["center", "Center button"],
    ["buttons", "Button presses"],
    ["force", "Force sensor press"],
  ];

  function position(name) {
    return (info?.positions || []).find((p) => p.name === name) || null;
  }

  function backOf(row, i) {
    if (row.comes_back_to) return row.comes_back_to;
    if (i === plan.launches.length - 1) return "stop";
    return position(row.position)?.home || "stop";
  }

  // Which cells a problem points at, from the rules engine's wording.
  function problemCells() {
    const out = new Map(); // launch -> Set of cell names
    for (const p of info?.problems || []) {
      if (!p.launch) continue;
      const set = out.get(p.launch) || new Set();
      if (/stops in place, which only|comes back to .* which isn't/.test(p.text)) set.add("back");
      else set.add("pos");
      out.set(p.launch, set);
    }
    return out;
  }

  function renderTable() {
    const body = $("mt-rows");
    const focus = document.activeElement?.id;
    body.innerHTML = "";
    const rows = plan?.launches || [];
    $("mt-empty").hidden = rows.length > 0;
    $("mt-empty").textContent = !loaded || (file && !plan)
      ? "Loading the match plan"
      : !plan
      ? plans.length
        ? "Pick a plan."
        : "This project has no match plans yet. Use More, then New plan."
      : "No launches yet. Click Add launch.";
    const bad = problemCells();
    rows.forEach((row, i) => {
      const n = i + 1;
      const cells = bad.get(n) || new Set();
      const tr = el("tr", { "aria-selected": String(i === sel), onclick: () => select(i) });
      // #
      tr.append(el("td", {}, el("div", { class: "mt-n" + (cells.size ? " bad" : ""), text: String(n) })));
      if (cells.size) tr.lastChild.firstChild.prepend(el("span", { class: "icon-x", "aria-label": "Problem" }));
      // Start position
      const pick = el("select", { id: `mt-pos-${i}`, "aria-label": `Launch ${n} start position` });
      if (!position(row.position)) pick.append(el("option", { value: row.position, text: row.position || "Pick a start position" }));
      const groups = new Map();
      for (const p of info?.positions || []) {
        const g = AREA_GROUPS[p.area] || "Other";
        if (!groups.has(g)) groups.set(g, el("optgroup", { label: g }));
        groups.get(g).append(el("option", { value: p.name, text: p.name }));
      }
      for (const g of groups.values()) pick.append(g);
      pick.value = row.position;
      pick.onchange = () => {
        row.position = pick.value;
        row.seconds = null;
        row.measured = false;
        row.ends_away = row.starts_outside = false;
        changed();
      };
      const pos = position(row.position);
      const sub = pos ? [pos.program_name || "No program", ...pos.attachments.map((a) => a.name)].join(", ") : "";
      const posCell = el("td", { class: cells.has("pos") ? "bad-cell" : "" }, pick, sub ? el("div", { class: "mt-sub", text: sub, title: [sub, pos.place].filter(Boolean).join(". ") }) : null);
      // The Program tab's warning when this start sticks out of the launch area.
      if (pos && pos.warning) posCell.append(el("div", { class: "mt-sub mt-warn", text: pos.warning, title: pos.warning }));
      // What the last match showed about this launch.
      if (row.starts_outside) posCell.append(el("div", { class: "mt-warn" }, el("span", { class: "icon-x", "aria-hidden": "true" }), "This start is outside the launch area."));
      if (row.ends_away && backOf(row, i) !== "stop")
        posCell.append(el("div", { class: "mt-warn" }, el("span", { class: "icon-x", "aria-hidden": "true" }), "This program doesn't drive back home."));
      tr.append(posCell);
      // Comes back to
      const back = el("select", { id: `mt-back-${i}`, "aria-label": `Launch ${n} comes back to` });
      for (const h of info?.homes || []) back.append(el("option", { value: h.id, text: h.name }));
      back.append(el("option", { value: "stop", text: "Stops in place" }));
      back.value = backOf(row, i);
      back.onchange = () => {
        row.comes_back_to = back.value;
        changed();
      };
      tr.append(el("td", { class: cells.has("back") ? "bad-cell" : "" }, back));
      // Program starts
      const starts = el("select", { id: `mt-starts-${i}`, "aria-label": `Launch ${n} program starts` });
      for (const [v, t] of STARTS) starts.append(el("option", { value: v, text: t }));
      starts.value = row.starts || "right-away";
      starts.onchange = () => {
        row.starts = starts.value;
        if (row.starts === "buttons" && !(row.buttons || []).length) row.buttons = ["center"];
        changed();
      };
      const td = el("td", {}, starts);
      if (row.starts === "buttons") {
        const seq = el("input", {
          id: `mt-buttons-${i}`,
          "aria-label": `Launch ${n} button presses`,
          value: (row.buttons || []).join(", "),
          title: "Left, center or right, in order",
        });
        seq.onchange = () => {
          row.buttons = seq.value.toLowerCase().split(/[\s,]+/).filter((b) => ["left", "center", "right"].includes(b));
          changed();
        };
        td.append(seq);
      }
      tr.append(td);
      // Change time
      if (i === 0) tr.append(el("td", {}, el("div", { class: "mt-time muted", text: "None", title: "The first launch has no change at the table" })));
      else {
        const ch = el("input", {
          id: `mt-change-${i}`,
          type: "number",
          min: "0",
          max: "150",
          step: "1",
          value: String(row.change_s ?? 8),
          "aria-label": `Launch ${n} change time in seconds`,
        });
        ch.onchange = () => {
          row.change_s = Math.max(0, Number(ch.value) || 0);
          changed();
        };
        tr.append(el("td", {}, ch));
      }
      // Time
      const t = row.seconds == null ? "Not run yet" : row.measured ? secs(row.seconds) : `About ${secs(row.seconds)}`;
      tr.append(el("td", {}, el("div", { class: "mt-time", text: t, title: row.measured ? "Measured in the last match" : row.seconds == null ? "" : "Estimated from the mission page's route" })));
      body.append(tr);
    });
    const name = `launch ${sel + 1}`;
    const has = rows.length > 0 && sel < rows.length;
    $("mt-dup").textContent = has ? `Duplicate ${name}` : "Duplicate launch";
    $("mt-del").textContent = has ? `Delete ${name}` : "Delete launch";
    $("mt-dup").disabled = $("mt-del").disabled = !has;
    $("mt-up").disabled = !has || sel === 0;
    $("mt-down").disabled = !has || sel >= rows.length - 1;
    $("mt-add").disabled = !plan;
    $("mt-undo").hidden = !undo;
    if (undo) $("mt-undo").textContent = `Undo delete of launch ${undo.index + 1}`;
    if (focus && $(focus)) $(focus).focus();
  }

  function select(i) {
    if (sel === i) return;
    sel = i;
    for (const [k, tr] of [...$("mt-rows").children].entries()) tr.setAttribute("aria-selected", String(k === sel));
    renderTable();
    renderTimeline($("mt-timeline"), planBlocks(), info?.length || 150, false);
  }

  function lastBackDefault() {
    // The launch before the new last one goes back to its own home section, and the new last
    // launch stops in place.
    const ls = plan.launches;
    for (let i = 0; i < ls.length - 1; i++) if (ls[i].comes_back_to === "stop") ls[i].comes_back_to = position(ls[i].position)?.home || "";
  }

  $("mt-add").onclick = () => {
    if (!plan) return;
    const prev = plan.launches[plan.launches.length - 1];
    const home = prev ? backOf(prev, plan.launches.length - 1) : null;
    const pos = (info?.positions || []).find((p) => p.home === (home === "stop" ? position(prev.position)?.home : home)) || (info?.positions || [])[0];
    plan.launches.push({ position: pos ? pos.name : "", comes_back_to: "stop", starts: "right-away", change_s: 8, seconds: null, measured: false });
    lastBackDefault();
    sel = plan.launches.length - 1;
    changed();
  };
  $("mt-dup").onclick = () => {
    const row = plan?.launches[sel];
    if (!row) return;
    plan.launches.splice(sel + 1, 0, JSON.parse(JSON.stringify(row)));
    sel += 1;
    lastBackDefault();
    changed();
  };
  $("mt-del").onclick = () => {
    const row = plan?.launches[sel];
    if (!row) return;
    undo = { row, index: sel };
    plan.launches.splice(sel, 1);
    sel = Math.max(0, Math.min(sel, plan.launches.length - 1));
    changed();
    $("mt-undo").focus();
  };
  $("mt-undo").onclick = () => {
    if (!undo || !plan) return;
    plan.launches.splice(Math.min(undo.index, plan.launches.length), 0, undo.row);
    sel = undo.index;
    undo = null;
    changed();
  };
  const move = (d) => {
    const ls = plan?.launches;
    if (!ls || !ls[sel] || !ls[sel + d]) return;
    [ls[sel], ls[sel + d]] = [ls[sel + d], ls[sel]];
    sel += d;
    changed();
  };
  $("mt-up").onclick = () => move(-1);
  $("mt-down").onclick = () => move(1);

  function renderProblems() {
    const ul = $("mt-problems");
    ul.innerHTML = "";
    for (const p of info?.problems || []) ul.append(el("li", {}, el("span", { class: "icon-x", "aria-hidden": "true" }), p.text));
    if (info?.physics) ul.append(el("li", {}, el("span", { class: "icon-x", "aria-hidden": "true" }), info.physics));
  }

  function renderRunButton() {
    const b = $("mt-run");
    const n = (info?.problems || []).length;
    b.textContent = n ? `Run match anyway (${n} problem${n === 1 ? "" : "s"})` : "Run match";
    b.disabled = !plan || !plan.launches.length || !!info?.physics || !!(m && !m.done);
    const tl = info?.timeline;
    const tot = $("mt-total");
    tot.textContent = tl ? `Total ${secs(tl.total)} of ${secs(tl.length)}` : "";
    tot.classList.toggle("over", !!tl && tl.over > 0);
  }

  // --- timeline ------------------------------------------------------------------------------

  function planBlocks() {
    // Drawn from the page's plan, so an edit shows before the server answers.
    const out = [];
    let t = 0;
    (plan?.launches || []).forEach((row, i) => {
      if (i > 0 && row.change_s > 0) {
        out.push({ kind: "change", start: t, seconds: row.change_s, label: secs(row.change_s), title: `Change at the table before launch ${i + 1}, ${secs(row.change_s)}` });
        t += row.change_s;
      }
      const s = row.seconds || 0;
      const label = row.seconds == null ? `${i + 1}` : `${i + 1}, ${row.measured ? "" : "about "}${secs(s)}`;
      out.push({
        kind: "launch",
        start: t,
        seconds: s,
        label,
        est: row.seconds != null && !row.measured,
        sel: i === sel,
        title: `Launch ${i + 1}, ${row.position}, ${row.seconds == null ? "not run yet" : (row.measured ? "" : "about ") + secs(s)}`,
        onclick: () => select(i),
      });
      t += s;
    });
    return out;
  }

  function renderTimeline(box, blocks, length, result) {
    box.innerHTML = "";
    const end = blocks.reduce((a, b) => Math.max(a, b.start + b.seconds), 0);
    const span = Math.max(length, end);
    const bar = el("div", { class: "mt-bar", role: "img" });
    const pct = (s) => `${(100 * s) / span}%`;
    for (const b of blocks) {
      const d = el("div", {
        class: `mt-block ${b.kind}${b.est ? " est" : ""}${b.sel ? " sel" : ""}${b.bad ? " interrupt" : ""}`,
        title: b.title || "",
        text: b.label || "",
      });
      d.style.left = pct(b.start);
      d.style.width = b.seconds > 0 ? pct(b.seconds) : "10px";
      if (b.onclick) d.onclick = b.onclick;
      bar.append(d);
      if (b.mark) {
        const mk = el("div", { class: "mt-mark", title: b.mark });
        mk.style.left = `calc(${pct(b.start + b.seconds)} - 1px)`;
        bar.append(mk);
      }
    }
    if (end > length) {
      const o = el("div", { class: "mt-block over", text: `${secs(end - length)} over` });
      o.style.left = pct(length);
      o.style.width = pct(end - length);
      bar.append(o);
    }
    bar.setAttribute("aria-label", blocks.map((b) => b.title).join(". "));
    const scale = el("div", { class: "mt-scale", "aria-hidden": "true" });
    for (const s of [0, 30, 60, 90, 120, length]) {
      if (s > length) continue;
      const sp = el("span", { text: `${s} s` });
      sp.style.left = pct(s);
      scale.append(sp);
    }
    const legend = el("div", { class: "mt-legend" });
    legend.append(el("span", {}, el("span", { class: "key launch" }), result ? "Launch, real time" : "Launch, measured"));
    if (!result) legend.append(el("span", {}, el("span", { class: "key est" }), "Launch, estimated"));
    legend.append(el("span", {}, el("span", { class: "key change" }), "Change at the table"));
    if (end > length) legend.append(el("span", { class: "over" }, el("span", { class: "icon-x" }), `The plan is ${secs(end)}, ${secs(end - length)} over the match length.`));
    box.append(bar, scale, legend);
  }

  // --- match setup ---------------------------------------------------------------------------

  function renderSetup() {
    const focus = document.activeElement?.id;
    const eq = $("mt-equipment");
    eq.innerHTML = "";
    for (const it of info?.equipment || []) {
      const seg = el("span", { class: "seg", role: "group", "aria-label": `${it.name} home section` });
      for (const h of info.homes) {
        const short = h.name.replace(" home", "");
        seg.append(
          el("button", {
            id: `mt-eq-${it.file}-${h.id}`,
            "aria-pressed": String(it.home === h.id),
            text: short,
            title: h.name,
            onclick: () => {
              plan.equipment_home = { ...(plan.equipment_home || {}), [it.file]: h.id };
              it.home = h.id;
              changed();
            },
          })
        );
      }
      eq.append(el("li", {}, el("span", { text: it.name, title: it.name }), seg));
    }
    const homesUsed = (info?.homes || [])
      .map((h) => [h.name.replace(" home", "").toLowerCase(), (info?.equipment || []).filter((it) => it.home === h.id).length])
      .filter(([, n]) => n);
    $("mt-eq-sum").textContent = homesUsed.length ? `(${homesUsed.map(([h, n]) => `${n} ${h}`).join(", ")})` : "";
    if (!(info?.equipment || []).length) eq.append(el("li", { class: "muted", text: "No attachments in the plan." }));
    const docks = $("mt-docks");
    docks.innerHTML = "";
    for (const d of info?.docks || []) {
      const s = el("select", { id: `mt-dock-${d.id}`, "aria-label": d.name });
      for (const a of d.accepts) s.append(el("option", { value: a.id, text: a.name }));
      s.value = d.model;
      s.onchange = () => {
        const now = Object.fromEntries(info.docks.map((x) => [x.id, x.model]));
        const other = Object.keys(now).find((k) => k !== d.id && now[k] === s.value);
        if (other) now[other] = now[d.id]; // each model sits on one dock
        now[d.id] = s.value;
        for (const x of info.docks) x.model = now[x.id];
        plan.docks = now;
        changed();
      };
      docks.append(el("label", { class: "mt-dock", for: s.id }, el("span", { text: d.name.replace(/ dock$/, "") }), s));
    }
    $("mt-docks-sum").textContent = (info?.docks || []).length
      ? `(${info.docks.map((d) => (d.accepts.find((a) => a.id === d.model)?.name || d.model || "").split(" ")[0]).join(", ")})`
      : "";
    $("mt-referee").value = plan?.referee || "standard";
    const vs = $("mt-variant");
    vs.innerHTML = "";
    for (const v of info?.variants || []) vs.append(el("option", { value: v.id, text: v.name }));
    vs.value = plan?.variant || info?.variant || "";
    $("mt-variant-label").hidden = !(info?.variants || []).length;
    $("mt-one-area").checked = !!plan?.one_launch_area;
    $("mt-one-area-text").textContent = `All attachments fit in one launch area (${info?.one_launch_area_points ?? 20} points)`;
    $("mt-rc-open").textContent = `Random changes: ${rcSummary()}`;
    for (const id of ["mt-referee", "mt-variant", "mt-one-area", "mt-rc-open"]) $(id).disabled = !plan;
    if (focus && $(focus)) $(focus).focus();
  }
  $("mt-referee").onchange = () => {
    plan.referee = $("mt-referee").value;
    changed();
  };
  $("mt-variant").onchange = () => {
    plan.variant = $("mt-variant").value;
    changed();
  };
  $("mt-one-area").onchange = () => {
    plan.one_launch_area = $("mt-one-area").checked;
    changed();
  };

  // --- random changes panel ------------------------------------------------------------------

  const LEVELS = [
    ["off", "Off"],
    ["a-little", "A little"],
    ["a-lot", "A lot"],
  ];
  function rc() {
    plan.random_changes ||= { preset: "perfect-conditions", levels: {} };
    plan.random_changes.levels ||= {};
    return plan.random_changes;
  }
  function levelOf(key) {
    return plan?.random_changes?.levels?.[key] || "off";
  }
  function presetChanged() {
    const p = info?.presets?.[plan?.random_changes?.preset || "perfect-conditions"];
    if (!p) return false;
    return (info.changes || []).some((c) => (p.levels[c.key] || "off") !== levelOf(c.key));
  }
  function rcSummary() {
    if (!plan) return "Off";
    const on = (info?.changes || []).some((c) => levelOf(c.key) !== "off");
    if (!on) return "Off";
    const p = info?.presets?.[plan.random_changes.preset];
    return `${p ? p.name : "Custom"}${presetChanged() ? " (changed)" : ""}`;
  }
  function renderRc() {
    const pr = $("rc-presets");
    pr.innerHTML = "";
    const cur = plan?.random_changes?.preset || "perfect-conditions";
    for (const [k, p] of Object.entries(info?.presets || {})) {
      const on = k === cur;
      pr.append(
        el("button", {
          "aria-pressed": String(on),
          text: on && presetChanged() ? `${p.name} (changed)` : p.name,
          onclick: () => {
            rc().preset = k;
            rc().levels = { ...p.levels };
            renderRc();
            changed();
          },
        })
      );
    }
    const ul = $("rc-rows");
    ul.innerHTML = "";
    for (const c of info?.changes || []) {
      const li = el("li");
      li.append(el("div", { class: "name", text: c.name }), el("div", { class: "desc", text: c.description }));
      const lv = levelOf(c.key);
      if (showNumbers && lv !== "off") {
        const name = LEVELS.find((x) => x[0] === lv)[1];
        li.append(el("div", { class: "nums", text: `${name}, ${c.shows[name] || ""}` }));
      }
      if (!c.available) li.append(el("div", { class: "muted seg", text: "Not available yet" }));
      else {
        const seg = el("span", { class: "seg", role: "group", "aria-label": c.name });
        for (const [v, t] of LEVELS) {
          seg.append(
            el("button", {
              "aria-pressed": String(lv === v),
              text: t,
              onclick: () => {
                rc().levels[c.key] = v;
                renderRc();
                changed();
              },
            })
          );
        }
        li.append(seg);
      }
      ul.append(li);
    }
  }
  $("mt-rc-open").onclick = () => {
    if (!plan) return;
    renderRc();
    $("rc-panel").hidden = false;
    $("rc-done").focus();
  };
  $("rc-done").onclick = () => {
    $("rc-panel").hidden = true;
    $("mt-rc-open").focus();
  };
  $("rc-numbers").onchange = () => {
    showNumbers = $("rc-numbers").checked;
    renderRc();
  };

  // --- running a match -----------------------------------------------------------------------

  const play = { t: 0, wall: 0, speed: 2, waiting: false, skip: false };

  $("mt-run").onclick = () => {
    if (!file) return;
    flushSave();
    // The save goes first on the same socket, so the run reads the plan as shown.
    send({ type: "match_run", file });
  };
  $("mt-again").onclick = () => {
    const f = shown?.result?.plan || file;
    if (!f) return;
    if (f !== file) openPlan(f);
    send({ type: "match_run", file: f });
  };
  $("mt-stop").onclick = () => send({ type: "match_stop" });
  $("mt-speed").onchange = () => (play.speed = Number($("mt-speed").value) || 1);
  $("mt-skip").onclick = () => {
    play.skip = true;
    if (m && m.done) openResult(m.folder, m.result);
  };
  $("mt-back").onclick = () => {
    showScreen("plan");
    if (file) send({ type: "match_open", file });
  };

  function started(msg) {
    m = {
      run: msg.run,
      name: msg.name,
      file: msg.file,
      length: msg.length,
      status: "Preparing the match",
      launches: msg.launches.map((l) => ({ ...l, frames: [], kind: "", text: "" })),
      done: false,
    };
    play.t = 0;
    play.wall = performance.now();
    play.skip = false;
    play.speed = Number($("mt-speed").value) || 2;
    shownLaunch = null;
    $("mt-run-title").textContent = msg.name;
    $("mt-stop").hidden = false;
    $("mt-skip").hidden = false;
    robotGroup.clear();
    if (fv) fv.setRun(null);
    showScreen("running");
    renderLaunchList();
    renderRunButton();
  }

  function launchOf(n) {
    return m?.launches.find((l) => l.n === n);
  }

  async function launchScene(msg) {
    const L = launchOf(msg.n);
    if (!L || !m || msg.run !== m.run) return;
    L.start_s = msg.start_s;
    L.field = msg.field;
    const keys = [...new Set(msg.instances.map((i) => i.mesh))];
    const loaded = new Map();
    await Promise.all(keys.map(async (k) => loaded.set(k, await view.template(k))));
    L.objs = msg.instances.map((i) => {
      const o = loaded.get(i.mesh).clone();
      o.matrixAutoUpdate = false;
      const base = new THREE.Matrix4().fromArray(i.m);
      o.matrix.copy(base);
      return { o, base, group: i.group };
    });
  }

  let shownLaunch = null;
  function showAt(t) {
    // The latest launch that has started by time t, and its frame at t.
    let L = null;
    for (const x of m.launches) if (x.frames.length && x.frames[0].mt <= t + 1e-9) L = x;
    if (!L) return null;
    if (!L.objs) return L;
    if (shownLaunch !== L) {
      shownLaunch = L;
      robotGroup.clear();
      for (const { o } of L.objs) robotGroup.add(o);
      if (fv) fv.setRun(L.field);
    }
    const f = L.frames;
    let lo = 0, hi = f.length - 1;
    if (t >= f[hi].mt) lo = hi;
    else
      while (lo < hi) {
        const mid = (lo + hi + 1) >> 1;
        if (f[mid].mt <= t + 1e-9) lo = mid;
        else hi = mid - 1;
      }
    const fr = f[lo];
    for (const { o, base, group } of L.objs) {
      const g = fr.g[group];
      if (g) o.matrix.multiplyMatrices(tmp.fromArray(g), base);
    }
    if (fv) fv.applyRun(fr);
    return L;
  }

  function lastMt() {
    let t = 0;
    for (const L of m.launches) if (L.frames.length) t = Math.max(t, L.frames[L.frames.length - 1].mt);
    return t;
  }

  function inGap(t) {
    // Between the end of one launch's frames and the start of the next one's.
    for (let i = 0; i < m.launches.length - 1; i++) {
      const a = m.launches[i], b = m.launches[i + 1];
      if (!a.frames.length) continue;
      const end = a.frames[a.frames.length - 1].mt;
      const next = b.frames.length ? b.frames[0].mt : Infinity;
      if (t >= end - 1e-9 && t < next) return true;
    }
    return false;
  }

  function tick(now) {
    requestAnimationFrame(tick);
    if (!m || screen !== "running") return;
    const dt = Math.min(0.25, (now - play.wall) / 1000);
    play.wall = now;
    const avail = lastMt();
    const fast = inGap(play.t) ? 6 : 1;
    let t = play.skip ? avail : play.t + dt * play.speed * fast;
    play.waiting = !m.done && t > avail && avail > 0;
    t = Math.min(t, avail);
    play.t = Math.max(play.t, t);
    const L = showAt(play.t);
    $("mt-wait").hidden = !play.waiting;
    showClock(L);
    if (m.done && play.t >= avail - 1e-6) openResult(m.folder, m.result);
  }
  requestAnimationFrame(tick);

  function showClock(L) {
    const n = m.launches.length;
    let text;
    if (!L) text = m.status || "Preparing the match";
    else if (inGap(play.t) && L.frames.length && play.t >= L.frames[L.frames.length - 1].mt - 1e-9 && L.n < n)
      text = `Change before launch ${L.n + 1}, ${secs(play.t)} of ${secs(m.length)}`;
    else text = `Launch ${L.n} of ${n}, ${secs(play.t)} of ${secs(m.length)}`;
    if (L && !m.done && m.status && !m.status.startsWith("Launch")) text += `. ${m.status}`;
    $("mt-clock").textContent = text;
    $("mt-progress-bar").style.width = `${Math.min(100, (100 * play.t) / (m.length || 150))}%`;
    renderLaunchList(L);
  }

  function renderLaunchList(cur) {
    const ol = $("mt-launch-list");
    const key = JSON.stringify([cur?.n, m.launches.map((l) => [l.kind, l.frames.length > 0, endPassed(l)])]);
    if (ol.dataset.key === key) return;
    ol.dataset.key = key;
    ol.innerHTML = "";
    for (const L of m.launches) {
      let st = "Waiting";
      let bad = false;
      if (L.kind && (endPassed(L) || L.kind === "not-run" || L.kind === "error")) {
        st = L.text;
        bad = L.kind === "interrupted" || L.kind === "not-run" || L.kind === "error";
      } else if (cur === L) st = "Running";
      const li = el("li", { "aria-current": cur === L && st === "Running" ? "true" : null });
      li.append(el("b", { text: `${L.n}. ${L.position}` }), el("span", { class: "st" + (bad ? " bad" : "") }, bad ? el("span", { class: "icon-x" }) : st === "Running" ? el("span", { class: "icon-dot" }) : null, st));
      ol.append(li);
    }
  }
  function endPassed(L) {
    if (!L.frames.length || !L.kind) return false;
    return play.t >= L.frames[L.frames.length - 1].mt - 1e-9;
  }

  // --- the result ----------------------------------------------------------------------------

  function openResult(folder, result) {
    if (!result) {
      showScreen("plan");
      return;
    }
    shown = { folder, result };
    showScreen("result");
    renderResult();
  }

  function renderResult() {
    const r = shown.result;
    $("mt-res-title").textContent = r.heading || r.name;
    $("mt-res-details").textContent = r.details || "";
    const tot = $("mt-totals");
    tot.innerHTML = "";
    const tok = r.tokens || {};
    tot.append(
      el("span", { class: "big", text: `Total ${r.total}` }),
      el("span", { text: `Missions ${r.mission_points}` }),
      el("span", { text: `Inspection ${r.inspection_points}` }),
      el("span", { text: `Precision tokens ${tok.left} left, ${tok.points} points` }),
      el("span", { text: `Interruptions ${r.interruptions}` }),
      el("span", { text: `Time used ${secs(r.time_used)} of ${secs(r.length)}` })
    );
    const blocks = [];
    for (const L of r.launches) {
      if (L.kind === "not-run") continue;
      if (L.n > 1 && L.change_s > 0) blocks.push({ kind: "change", start: L.start_s - L.change_s, seconds: L.change_s, label: secs(L.change_s), title: `Change before launch ${L.n}, ${secs(L.change_s)}` });
      blocks.push({
        kind: "launch",
        start: L.start_s,
        seconds: L.seconds,
        label: `${L.n}, ${secs(L.seconds)}`,
        bad: L.kind === "interrupted",
        mark: L.kind === "interrupted" ? L.text : null,
        title: `Launch ${L.n}, ${L.position}, ${L.text}`,
      });
    }
    renderTimeline($("mt-res-timeline"), blocks, r.length, true);
    const body = $("mt-mission-rows");
    body.innerHTML = "";
    for (const ms of r.missions) {
      const conds = ms.conditions || [];
      const passed = conds.filter((c) => c.passed && c.scored !== false).length;
      const det = el("details");
      det.append(el("summary", { text: ms.not_scored ? "Not scored in the app" : `${passed} of ${conds.length} passed` }));
      const ul = el("ul", { class: "mt-conds" });
      for (const c of conds) {
        const cls = c.scored === false ? "na" : c.passed ? "pass" : "fail";
        const word = c.scored === false ? "Not scored in the app" : c.passed ? "Passed" : "Failed";
        ul.append(el("li", { class: cls }, el("span", { class: c.scored === false ? "" : c.passed ? "icon-check" : "icon-x" }), `${word}. ${c.text}.${c.said ? ` ${c.said}` : ""}`));
      }
      if (ms.zeroed) ul.append(el("li", { class: "fail" }, el("span", { class: "icon-x" }), ms.zeroed));
      if (ms.not_scored) ul.append(el("li", { class: "na", text: ms.not_scored }));
      det.append(ul);
      body.append(
        el(
          "tr",
          { class: ms.points ? "" : "zero" },
          el("td", { text: `${ms.id} ${ms.name}` }),
          el("td", { text: String(ms.points) }),
          el("td", { text: ms.launch ? String(ms.launch) : "" }),
          el("td", {}, det)
        )
      );
    }
    const ol = $("mt-res-launches");
    ol.innerHTML = "";
    for (const L of r.launches) {
      const bad = L.kind === "interrupted" || L.kind === "not-run" || L.kind === "error";
      const li = el("li");
      li.append(el("b", { text: `${L.n}. ${L.position}` }), el("span", { class: "st" + (bad ? " bad" : "") }, bad ? el("span", { class: "icon-x" }) : null, L.text || ""));
      if (L.replay && shown.folder)
        li.append(
          el("button", {
            text: "Replay",
            title: `Play launch ${L.n} in the Program tab`,
            onclick: () => {
              S.showTab("program");
              if (L.program) send({ type: "program_open", name: L.program });
              send({ type: "run_replay", folder: `results/${shown.folder}/${L.replay}` });
            },
          })
        );
      if (L.events?.length) {
        const ul = el("ul", { class: "mt-events" });
        S.eventList(ul, L.events);
        li.append(ul);
      }
      ol.append(li);
    }
    const notes = $("mt-notes");
    notes.innerHTML = "";
    if (r.stopped) notes.append(el("li", { class: "bad", text: r.stopped }));
    if (r.error) notes.append(el("li", { class: "bad", text: r.error }));
    for (const n of r.notes || []) notes.append(el("li", { text: n }));
    $("mt-notes-h").hidden = !notes.children.length;
    $("mt-again").disabled = !!(m && !m.done);
  }

  // --- messages ------------------------------------------------------------------------------

  S.handlers.push((msg) => {
    switch (msg.type) {
      case "project":
        // The socket is open now; a page that opens on the Match tab asks for its plans here.
        if (active) send({ type: "match_list" });
        break;
      case "match_plans": {
        loaded = true;
        plans = msg.plans || [];
        results = msg.results || [];
        if (file && !plans.some((p) => p.file === file)) file = plan = info = null;
        const want = file || storeGet();
        if (!file && plans.length && !expectNew) openPlan(plans.some((p) => p.file === want) ? want : plans[0].file);
        render();
        break;
      }
      case "match_plan":
        if (expectNew) {
          expectNew = false;
          sel = 0;
          undo = null;
          clearTimeout(saveTimer);
          saveTimer = null;
          storeSet(msg.file);
        } else if (msg.file !== file && file) break;
        file = msg.file;
        // Keep the page's plan while a save is waiting, so typing isn't undone.
        if (!saveTimer) plan = msg.plan;
        info = msg.info;
        sel = Math.min(sel, Math.max(0, (plan.launches || []).length - 1));
        render();
        if (!$("rc-panel").hidden) renderRc();
        break;
      case "match_error":
        status(msg.message);
        if (screen === "running" && m && !m.launches.some((l) => l.frames.length) && !m.done) {
          m.done = true;
          showScreen("plan");
        }
        renderRunButton();
        break;
      case "match_started":
        started(msg);
        break;
      case "match_status":
        if (m && msg.run === m.run) m.status = msg.text;
        break;
      case "match_launch":
        launchScene(msg);
        break;
      case "match_frames": {
        const L = m && msg.run === m.run ? launchOf(msg.n) : null;
        if (L) L.frames.push(...msg.frames);
        break;
      }
      case "match_launch_done": {
        const L = m && msg.run === m.run ? launchOf(msg.n) : null;
        if (L) Object.assign(L, { kind: msg.kind, text: msg.text, seconds: msg.seconds });
        break;
      }
      case "match_done":
        if (!m || msg.run !== m.run) break;
        m.done = true;
        m.result = msg.result;
        m.folder = msg.folder;
        $("mt-stop").hidden = true;
        if (msg.error) status(msg.error);
        for (const L of msg.result?.launches || []) {
          const x = launchOf(L.n);
          if (x) Object.assign(x, { kind: L.kind, text: L.text });
        }
        if (!m.launches.some((l) => l.frames.length)) openResult(msg.folder, msg.result);
        renderRunButton();
        break;
      case "match_result":
        openResult(msg.folder, msg.result);
        break;
    }
  });

  document.addEventListener("keydown", (e) => {
    if (e.key === "Escape" && active && !$("rc-panel").hidden) $("rc-done").click();
  });

  render();
  if (document.querySelector('[data-tab="match"]')?.getAttribute("aria-selected") === "true") onTab("match");
}
