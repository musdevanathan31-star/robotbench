// Tests tab: make a test from a start position, run it many times with random changes, find
// what breaks it, and watch any run in the Program tab. Message format:
// src/robotbench/studio/tests_tab.py. Layout: docs/ux/studio-ux.md, Tests.

const S = window.studio;
const $ = (id) => document.getElementById(id);

if (S) setup();

function setup() {
  const send = (m) => S.send(m);
  let info = null; // the last "tests" message
  let files = [];
  let picked = null; // test file name
  let running = null; // {name, total, done, t0, find}
  let clock = null;
  let report = null; // newest report of the picked test
  let found = null; // its Find what breaks it list
  let live = new Map(); // results of the run going now, by cell id
  let detail = null; // {label, index} of the run shown under the cells
  let saveTimer = null;
  let showNumbers = false;
  let wantPick = null; // a test just made, picked when the list comes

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
  const cm = (mm) => Math.round(mm / 10);
  const fileOf = () => files.find((f) => f.name === picked) || null;
  const plural = (n, one, many) => `${n} ${n === 1 ? one : many}`;

  function about(seconds) {
    if (seconds < 90) return `about ${Math.max(5, Math.round(seconds / 5) * 5)} seconds`;
    return `about ${Math.round(seconds / 60)} minutes`;
  }

  function onTab(name) {
    if (name === "tests") send({ type: "tests_list" });
  }
  S.onTab.push(onTab);

  // --- the list and the setup form ------------------------------------------------------------

  function renderList() {
    const ul = $("tests-list");
    ul.innerHTML = "";
    $("tests-none").hidden = files.length > 0;
    for (const f of files) {
      const li = el("li", { class: "row click" + (f.name === picked ? " sel" : ""), "aria-selected": String(f.name === picked) });
      li.append(el("div", { text: f.title }));
      const now = running && running.name === f.name ? (running.find ? "Finding what breaks it" : "Running") : null;
      li.append(el("div", { class: f.error ? "fail" : "muted", text: f.error ? f.error : now || lastText(f.last) }));
      li.onclick = () => pick(f.name);
      ul.append(li);
    }
  }

  function lastText(last) {
    const s = last && last.summary;
    if (!s) return "Not run yet";
    const parts = [];
    if (s.perfect) parts.push(`Perfect run ${s.perfect.passed ? "passed" : "failed"}`);
    if (s.random && s.random.runs) parts.push(`${s.random.passed} of ${s.random.runs} random runs passed`);
    return parts.join(", ") || "Ran before";
  }

  function pick(name) {
    if (picked !== name) {
      flushSave();
      report = found = null;
      detail = null;
      if (!running) live = new Map();
    }
    picked = name;
    renderList();
    renderForm();
    renderHead();
    if (!running) renderReport();
    if (name) send({ type: "test_report", name });
  }

  function renderForm() {
    const f = fileOf();
    const form = f && f.form;
    $("test-form").hidden = !form;
    if (!form) return;
    const focus = document.activeElement?.id;
    if (focus !== "tf-title") $("tf-title").value = form.title || "";
    const ps = $("tf-position");
    ps.innerHTML = "";
    const positions = info?.positions || [];
    if (!positions.some((p) => p.name === form.position)) ps.append(el("option", { value: form.position || "", text: form.position || "Pick a start position" }));
    for (const p of positions) ps.append(el("option", { value: p.name, text: p.name }));
    ps.value = form.position || "";
    const pos = positions.find((p) => p.name === form.position);
    $("tf-about").textContent = pos ? [pos.about, pos.place].filter(Boolean).join(". ") : "";
    $("tf-warn").textContent = (pos && pos.warning) || "";
    $("tf-warn").hidden = !(pos && pos.warning);
    // The program: the start position's, or any program in the project, such as the
    // driving examples.
    const pg = $("tf-program");
    pg.innerHTML = "";
    const programs = info?.programs || [];
    if (form.program && !programs.some((p) => p.name === form.program)) pg.append(el("option", { value: form.program, text: programLabel(form.program) }));
    for (const p of programs) pg.append(el("option", { value: p.name, text: p.label }));
    pg.value = form.program || "";
    const cmp = form.compare || [];
    $("tf-compare").hidden = !cmp.length;
    $("tf-compare").textContent = cmp.length
      ? [{ name: form.program_name || programLabel(form.program), program: form.program }, ...cmp].map((c) => `${c.name} uses ${programLabel(c.program)}.`).join(" ") + " Both get the same random changes in each run."
      : "";
    // A test without a mission check shows its checks in words.
    const scored = !!form.mission;
    $("tf-check").hidden = !scored;
    $("tf-checks").hidden = scored;
    $("tf-checks").textContent = scored ? "" : (form.checks || []).join(". ") + ((form.checks || []).length ? "." : "");
    const ms = $("tf-mission");
    ms.innerHTML = "";
    for (const m of info?.missions || []) ms.append(el("option", { value: m.id, text: m.name }));
    ms.value = form.mission || "";
    if (focus !== "tf-points") $("tf-points").value = form.at_least ?? "";
    if (focus !== "tf-runs") $("tf-runs").value = form.runs ?? 10;
    $("tf-rc").textContent = `Random changes: ${rcSummary(form)}`;
    const busy = !!running;
    for (const id of ["tf-title", "tf-position", "tf-program", "tf-mission", "tf-points", "tf-runs", "tf-rc", "tf-delete"]) $(id).disabled = busy;
  }

  function programLabel(name) {
    const p = (info?.programs || []).find((x) => x.name === name);
    if (p) return p.label;
    return String(name || "").replace(/\.(llsp3|py)$/i, "").replace(/[-_]/g, " ");
  }

  function formNow() {
    const f = fileOf();
    return f && f.form;
  }

  function changed(fields) {
    const form = formNow();
    if (!form) return;
    Object.assign(form, fields);
    clearTimeout(saveTimer);
    saveTimer = setTimeout(saveNow, 400);
    renderHead();
  }
  function saveNow() {
    clearTimeout(saveTimer);
    saveTimer = null;
    const form = formNow();
    if (picked && form) send({ type: "test_save", name: picked, test: form });
  }
  function flushSave() {
    if (saveTimer) saveNow();
  }

  $("tf-title").oninput = () => changed({ title: $("tf-title").value });
  $("tf-position").onchange = () => {
    const name = $("tf-position").value;
    const mission = /^\s*(M\d+)/i.exec(name)?.[1]?.toUpperCase();
    const fields = { position: name };
    if (mission && (info?.missions || []).some((m) => m.id === mission)) fields.mission = mission;
    const pos = (info?.positions || []).find((p) => p.name === name);
    if (pos && pos.program) fields.program = pos.program;
    changed(fields);
    renderForm();
  };
  $("tf-program").onchange = () => changed({ program: $("tf-program").value });
  $("tf-mission").onchange = () => changed({ mission: $("tf-mission").value });
  $("tf-points").onchange = () => changed({ at_least: Math.max(0, Number($("tf-points").value) || 0) });
  $("tf-runs").onchange = () => changed({ runs: Math.max(0, Math.min(500, parseInt($("tf-runs").value, 10) || 0)) });
  $("tf-delete").onclick = () => {
    const f = fileOf();
    if (!f || !window.confirm(`Delete the test "${f.title}"? It goes to the project's .trash folder.`)) return;
    send({ type: "test_delete", name: f.name });
    picked = null;
    report = found = detail = null;
  };
  $("test-new").onclick = () => {
    flushSave();
    send({ type: "test_new" });
  };
  const make = $("pg-make-test");
  if (make)
    make.onclick = () => {
      send({ type: "test_new", position: $("pg-start")?.value || null });
      S.showTab("tests");
    };

  // --- the random changes panel ---------------------------------------------------------------

  const LEVELS = [
    ["off", "Off"],
    ["a-little", "A little"],
    ["a-lot", "A lot"],
  ];
  function presetChanged(form) {
    const p = info?.presets?.[form.preset];
    if (!p) return false;
    return (info.changes || []).some((c) => (p.levels[c.key] || "off") !== (form.levels?.[c.key] || "off"));
  }
  function rcSummary(form) {
    const on = (info?.changes || []).some((c) => (form.levels?.[c.key] || "off") !== "off");
    if (!on) return "Off";
    const p = info?.presets?.[form.preset];
    return `${p ? p.name : "Custom"}${presetChanged(form) ? " (changed)" : ""}`;
  }
  function renderRc() {
    const form = formNow();
    if (!form) return;
    const pr = $("trc-presets");
    pr.innerHTML = "";
    for (const [k, p] of Object.entries(info?.presets || {})) {
      const on = k === form.preset;
      pr.append(
        el("button", {
          "aria-pressed": String(on),
          text: on && presetChanged(form) ? `${p.name} (changed)` : p.name,
          onclick: () => {
            changed({ preset: k, levels: { ...p.levels } });
            renderRc();
          },
        })
      );
    }
    const ul = $("trc-rows");
    ul.innerHTML = "";
    for (const c of info?.changes || []) {
      const li = el("li");
      li.append(el("div", { class: "name", text: c.name }), el("div", { class: "desc", text: c.description }));
      const lv = form.levels?.[c.key] || "off";
      if (showNumbers && lv !== "off") {
        const name = LEVELS.find((x) => x[0] === lv)[1];
        li.append(el("div", { class: "nums", text: `${name}, ${c.shows[name] || ""}` }));
      }
      if (!c.available) li.append(el("div", { class: "muted seg", text: "Not available yet" }));
      else {
        const seg = el("span", { class: "seg", role: "group", "aria-label": c.name });
        for (const [v, t] of LEVELS)
          seg.append(
            el("button", {
              "aria-pressed": String(lv === v),
              text: t,
              onclick: () => {
                changed({ levels: { ...(form.levels || {}), [c.key]: v } });
                renderRc();
              },
            })
          );
        li.append(seg);
      }
      ul.append(li);
    }
  }
  $("tf-rc").onclick = () => {
    renderRc();
    $("trc-panel").hidden = false;
    $("trc-done").focus();
  };
  $("trc-done").onclick = () => {
    $("trc-panel").hidden = true;
    renderForm();
    $("tf-rc").focus();
  };
  $("trc-numbers").onchange = () => {
    showNumbers = $("trc-numbers").checked;
    renderRc();
  };

  // --- running --------------------------------------------------------------------------------

  function renderHead() {
    const f = fileOf();
    $("test-title").textContent = f ? f.title : files.length ? "Pick a test" : "No tests yet";
    const runs = ((f?.form?.runs ?? f?.runs ?? 10) + 1) * (1 + (f?.form?.compare || []).length);
    let text = `Run ${runs} times`;
    if (f?.seconds_per_run) text += `, ${about(f.seconds_per_run * runs)}`;
    const b = $("test-run");
    b.textContent = f ? text : "Run";
    b.disabled = !f || !!f.error || !!running;
    b.hidden = !!running;
    $("test-stop").hidden = !running;
    const find = $("test-find");
    const perfectFailed = !!report?.perfect && !report.perfect.passed;
    find.disabled = !f || !!f.error || !!running || !report || perfectFailed;
    find.title = !report
      ? "Run the test once first"
      : perfectFailed
      ? "Your program fails the perfect run, so random changes can't tell you anything yet. Fix the program, then run the test again."
      : "Runs the test 5 times with each random change on its own, set to A lot";
  }

  $("test-run").onclick = () => {
    const f = fileOf();
    if (!f || running) return;
    flushSave();
    send({ type: "test_run", name: f.name, runs: f.form?.runs ?? f.runs });
  };
  $("test-find").onclick = () => {
    const f = fileOf();
    if (!f || running) return;
    flushSave();
    send({ type: "test_find", name: f.name });
  };
  $("test-stop").onclick = () => {
    send({ type: "test_stop" });
    $("test-status").textContent = "Stopping after the runs already going";
  };

  function started(msg) {
    running = { name: msg.name, total: msg.total, done: 0, t0: performance.now(), find: msg.find };
    renderList();
    if (!msg.find) {
      live = new Map();
      report = null;
      found = null;
      detail = null;
    }
    renderHead();
    renderForm();
    renderReport();
    clearInterval(clock);
    clock = setInterval(status, 1000);
    status();
  }

  function status() {
    if (!running) return;
    const s = Math.round((performance.now() - running.t0) / 1000);
    const sides = 1 + (fileOf()?.form?.compare || []).length;
    const each = running.total / sides - 1;
    const what = running.find
      ? `The perfect run, then each random change on its own, ${running.total} runs.`
      : sides > 1
      ? `${sides} programs, each with the perfect run and ${plural(each, "random run", "random runs")}.`
      : `The perfect run and ${plural(running.total - 1, "random run", "random runs")}.`;
    let text = `${what} ${running.done} finished, ${s} s so far`;
    if (running.done > 0 && running.done < running.total) text += `, ${about((s / running.done) * (running.total - running.done))} left`;
    $("test-status").textContent = text + ".";
  }

  function cellKey(rec) {
    return rec.label === "perfect" ? "perfect" : rec.label === "random" ? `r${rec.index}` : `${rec.label}-${rec.index}`;
  }

  function result(msg) {
    if (!running) return;
    running.done += 1;
    live.set(cellKey(msg), msg);
    if (!running.find) renderCells();
    else renderFind();
    status();
  }

  // --- the report -----------------------------------------------------------------------------

  function records() {
    // The runs to show: the run going now, or the newest report's.
    if (running && !running.find) {
      const out = [];
      out.push(live.get("perfect") || { label: "perfect", index: 0, pending: true });
      for (let i = 1; i < running.total; i++) out.push(live.get(`r${i}`) || { label: "random", index: i, pending: true });
      return out;
    }
    if (!report) return [];
    return [report.perfect, ...(report.runs || [])].filter(Boolean);
  }

  // A run of a compared program has a label like "1:random"; its program is
  // report.compare[0].
  function sideOf(rec) {
    const m = /^(\d+):(.*)$/.exec(rec.label || "");
    if (!m) return { side: null, label: rec.label };
    return { side: report?.compare?.[Number(m[1]) - 1] || null, label: m[2] };
  }

  function runName(rec) {
    const { side, label } = sideOf(rec);
    const pre = side ? `${side.name}, ` : "";
    if (label === "perfect") return `${pre}${side ? "perfect run" : "Perfect run"}`;
    if (label === "random") return `${pre}${side ? "run" : "Run"} ${rec.index}`;
    const c = (info?.changes || []).find((x) => x.key === label);
    return `${c ? c.name : label}, run ${rec.index}`;
  }

  function endText(rec) {
    if (rec.error) return rec.error;
    if (!rec.end) return "";
    const e = rec.end;
    return `Ended ${cm(e.x_mm)} cm from the left wall and ${cm(e.y_mm)} cm from the bottom wall` + (rec.score != null ? `, score ${rec.score}` : "");
  }

  function offText(rec) {
    if (rec.off_mm == null) return "";
    const n = cm(rec.off_mm);
    return n < 1 ? "Ended less than 1 cm from where the perfect run ended" : `Ended ${n} cm from where the perfect run ended`;
  }

  function renderCells() {
    const box = $("test-cells");
    box.innerHTML = "";
    // A comparison shows each program's runs in its own box under "Programs side by side".
    if (report?.compare && !(running && !running.find)) return;
    for (const rec of records()) {
      const state = rec.pending ? "" : rec.passed ? " pass" : " fail";
      const sel = detail && detail.label === rec.label && detail.index === rec.index;
      const word = rec.pending ? "" : rec.passed ? " Pass" : " Fail";
      const b = el("button", {
        class: "test-cell" + (rec.label === "perfect" ? " perfect" : "") + state + (sel ? " sel" : ""),
        text: (rec.label === "perfect" ? "Perfect run" : `Run ${rec.index}`) + word,
        title: rec.pending ? "Not finished yet" : endText(rec),
        "aria-pressed": String(!!sel),
        disabled: !!rec.pending,
        onclick: () => showDetail(rec),
      });
      box.append(b);
    }
  }

  function showDetail(rec) {
    detail = { label: rec.label, index: rec.index };
    const d = $("test-detail");
    d.innerHTML = "";
    d.hidden = false;
    const head = el("div", { class: "td-head" });
    head.append(el("h3", { text: `${runName(rec)} ${rec.passed ? "passed" : "failed"}` }));
    const canWatch = !!info?.field && !running;
    head.append(
      el("button", {
        class: "primary",
        text: "Watch this run",
        disabled: !canWatch,
        title: canWatch ? "Plays this run in the Program tab with the same random changes" : "",
        onclick: () => watch(rec),
      }),
      el("button", { text: "Close", onclick: closeDetail })
    );
    d.append(head);
    if (rec.error) d.append(el("p", { class: "fail", text: `The run stopped with an error: ${rec.error}` }));
    const ul = el("ul", { class: "td-checks" });
    for (const c of rec.checks || []) {
      const cls = c.result === "pass" ? "pass" : c.result === "fail" ? "fail" : "na";
      const icon = c.result === "pass" ? "icon-check" : c.result === "fail" ? "icon-x" : "";
      const word = c.result === "pass" ? "Passed" : c.result === "fail" ? "Failed" : "Not checked";
      ul.append(el("li", { class: cls }, el("span", { class: icon, "aria-hidden": "true" }), `${word}. ${c.label}. ${c.detail ? c.detail[0].toUpperCase() + c.detail.slice(1) + "." : ""}`));
    }
    d.append(ul);
    const end = endText(rec);
    if (end && !rec.error) d.append(el("p", { class: "muted", text: end + "." }));
    const off = offText(rec);
    if (off && !rec.error) d.append(el("p", { class: "muted", text: off + "." }));
    const words = rec.drawn_words || [];
    d.append(el("p", { class: "muted", text: words.length ? "Random changes in this run" : "No random changes in this run." }));
    if (words.length) {
      const wl = el("ul", { class: "td-changes" });
      for (const w of words) wl.append(el("li", { text: w }));
      d.append(wl);
    }
    renderCells();
    if (report?.compare) renderSummary();
    renderPlot();
    renderFind();
  }

  function closeDetail() {
    detail = null;
    $("test-detail").hidden = true;
    renderCells();
    if (report?.compare) renderSummary();
    renderPlot();
    renderFind();
  }

  function watch(rec) {
    const f = fileOf();
    if (!f) return;
    const prog = sideOf(rec).side?.program || report?.test?.program;
    S.showTab("program");
    if (prog) send({ type: "program_open", name: prog.split(/[\\/]/).pop() });
    send({ type: "test_replay", name: f.name, label: rec.label, index: rec.index });
  }

  function renderReport() {
    renderCells();
    const all = [...records(), ...(report?.compare || []).flatMap((c) => [c.perfect, ...(c.runs || [])]).filter(Boolean)];
    const det = detail && all.find((r) => r.label === detail.label && r.index === detail.index);
    if (det && !det.pending) showDetail(det);
    else {
      $("test-detail").hidden = true;
      if (!det) detail = null;
    }
    renderSummary();
    renderPlot();
    renderFind();
    if (!running) {
      const f = fileOf();
      $("test-status").textContent = !f
        ? ""
        : report
        ? `Last run ${new Date(report.created).toLocaleString()}` + (report.stopped_text ? `. ${report.stopped_text}` : "")
        : f.error
        ? ""
        : "This test hasn't run yet.";
    }
  }

  function renderSummary() {
    const out = $("test-summary");
    out.innerHTML = "";
    const s = report?.summary;
    if (!s || (running && !running.find)) return;
    if (report.gate) {
      // The perfect run failed, so the random runs didn't run.
      const g = el("div", { class: "panel test-gate", role: "alert" });
      g.append(el("p", { text: report.gate }));
      const canWatch = !!info?.field && !running && !!report.perfect;
      g.append(
        el("button", {
          class: "primary",
          text: "Watch the perfect run",
          disabled: !canWatch,
          title: canWatch ? "Plays the perfect run in the Program tab" : "",
          onclick: () => watch(report.perfect),
        })
      );
      out.append(g);
      if (!report.compare) return;
    }
    if (report.compare) {
      renderCompare(out);
      if (report.gate) return;
    } else {
      const grid = el("div", { class: "test-results" });
      const box = (title, big, line) => el("div", { class: "panel" }, el("h3", { text: title }), el("div", { class: "test-big", text: big }), line ? el("div", { class: "muted", text: line }) : null);
      if (s.perfect) grid.append(box("Perfect run", s.perfect.text));
      if (s.random) {
        const sc = s.random.score;
        grid.append(box("Random changes", s.random.runs ? s.random.text : "No random runs", sc ? `Score lowest ${sc.lowest}, middle ${sc.middle}, highest ${sc.highest}` : ""));
      }
      out.append(grid);
      const ul = el("ul", { class: "test-checks" });
      for (const c of s.checks || []) {
        const n = c.runs;
        ul.append(el("li", { text: `${c.label}: ${c.passed} of ${plural(n, "run", "runs")}` + (c.skipped ? `, ${c.skipped} not checked` : "") }));
      }
      out.append(ul);
    }
    const lines = [];
    if (report.compare) lines.push(`Each program passes when ${(s.checks || []).map((c) => c.label[0].toLowerCase() + c.label.slice(1)).join(" and ")}.`);
    if (s.advice) lines.push("Passes in the perfect run and fails with random changes. Click Find what breaks it to see which change causes the failures.");
    const waiting = report.waiting_for_physics || [];
    if (waiting.length) lines.push(`${andList(waiting)} ${waiting.length === 1 ? "doesn't" : "don't"} do anything yet.`);
    for (const n of report.notes || []) lines.push(n);
    for (const t of lines) out.append(el("p", { class: "muted", text: t }));
  }

  // Programs side by side: each program's pass count, and its runs to click and watch.
  function renderCompare(out) {
    const sides = [
      { name: report.program_name, program: report.test?.program, perfect: report.perfect, runs: report.runs || [], gate: report.gate },
      ...(report.compare || []),
    ];
    const box = el("div", { class: "test-compare" });
    box.append(el("h3", { text: "Programs side by side" }));
    if (report.side_by_side) box.append(el("p", { class: "test-sbs", text: report.side_by_side }));
    const grid = el("div", { class: "test-results" });
    for (const c of sides) {
      const rr = c.runs || [];
      const passed = rr.filter((r) => r.passed).length;
      const p = el("div", { class: "panel" });
      p.append(el("h3", { text: c.name }));
      const failedPerfect = c.perfect && !c.perfect.passed;
      p.append(el("div", { class: "test-big", text: failedPerfect ? "Fails the perfect run" : `${passed} of ${rr.length} passed` }));
      p.append(el("div", { class: "muted", text: `Program ${programLabel(String(c.program || "").split(/[\\/]/).pop())}` }));
      const cells = el("div", { class: "test-cells" });
      for (const rec of [c.perfect, ...rr].filter(Boolean)) {
        const { label } = sideOf(rec);
        const sel = detail && detail.label === rec.label && detail.index === rec.index;
        cells.append(
          el("button", {
            class: "test-cell" + (label === "perfect" ? " perfect" : "") + (rec.passed ? " pass" : " fail") + (sel ? " sel" : ""),
            text: (label === "perfect" ? "Perfect run" : `Run ${rec.index}`) + (rec.passed ? " Pass" : " Fail"),
            title: endText(rec),
            "aria-pressed": String(!!sel),
            onclick: () => showDetail(rec),
          })
        );
      }
      p.append(cells);
      grid.append(p);
    }
    box.append(grid);
    out.append(box);
  }

  function andList(xs) {
    return xs.length === 1 ? xs[0] : `${xs.slice(0, -1).join(", ")} and ${xs[xs.length - 1]}`;
  }

  // The end position plot: the mat from above with a dot where the robot ended in each run.
  function renderPlot() {
    const box = $("test-plot-box") || $("test-summary").appendChild(el("div", { id: "test-plot-box", class: "test-plot" }));
    box.innerHTML = "";
    const recs = records().filter((r) => !r.pending && r.end);
    const mat = info?.mat;
    if (!recs.length || !mat || (running && !running.find)) return;
    const [W, H] = mat;
    const ns = "http://www.w3.org/2000/svg";
    const svg = document.createElementNS(ns, "svg");
    svg.setAttribute("viewBox", `0 0 ${W} ${H}`);
    svg.setAttribute("role", "img");
    svg.setAttribute("aria-label", "Where the robot ended in each run, on the mat seen from above");
    const img = document.createElementNS(ns, "image");
    img.setAttribute("href", `/mat/field.png?p=${encodeURIComponent(S.token)}`);
    img.setAttribute("width", W);
    img.setAttribute("height", H);
    img.setAttribute("preserveAspectRatio", "none");
    img.setAttribute("opacity", "0.55");
    svg.append(img);
    const r = Math.max(W, H) / 110;
    const st = report?.test?.start;
    if (st) {
      const sq = document.createElementNS(ns, "rect");
      sq.setAttribute("x", st.x - r * 1.2);
      sq.setAttribute("y", H - st.y - r * 1.2);
      sq.setAttribute("width", r * 2.4);
      sq.setAttribute("height", r * 2.4);
      sq.setAttribute("class", "tp-start");
      const t = document.createElementNS(ns, "title");
      t.textContent = "Start";
      sq.append(t);
      svg.append(sq);
    }
    for (const rec of recs) {
      const x = rec.end.x_mm;
      const y = H - rec.end.y_mm;
      const g = document.createElementNS(ns, "g");
      g.setAttribute("class", "tp-dot" + (rec.passed ? " pass" : " fail") + (detail && detail.label === rec.label && detail.index === rec.index ? " sel" : ""));
      g.setAttribute("tabindex", "0");
      g.setAttribute("role", "button");
      const big = rec.label === "perfect" ? 1.6 : 1;
      if (rec.passed) {
        const c = document.createElementNS(ns, "circle");
        c.setAttribute("cx", x);
        c.setAttribute("cy", y);
        c.setAttribute("r", r * big);
        g.append(c);
      } else {
        const p = document.createElementNS(ns, "path");
        const k = r * big;
        p.setAttribute("d", `M${x - k} ${y - k}L${x + k} ${y + k}M${x - k} ${y + k}L${x + k} ${y - k}`);
        p.setAttribute("stroke-width", r * 0.6);
        g.append(p);
      }
      const t = document.createElementNS(ns, "title");
      t.textContent = [`${runName(rec)}, ${rec.passed ? "passed" : "failed"}`, endText(rec), ...(rec.drawn_words || [])].filter(Boolean).join("\n");
      g.append(t);
      g.addEventListener("click", () => showDetail(rec));
      g.addEventListener("keydown", (e) => {
        if (e.key === "Enter" || e.key === " ") showDetail(rec);
      });
      svg.append(g);
    }
    box.append(el("h3", { text: "Where the robot ended" }), svg);
    const legend = el("p", { class: "muted tp-legend" });
    legend.append(
      el("span", { class: "tp-key tpk-start" }),
      "Start ",
      el("span", { class: "tp-key pass" }),
      "Passed ",
      el("span", { class: "tp-key fail" }, "✕"),
      " Failed. The big mark is the perfect run. Click a mark to see that run."
    );
    box.append(legend);
  }

  // Find what breaks it: each random change on its own, by how many runs failed.
  function renderFind() {
    const box = $("test-find-list");
    box.innerHTML = "";
    if (running && running.find) {
      const rows = new Map();
      for (const rec of live.values()) {
        if (rec.label === "perfect") continue;
        const r = rows.get(rec.label) || { failed: 0, runs: 0 };
        r.runs += 1;
        if (!rec.passed) r.failed += 1;
        rows.set(rec.label, r);
      }
      box.append(el("h3", { text: "Find what breaks it" }));
      const ul = el("ul", { class: "tf-rows" });
      for (const [k, r] of rows) {
        const c = (info?.changes || []).find((x) => x.key === k);
        ul.append(el("li", { text: `${c ? c.name : k}, ${r.failed} of ${r.runs} failed so far` }));
      }
      box.append(ul);
      return;
    }
    if (!found) return;
    box.append(el("h3", { text: "Find what breaks it" }));
    if (found.gate) box.append(el("p", { class: "fail", text: found.gate }));
    const ul = el("ul", { class: "tf-rows" });
    const canWatch = !!info?.field && !running;
    for (const row of found.find_what_breaks || []) {
      const li = el("li", { class: row.failed ? "" : "zero" });
      // The change, how many runs failed and how far off they ended, what to try, and
      // the failing run that ended farthest off.
      const line = el("div", { class: "tf-line" });
      line.append(el("span", { class: "tf-name", text: `${row.name}, ${row.failed} of ${row.runs} failed` + (row.far_text ? `. ${row.far_text}.` : "") }));
      const worst = row.watch != null ? (row.records || []).find((r) => r.index === row.watch) : null;
      if (worst)
        line.append(
          el("button", {
            class: "tf-watch",
            text: "Watch",
            disabled: !canWatch,
            title: canWatch ? `Plays run ${worst.index}, the failed run that ended farthest off, in the Program tab` : "",
            "aria-label": `Watch ${row.name} run ${worst.index}`,
            onclick: () => watch(worst),
          })
        );
      li.append(line);
      if (row.tip) li.append(el("p", { class: "tf-tip", text: row.tip }));
      const det = el("details");
      det.append(el("summary", { text: `All ${plural(row.runs, "run", "runs")}` }));
      const runs = el("div", { class: "test-cells" });
      for (const rec of row.records || []) {
        const sel = detail && detail.label === rec.label && detail.index === rec.index;
        runs.append(
          el("button", {
            class: "test-cell" + (rec.passed ? " pass" : " fail") + (sel ? " sel" : ""),
            text: `Run ${rec.index} ${rec.passed ? "Pass" : "Fail"}`,
            title: [endText(rec), offText(rec)].filter(Boolean).join(". "),
            onclick: () => showDetail(rec),
          })
        );
        if (sel) det.open = true;
      }
      det.append(runs);
      li.append(det);
      ul.append(li);
    }
    for (const row of found.not_run || []) ul.append(el("li", { class: "zero", text: row.text }));
    box.append(ul);
  }

  // --- messages -------------------------------------------------------------------------------

  S.handlers.push((msg) => {
    switch (msg.type) {
      case "tests":
        info = msg;
        files = msg.files || [];
        if (wantPick && files.some((f) => f.name === wantPick)) {
          const w = wantPick;
          wantPick = null;
          pick(w);
          break;
        }
        if (picked && !files.some((f) => f.name === picked)) {
          picked = null;
          report = found = detail = null;
        }
        if (!picked && files.length) pick(files[0].name);
        else {
          renderList();
          renderForm();
          renderHead();
          if (!files.length) renderReport();
        }
        break;
      case "test_made":
        wantPick = msg.name;
        if (files.some((f) => f.name === msg.name)) {
          wantPick = null;
          pick(msg.name);
        }
        setTimeout(() => $("tf-title")?.focus(), 0);
        break;
      case "test_report":
        if (msg.name !== picked || (running && !running.find)) break;
        report = msg.report;
        found = msg.find;
        renderReport();
        renderHead();
        break;
      case "test_started":
        started(msg);
        break;
      case "test_result":
        result(msg);
        break;
      case "test_done":
        clearInterval(clock);
        running = null;
        if (msg.name === picked) {
          report = msg.report;
          found = null;
        }
        live = new Map();
        renderList();
        renderHead();
        renderForm();
        renderReport();
        if (report)
          $("test-status").textContent =
            `Done in ${Math.round(report.elapsed_seconds)} s.` +
            (report.stopped_text ? ` ${report.stopped_text}.` : report.gate && !report.compare ? " The random runs didn't run, because the perfect run failed." : "");
        break;
      case "test_found":
        clearInterval(clock);
        running = null;
        if (msg.name === picked) found = msg.find;
        live = new Map();
        renderList();
        renderHead();
        renderForm();
        renderReport();
        $("test-status").textContent = `Done in ${Math.round(found?.elapsed_seconds || 0)} s.`;
        break;
      case "test_error":
        if (msg.ended || !running) {
          clearInterval(clock);
          if (msg.ended) running = null;
          live = new Map();
          renderList();
          renderHead();
          renderForm();
        }
        $("test-status").textContent = msg.message;
        break;
    }
  });

  if (document.querySelector('[data-tab="tests"]')?.getAttribute("aria-selected") === "true") onTab("tests");
}
