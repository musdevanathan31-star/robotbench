// Tests tab: lists the project's test files and runs one with robotbench.testing on the server.
// Message format: src/robotbench/studio/tests_tab.py.

const S = window.studio;
const $ = (id) => document.getElementById(id);

if (S) setup();

function setup() {
  const send = (m) => S.send(m);
  let files = [];
  let picked = null; // test file name
  let running = null; // {name, total, done, t0}
  let clock = null;

  function onTab(name) {
    if (name === "tests") send({ type: "tests_list" });
  }
  S.onTab.push(onTab);

  function renderList() {
    const ul = $("tests-list");
    ul.innerHTML = "";
    $("tests-none").hidden = files.length > 0;
    for (const f of files) {
      const li = document.createElement("li");
      li.className = "row click" + (f.name === picked ? " sel" : "");
      const title = document.createElement("div");
      title.textContent = f.title;
      const sub = document.createElement("div");
      sub.className = f.error ? "fail" : "muted";
      sub.textContent = f.error ? f.error : f.last ? lastText(f.last.summary) : `${f.name}, not run yet`;
      li.append(title, sub);
      li.onclick = () => pick(f.name);
      ul.appendChild(li);
    }
  }

  function lastText(s) {
    if (!s) return "Ran before";
    const parts = [];
    if (s.perfect) parts.push(`Perfect conditions ${s.perfect.passed ? "passed" : "failed"}`);
    if (s.random) parts.push(`${s.random.passed} of ${s.random.runs} passed`);
    return parts.join(", ");
  }

  function pick(name) {
    picked = name;
    const f = files.find((x) => x.name === name);
    $("test-title").textContent = f ? f.title : name;
    if (f && f.runs != null && !running) $("test-runs").value = f.runs;
    $("test-run").disabled = !f || !!f.error || !!running;
    if (!running) {
      $("test-cells").innerHTML = "";
      $("test-status").textContent = f && f.last ? `Last report in reports/${f.last.folder}` : "";
      showSummary(f && f.last ? f.last.summary : null, null);
    }
    renderList();
  }

  $("test-run").onclick = () => {
    if (!picked || running) return;
    const runs = Math.max(0, parseInt($("test-runs").value, 10) || 0);
    send({ type: "test_run", name: picked, runs });
  };
  $("test-stop").onclick = () => {
    send({ type: "test_stop" });
    $("test-status").textContent = "Stopping after the runs already going";
  };

  function cellFor(rec) {
    const id = rec.label === "perfect" ? "test-cell-perfect" : `test-cell-${rec.index}`;
    return document.getElementById(id);
  }

  function started(msg) {
    running = { name: msg.name, total: msg.total, done: 0, t0: performance.now() };
    $("test-run").disabled = true;
    $("test-stop").hidden = false;
    const box = $("test-cells");
    box.innerHTML = "";
    showSummary(null, null);
    const p = document.createElement("div");
    p.className = "test-cell perfect";
    p.id = "test-cell-perfect";
    p.textContent = "Perfect conditions";
    box.appendChild(p);
    for (let i = 1; i < msg.total; i++) {
      const c = document.createElement("div");
      c.className = "test-cell";
      c.id = `test-cell-${i}`;
      c.textContent = `Run ${i}`;
      box.appendChild(c);
    }
    clearInterval(clock);
    clock = setInterval(status, 1000);
    status();
  }

  function status() {
    if (!running) return;
    const s = Math.round((performance.now() - running.t0) / 1000);
    let text = `${running.done} of ${running.total} runs finished, ${s} s so far`;
    if (running.done > 0 && running.done < running.total) {
      const left = Math.round((s / running.done) * (running.total - running.done));
      text += `, about ${left} s left`;
    }
    $("test-status").textContent = text;
  }

  function result(msg) {
    if (!running) return;
    running.done += 1;
    const c = cellFor(msg);
    if (c) {
      c.classList.add(msg.passed ? "pass" : "fail");
      const head = msg.label === "perfect" ? "Perfect conditions" : `Run ${msg.index}`;
      c.textContent = `${head} ${msg.passed ? "Pass" : "Fail"}`;
      c.title = msg.error
        ? msg.error
        : msg.end
          ? `Ended at ${Math.round(msg.end.x_mm)}, ${Math.round(msg.end.y_mm)} mm` + (msg.score != null ? `, score ${msg.score}` : "")
          : "";
    }
    status();
  }

  function finished(msg) {
    clearInterval(clock);
    running = null;
    $("test-stop").hidden = true;
    $("test-status").textContent = (msg.stopped_text ? msg.stopped_text + ". " : "") + `Report saved in reports/${msg.folder}`;
    showSummary(msg.summary, msg);
    send({ type: "tests_list" });
    pickButtons();
  }

  function pickButtons() {
    const f = files.find((x) => x.name === picked);
    $("test-run").disabled = !f || !!f.error || !!running;
  }

  function showSummary(s, extra) {
    const out = $("test-summary");
    out.innerHTML = "";
    if (!s) return;
    const grid = document.createElement("div");
    grid.className = "test-results";
    const box = (title, big, line) => {
      const d = document.createElement("div");
      d.className = "panel";
      const h = document.createElement("h3");
      h.textContent = title;
      const b = document.createElement("div");
      b.className = "test-big";
      b.textContent = big;
      d.append(h, b);
      if (line) {
        const l = document.createElement("div");
        l.className = "muted";
        l.textContent = line;
        d.appendChild(l);
      }
      return d;
    };
    if (s.perfect) grid.appendChild(box("Perfect conditions", s.perfect.text));
    if (s.random) {
      const sc = s.random.score;
      grid.appendChild(
        box("Random changes", s.random.text, sc ? `Score lowest ${sc.lowest}, middle ${sc.middle}, highest ${sc.highest}` : "")
      );
    }
    out.appendChild(grid);
    const ul = document.createElement("ul");
    ul.className = "test-checks";
    for (const c of s.checks || []) {
      const li = document.createElement("li");
      li.textContent = `${c.label}: ${c.passed} of ${c.runs} passed` + (c.skipped ? `, ${c.skipped} skipped` : "");
      ul.appendChild(li);
    }
    out.appendChild(ul);
    const lines = [];
    if (s.advice) lines.push(s.advice);
    if (extra && extra.waiting_for_physics && extra.waiting_for_physics.length)
      lines.push(`These changes have no effect until the physics supports them: ${extra.waiting_for_physics.join(", ")}.`);
    for (const n of (extra && extra.notes) || []) lines.push(n);
    for (const t of lines) {
      const p = document.createElement("p");
      p.className = "muted";
      p.textContent = t;
      out.appendChild(p);
    }
  }

  S.handlers.push((msg) => {
    switch (msg.type) {
      case "tests":
        files = msg.files || [];
        if (picked && !files.some((f) => f.name === picked)) picked = null;
        if (!picked && files.length) pick(files[0].name);
        else renderList();
        pickButtons();
        break;
      case "test_started":
        started(msg);
        break;
      case "test_result":
        result(msg);
        break;
      case "test_done":
        finished(msg);
        break;
      case "test_error":
        $("test-status").textContent = msg.message;
        if (!msg.ended) break;
        clearInterval(clock);
        running = null;
        $("test-stop").hidden = true;
        pickButtons();
        break;
    }
  });

  if (document.querySelector('[data-tab="tests"]')?.getAttribute("aria-selected") === "true") onTab("tests");
}
