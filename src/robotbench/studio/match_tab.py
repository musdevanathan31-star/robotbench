"""The Match tab on the server: match plans, running a match, and saved match results.

Plans are ``matches/*.yaml`` (``studio.match``). A match runs with ``studio.matchrun`` in a
thread on the Program tab's field world, and its result goes to
``results/<date>-<time>-<plan>/``. The message format is in docs/build/match.md.
"""

from __future__ import annotations

import asyncio
import contextlib
from pathlib import Path

from robotbench.studio import field, live, matchrun, program_tab
from robotbench.studio import match as plans
from robotbench.studio import project as projects

MESSAGES = {
    "match_list",
    "match_open",
    "match_save",
    "match_new",
    "match_delete",
    "match_run",
    "match_stop",
    "match_result",
}
PUMP_S = 1 / 20
KEEP_ROBOTS = 4


class MatchTab:
    def __init__(self, sess):
        self.sess = sess
        self.run: matchrun.MatchRun | None = None
        self.next_run = 1
        self._robots: dict[tuple, live.Robot] = {}
        self._pump: asyncio.Task | None = None

    @property
    def root(self) -> Path:
        return self.sess.project.root

    @property
    def program(self) -> program_tab.ProgramTab:
        return program_tab.tab_for(self.sess)

    @property
    def running(self) -> bool:
        return self.run is not None and self.run.state != "done"

    async def send(self, msg: dict) -> None:
        if self.sess.owner is not None:
            await self.sess.owner.send(msg)

    async def handle(self, msg: dict) -> None:
        kind = str(msg.get("type"))
        fn = getattr(self, "on_" + kind, None)
        if fn is None:
            return
        try:
            await fn(msg)
        except Exception as e:  # report every failure instead of dropping the message
            await self.send({"type": "match_error", "message": f"{kind} failed: {e}"})

    # environment and plans -------------------------------------------------------------

    def env(self):
        phys = self.program.physics_folder()
        if phys is None:
            return None
        from robotbench.environment.load import load

        return load(phys).env

    def info(self, plan: plans.MatchPlan) -> dict:
        from robotbench.testing.changes import CHANGES, LEVEL_NAMES, PRESETS

        env = self.env()
        positions = projects.read_positions(self.root)
        out: dict = {
            "positions": [
                {
                    "name": p["name"],
                    "area": p.get("area"),
                    "home": plans.home_of(env, p.get("area")),
                    "attachments": [
                        {"file": f, "name": plans.attachment_label(f)}
                        for f in plans.attachment_files(p)
                    ],
                    "program": p.get("program"),
                    # From the Program tab: where the robot starts, and a warning when it
                    # sticks out of the launch area.
                    "place": p.get("place"),
                    "warning": p.get("warning"),
                    "program_name": plans.program_label(p.get("program")),
                }
                for p in positions
            ],
            "problems": plans.problems(env, plan, positions, self.root),
            "timeline": plans.timeline(env, plan),
            "changes": [
                {
                    "key": c.key,
                    "name": c.name,
                    "description": c.description,
                    "available": c.available,
                    "shows": {LEVEL_NAMES[k]: v for k, v in c.shows.items()},
                }
                for c in CHANGES
            ],
            "presets": {k: {"name": n, "levels": lv} for k, (n, lv) in PRESETS.items()},
            "physics": matchrun.physics_ready(),
        }
        if env is None:
            out.update(environment=None, homes=[], docks=[], variants=[], equipment=[])
            return out
        names = {}
        for m in env.models:
            mission = next(
                (x for x in env.missions if x.id.lower() == (m.mission or "").lower()), None
            )
            names[m.id] = f"{mission.id} {mission.name}" if mission else m.name
        default = env.default_docks()
        team = field.project_docks(self.sess.project.settings, self.program.environment_path())
        out["environment"] = env.season
        out["homes"] = [
            {"id": h, "name": h.replace("home-", "").capitalize() + " home"}
            for h in (env.rules.home.sections or env.homes())
        ]
        out["docks"] = [
            {
                "id": d.id,
                "name": d.name,
                "model": (plan.docks or {}).get(d.id)
                or (team or {}).get(d.id)
                or default.get(d.id),
                "accepts": [{"id": a, "name": names.get(a, a)} for a in d.accepts],
            }
            for d in env.docks
        ]
        out["variants"] = [{"id": v.id, "name": v.name} for v in env.variants]
        out["variant"] = plan.variant or env.default_variant()
        out["equipment"] = [
            {"file": f, "name": plans.attachment_label(f).removesuffix(" attachment"), "home": h}
            for f, h in plans.equipment_homes(env, plan, positions).items()
        ]
        out["length"] = env.rules.match_seconds
        out["one_launch_area_points"] = env.rules.inspection.one_launch_area_points or 0
        return out

    async def on_match_list(self, msg: dict) -> None:
        await self.send(
            {
                "type": "match_plans",
                "plans": await asyncio.to_thread(plans.list_plans, self.root),
                "results": await asyncio.to_thread(matchrun.list_results, self.root),
                "running": self.running,
            }
        )

    async def _send_plan(self, file: str, plan: plans.MatchPlan | None = None) -> None:
        if plan is None:
            plan = await asyncio.to_thread(plans.read_plan, self.root, file)
        info = await asyncio.to_thread(self.info, plan)
        await self.send({"type": "match_plan", "file": file, "plan": plan.to_dict(), "info": info})

    async def on_match_open(self, msg: dict) -> None:
        file = Path(str(msg.get("file") or "")).name
        if not plans.plan_path(self.root, file).exists():
            await self.send({"type": "match_error", "message": f"There's no plan called {file}."})
            return
        await self._send_plan(file)

    async def on_match_save(self, msg: dict) -> None:
        file = Path(str(msg.get("file") or "")).name
        plan = plans.MatchPlan.from_dict(msg.get("plan") or {}, Path(file).stem)
        await asyncio.to_thread(plans.write_plan, self.root, file, plan)
        await self._send_plan(file, plan)

    async def on_match_new(self, msg: dict) -> None:
        name = str(msg.get("name") or "New match").strip() or "New match"
        file = plans.free_file(self.root, name)
        env = self.env()
        plan = plans.MatchPlan(name)
        if env is not None:
            team = field.project_docks(self.sess.project.settings, self.program.environment_path())
            plan.docks = dict(team or {})
        await asyncio.to_thread(plans.write_plan, self.root, file, plan)
        await self.on_match_list({})
        await self._send_plan(file, plan)

    async def on_match_delete(self, msg: dict) -> None:
        """Move a plan file to the project's .trash folder."""
        file = Path(str(msg.get("file") or "")).name
        p = plans.plan_path(self.root, file)
        if p.exists():
            trash = self.root / projects.TRASH
            trash.mkdir(exist_ok=True)
            p.replace(trash / p.name)
        await self.on_match_list({})

    async def on_match_result(self, msg: dict) -> None:
        folder = Path(str(msg.get("folder") or "")).name
        result = await asyncio.to_thread(matchrun.read_result, self.root, folder)
        await self.send({"type": "match_result", "folder": folder, "result": result})

    # running ---------------------------------------------------------------------------

    def _robot_for(self, attachments: tuple) -> live.Robot:
        key = (self.program._robot_key(), attachments)
        rob = self._robots.get(key)
        if rob is None:
            rob = live.load_robot(
                self.sess.project.robot,
                self.sess.catalog,
                self.sess.meshes,
                attachments,
                self.root,
            )
            rob.key = key
            while len(self._robots) >= KEEP_ROBOTS:
                self._robots.pop(next(iter(self._robots)))
            self._robots[key] = rob
        return rob

    async def on_match_run(self, msg: dict) -> None:
        if self.running:
            await self.send({"type": "match_error", "message": "A match is already running."})
            return
        prun = self.program.run
        if prun is not None and prun.state != "done":
            await self.send(
                {
                    "type": "match_error",
                    "message": "A run is going in the Program tab. Stop it, then run the match.",
                }
            )
            return
        missing = matchrun.physics_ready()
        phys = self.program.physics_folder()
        if missing or phys is None:
            await self.send(
                {
                    "type": "match_error",
                    "message": missing or "This project has no field, so a match can't run.",
                }
            )
            return
        file = Path(str(msg.get("file") or "")).name
        plan = await asyncio.to_thread(plans.read_plan, self.root, file)
        if not plan.launches:
            await self.send({"type": "match_error", "message": "The plan has no launches."})
            return
        positions = projects.read_positions(self.root)
        mat = await asyncio.to_thread(self.program.field_mat)
        run_id = self.next_run
        self.next_run += 1
        mr = matchrun.MatchRun(
            self.root,
            file,
            plan,
            positions,
            phys,
            self._robot_for,
            self.program.field_sim,
            lambda rob: field.reference(rob.asm, rob.mech),
            field_mat=mat,
            run_id=run_id,
        )
        self.run = mr
        await self.send(
            {
                "type": "match_started",
                "run": run_id,
                "file": file,
                "name": plan.name,
                "length": mr.length,
                "launches": [
                    {"n": r.n, "position": r.position, "program": r.program, "change_s": r.change_s}
                    for r in mr._records()
                ],
            }
        )
        mr.begin()
        self._pump = asyncio.create_task(self._pump_match(mr))

    async def on_match_stop(self, msg: dict) -> None:
        if self.run is not None:
            self.run.stop()

    async def _pump_match(self, mr: matchrun.MatchRun) -> None:
        told = ""
        announced: set[int] = set()
        sent: dict[int, int] = {}
        done_sent: set[int] = set()
        while True:
            await asyncio.sleep(PUMP_S)
            finished = mr.state == "done"
            if mr.status != told:
                told = mr.status
                await self.send({"type": "match_status", "run": mr.run_id, "text": told})
            for rec in list(mr.launches):
                run = rec.run
                if run is None:
                    continue
                if rec.n not in announced and (run.frames or run.state == "done"):
                    announced.add(rec.n)
                    started = run.started_message()
                    await self.send(
                        {
                            "type": "match_launch",
                            "run": mr.run_id,
                            "n": rec.n,
                            "start_s": rec.start_s,
                            "instances": started["instances"],
                            "field": started.get("field"),
                            "floor_y": started["floor_y"],
                        }
                    )
                if rec.n not in announced:
                    continue
                frames = run.take_frames(sent.get(rec.n, 0))
                if frames:
                    sent[rec.n] = sent.get(rec.n, 0) + len(frames)
                    out = []
                    for f in frames:
                        g = {k: f[k] for k in ("t", "g", "f", "fg", "ev") if k in f}
                        g["mt"] = round(rec.start_s + f["t"], 3)
                        out.append(g)
                    await self.send(
                        {"type": "match_frames", "run": mr.run_id, "n": rec.n, "frames": out}
                    )
                if rec.kind and rec.n not in done_sent and run.state == "done":
                    done_sent.add(rec.n)
                    await self.send(
                        {
                            "type": "match_launch_done",
                            "run": mr.run_id,
                            "n": rec.n,
                            "kind": rec.kind,
                            "text": rec.text,
                            "seconds": rec.seconds,
                            "tokens": mr.tokens.left,
                        }
                    )
            if finished:
                break
        folder = None
        if mr.result is not None:
            with contextlib.suppress(Exception):
                folder = (await asyncio.to_thread(mr.save)).name
            await asyncio.to_thread(self._measure, mr)
        await self.send(
            {
                "type": "match_done",
                "run": mr.run_id,
                "folder": folder,
                "result": mr.result,
                "error": mr.error,
            }
        )
        await self.on_match_list({})

    def _measure(self, mr: matchrun.MatchRun) -> None:
        """Write each launch's program time from this match into the plan."""
        try:
            plan = plans.read_plan(self.root, mr.file)
        except Exception:  # the plan was deleted while the match ran
            return
        by = {r.position: r for r in mr.launches if r.kind not in ("", "not-run", "error")}
        changed = False
        for row in plan.launches:
            rec = by.get(row.position)
            if rec is not None and rec.kind != "match-end":
                row.seconds = round(rec.seconds, 1)
                row.measured = True
                changed = True
            if rec is not None:
                row.ends_away = rec.kind == "interrupted"
                row.starts_outside = bool(rec.start_problems)
        if changed:
            plans.write_plan(self.root, mr.file, plan)


def tab_for(sess) -> MatchTab:
    tab = getattr(sess, "match_tab", None)
    if tab is None:
        tab = MatchTab(sess)
        sess.match_tab = tab
    return tab


async def handle(sess, client, msg: dict) -> None:
    if client is not sess.owner:
        await client.send({"type": "locked", "message": "This project is open in another tab."})
        return
    await tab_for(sess).handle(msg)
