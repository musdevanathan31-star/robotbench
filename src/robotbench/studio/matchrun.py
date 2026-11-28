"""Running a whole match on one field: the launches of a plan one after another.

The field state carries over between launches. Before each launch the robot is set down at
the launch's start position with that launch's attachments (``FieldSim.use_robot``, which
is ``FieldWorld.place_robot`` with attachments). A launch ends when the robot and everything
it touches are completely in a home section after it has left home
(``rules.launch_ended``), or when its program ends. A program that ends with the robot
outside home is an interruption (``rules.interrupt``), which costs a precision token unless
it's the last launch set to stop in place. The match clock is program time plus the change
time before each launch, up to the environment's match length. At the end the field is
scored with ``scoring.score``.

The physics API this needs is checked by ``physics_ready``: ``FieldWorld.place_robot`` with
attachments, ``reset`` with docks and variant, ``origin_pose``, ``field_body_poses``,
``robot_boxes`` and ``robot_areas`` for the home checks, and ``move_body`` and
``remove_body`` for the referee.
"""

from __future__ import annotations

import json
import math
import os
import re
import threading
import time
import traceback
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path

import numpy as np

from robotbench.environment import rules
from robotbench.studio import live
from robotbench.studio import match as plans

CHECK_EVERY = 0.1  # simulated seconds between home checks
PRESS_S = 0.15  # how long a start button or force sensor press lasts
LEFT_MM = 30.0  # how far the robot moves from its start before it has left home
RESULTS = "results"
DEBUG = bool(os.environ.get("ROBOTBENCH_MATCH_DEBUG"))


def physics_ready() -> str | None:
    """None when FieldWorld has the methods a match needs, or what's missing."""
    try:
        import inspect

        from robotbench.physics.field import FieldWorld
    except Exception as e:  # no MuJoCo
        return f"The app can't load the field: {e}"
    missing = [
        n
        for n in (
            "place_robot",
            "origin_pose",
            "field_body_poses",
            "set_mat",
            "robot_boxes",
            "robot_areas",
            "move_body",
            "remove_body",
        )
        if not hasattr(FieldWorld, n)
    ]
    place = getattr(FieldWorld, "place_robot", None)
    if place is not None and "attachments" not in inspect.signature(place).parameters:
        missing.append("place_robot(attachments=)")
    if "docks" not in inspect.signature(FieldWorld.reset).parameters:
        missing.append("reset(docks=)")
    if missing:
        return (
            "Matches can't run in this version of the app yet. Missing: " + ", ".join(missing) + "."
        )
    return None


def field_changes_for(levels: dict[str, str] | None):
    """FieldWorld random changes for the Random changes panel's settings (change key ->
    off, a-little or a-lot), and the names of the changes that are on but have no effect in
    the field simulation yet."""
    from robotbench.physics.field import RandomChanges
    from robotbench.testing.changes import BY_KEY, OFF

    levels = levels or {}

    def n(key: str) -> dict | None:
        lv = levels.get(key, OFF)
        return None if lv == OFF else BY_KEY[key].numbers[lv]

    ch = RandomChanges()
    if v := n("start_position"):
        ch.start_xy_mm, ch.start_heading_deg = v["distance_mm"], v["heading_deg"]
    if v := n("mission_models"):
        ch.model_xy_mm, ch.model_heading_deg = v["distance_mm"], v["heading_deg"]
    if v := n("dusty_wheels"):
        ch.tire_grip = v["grip"]
    if v := n("one_wheel_slips"):
        ch.one_tire_loss = v["less"]
    if v := n("table_not_level"):
        ch.tilt_deg = v["tilt_deg"]
    if v := n("low_battery"):
        ch.motor_scale = v["level"]
    if v := n("wobbly_gears"):
        lo, hi = v["backlash_mm"]
        ch.backlash_mm = (lo, hi)
    if v := n("worn_tires"):
        ch.wheel_radius_scale = 1.0 - v["smaller"]
    waiting = [
        BY_KEY[k].name
        for k in ("dusty_mat", "bumpy_mat", "room_light", "bendy_beams")
        if levels.get(k, OFF) != OFF
    ]
    return ch, waiting


# --- one launch ----------------------------------------------------------------------------


class LaunchEnded(live.RunStopped):
    """Raised in the launch's thread when the robot is back in home."""


class MatchWorld(live.RunWorld):
    """The field as the last launch left it, with the launch's robot already set down."""

    def __init__(self, robot: live.Robot, sim: live.FieldSim, start: live.Start, seed: int):
        self.robot = robot
        self.start = start
        self.field = sim
        self.dynamic = True
        self.seed = seed
        self.drawn = sim.world.drawn_values()
        self.events = []
        # The field's clock runs on through the match, and a launch's lines count from 0.
        self.event_t0 = float(sim.world.time)
        self.hub_world = sim.world
        self.environment = sim.world.env
        self._extra = np.eye(4)


class LaunchRun(live.LiveRun):
    """One launch of a match: a LiveRun that steps the shared field and stops when the robot
    is back in home."""

    def __init__(self, *a, env=None, area: str = "", press: list | None = None, **kw):
        super().__init__(*a, **kw)
        self.env = env
        self.area = area
        self._start_xy = None
        self.launch_problems: list[str] = []
        self.left_home = False
        self.ended_in: str | None = None
        self._next_check = 0.0
        # (time s, button or "force", down)
        self.presses = sorted(press or [], key=lambda p: p[0])

    def make_world(self) -> live.RunWorld:
        return MatchWorld(self.robot, self.field_sim, self.start, self.seed)

    def _prepare(self) -> None:
        super()._prepare()
        # A new hub starts its motors at 0, and the field's motor joints are where the last
        # launch left them, so the motors start from the joint angles.
        w = self.world.hub_world
        for m in self.hub.motors.values():
            try:
                a, _ = w.motor_angle(m.part_id)
            except KeyError:  # a motor the field world doesn't drive
                continue
            m.position = m.measured = a

    def robot_boxes(self) -> list:
        """The robot and everything it touches, as boxes for the home rules."""
        return robot_boxes(self.world.hub_world)

    def _after_tick(self) -> None:
        super()._after_tick()
        hub = self.hub
        t = hub.time
        while self.presses and self.presses[0][0] <= t + 1e-9:
            _, what, down = self.presses.pop(0)
            if what == "force":
                port = next((p for p, s in hub.sensors.items() if s.kind == "force"), None)
                if port is not None:
                    hub.sensors[port].forced = 50 if down else None
            elif down:
                hub.buttons = set(hub.buttons) | {what}
            else:
                hub.buttons = set(hub.buttons) - {what}
        if self.env is None or t < self._next_check - 1e-9:
            return
        self._next_check = t + CHECK_EVERY
        w = self.world.hub_world
        st = home_now(w, self.env)
        here = np.array(w.pose_of("robot")[:2])
        if self._start_xy is None:
            # A robot set down partly over the home line settles a few millimeters, so it
            # has left home only once it's partly outside and has moved away from its start.
            self._start_xy = here
            if self.area:
                # One box per robot part, then what the robot touches, so a launch-area
                # warning names the part that's outside (FieldWorld.robot_part_boxes).
                w = self.world.hub_world
                parts = getattr(w, "robot_part_boxes", None)
                boxes = parts() if parts else self.robot_boxes()[:1]
                bad = [c for c in rules.launch_checks(self.env, self.area, boxes) if not c.ok]
                self.launch_problems = [c.text for c in bad]
        if DEBUG and t < 0.5:
            print("home check", self.run_id, round(t, 2), st, here)
        if st.completely_in is None:
            if np.linalg.norm(here - self._start_xy) > LEFT_MM:
                self.left_home = True
            return
        home = st.completely_in if self.left_home else None
        if home is not None:
            self.ended_in = home
            self._frame(force=True)
            raise LaunchEnded()


def robot_boxes(world) -> list:
    """The robot and every mission model body or piece it touches now, as boxes on the mat
    (``FieldWorld.robot_boxes``)."""
    return world.robot_boxes()


def home_now(world, env) -> rules.HomeStatus:
    """Where the robot and everything it touches are against the home sections, from
    ``FieldWorld.robot_areas``, which reads only the robot and its contacts."""
    homes = list(env.rules.home.sections or env.homes())
    rel = world.robot_areas(homes)
    full = next((h for h in homes if rel.get(h) == "completely"), None)
    partly = [h for h in homes if rel.get(h, "outside") != "outside"]
    return rules.HomeStatus(full, partly, not partly)


def _and(items: list[str]) -> str:
    """ "a", "a and b", "a, b and c"."""
    return items[0] if len(items) == 1 else ", ".join(items[:-1]) + " and " + items[-1]


def set_arm_start(run: live.LiveRun, pos: dict) -> None:
    """A launch from a start position with an arm_start turns the arm there before its
    program starts, as the Program tab does (``missionrun.start_arm``)."""
    from robotbench.studio.missionrun import arm_start_of

    up = arm_start_of(pos)
    if up is not None:
        run.meta["arm_start"] = up


def press_plan(row: plans.LaunchRow) -> list:
    """The button or force sensor presses that start the launch's program."""
    if row.starts == "center":
        seq = ["center"]
    elif row.starts == "buttons":
        seq = list(row.buttons) or ["center"]
    elif row.starts == "force":
        seq = ["force"]
    else:
        return []
    out, t = [], 0.1
    for b in seq:
        out += [(t, b, True), (t + PRESS_S, b, False)]
        t += 2 * PRESS_S
    return out


# --- the match -----------------------------------------------------------------------------


@dataclass
class LaunchRecord:
    n: int
    position: str
    program: str
    area: str
    home: str | None
    comes_back_to: str
    change_s: float
    start_s: float = 0.0  # match clock when the program started
    seconds: float = 0.0  # program time
    kind: str = ""  # home, interrupted, stopped, match-end, error, not-run
    text: str = ""
    token_lost: bool = False
    back_in: str | None = None
    events: list[str] = field(default_factory=list)  # event lines, "Hit M07 ... at 12.4 s"
    start_problems: list[str] = field(default_factory=list)  # launch area checks that failed
    run: LaunchRun | None = None


@dataclass
class MatchRun:
    """A whole match in a thread. ``robot_for(attachments)`` loads the robot with those
    attachments (a ``live.attachment_key``), and ``sim_for(robot)`` gives the project's
    FieldSim with that robot on it. Both run in the match's thread."""

    root: Path
    file: str
    plan: plans.MatchPlan
    positions: list[dict]
    physics: Path
    robot_for: object
    sim_for: object
    reference_for: object
    field_mat: object = None
    seed: int | None = None
    run_id: int = 0
    launches: list[LaunchRecord] = field(default_factory=list)
    state: str = "preparing"  # preparing, running, done
    status: str = ""
    result: dict | None = None
    folder: str | None = None
    error: str | None = None

    def __post_init__(self):
        from robotbench.environment.load import load

        self.lock = threading.Lock()
        self.stopping = False
        self.current: LaunchRecord | None = None
        self.loaded = load(self.physics)
        self.env = self.loaded.env
        if self.seed is None:
            self.seed = int(np.random.default_rng().integers(2**31))
        self.levels = (self.plan.random_changes or {}).get("levels") or {}
        self.changes, self.waiting = field_changes_for(self.levels)
        self.random_on = any(v != "off" for v in self.levels.values())
        self.tokens = rules.Tokens(self.env)
        self.events: list = []
        self.clock = 0.0
        self.notes: list[str] = []
        self.stopped_text: str | None = None
        self.by_launch: list[dict[str, int]] = []
        self.thread: threading.Thread | None = None

    @property
    def length(self) -> float:
        return float(self.env.rules.match_seconds)

    def begin(self) -> None:
        self.thread = threading.Thread(target=self._main, name=f"match-{self.run_id}", daemon=True)
        self.thread.start()

    def stop(self) -> None:
        self.stopping = True
        cur = self.current
        if cur is not None and cur.run is not None:
            cur.run.stop()

    # the match's thread --------------------------------------------------------------------

    def _records(self) -> list[LaunchRecord]:
        by = {p["name"]: p for p in self.positions}
        n = len(self.plan.launches)
        out = []
        for i, row in enumerate(self.plan.launches, 1):
            pos = by.get(row.position) or {}
            out.append(
                LaunchRecord(
                    n=i,
                    position=row.position,
                    program=str(pos.get("program") or ""),
                    area=str(pos.get("area") or ""),
                    home=plans.home_of(self.env, pos.get("area")),
                    comes_back_to=plans.comes_back(self.env, row, pos, i == n),
                    change_s=row.change_s if i > 1 else 0.0,
                )
            )
        return out

    def _main(self) -> None:
        try:
            self._run_launches()
        except Exception as e:  # report every failure to the page
            traceback.print_exc()
            self.error = f"The match failed: {e}"
        try:
            self.result = self._result()
        except Exception as e:
            traceback.print_exc()
            self.error = self.error or f"The match couldn't be scored: {e}"
        self.state = "done"

    def _run_launches(self) -> None:
        from robotbench.studio.programs import read_program

        self.launches = self._records()
        by = {p["name"]: p for p in self.positions}
        robot_at: str | None = None
        sim = None
        for rec, row in zip(self.launches, self.plan.launches, strict=True):
            if self.stopping:
                rec.kind, rec.text = "not-run", "Not run, the match was stopped"
                continue
            if rec.n > 1:
                self.clock += rec.change_s
                if sim is not None:
                    # The field comes to rest while the team changes attachments: a piece
                    # the robot pushed just before it got home stops sliding.
                    self.status = f"Changing attachments for launch {rec.n}"
                    sim.world.settle_field(rec.change_s)
                    sim.world.events()
            left = self.length - self.clock
            if left < 0.5:
                rec.kind, rec.text = "not-run", "Not run, the match time was used up"
                continue
            if robot_at is not None and robot_at != rec.home:
                where = (
                    "stopped in place"
                    if robot_at == "stop"
                    else (f"came back to {rules._section_word(robot_at)}")
                )
                self.stopped_text = (
                    f"Launch {rec.n} couldn't start. It needs the "
                    f"{rules._section_word(rec.area)}, and the robot {where}."
                )
                rec.kind, rec.text = "not-run", self.stopped_text
                for later in self.launches[rec.n :]:
                    later.kind, later.text = "not-run", "Not run"
                break
            pos = by.get(row.position) or {}
            self.current = rec
            self.status = f"Loading the robot for launch {rec.n}"
            rob = self.robot_for(live.attachment_key(pos.get("attachments"), pos.get("pieces")))
            ref = self.reference_for(rob)
            from robotbench.studio.field import start_from_mat

            start = start_from_mat(
                float(pos.get("x") or 0),
                float(pos.get("y") or 0),
                float(pos.get("heading") or 0),
                ref,
            )
            if sim is None:
                self.status = "Building the field. The first match takes about a minute."
                sim = self.sim_for(rob)
                w = sim.world
                if w.env.mat is None and self.field_mat is not None:
                    w.set_mat(self.field_mat)
                sim.use_robot(rob)
                w.reset(
                    self.seed,
                    self.changes,
                    start=sim.pose_for(start),
                    docks=self.plan.docks or None,
                    variant=self.plan.variant,
                )
                if self.plan.referee == "random":
                    self._referee_setup(w)
                sim.place_extras(rob)
                w.forget_poses()
                w.events()
                self.drawn = w.drawn_values()
            else:
                self.status = f"Setting the robot down for launch {rec.n}"
                sim.use_robot(rob, sim.pose_for(start))
                # This launch's equipment and team pieces go next to the robot. Those of
                # earlier launches stay where the robot left them.
                sim.place_extras(rob)
            self.sim = sim
            try:
                text = read_program(self.root, rec.program) if rec.program else None
            except Exception as e:
                text = None
                self.notes.append(f"Launch {rec.n}: {e}")
            if text is None:
                rec.kind, rec.text = "error", "No program, so the robot stayed in home"
                robot_at = rec.home
                continue
            prog = live.Program(
                rec.program, text["kind"], text.get("text", ""), text.get("workspace")
            )
            settings = live.Settings(
                physics=True,
                seconds=left,
                mat="field",
                random_changes=self.random_on,
                speed=0.0,
                seed=self.seed,
            )
            run = LaunchRun(
                rob,
                prog,
                settings,
                start,
                run_id=rec.n,
                field_sim=sim,
                field_mat=self.field_mat,
                env=self.env,
                area=rec.area,
                press=press_plan(row),
            )
            set_arm_start(run, pos)
            rec.run = run
            rec.start_s = self.clock
            self.status = f"Launch {rec.n} of {len(self.launches)}"
            self.state = "running"
            run.started_wall = time.perf_counter()
            run.thread = threading.current_thread()
            threading.Thread(target=run._watchdog, daemon=True).start()
            run._main()
            rec.start_problems = list(run.launch_problems)
            for text in run.launch_problems:
                text = re.sub(r"\s*\(robot\)$", "", text)
                # Whole cm, rounded up, as the Program tab measures: "by 51 mm" -> "by 6 cm".
                text = re.sub(
                    r"\bby (\d+) mm\b", lambda m: f"by {max(1, -(-int(m[1]) // 10))} cm", text
                )
                self.notes.append(f"Launch {rec.n} started {text[0].lower()}{text[1:]}.")
            self.events += list(run.world.events) if run.world is not None else []
            with run.lock:
                rec.events = [
                    plans.event_words(text) for f in run.frames for _t, text in f.get("ev", ())
                ]
            rec.seconds = run.result.seconds if run.result else 0.0
            self.clock = min(self.length, self.clock + rec.seconds)
            robot_at = self._ending(rec, run)
            self.by_launch.append(self._points_now())

    def _ending(self, rec: LaunchRecord, run: LaunchRun) -> str | None:
        """Work out how the launch ended, apply the token rule, and return the home section
        the robot is in for the next launch ("stop" when it stopped in place)."""
        r = run.result
        last = rec.n == len(self.launches)
        if run.ended_in is not None:
            rec.kind, rec.back_in = "home", run.ended_in
            rec.text = f"Back in {rules._section_word(run.ended_in)} at {rec.seconds:.1f} s"
            return run.ended_in
        if r is not None and r.reason == "error":
            self.notes.append(f"Launch {rec.n}: {r.message}")
        if self.stopping:
            rec.kind, rec.text = "stopped", "Stopped"
            return None
        if self.clock >= self.length - 1e-6:
            rec.kind, rec.text = "match-end", "The match ended during this launch"
            return None
        boxes = robot_boxes(run.world.hub_world)
        home = rules.home_status(self.env, boxes).completely_in
        if home is not None:
            rec.kind, rec.back_in = "home", home
            rec.text = (
                f"Back in {rules._section_word(home)} at {rec.seconds:.1f} s"
                if run.left_home
                else f"The program ended without leaving {rules._section_word(home)}"
            )
            return home
        stop = last and rec.comes_back_to == "stop"
        it = rules.interrupt(self.env, boxes, rec.seconds, last_launch_stop=stop)
        if not it.return_to and not it.token_lost:
            rec.kind, rec.text = "stop", "Stopped in place, no token lost"
            return "stop"
        rec.kind = "interrupted"
        rec.token_lost = it.token_lost
        self.tokens.apply(it)
        back = rec.comes_back_to if rec.comes_back_to in it.return_to else it.return_to[0]
        rec.back_in = back
        rec.text = (
            f"Interrupted outside home at {rec.seconds:.1f} s"
            + (", 1 token lost" if it.token_lost else "")
            + f". Back to {rules._section_word(back)}"
        )
        if self.env.rules.home.referee_takes_pieces and len(boxes) > 1:
            self._referee_takes(rec, run.world.hub_world, [b.name for b in boxes[1:]])
        return back

    # the referee ----------------------------------------------------------------------------

    def _model(self, name: str):
        mid = name.split(".", 1)[0]
        return next((m for m in self.env.models if m.id == mid), None)

    def body_label(self, name: str) -> str:
        """ "M04 katydid" for the body m04.katydid, the model's name for a whole model."""
        if name.startswith("piece:"):
            return "team piece " + name.split(":", 1)[1].replace("-", " ")
        m = self._model(name)
        if m is None:
            return name
        if "." not in name:
            return live.model_label(m)
        return f"{m.mission or m.id.upper()} {name.split('.', 1)[1]}"

    def _referee_setup(self, w) -> None:
        """Place the referee setup's pieces at random with ``FieldWorld.move_body``. A piece
        with ``choices`` goes to one of them, one with ``anywhere_mm`` moves up to that far
        from its spot, and ``turn_deg`` turns it. A turn of 180 degrees means it faces one
        way or the other, and a smaller one turns it by up to that much either way. Pieces
        with the same ``shuffle`` trade seats at random: each moves so that its ``seat``
        part lands where another piece's seat was, turned as that slot is, and a turn then
        goes about the seat. The draw comes from the match's seed."""
        rng = np.random.default_rng([self.seed, 7])
        moved, fixed = [], []
        names = set(w.owner_names())
        seats = self._seats(w, names)
        target: dict[str, str] = {}
        groups: dict[str, list[str]] = {}
        for piece in self.env.referee_setup:
            if piece.shuffle and piece.body in seats:
                groups.setdefault(piece.shuffle, []).append(piece.body)
        for bodies in groups.values():
            order = rng.permutation(len(bodies))
            target.update({b: bodies[int(i)] for b, i in zip(bodies, order, strict=True)})
        for piece in self.env.referee_setup:
            name = piece.body
            model = name if name in names else name.split(".", 1)[0]
            if model not in names:
                continue
            if piece.choices:
                ch = piece.choices[int(rng.integers(len(piece.choices)))]
                pose = tuple(float(v) for v in ch.at)
                how = f"went to {ch.name}"
            else:
                try:
                    x, y, h = w.pose_of(name if "." in name else model)
                except (KeyError, ValueError, StopIteration):
                    # A body that isn't loose has no pose of its own.
                    x, y, h = w.pose_of(model)
                parts = []
                if name in target and name in seats:
                    # Move by the seat: from this piece's slot to the one it drew. A 2x4
                    # plate fits its recess either way round, so the turn between the two
                    # slots is taken within 90 degrees.
                    sx, sy, sh = seats[name]
                    tx, ty, th = seats[target[name]]
                    d = (th - sh + 90.0) % 180.0 - 90.0
                    c, s = math.cos(math.radians(d)), math.sin(math.radians(d))
                    rx, ry = x - sx, y - sy
                    x, y, h = tx + c * rx - s * ry, ty + s * rx + c * ry, h + d
                    if target[name] != name:
                        parts.append(f"went to the {self.body_label(target[name])}'s spot")
                    cx, cy = tx, ty
                elif name in seats:
                    cx, cy = seats[name][0], seats[name][1]
                else:
                    cx, cy = x, y
                r = float(piece.anywhere_mm or 0) * math.sqrt(float(rng.random()))
                a = float(rng.random()) * 2 * math.pi
                turn = float(piece.turn_deg or 0)
                if abs(turn - 180) < 1e-6:
                    turn = 180.0 * int(rng.integers(2))
                elif turn:
                    turn = float(rng.uniform(-turn, turn))
                if turn:
                    c, s = math.cos(math.radians(turn)), math.sin(math.radians(turn))
                    x, y = cx + c * (x - cx) - s * (y - cy), cy + s * (x - cx) + c * (y - cy)
                pose = (x + r * math.cos(a), y + r * math.sin(a), h + turn)
                if r >= 0.5:
                    parts.append(f"moved {r:.0f} mm")
                if abs(turn) >= 0.5:
                    parts.append(f"turned {abs(turn):.0f} degrees")
                how = " and ".join(parts) or "stayed at its usual spot"
            try:
                w.move_body(name, pose, start=True)
            except (KeyError, ValueError):
                fixed.append(self.body_label(name))
                continue
            moved.append(f"Before the match, the {self.body_label(name)} {how}.")
        self.notes += moved
        if fixed:
            one = len(fixed) == 1
            self.notes.append(
                f"The app can't move the {_and(fixed)} on {'its' if one else 'their'} "
                f"own yet, so {'it' if one else 'they'} started at the usual spot."
            )

    def _seats(self, w, names: set[str]) -> dict[str, tuple[float, float, float]]:
        """Where each referee piece's ``seat`` part sits: x and y in mm and the heading in
        degrees of the part's long side, from ``part_poses``, which are in LDU and LDraw
        axes turned onto the field: x east, z north, -y up."""
        pieces = [p for p in self.env.referee_setup if p.seat and p.body.split(".")[0] in names]
        if not pieces or not hasattr(w, "part_poses"):
            return {}
        poses = w.part_poses()
        out = {}
        for p in pieces:
            m = poses.get(f"{p.body.split('.')[0]}/{p.seat}")
            if m is None:
                continue
            out[p.body] = (
                float(m[0, 3]) * 0.4,
                float(m[2, 3]) * 0.4,
                math.degrees(math.atan2(float(m[2, 0]), float(m[0, 0]))),
            )
        return out

    def _referee_takes(self, rec: LaunchRecord, w, touching: list[str]) -> None:
        """Rule 15: pieces the robot holds when it's interrupted go to the referee. A piece
        is a loose model's body, a loose piece split off a held model (``loose_bodies()``,
        such as m02.seed-1), a model whose Dual Lock or dock let go, or a team piece.
        ``FieldWorld.remove_body`` takes each one off the field."""
        released = {
            str(e.get("model"))
            for e in self.events
            if isinstance(e, dict) and e.get("kind") == "release"
        }
        split = set(w.loose_bodies()) if hasattr(w, "loose_bodies") else set()
        taken, stuck = [], []
        for name in touching:
            m = self._model(name)
            loose = (
                name.startswith("piece:")
                or name in split
                or (m is not None and (m.mount == "loose" or m.id in released))
            )
            if not loose or name in w.removed_bodies():
                continue
            try:
                w.remove_body(name)
            except (KeyError, ValueError):
                stuck.append(self.body_label(name))
                continue
            taken.append(self.body_label(name))
        if taken:
            self.notes.append(f"Launch {rec.n}: the referee took the {_and(taken)} off the field.")
        if stuck:
            self.notes.append(
                f"Launch {rec.n}: the robot held the {_and(stuck)} when it was interrupted. "
                "The app can't take a piece that's part of a larger model off the field yet, "
                "so it stayed."
            )

    # scoring and the result ----------------------------------------------------------------

    def _setup(self):
        from robotbench.environment.state import MatchSetup

        docks = self.env.default_docks() | dict(self.plan.docks or {})
        return MatchSetup(docks=docks, variant=self.plan.variant or self.env.default_variant())

    def _score(self):
        from robotbench.environment import scoring
        from robotbench.physics.fieldstate import field_events

        w = self.sim.world
        insp = self.inspection_points()
        return scoring.score(
            self.env,
            w.field_state(),
            field_events(self.events),
            self._setup(),
            self.tokens.left,
            insp,
        )

    def _points_now(self) -> dict[str, int]:
        try:
            return {m.id: m.points for m in self._score().missions}
        except Exception:  # the per-launch split is a convenience; the end score decides
            return {}

    def inspection_points(self) -> int:
        if not self.plan.one_launch_area:
            return 0
        return int(self.env.rules.inspection.one_launch_area_points or 0)

    def _scored_by(self, mid: str, final: int) -> int | None:
        """The launch that brought the mission to its final points."""
        if not final:
            return None
        prev = 0
        k = None
        for i, pts in enumerate(self.by_launch, 1):
            p = pts.get(mid, 0)
            if p != prev:
                k = i
            prev = p
        return k

    def _result(self) -> dict:
        when = datetime.now()
        sc = self._score() if getattr(self, "sim", None) is not None else None
        pt = self.env.rules.precision_tokens
        missions = []
        if sc is not None:
            for m in sc.missions:
                missions.append(
                    {
                        "id": m.id,
                        "name": m.name,
                        "points": m.points,
                        "launch": self._scored_by(m.id, m.points),
                        "zeroed": m.zeroed,
                        "not_scored": m.not_scored,
                        "conditions": [
                            {
                                "text": c.text,
                                "passed": c.passed,
                                "points": c.points,
                                "measured": c.measured,
                                "scored": c.scored,
                            }
                            for c in m.conditions
                        ],
                    }
                )
            missions.sort(key=lambda m: (m["points"] == 0, m["id"]))
            try:
                from robotbench.physics.fieldstate import field_events

                plans.explain_missions(
                    self.env,
                    self._setup(),
                    self.sim.world.field_state(),
                    field_events(self.events),
                    missions,
                )
            except Exception:  # the plain sentences are a convenience; the points stand
                traceback.print_exc()
        variant = self.plan.variant or self.env.default_variant()
        vname = next((v.name for v in self.env.variants if v.id == variant), variant)
        notes = list(self.notes)
        if self.waiting:
            one = len(self.waiting) == 1
            notes.append(f"{_and(self.waiting)} {'doesn' if one else 'don'}'t do anything yet.")
        for n in self.env.rules.notes:
            # The rulebook's "equipment" is the robot and its attachments; students say
            # "attachments" at the table.
            n = re.sub(r"\bEquipment that rests\b", "An attachment that rests", n)
            n = re.sub(
                r"\b([Ee])quipment\b",
                lambda m: m[1].replace("E", "A").replace("e", "a") + "ttachments",
                n,
            )
            notes.append(n)
        conditions = "random changes on" if self.random_on else "no random changes"
        vname = vname[:1].lower() + vname[1:] if vname else vname
        return {
            "result": 1,
            "plan": self.file,
            "name": self.plan.name,
            "heading": f"{self.plan.name}, {when.strftime('%I:%M %p').lstrip('0')}",
            "created": when.isoformat(timespec="seconds"),
            "details": ", ".join(
                x
                for x in (
                    f"{self.env.season}",
                    vname,
                    "models set up a little off"
                    if self.plan.referee == "random"
                    else "models set up exactly",
                    conditions,
                )
                if x
            ),
            "total": sc.total if sc else 0,
            "mission_points": sc.mission_points if sc else 0,
            "inspection_points": self.inspection_points(),
            "tokens": {
                "start": pt.start if pt else 0,
                "left": self.tokens.left,
                "points": self.tokens.points,
            },
            "interruptions": sum(1 for r in self.launches if r.kind == "interrupted"),
            "time_used": round(self.clock, 1),
            "length": self.length,
            "launches": [
                {
                    "n": r.n,
                    "position": r.position,
                    "program": r.program,
                    "area": r.area,
                    "start_s": round(r.start_s, 2),
                    "seconds": round(r.seconds, 2),
                    "change_s": r.change_s,
                    "kind": r.kind,
                    "text": r.text,
                    "token_lost": r.token_lost,
                    "events": r.events,
                    "replay": f"launch-{r.n}" if r.run is not None and r.run.frames else None,
                    "starts_outside": bool(r.start_problems),
                }
                for r in self.launches
            ],
            "missions": missions,
            "stopped": self.stopped_text,
            "error": self.error,
            "notes": notes,
            "random_changes": {
                "on": self.random_on,
                "levels": self.levels,
                "seed": self.seed,
                "drawn": getattr(self, "drawn", None),
            },
            "docks": self._setup().docks,
            "variant": variant,
            "referee": self.plan.referee,
        }

    def save(self) -> Path:
        """Write ``results/<date>-<time>-<plan>/result.json`` and one ``launch-N/trace.json``
        per launch, which the Program tab replays."""
        stamp = datetime.now().strftime("%Y-%m-%d-%H%M%S")
        base = Path(self.root) / RESULTS
        folder = base / f"{stamp}-{plans.slug(self.plan.name)}"
        n = 2
        while folder.exists():
            folder = base / f"{stamp}-{plans.slug(self.plan.name)}-{n}"
            n += 1
        folder.mkdir(parents=True)
        for r in self.launches:
            run = r.run
            if run is None or not run.frames:
                continue
            d = folder / f"launch-{r.n}"
            d.mkdir()
            with run.lock:
                frames = list(run.frames)
            trace = {
                "trace": 1,
                "started": run.started_message(),
                "frames": frames,
                "done": run.done_message(),
            }
            (d / "trace.json").write_text(
                json.dumps(trace, separators=(",", ":")), encoding="utf-8"
            )
        (folder / "result.json").write_text(json.dumps(self.result, indent=2), encoding="utf-8")
        self.folder = folder.name
        return folder


def list_results(root: Path, limit: int = 30) -> list[dict]:
    base = Path(root) / RESULTS
    out = []
    if not base.is_dir():
        return out
    for d in sorted(base.iterdir(), reverse=True):
        f = d / "result.json"
        if not f.is_file():
            continue
        try:
            r = json.loads(f.read_text(encoding="utf-8"))
        except (OSError, ValueError):
            continue
        out.append({"folder": d.name, "heading": r.get("heading"), "total": r.get("total")})
        if len(out) >= limit:
            break
    return out


def read_result(root: Path, folder: str) -> dict:
    f = Path(root) / RESULTS / Path(str(folder)).name / "result.json"
    return json.loads(f.read_text(encoding="utf-8"))
