"""Mechanism checks after placement, and the plain-text description of a model."""

from __future__ import annotations

from collections import Counter

import numpy as np

from technik.parts import connectors as cn
from technik.solve.collide import find_overlaps
from technik.solve.mechanism import Mechanism, analyze, body_speeds
from technik.tdl.assemble import Assembly
from technik.tdl.diagnostics import Diagnostic


def run_checks(asm: Assembly, collisions: bool = True) -> Mechanism | None:
    """Add E203, E301, E402, W507 and W508 diagnostics to the assembly. Returns the mechanism."""
    if not asm.placed():
        return None
    mech = analyze(asm)
    meshed = {frozenset((m.a, m.b)) for m in mech.meshes}
    for a, b, path in asm.meshes:
        if frozenset((a, b)) not in meshed:
            asm.diagnostics.append(Diagnostic("E203", path, _mesh_message(asm, a, b), None))
    for a, b, dist, need in mech.near_misses:
        if frozenset((a, b)) in {frozenset(x[:2]) for x in asm.meshes}:
            continue
        ta, tb = (asm.instances[x].part.gear.teeth for x in (a, b))
        asm.diagnostics.append(
            Diagnostic(
                "W507",
                asm.instances[b].path,
                f"{asm.instances[a].part.name} '{a}' and {asm.instances[b].part.name} '{b}' are "
                f"{dist / cn.STUD:.2f} studs apart; {ta} + {tb} teeth mesh at "
                f"{need / cn.STUD:.2f}.",
                "Move one axle, or use gears whose teeth add up to 16 times the spacing in studs.",
                asm.instances[b].line,
            )
        )
    for gid, off in _off_center_gears(asm, mech):
        inst = asm.instances[gid]
        asm.diagnostics.append(
            Diagnostic(
                "W508",
                inst.path,
                f"{inst.part.name} '{gid}' turns about an axis {off / cn.STUD:.2f} studs from "
                "its center, so it wobbles and can't stay in mesh.",
                "Mount a gear through its center hole, or with pins in opposite holes into "
                "holes that are centered on the shaft.",
                inst.line,
            )
        )
    for motor in _motors(asm):
        if not _motor_can_turn(mech, motor):
            inst = asm.instances[motor]
            asm.diagnostics.append(
                Diagnostic(
                    "E402",
                    inst.path,
                    f"Motor '{motor}' can't turn: the parts it drives are "
                    "locked, often by gears with conflicting ratios in a loop or by a gear "
                    "meshing with two gears on one axle.",
                    None,
                    inst.line,
                )
            )
    if collisions:
        for o in find_overlaps(asm, meshed):
            ia, ib = asm.instances[o.a], asm.instances[o.b]
            w = ", ".join(f"{v / cn.STUD:.1f}" for v in o.where)
            asm.diagnostics.append(
                Diagnostic(
                    "E301",
                    ib.path,
                    f"{ia.part.name} '{o.a}' and {ib.part.name} '{o.b}' overlap near ({w}) studs.",
                    "Check the holes and sides used to place them.",
                    ib.line,
                )
            )
    return mech


def _off_center_gears(asm: Assembly, mech: Mechanism) -> list[tuple[str, float]]:
    """Gears whose rigid body turns about a parallel axis that misses the gear's center."""
    out = []
    for inst in asm.placed():
        gear = inst.part.gear
        if gear is None or inst.matrix is None or (inst.id, "main") not in mech.group_of:
            continue
        g = mech.group(inst.id)
        if g == mech.ground:
            continue
        frame = inst.matrix @ gear.frame()
        center, axis = frame[:3, 3], frame[:3, 2]
        offsets = []
        for j in mech.joints:
            if j.kind not in ("revolute", "motor") or g not in (
                mech.group_of.get(j.a),
                mech.group_of.get(j.b),
            ):
                continue
            ax = j.axis / np.linalg.norm(j.axis)
            if abs(float(np.dot(ax, axis))) < 0.99:
                continue
            d = center - j.point
            offsets.append(float(np.linalg.norm(d - np.dot(d, ax) * ax)))
        if offsets and min(offsets) > 1.0:
            out.append((inst.id, min(offsets)))
    return out


def _mesh_message(asm: Assembly, a: str, b: str) -> str:
    ia, ib = asm.instances.get(a), asm.instances.get(b)
    if ia is None or ib is None or ia.matrix is None or ib.matrix is None:
        return f"'{a}' and '{b}' can't mesh because one isn't placed."
    ga, gb = ia.part.gear, ib.part.gear
    if ga is None or gb is None:
        return f"'{a}' or '{b}' isn't a gear."
    ca = (ia.matrix @ ga.frame())[:3, 3]
    cb = (ib.matrix @ gb.frame())[:3, 3]
    dist = float(np.linalg.norm(cb - ca)) / cn.STUD
    need = (ga.radius + gb.radius) / cn.STUD
    return (
        f"{ia.part.name} '{a}' and {ib.part.name} '{b}' don't mesh: their centers are "
        f"{dist:.2f} studs apart and {ga.teeth} + {gb.teeth} teeth need {need:.2f}."
    )


def _motors(asm: Assembly) -> list[str]:
    return [i.id for i in asm.placed() if i.part.kind == "motor" and len(i.part.bodies) > 1]


# Parts that only join others. A housing that carries nothing else is treated as mounted.
_JOINERS = {"pin", "axle", "axle_pin", "bush"}


def _reachable(mech: Mechanism, start: int, skip) -> set[int]:
    """Body groups reached from start through joints and gear meshes, without joint skip."""
    adj: dict[int, set[int]] = {g: set() for g in range(len(mech.bodies))}
    for j in mech.joints:
        if j is skip:
            continue
        x, y = mech.group_of[j.a], mech.group_of[j.b]
        adj[x].add(y)
        adj[y].add(x)
    for gm in mech.meshes:
        x = mech.group_of[(gm.a, mech.asm.instances[gm.a].part.gear.body)]
        y = mech.group_of[(gm.b, mech.asm.instances[gm.b].part.gear.body)]
        adj[x].add(y)
        adj[y].add(x)
    seen, todo = {start}, [start]
    while todo:
        g = todo.pop()
        for h in adj[g] - seen:
            seen.add(h)
            todo.append(h)
    return seen


def _motor_can_turn(mech: Mechanism, motor: str) -> bool:
    from technik.solve.mechanism import _idle_rows, constraint_rows

    a, _ = constraint_rows(mech)
    if mech.idle:
        a = np.concatenate([a, _idle_rows(mech)])
    for j in mech.joints:
        if j.kind == "motor" and j.a[0] == motor:
            i, k = mech.group_of[j.a], mech.group_of[j.b]
            housing_side = _reachable(mech, i, j)
            if mech.ground not in housing_side:
                # The housing hangs from the motor's own output.
                carried = any(
                    mech.asm.instances[iid].part.kind not in _JOINERS and iid != motor
                    for g in housing_side
                    for iid, _ in mech.bodies[g]
                )
                if carried:
                    # The motor swings what it carries, so it can turn.
                    return True
                # A bare housing counts as mounted, so a loose housing can't turn in
                # place of a locked output.
                hold = np.zeros((6, 6 * len(mech.bodies)))
                hold[:, 6 * i : 6 * i + 6] = np.eye(6)
                a = np.concatenate([a, hold])
            # When the housing reaches the ground without this joint, the ground already
            # holds it. Holding it as well would freeze a motor whose output carries the
            # anchor, as when two motors drive one part.
            r = np.zeros(6 * len(mech.bodies))
            r[6 * k : 6 * k + 3] += j.axis
            r[6 * i : 6 * i + 3] -= j.axis
            with_lock = np.concatenate([a, r[None]])
            return np.linalg.matrix_rank(with_lock, 1e-7) > np.linalg.matrix_rank(a, 1e-7)
    return True


# --- describe --------------------------------------------------------------------------------


def describe(asm: Assembly, mech: Mechanism | None = None) -> str:
    mech = mech or analyze(asm)
    doc = asm.document
    lines = []
    named = [i for i in asm.instances.values() if not i.auto]
    auto = [i for i in asm.instances.values() if i.auto]
    extra = f" + {len(auto)} pins and joiners" if auto else ""
    lines.append(
        f"{asm.name or 'Model'}: {len(named)} parts{extra}, {len(mech.bodies)} rigid bodies, "
        f"{mech.dof} degree{'s' if mech.dof != 1 else ''} of freedom"
    )
    ports = (doc.electronics or {}).get("ports", {}) if doc else {}
    port_of = {str(v): str(k) for k, v in ports.items()}
    motors = _motors(asm)
    if motors:
        parts = []
        for m in motors:
            p = port_of.get(m)
            name = asm.instances[m].part.name
            parts.append(f"motor {p} ({name} '{m}')" if p else f"{name} '{m}' (no port)")
        lines.append("Inputs: " + ", ".join(parts))
    sensors = [i for i in asm.placed() if i.part.kind == "sensor"]
    if sensors:
        lines.append(
            "Sensors: "
            + ", ".join(f"{port_of.get(s.id, '-')}: {s.part.name} '{s.id}'" for s in sensors)
        )
    if mech.meshes:
        pairs = []
        for gm in mech.meshes:
            ta, tb = gm.teeth
            r = tb / ta if ta else 0
            ratio = f"{r:g}:1" if r >= 1 else f"1:{1 / r:g}"
            pairs.append(f"{gm.a} ({ta}) -> {gm.b} ({tb}) {ratio}{_kind(gm.kind)}")
        lines.append("Gear meshes: " + "; ".join(pairs) + ".")
    for m in motors:
        held: set[int] = set()
        maxdps = float(asm.instances[m].part.params.get("max_speed_dps", 1000))
        sp = body_speeds(mech, {m: maxdps}, held)
        if sp is None:
            lines.append(f"Motor '{m}' at 100% ({maxdps:g} deg/s): the mechanism is locked.")
            continue
        out_g = mech.group_of[(m, "output")]
        w0 = sp.get(out_g)
        moving = []
        for g, w in sp.items():
            if w is None or g == out_g or g in held or g == mech.ground:
                continue
            mag = float(np.linalg.norm(w))
            if mag < 1e-3:
                continue
            sign = ""
            if w0 is not None and np.linalg.norm(w0) > 0:
                cos = float(w @ w0) / (mag * float(np.linalg.norm(w0)))
                if abs(cos) > 0.999:
                    sign = ", same direction" if cos > 0 else ", opposite direction"
            moving.append((mag, f"{mech.group_name(g)} {mag:.4g} deg/s{sign}"))
        moving.sort(key=lambda x: -x[0])
        head = f"Motor '{m}' at 100% ({maxdps:g} deg/s on {mech.group_name(out_g)})"
        if moving:
            lines.append(head + ": " + "; ".join(t for _, t in moving) + ".")
        else:
            lines.append(head + ": nothing else turns.")
        loose = [mech.group_name(g) for g in held]
        if loose:
            lines.append(
                f"Motor '{m}' housing isn't fixed to the frame; its speeds assume it is held still."
            )
    lines += robustness(asm, mech, motors)
    free = mech.dof - len(motors)
    if free > 0:
        lines.append(
            f"Free motion not driven by a motor: {free} degree"
            f"{'s' if free != 1 else ''} of freedom."
        )
    if mech.idle:
        names = sorted(mech.group_name(g) for g in mech.idle)
        lines.append(f"Spin freely in place: {', '.join(names)}.")
    bom = Counter()
    for i in asm.instances.values():
        bom[(i.part.name, _color_name(asm, i.color))] += 1
    items = [f"{name} x{n}" + (f" {col}" if col else "") for (name, col), n in sorted(bom.items())]
    lines.append("BOM: " + ", ".join(items) + ".")
    errs = [d for d in asm.diagnostics if d.severity == "error"]
    if errs:
        lines.append(f"{len(errs)} error{'s' if len(errs) != 1 else ''}; run validate for details.")
    return "\n".join(lines)


def _kind(kind: str) -> str:
    return "" if kind == "spur" else f", {kind}"


def _color_name(asm: Assembly, code: int) -> str:
    if asm.catalog is None:
        return str(code)
    from technik.ldraw.colors import ColorTable, color_key

    c = ColorTable(asm.catalog.library.ldconfig).colors.get(code)
    return color_key(c.name) if c else str(code)


# --- robustness ------------------------------------------------------------------------------

BACKLASH_MM = 0.1  # placeholder circular backlash per mesh until LEGO gears are measured
PRESSURE_ANGLE = 20.0  # degrees, assumed


def robustness(asm: Assembly, mech: Mechanism, motors: list[str]) -> list[str]:
    """Lines on what makes the design fragile: gear lash at each output, the force pushing
    each mesh apart at motor stall, and gears on overhanging axles."""
    import math

    from technik.physics.world import MOTOR

    out: list[str] = []
    for m in motors:
        sp = body_speeds(mech, {m: 1.0})
        if not sp or not mech.meshes:
            continue
        stall = MOTOR.get(asm.instances[m].part.name, (0.2, 1000.0))[0]  # N m
        # Walk the gear train out from the motor. The play of a gear is the play of the
        # gear driving it plus this mesh's backlash, seen at this gear's speed.
        gear_group = {}
        for gid in {x for gm in mech.meshes for x in (gm.a, gm.b)}:
            inst = asm.instances[gid]
            gear_group[gid] = mech.group_of[(gid, inst.part.gear.body)]
        start = mech.group_of[(m, "output")]
        play = {start: 0.0}
        forces = []
        frontier = [start]
        while frontier:
            g = frontier.pop(0)
            for gm in mech.meshes:
                ga, gb = gear_group[gm.a], gear_group[gm.b]
                if g not in (ga, gb):
                    continue
                near, far = (gm.a, gm.b) if g == ga else (gm.b, gm.a)
                gn, gf = gear_group[near], gear_group[far]
                wn, wf = sp.get(gn), sp.get(gf)
                if wn is None or wf is None or np.linalg.norm(wn) < 1e-9:
                    continue
                r_near = asm.instances[near].part.gear.radius * 0.4  # mm
                v_pitch = float(np.linalg.norm(wn)) * r_near
                torque = stall / float(np.linalg.norm(wn))  # N m at the driving gear
                forces.append(
                    (torque / (r_near / 1000.0) * math.tan(math.radians(PRESSURE_ANGLE)), gm)
                )
                if gf in play:
                    continue
                ratio = float(np.linalg.norm(wf)) / float(np.linalg.norm(wn))
                play[gf] = play[g] * ratio + math.degrees(
                    BACKLASH_MM * float(np.linalg.norm(wf)) / v_pitch
                )
                frontier.append(gf)
        named = sorted(
            ((d, mech.group_name(g)) for g, d in play.items() if g != start and d > 0.05),
            reverse=True,
        )
        if named:
            parts = ", ".join(f"{n} {d:.1f} degrees" for d, n in named[:4])
            out.append(
                f"Play in the gear train of motor '{m}' with the motor held still "
                f"(assuming {BACKLASH_MM} mm of backlash per mesh): {parts}."
            )
        if forces:
            f, gm = max(forces, key=lambda x: x[0])
            out.append(
                f"At motor '{m}' stall, the largest force pushing gears apart is "
                f"{f:.0f} N, at {gm.a} and {gm.b}."
            )
    out += _overhang(asm, mech)
    return out


def _overhang(asm: Assembly, mech: Mechanism) -> list[str]:
    """Gears mounted past the last hole that supports their axle."""
    lines = []
    for gm in mech.meshes:
        for gid in (gm.a, gm.b):
            mount = next((c for c in asm.connections if c.female == gid), None)
            if mount is None:
                continue
            axle = mount.male
            supports = [
                c.station
                for c in asm.connections
                if c.male == axle
                and c.male_conn == mount.male_conn
                and asm.instances[c.female].part.kind
                in ("beam", "frame", "motor", "hub", "connector")
            ]
            if not supports:
                continue
            s = mount.station
            if s < min(supports) - 1.01 or s > max(supports) + 1.01:
                d = min(abs(s - x) for x in supports)
                lines.append(
                    f"Gear '{gid}' sits {d:g} studs past the last support of its "
                    f"axle '{axle}', so the axle can bend and the teeth can skip "
                    "under load. Add a beam or bush closer to the gear."
                )
    return sorted(set(lines))
